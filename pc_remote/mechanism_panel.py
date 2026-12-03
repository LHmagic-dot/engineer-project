import time
import tkinter as tk
from tkinter import ttk
from mechanism_client import ManualClient

AXES=(('底座回转','达妙 DM-J4310 / CAN2','负向','正向'),
      ('丝杆升降','张大头 35 · X · CAN2 ID5','负向','正向'),
      ('齿条伸缩','张大头 28 · X · CAN2 ID6','负向','正向'),
      ('夹爪开合','360° 舵机 / 待确认类型','松开','夹紧'),
      ('末端平移','360° 舵机 / 待确认类型','退回','前移'),
      ('物料转盘','360° 舵机 / 待确认类型','反转','正转'))

class MechanismPanel:
    def __init__(self,app):
        self.app=app
        self.window=None
        self.client=ManualClient(self.write)
        self.buttons=[]
        self.labels=[]
        self.last_status=None
        self.bridge=None
        self.last_query=0.0
        app.root.after(40,self.tick)
    def write(self,text):
        if self.app.bridge is None or not self.app.bridge.alive or not hasattr(self.app.bridge,'_write'):
            raise OSError('串口未连接')
        self.app.bridge._write(text)
    def stop(self):
        self.client.intent=None
        self.client.phase='idle'
        self.client.in_flight=False
        if self.app.bridge is not None and self.app.bridge.alive:
            try:self.write('US\r')
            except OSError as exc:self.app.log(f'机构停止命令未送达：{exc}')
    def busy(self):
        s=self.client.status
        return self.client.intent is not None or bool(s and (s['armed'] or s['busy'] or s['fault']))
    def open(self):
        if self.window is not None and self.window.winfo_exists():
            self.window.lift();return
        w=self.window=tk.Toplevel(self.app.root)
        w.title('整车遥控 · 机械臂与物料转盘')
        w.resizable(False,False)
        body=ttk.Frame(w,padding=14);body.pack(fill='both',expand=True)
        self.summary=tk.StringVar(value='未连接 · CAN2 1M · 人工点动')
        ttk.Label(body,textvariable=self.summary).grid(row=0,column=0,columnspan=5,sticky='w',pady=(0,12))
        self.buttons=[];self.labels=[]
        ttk.Label(body,text='限时点动 · 无外接行程限位 · 方向待实物核对',foreground='#9b3b00').grid(row=8,column=0,columnspan=5,sticky='w',pady=(10,0))
        for a,(name,device,negative,positive) in enumerate(AXES):
            ttk.Label(body,text=name,width=12).grid(row=a+1,column=0,sticky='w',pady=8)
            ttk.Label(body,text=device,width=30).grid(row=a+1,column=1,sticky='w')
            pair=[]
            for column,sign,label in ((2,-1,negative),(3,1,positive)):
                button=ttk.Button(body,text=label,width=8,takefocus=False,state='disabled')
                button.grid(row=a+1,column=column,padx=4)
                button.bind('<ButtonPress-1>',lambda e,a=a,d=sign,b=button:self.press(a,d,b))
                button.bind('<ButtonRelease-1>',lambda e:self.release())
                button.bind('<Leave>',lambda e:self.release())
                pair.append(button)
            self.buttons.append(pair)
            label=ttk.Label(body,text='等待在线反馈',width=14)
            label.grid(row=a+1,column=4,padx=(12,0));self.labels.append(label)
        prepare=ttk.Frame(body);prepare.grid(row=9,column=0,columnspan=5,sticky='ew',pady=(10,0))
        ttk.Button(prepare,text='使能 ID5',command=lambda:self.enable_axis(1)).pack(side='left')
        ttk.Button(prepare,text='使能 ID6',command=lambda:self.enable_axis(2)).pack(side='left',padx=8)
        footer=ttk.Frame(body);footer.grid(row=10,column=0,columnspan=5,sticky='ew',pady=(14,0))
        ttk.Button(footer,text='停止并锁定',command=self.app.emergency_stop).pack(side='left')
        ttk.Button(footer,text='复位故障锁',command=self.reset).pack(side='left',padx=10)
        ttk.Label(footer,text='遥控模式 · OPS 未安装 · 自动任务关闭').pack(side='right')
        w.protocol('WM_DELETE_WINDOW',self.close)
        w.bind('<FocusOut>',lambda e:w.after_idle(self.check_focus))
    def check_focus(self):
        if self.window is not None and self.window.winfo_exists():
            focused=self.window.focus_displayof()
            if focused is None or focused.winfo_toplevel() is not self.window:
                self.stop()
    def press(self,axis,direction,button):
        if button.instate(['disabled']):return 'break'
        self.app.emergency_stop('切换到机构点动，底盘已锁定')
        try:
            if not self.client.press(axis,direction,time.monotonic()):self.app.log('机构拒绝点动：检查就绪状态与限位。')
        except OSError as exc:self.app.log(str(exc))
        return 'break'
    def release(self):
        try:self.client.release()
        except OSError:self.client.intent=None;self.client.phase='idle'
    def reset(self):
        try:self.client.reset()
        except OSError as exc:self.app.log(str(exc))
    def enable_axis(self,axis):
        if self.app.armed or self.client.intent is not None:
            self.app.log('先停止底盘和机构，再使能张大头电机。');return
        try:self.write(f'UE{axis}\rU?\r')
        except OSError as exc:self.app.log(str(exc))
    def close(self):
        self.stop()
        if self.window is not None:self.window.destroy();self.window=None
    def tick(self):
        try:
            bridge=self.app.bridge
            if bridge is not self.bridge:
                self.client=ManualClient(self.write);self.bridge=bridge;self.last_status=None
            now=time.monotonic()
            if bridge is not None and bridge.alive:
                entry=getattr(bridge,'mechanism_status',None)
                if entry is not None and entry is not self.last_status:
                    self.last_status=entry;self.client.receive(entry[1],entry[0])
                if now-self.last_query>=.2:self.write('U?\r');self.last_query=now
                self.client.tick(now)
            else:self.client.intent=None;self.client.status=None
            if self.window is not None and self.window.winfo_exists():
                s=self.client.status
                fresh=s is not None and now-self.client.status_at<.5
                self.summary.set('机构故障锁定' if fresh and s['fault'] else ('单轴点动中' if self.client.intent else ('准备 / 停稳确认中' if fresh and s['busy'] else ('已连接 · CAN2 1M · 遥控待命' if fresh else '未连接或固件不支持'))))
                for a,pair in enumerate(self.buttons):
                    ready=fresh and bool(s['ready']&(1<<a)) and not s['fault'] and not s['busy']
                    self.labels[a].configure(text='就绪' if ready else ('暂不启用' if a>=3 else '等待反馈 / 使能'))
                    for j,b in enumerate(pair):b.state(['!disabled'] if ready and not s['neg' if j==0 else 'pos']&(1<<a) else ['disabled'])
        except (OSError,ValueError) as exc:
            self.client.intent=None;self.client.phase='idle';self.app.log(f'机构遥控：{exc}')
        finally:self.app.root.after(40,self.tick)
