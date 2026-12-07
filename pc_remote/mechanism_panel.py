import time
import ctypes
import tkinter as tk
from tkinter import ttk
from mechanism_client import ManualClient
from parallel_client import ParallelClient
from extension_prepare import ExtensionPreparation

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
        self.held_button=None
        self.mouse_down=lambda: bool(ctypes.windll.user32.GetAsyncKeyState(1)&0x8000)
        self.client=ManualClient(self.write)
        self.parallel=ParallelClient(self.write,self.prepare_keyboard)
        self.preparation=ExtensionPreparation(self.write)
        self.key_down=lambda vk: bool(ctypes.windll.user32.GetAsyncKeyState(vk)&0x8000)
        self.foreground=lambda w: ctypes.windll.user32.GetForegroundWindow()==ctypes.windll.user32.GetAncestor(w.winfo_id(),2)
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
        self.preparation.cancel(send=False)
        self.held_button=None
        self.client.intent=None
        self.client.phase='idle'
        self.client.in_flight=False
        self.parallel.cancel(send=False)
        if self.app.bridge is not None and self.app.bridge.alive:
            try:self.write('US\r')
            except OSError as exc:self.app.log(f'机构停止命令未送达：{exc}')
    def busy(self):
        s=self.client.status
        return self.preparation.active or self.client.intent is not None or self.parallel.busy() or bool(s and (s['armed'] or s['va'] or s['busy'] or s['fault']))
    def prepare_keyboard(self):
        self.app.emergency_stop('切换到机构键盘遥控，底盘已锁定')
    def keyboard_eligible(self):
        w=self.window
        try:
            if w is None or not w.winfo_exists() or not self.foreground(w):return False
            focused=w.focus_displayof()
            return (focused is not None and focused.winfo_toplevel() is w and
                    focused.winfo_class() not in ('Entry','TEntry','Text','TCombobox','Spinbox','TSpinbox'))
        except (OSError,AttributeError,tk.TclError):return False
    def check_keyboard(self,now):
        if self.preparation.active or not self.keyboard_eligible() or self.client.intent is not None:
            self.parallel.sample(set(),False,now,False)
            return
        if self.key_down(32) or self.key_down(27):
            self.app.emergency_stop('键盘全停，松开 J/K/L 后重新操作')
            return
        keys={axis for axis,vk in enumerate((ord('J'),ord('K'),ord('L'))) if self.key_down(vk)}
        if self.preparation.phase in ('failed','cancelled'):keys.discard(2)
        self.parallel.sample(keys,self.key_down(16),now)
    def open(self):
        if self.window is not None and self.window.winfo_exists():
            self.window.lift();return
        w=self.window=tk.Toplevel(self.app.root)
        self.parallel.cancel(send=False)
        w.title('整车遥控 · 机械臂与物料转盘')
        w.resizable(False,False)
        body=ttk.Frame(w,padding=14);body.pack(fill='both',expand=True)
        self.summary=tk.StringVar(value='未连接 · CAN2 1M · 按住遥控')
        ttk.Label(body,textvariable=self.summary).grid(row=0,column=0,columnspan=5,sticky='w',pady=(0,12))
        self.buttons=[];self.labels=[]
        ttk.Label(body,text='J 回转 / K 升降 / L 伸缩，可同时按住 · Shift+新按键反向，按住期间方向锁存\n松一键仅停该轴 · 空格 / Esc 全停 · 鼠标单轴 · 无外接行程限位',foreground='#9b3b00').grid(row=8,column=0,columnspan=5,sticky='w',pady=(10,0))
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
    def check_hold(self):
        if self.client.intent is None:
            self.held_button=None;return
        w=self.window
        try:
            focused=w.focus_displayof() if w is not None and w.winfo_exists() else None
            held=self.held_button is not None and self.mouse_down() and focused is not None and focused.winfo_toplevel() is w
        except (OSError,AttributeError,tk.TclError):held=False
        if not held:self.stop()
    def check_focus(self):
        if self.window is not None and self.window.winfo_exists():
            focused=self.window.focus_displayof()
            if focused is None or focused.winfo_toplevel() is not self.window:
                self.stop()
    def press(self,axis,direction,button):
        if button.instate(['disabled']):return 'break'
        if self.preparation.active or axis==2 and self.preparation.phase in ('failed','cancelled'):
            self.app.log('先完成 ID6 准备，再开始遥控。');return 'break'
        if self.parallel.busy():
            self.app.log('键盘会话正在运行，先按空格停止再用鼠标。');return 'break'
        self.app.emergency_stop('切换到机构遥控，底盘已锁定')
        try:
            if self.client.press(axis,direction,time.monotonic()):self.held_button=button
            else:self.app.log('机构拒绝运动：检查就绪状态与限位。')
        except OSError as exc:self.app.log(str(exc))
        return 'break'
    def release(self):
        self.held_button=None
        try:self.client.release()
        except OSError:self.client.intent=None;self.client.phase='idle'
    def reset(self):
        self.stop()
        try:self.client.reset()
        except OSError as exc:self.app.log(str(exc))
    def enable_axis(self,axis):
        s=self.client.status
        if self.preparation.active or self.app.armed or self.client.intent is not None or self.parallel.busy() or s and (s['armed'] or s['va'] or s['fault']):
            self.app.log('先停止底盘和机构，再使能张大头电机。');return
        try:
            if axis==2:
                self.app.emergency_stop('准备 ID6，底盘已锁定')
                if not self.preparation.start(self.app.bridge,time.monotonic()):self.app.log(self.preparation.message)
            else:self.write(f'UE{axis}\rU?\r')
        except OSError as exc:self.app.log(str(exc))
    def close(self):
        self.stop()
        if self.window is not None:self.window.destroy();self.window=None
    def tick(self):
        try:
            bridge=self.app.bridge
            if bridge is not self.bridge:
                self.preparation.cancel('ID6 准备已取消：串口连接改变',send=False)
                self.client=ManualClient(self.write)
                self.parallel=ParallelClient(self.write,self.prepare_keyboard)
                self.held_button=None;self.bridge=bridge;self.last_status=None
            now=time.monotonic()
            if bridge is not None and bridge.alive:
                entry=getattr(bridge,'mechanism_status',None)
                if entry is not None and entry is not self.last_status:
                    self.last_status=entry;self.client.receive(entry[1],entry[0]);self.parallel.receive(entry[1],entry[0])
                preparing=self.preparation.active
                if preparing:
                    self.check_focus()
                    self.preparation.tick(bridge,now)
                    if not self.preparation.active:self.app.log(self.preparation.message)
                if not preparing and now-self.last_query>=.2:self.write('U?\r');self.last_query=now
                self.check_hold()
                self.check_keyboard(now)
                self.client.tick(now)
                self.parallel.tick(now)
            else:
                self.preparation.cancel('ID6 准备已取消：串口未连接',send=False)
                self.held_button=None;self.client.intent=None;self.client.status=None
                self.parallel.cancel(send=False);self.parallel.status=None
            if self.window is not None and self.window.winfo_exists():
                s=self.client.status
                fresh=s is not None and now-self.client.status_at<.5
                if self.preparation.active:summary=self.preparation.message
                elif self.parallel.busy():
                    summary='键盘并行准备中' if self.parallel.phase=='arming' else '键盘并行会话 · J/K/L 独立按住，空格全停'
                elif fresh and s['fault']:summary='机构故障锁定'
                elif self.client.intent:summary='单轴连续遥控中' if self.client.continuous else '单轴限时点动中'
                elif self.preparation.message:summary=self.preparation.message
                elif fresh and s['busy']:summary='准备 / 停稳确认中'
                elif fresh:summary='已连接 · J/K/L 三轴键盘待命' if s['vec']==7 else '旧固件 · 键盘多轴不可用，鼠标单轴'
                else:summary='未连接或固件不支持'
                self.summary.set(summary)
                for a,pair in enumerate(self.buttons):
                    ready=fresh and bool(s['ready']&(1<<a)) and not s['fault'] and not s['busy'] and not self.parallel.busy() and not self.preparation.active
                    if a==2 and self.preparation.phase in ('failed','cancelled'):ready=False
                    self.labels[a].configure(text='就绪' if ready else ('暂不启用' if a>=3 else '等待反馈 / 使能'))
                    for j,b in enumerate(pair):b.state(['!disabled'] if ready and not s['neg' if j==0 else 'pos']&(1<<a) else ['disabled'])
        except Exception as exc:
            self.stop();self.app.log(f'机构遥控：{exc}')
        finally:self.app.root.after(40,self.tick)
