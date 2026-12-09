import time
import ctypes
import tkinter as tk
from tkinter import ttk
from mechanism_client import ManualClient
from parallel_client import ParallelClient
from extension_prepare import ExtensionPreparation

KEYBOARD_AXIS_EFFORTS=(5000,150,150)

def keyboard_client(write,before_start):
    return ParallelClient(write,before_start,axis_efforts=KEYBOARD_AXIS_EFFORTS)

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
        self.mouse_intent=None
        self.mouse_session=False
        self.mouse_down=lambda: bool(ctypes.windll.user32.GetAsyncKeyState(1)&0x8000)
        self.client=ManualClient(self.write)
        self.parallel=keyboard_client(self.write,self.prepare_keyboard)
        self.preparation=ExtensionPreparation(self.write)
        self.key_down=lambda vk: bool(ctypes.windll.user32.GetAsyncKeyState(vk)&0x8000)
        self.foreground=lambda w: ctypes.windll.user32.GetForegroundWindow()==ctypes.windll.user32.GetAncestor(w.winfo_id(),2)
        self.buttons=[]
        self.labels=[]
        self.last_status=None
        self.last_ack=None
        self.bridge=None
        self.last_query=0.0
        self.fault_requested_at=None
        self.last_fault_entry=None
        self.fault_text=''
        self.fault_source=None;self.last_fault_detail=None
        app.root.after(40,self.tick)
    def write(self,text):
        if self.app.bridge is None or not self.app.bridge.alive or not hasattr(self.app.bridge,'_write'):
            raise OSError('串口未连接')
        self.app.bridge._write(text)
    def stop(self):
        self.preparation.cancel(send=False)
        self.held_button=None
        self.mouse_intent=None;self.mouse_session=False
        self.client.intent=None
        self.client.phase='idle'
        self.client.in_flight=False
        self.parallel.cancel(send=False)
        if self.app.bridge is not None and self.app.bridge.alive:
            try:self.write('US\r')
            except OSError as exc:self.app.log(f'机构停止命令未送达：{exc}')
    def emergency_stop(self):
        # Explicit Space/Esc/stop uses immediate disable for a live mechanism.
        # Ordinary release and pre-arm cleanup retain the smooth stop path.
        s=self.client.status
        active=s is not None and time.monotonic()-self.client.status_at<.5 and (s['armed'] or s['va'] or s['busy'])
        try:
            if active:self.write('UX\r')
        except OSError as exc:self.app.log(f'机构急停命令未送达：{exc}')
        finally:self.stop()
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
        if self.mouse_session:
            if self.key_down(32) or self.key_down(27):
                self.app.emergency_stop('键盘全停，松开鼠标后重新操作')
            return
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
        ttk.Label(body,text='键盘默认：回转 0.5rad/s · 升降/伸缩 1.5RPM\nJ 回转 / K 升降 / L 伸缩，可同时按住 · Shift+新按键反向，按住期间方向锁存\n松一键仅停该轴 · 空格 / Esc 全停 · 鼠标同档单轴 · 无外接行程限位',foreground='#9b3b00').grid(row=8,column=0,columnspan=5,sticky='w',pady=(10,0))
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
        holding=self.client.intent is not None or self.mouse_intent is not None
        if not holding and not self.mouse_session:
            self.held_button=None;return
        w=self.window
        try:
            focused=w.focus_displayof() if w is not None and w.winfo_exists() else None
            safe=focused is not None and focused.winfo_toplevel() is w and self.foreground(w)
            if holding:safe=safe and self.held_button is not None and self.mouse_down()
        except (OSError,AttributeError,tk.TclError):safe=False
        if not safe:self.stop()
    def check_focus(self):
        if self.window is not None and self.window.winfo_exists():
            focused=self.window.focus_displayof()
            if focused is None or focused.winfo_toplevel() is not self.window:
                self.stop()
    def press(self,axis,direction,button):
        now=time.monotonic()
        if axis<3:
            s=self.parallel.status
            if s is None or not 0<=now-self.parallel.status_at<.5:
                self.app.log('机构反馈未就绪，请等待在线状态。');return 'break'
            if s['fault']:
                self.app.log('机构故障锁定，请先查看原因并复位故障。');return 'break'
            if s['yprobe'] and not self.parallel.allow_probe:
                self.app.log('主控是调试验证固件，日常运动已禁用。');return 'break'
            if s['ready']&7!=7:
                self.app.log('先使能 ID5 / ID6，等待回转、升降、伸缩三轴准备完成后再遥控。');return 'break'
            if s['vec']!=7:
                self.app.log('主控固件不支持三轴平滑遥控，请更新固件。');return 'break'
        if button.instate(['disabled']):return 'break'
        if self.preparation.active or axis==2 and self.preparation.phase in ('failed','cancelled'):
            self.app.log('先完成 ID6 准备，再开始遥控。');return 'break'
        if self.parallel.busy():
            self.app.log('键盘会话正在运行，先按空格停止再用鼠标。');return 'break'
        self.app.emergency_stop('切换到机构遥控，底盘已锁定')
        try:
            if axis<3:
                self.parallel.sample(set(),False,now)
                self.parallel.sample({axis},direction<0,now)
                accepted=self.parallel.busy()
                if accepted:
                    self.mouse_intent=(axis,self.parallel.values[axis]);self.mouse_session=True
            else:accepted=self.client.press(axis,direction,now)
            if accepted:self.held_button=button
            else:self.app.log('机构拒绝运动：检查就绪状态与限位。')
        except OSError as exc:self.app.log(str(exc))
        return 'break'
    def release(self):
        self.held_button=None
        try:
            if self.mouse_session:
                self.mouse_intent=None
                self.parallel.sample(set(),False,time.monotonic())
            else:self.client.release()
        except OSError:self.stop()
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
    def update_fault(self,bridge,now):
        s=self.client.status
        if s is None or not s['fault']:
            self.fault_requested_at=None;self.fault_text='';self.fault_source=None;self.last_fault_detail=None;return
        if self.fault_requested_at is None:
            self.fault_requested_at=now
            self.fault_query_at=now
            self.write('UF?\r')
            self.write('UT\r')
            self.app.log('机构故障锁定：已请求首发原因与电机快照。')
        if not self.fault_text and now-self.fault_query_at>=.5:
            self.write('UF?\r');self.fault_query_at=now
        entry=getattr(bridge,'mechanism_fault',None)
        if entry is None or entry is self.last_fault_entry or entry[0]<self.fault_requested_at:return
        self.last_fault_entry=entry
        try:
            fields=dict(part.split('=',1) for part in entry[1][3:].split(','))
            source,reason=fields['source'],fields['reason']
            self.fault_source=(source,reason)
            names={'COMMAND_TIMEOUT':'指令续租超时','LOOP_LATE':'主控调度超时',
                   'CHASSIS_FEEDBACK':'底盘停稳反馈丢失或非零','PORT_FAULT':'驱动或通信保护',
                   'NOT_READY':'轴就绪反馈丢失','OUTPUT_BLOCKED':'输出持续未获接收',
                   'OUTPUT_FAILED':'输出命令未获接收','STOP_OUTPUT_FAILED':'停止命令未获接收',
                   'JOG_TIMEOUT':'点动超时','NEGATIVE_LIMIT':'负向限位','POSITIVE_LIMIT':'正向限位'}
            self.fault_text=names.get(reason,reason)
            self.app.log(f"机构首发故障：{source}/{reason} · 轴 {fields.get('axis','?')} · 主控时刻 {fields.get('at','?')}ms")
        except (ValueError,KeyError):self.app.log('机构故障诊断格式无效：'+entry[1])

    def update_fault_detail(self,bridge):
        if self.fault_source!=('APP','PORT_FAULT'):return
        entry=getattr(bridge,'mechanism_diagnostics',None)
        if entry is None or entry is self.last_fault_detail or entry[0]<self.fault_requested_at:return
        self.last_fault_detail=entry
        try:
            fields=dict(part.split('=',1) for part in entry[1][3:].split(','))
            yf=int(fields.get('yf','0'))
            faults={1:'回转配置错误',2:'回转参数查询超时',3:'回转参数未通过校验',
                    4:'回转反馈丢失',5:'回转驱动报警',6:'回转速度保护',7:'回转转角保护',
                    8:'回转温度保护',9:'回转主控调度超时',10:'回转发送失败',11:'回转紧急停车',
                    12:'回转位置反馈突变',13:'回转停稳确认超时',14:'回转跟踪误差保护',15:'回转扭矩保护'}
            if yf:
                self.fault_text=faults.get(yf,f'回转驱动保护 {yf}')
                if yf==3 and fields.get('yreg')=='60':
                    bus=int(fields.get('ybus','-1'));uv=int(fields.get('yuv','-1'))
                    if bus>=0 and uv>=0:
                        self.fault_text=f'回转供电校验未通过 · 实测 {bus/1000:.1f}V · 驱动欠压设定 {uv/1000:.1f}V'
                if yf==6:
                    peak=max(abs(int(fields.get('yfv','0')))/1000,abs(int(fields.get('ypeak','0')))/1e6)
                    self.fault_text+=f' · 记录峰值 {peak:.3f}rad/s'
                self.app.log(f'机构驱动细节：{self.fault_text}（yf={yf}）')
            elif fields.get('cf')=='1':self.fault_text='CAN2 通信保护'
        except (ValueError,KeyError):self.app.log('机构驱动快照格式无效。')

    def tick(self):
        try:
            bridge=self.app.bridge
            if bridge is not self.bridge:
                self.preparation.cancel('ID6 准备已取消：串口连接改变',send=False)
                self.client=ManualClient(self.write)
                self.parallel=keyboard_client(self.write,self.prepare_keyboard)
                self.held_button=None;self.bridge=bridge;self.last_status=None;self.last_ack=None
                self.fault_requested_at=None;self.last_fault_entry=None;self.fault_text=''
                self.fault_source=None;self.last_fault_detail=None
                self.mouse_intent=None;self.mouse_session=False
            now=time.monotonic()
            if bridge is not None and bridge.alive:
                entry=getattr(bridge,'mechanism_status',None)
                if entry is not None and entry is not self.last_status:
                    self.last_status=entry;self.client.receive(entry[1],entry[0]);self.parallel.receive(entry[1],entry[0])
                ack=getattr(bridge,'mechanism_ack',None)
                if ack is not None and ack is not self.last_ack:
                    self.last_ack=ack;self.client.receive(ack[1],ack[0]);self.parallel.receive(ack[1],ack[0])
                self.update_fault(bridge,now)
                self.update_fault_detail(bridge)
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
                if self.mouse_session:
                    s=self.parallel.status
                    if not self.parallel.busy():
                        self.mouse_intent=None;self.mouse_session=False;self.held_button=None
                    elif self.mouse_intent is None and s and self.parallel.phase=='active' and not s['vm'] and not s['busy']:
                        self.parallel.cancel();self.mouse_session=False
            else:
                self.preparation.cancel('ID6 准备已取消：串口未连接',send=False)
                self.held_button=None;self.mouse_intent=None;self.mouse_session=False;self.client.intent=None;self.client.status=None
                self.parallel.cancel(send=False);self.parallel.status=None
            if self.window is not None and self.window.winfo_exists():
                s=self.client.status
                fresh=s is not None and now-self.client.status_at<.5
                if fresh and s['fault']:summary='机构故障锁定'+(' · '+self.fault_text if self.fault_text else ' · 正在读取原因')
                elif fresh and s['yprobe']:summary='主控为调试验证固件 · 日常运动已禁用'
                elif self.preparation.active:summary=self.preparation.message
                elif self.mouse_session:summary='鼠标单轴平滑遥控中 · 松手停' if self.mouse_intent else '鼠标松手 · 平滑停车 / 停稳确认中'
                elif self.parallel.busy():
                    summary='键盘并行准备中' if self.parallel.phase=='arming' else '键盘并行会话 · J/K/L 独立按住，空格全停'
                elif self.client.intent:summary='单轴连续遥控中' if self.client.continuous else '单轴限时点动中'
                elif fresh and s['busy']:summary='准备 / 停稳确认中'
                elif fresh and s['ready']&7!=7:summary='先使能 ID5 / ID6，等待三轴准备完成后遥控'
                elif fresh and s['vec']!=7:summary='主控固件不支持三轴平滑遥控，请更新固件'
                elif self.preparation.message:summary=self.preparation.message
                elif fresh:summary='已连接 · 鼠标单轴 / J/K/L 三轴平滑遥控待命'
                else:summary='未连接或固件不支持'
                self.summary.set(summary)
                for a,pair in enumerate(self.buttons):
                    safe=fresh and bool(s['ready']&(1<<a)) and not s['fault'] and not s['yprobe'] and not self.preparation.active
                    if a==2 and self.preparation.phase in ('failed','cancelled'):safe=False
                    intent=self.mouse_intent if self.mouse_session else self.client.intent
                    held=intent is not None and intent[0]==a
                    prepared=a>=3 or (fresh and s['ready']&7==7 and s['vec']==7)
                    ready=safe and prepared and not s['busy'] and not s['armed'] and not s['va'] and not self.parallel.busy() and self.client.intent is None
                    if fresh and s['fault']:label='故障锁定'
                    elif fresh and s['yprobe']:label='辨识固件 · 禁用'
                    elif held:label='遥控中 · 松手停'
                    elif a<3 and self.parallel.busy() and self.parallel.values[a]:label='键盘遥控中'
                    elif ready:label='就绪'
                    elif a>=3:label='暂不启用'
                    elif fresh and s['busy']:label='起停确认 / 另一轴运行'
                    elif fresh and s['ready']&7!=7:label='等待三轴准备'
                    else:label='等待反馈 / 使能'
                    self.labels[a].configure(text=label)
                    for j,b in enumerate(pair):
                        # Keep the held control live for normal Release/Leave events.
                        allowed=ready or (safe and held and b is self.held_button and (self.mouse_session or not self.parallel.busy()))
                        b.state(['!disabled'] if allowed and not s['neg' if j==0 else 'pos']&(1<<a) else ['disabled'])
        except Exception as exc:
            self.stop();self.app.log(f'机构遥控：{exc}')
        finally:self.app.root.after(40,self.tick)
