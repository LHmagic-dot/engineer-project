import time
import ctypes
from collections import deque
import tkinter as tk
from tkinter import ttk
from mechanism_client import ManualClient, parse_status
from ops_guard import INPUT_EXPIRED, INPUT_MAX_AGE, linked_status_ok, manual
from parallel_client import ParallelClient
from extension_prepare import ExtensionPreparation
from arm_coordinates import stopped_sample
from linked_unlock import bus_voltage, supply_problem

KEYBOARD_AXIS_EFFORTS=(3500,150,150)
LINK_AXIS_EFFORTS=(650,130,130)
COMPETITION_EFFORTS = {
    'fine': (3000, 200, 200),
    'linked': (8500, 600, 600),
    'original': (14000, 1000, 1000),
}

def keyboard_client(write,before_start,on_link_timeout=None):
    client=ParallelClient(write,before_start,axis_efforts=KEYBOARD_AXIS_EFFORTS,keyboard_hold=True)
    client.on_link_timeout=on_link_timeout
    return client

AXES=(('底座回转','达妙 DM-J4310 / CAN2','负向','正向'),
      ('丝杆升降','张大头 35 · X · CAN2 ID5','负向','正向'),
      ('齿条伸缩','张大头 28 · X · CAN2 ID6','负向','正向'),
      ('夹爪开合','360° 舵机 / 待确认类型','松开','夹紧'),
      ('末端平移','360° 舵机 / 待确认类型','退回','前移'),
      ('物料转盘','360° 舵机 / 待确认类型','反转','正转'))

class LinkedWriteRefused(Exception):
    """Stop only after leaving the shared serial writer."""


class MechanismPanel:
    def __init__(self,app):
        self.app=app
        self.window=None
        self.position_request=None
        self._sampled_at = -float('inf')
        self.held_button=None
        self.mouse_intent=None
        self.mouse_session=False
        self.mouse_down=lambda: bool(ctypes.windll.user32.GetAsyncKeyState(1)&0x8000)
        self.client=ManualClient(self.write)
        self.parallel=keyboard_client(self.write,self.prepare_keyboard,self._link_timeout)
        self.preparation=ExtensionPreparation(self.write)
        self.key_down=lambda vk: bool(ctypes.windll.user32.GetAsyncKeyState(vk)&0x8000)
        self.foreground=lambda w: ctypes.windll.user32.GetForegroundWindow()==ctypes.windll.user32.GetAncestor(w.winfo_id(),2)
        self.buttons=[]
        self.labels=[]
        self.last_status=None
        self.last_ack=None
        self.bridge=None
        self._lift_request=None
        self.last_query=0.0
        self._early_queries=deque(maxlen=2)
        self._redundant_query=False
        self._queried_vector=None
        self.fault_requested_at=None
        self.last_fault_entry=None
        self._pending_archive=None
        self.release_required=False
        self.fault_text=''
        self.wheel_snapshot={}
        self.fault_source=None;self.last_fault_detail=None
        if not getattr(app, 'ignore_can2', False):
            app.root.after(20,self.tick)
    def apply_speed_profile(self):
        profile = getattr(self.app, "speed_profile", "linked")
        limited = manual(self.app.bridge) and profile != "original"
        if (self.parallel.status or {}).get('ymax') == 15000:
            self.parallel.axis_efforts = COMPETITION_EFFORTS.get(profile, COMPETITION_EFFORTS['fine'])
        else:
            self.parallel.axis_efforts = LINK_AXIS_EFFORTS if limited else KEYBOARD_AXIS_EFFORTS
        if self.window is not None and self.window.winfo_exists():
            self.speed_text.set(self._speed_hint())

    def _speed_hint(self):
        yaw, lift, extend = self.parallel.axis_efforts
        competition = (self.parallel.status or {}).get('ymax') == 15000
        lift_rpm = lift * 240 / 1000 if competition else lift / 100
        extend_rpm = extend * 80 / 1000 if competition else extend / 100
        note = "Enter 解锁整车，主页可直接按键" if manual(self.app.bridge) else "Enter 解锁底盘后联动"
        return (f"回转目标 {yaw / 10000:g} rad/s · 升降 {lift_rpm:g} RPM · 伸缩 {extend_rpm:g} RPM · {note}\n"
                "J 回转 / K 升降 / L 伸缩，可同时按住 · Shift + 新按键反向，按住期间方向不变\n"
                "松开 J 后减速并保持位置 · 切出两个窗口或关闭详情会释放保持\n"
                "空格 / Esc 全停 · 鼠标单轴松手停 · 无外接行程限位")

    def write(self,text):
        if getattr(self.app, 'ignore_can2', False) or getattr(self.app, 'easy_chassis_only', False):
            raise OSError('仅底盘模式禁用机构')
        if self.app.bridge is None or not self.app.bridge.alive or not hasattr(self.app.bridge,'_write'):
            raise OSError('串口未连接')
        bridge = self.app.bridge
        if getattr(self.app,"speed_profile","")=="race" and text not in (
                "U?\r","UNR3C\r","UNR?\r","US\r","UX\r","UF?\r","UT\r","UF?\rUT\r"):
            raise LinkedWriteRefused("赛速仅限底盘，机构控制已锁定")
        if (manual(bridge) and text.startswith(('UBH', 'UBD', 'UV', 'USM'))
                and hasattr(bridge, 'write_guarded')):
            def check():
                if not self.app.armed or bridge is not self.bridge or not self.app.ctrl:
                    return '联动会话已结束'
                return self.app.binding.check(bridge, controller=self.app.ctrl,
                                              sampled_at=self._sampled_at,
                                              axis_check=self.parallel.permits_write)
            reason = bridge.write_guarded(text, check)
            if reason:
                # No byte of this start reached the wire. A positively idle
                # device must not get a new APP/EMERGENCY fault just because
                # sample() set the local phase to arming before this check.
                # Unknown or active state keeps the original emergency path.
                if text in ('UBH\r', 'UBD\r') and self._confirmed_idle_before_start(bridge):
                    self.parallel.cancel(send=False)
                raise LinkedWriteRefused(reason)
        else:
            bridge._write(text)

    def _confirmed_idle_before_start(self, bridge):
        entry = getattr(bridge, 'mechanism_status', None)
        if (not entry or self.parallel.phase != 'arming' or bridge is not self.bridge
                or not 0 <= time.monotonic() - entry[0] < .5):
            return False
        s = parse_status(entry[1])
        return (linked_status_ok(s) and s['token'] == self.parallel.token and s['jh'] == 1
                and not (s['va'] or s['busy'] or s['vm']) and not self.parallel.in_flight)

    def _refused(self, exc):
        self.app.emergency_stop(str(exc), chassis_only=(str(exc) == INPUT_EXPIRED))

    def stop(self):
        if getattr(self.app, 'ignore_can2', False) or getattr(self.app, 'easy_chassis_only', False):
            return
        if self.preparing_joint():
            self.app.unlock.cancel(stop=False)
        self._lift_request=None
        self.preparation.cancel(send=False)
        self.held_button=None
        self.mouse_intent=None;self.mouse_session=False
        self.client.intent=None
        self.client.phase='idle'
        self.client.in_flight=False
        self.parallel.cancel(send=False)
        self.release_required=False
        if self.app.bridge is not None and self.app.bridge.alive:
            try:self.write('US\r')
            except OSError as exc:self.app.log(f'机构停止命令未送达：{exc}')
    def emergency_stop(self):
        # Explicit Space/Esc/stop uses immediate disable for a live mechanism.
        # Ordinary release and pre-arm cleanup retain the smooth stop path.
        s=self.client.status
        active=s is not None and time.monotonic()-self.client.status_at<.5 and (s['armed'] or s['va'] or s['busy'])
        try:
            if active or self.parallel.busy() or self.client.intent is not None:self.write('UX\r')
        except OSError as exc:self.app.log(f'机构急停命令未送达：{exc}')
        finally:self.stop()
    def _lift_pending(self,now):
        if self._lift_request is None:return False
        s=self.client.status
        acknowledged=(s and self.client.status_at>self._lift_request and
                      s['ready']&2 and not s['busy'] and s['ok'])
        if not acknowledged and now-self._lift_request<1.6:
            return True
        self._lift_request=None
        return False

    def busy(self):
        s=self.client.status
        return self._lift_pending(time.monotonic()) or self.preparation.active or self.client.intent is not None or self.parallel.busy() or bool(s and (s['armed'] or s['va'] or s['busy'] or s['fault']))
    def fault_locked(self):
        return bool(self.client.status and self.client.status['fault'])

    def drive_block_reason(self):
        if self.fault_locked():
            reason=self.fault_text or '正在读取首发原因'
            return f'故障锁定 · {reason}。确认停稳并排除故障后点“复位故障锁”，再按 Enter。'
        if self._lift_pending(time.monotonic()):return "升降 ID5 正在准备，请等待停稳确认。"
        if self.preparation.active:
            return 'ID6 准备中，请等待准备完成再解锁。'
        if self.parallel.busy():
            return '三轴尚未进入可联动状态，请等待联动确认或松键停稳后再解锁。'
        return '机构正在单独点动或停止，请松键停稳后再解锁。'

    def linked_available(self):
        s=self.parallel.status
        return bool(s and s.get('mix') and not s['yprobe'] and
                    0 <= time.monotonic()-self.parallel.status_at < .5)

    def preparing_joint(self):
        return bool(getattr(self.app, 'unlock', None) and self.app.unlock.pending)

    def joint_feedback_ok(self):
        return (self.bridge is self.app.bridge and self.linked_available()
                and linked_status_ok(self.parallel.status))

    def main_status(self):
        s = self.parallel.status
        if not self.linked_available():
            return '等待三轴联动反馈'
        if self.release_required:
            return '请松开全部 J/K/L 后重新按键'
        if not self.parallel.busy() and (s['va'] or s['busy']):
            return '三轴等待退出 · 等待主控确认停稳后再按'
        live = (s.get('sr') and s['va'] and s['vd'] and self.parallel.linked
                and self.parallel.token == s['token'])
        phase = {1:'预检', 2:'停机确认', 3:'使能中', 4:'使能中',
                 6:'缓停', 7:'等停稳', 8:'停机确认'}.get(s.get('js')) if live else None
        labels = []
        for i, label in enumerate(('J 回转', 'K 升降', 'L 伸缩')):
            v = self.parallel.values[i]
            bit = 1 << i
            if live and not v and self.parallel.in_flight and self.parallel.release_sent & bit:
                state = '已发松键'
            elif i == 0 and phase:
                state = phase
            elif live and s.get('zw', 0) & bit:
                state = '等停稳'
            elif s['vm'] & bit and not s['ready'] & bit:
                state = '等停'
            elif v and self.parallel.phase == 'arming':
                state = '等确认'
            elif self.parallel.in_flight and v != self.parallel.last_vector[i]:
                state = '等回包'
            elif v:
                state = '请求＋' if v > 0 else '请求－'
            elif i == 0 and s.get('jh') == 2:
                state = '保持'
            elif s['vm'] & (1 << i):
                state = '等停'
            else:
                state = '就绪' if s['ready'] & (1 << i) else '待准备'
            labels.append(label + ' ' + state)
        return '    '.join(labels)

    def drive_focus(self):
        return self.linked_available() and self.keyboard_eligible(panel_only=True)

    def drive_compatible(self):
        s=self.parallel.status
        return (self.linked_available() and self.parallel.linked and
                self.parallel.phase=='active' and s['vd'] and not s['fault'] and
                not self.preparation.active and self.client.intent is None)

    def prepare_keyboard(self):
        if self.parallel.status.get('mix'):
            return 'drive'
        self.app.emergency_stop('切换到机构键盘遥控，底盘已锁定')
    def keyboard_eligible(self,panel_only=False):
        if getattr(self.app,"speed_profile","")=="race":return False
        w=self.window
        try:
            joint = manual(self.app.bridge)
            if joint and not panel_only and not self.app.armed:return False
            if w is None or not w.winfo_exists():
                if panel_only or not joint:return False
                w=None
            focused=(w if w is not None else self.app.root).focus_displayof()
            if focused is None:return False
            top=focused.winfo_toplevel()
            if top is not w and (panel_only or top is not self.app.root or not self.linked_available()):return False
            return (self.foreground(top) and
                    focused.winfo_class() not in ('Entry','TEntry','Text','TCombobox','Spinbox','TSpinbox'))
        except (OSError,AttributeError,tk.TclError):return False
    def check_keyboard(self,now):
        self.release_required=False
        if getattr(self.app, 'easy_chassis_only', False):
            return
        if getattr(self.app,'easy',False) and self.app._manual_pause():
            self.parallel.sample(set(), False, now)
            return
        if self.mouse_session:
            if self.key_down(32) or self.key_down(27):
                self.app.emergency_stop('键盘全停，松开鼠标后重新操作')
            return
        if getattr(self.app,'test_wheel',None) or self._lift_pending(now) or self.preparation.active or not self.keyboard_eligible() or self.client.intent is not None:
            self.parallel.sample(set(),False,now,False)
            return
        if self.key_down(32) or self.key_down(27):
            self.app.emergency_stop('键盘全停，松开 J/K/L 后重新操作')
            return
        keys={axis for axis,vk in enumerate((ord('J'),ord('K'),ord('L'))) if self.key_down(vk)}
        if self.preparation.phase in ('failed','cancelled'):keys.discard(2)
        shift = self.key_down(16)
        # The last physical read may return after a focus change or a long
        # stall. Recheck before sample() can start a new linked session.
        if manual(self.app.bridge) and self.app.armed and not self.app._linked_feedback_ok(now):
            return
        self.parallel.sample(keys,shift,now)
        self.release_required=bool(keys) and self.parallel.blocked
        if manual(self.app.bridge) and self.app.armed and not self.parallel.blocked:
            c=self.parallel
            status=c.status or {}
            same=(c.linked and c.phase=='active' and status.get('vd')
                  and status.get('token')==c.token and status.get('sr'))
            return self.app.reverse_hint.sample(c.values,now,
                waiting=status.get('zw',0) if same else 0,received=c.status_at)
    def open(self):
        if getattr(self.app, 'ignore_can2', False) or getattr(self.app, 'easy_chassis_only', False):
            return
        if getattr(self.app,"speed_profile","")=="race":
            self.app.log("赛速已锁定三轴，先锁车并切回精细挡再打开机构详情。")
            return
        if self.window is not None and self.window.winfo_exists():
            self.window.lift();return
        w=self.window=tk.Toplevel(self.app.root)
        if not manual(self.app.bridge):
            self.parallel.cancel(send=False)
        w.title('整车遥控 · 机械臂与物料转盘')
        w.resizable(False,False)
        body=ttk.Frame(w,padding=14);body.pack(fill='both',expand=True)
        self.summary=tk.StringVar(value='未连接 · CAN2 1M · 按住遥控')
        ttk.Label(body,textvariable=self.summary).grid(row=0,column=0,columnspan=5,sticky='w',pady=(0,12))
        self.buttons=[];self.labels=[]
        self.speed_text = tk.StringVar(value=self._speed_hint())
        ttk.Label(body,textvariable=self.speed_text,foreground='#9b3b00').grid(row=8,column=0,columnspan=5,sticky='w',pady=(10,0))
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
        self.prepare_buttons=[]
        for axis,title in ((1,'使能 ID5'),(2,'准备 ID6')):
            btn=ttk.Button(prepare,text=title,takefocus=False,state='disabled',
                           command=lambda a=axis:self.enable_axis(a))
            btn.pack(side='left',padx=(0,8))
            self.prepare_buttons.append(btn)
        footer=ttk.Frame(body);footer.grid(row=10,column=0,columnspan=5,sticky='ew',pady=(14,0))
        ttk.Button(footer,text='停止并锁定',command=self.app.emergency_stop).pack(side='left')
        ttk.Button(footer,text='复位故障锁',command=self.reset).pack(side='left',padx=10)
        self.release_button=ttk.Button(footer,text='结束回转保持',takefocus=False,state='disabled',command=self.release_hold)
        self.release_button.pack(side='left')
        ttk.Label(footer,text='手动模式 · 自动任务关闭').pack(side='right')
        ttk.Button(prepare,text='解锁 / 锁定 (Enter)',takefocus=False,command=self.app.toggle_arm).pack(side='left')
        self.drive_label=ttk.Label(prepare,text='底盘已锁定')
        self.drive_label.pack(side='left',padx=10)
        snapshot=ttk.Frame(body)
        snapshot.grid(row=11,column=0,columnspan=5,sticky='ew',pady=(8,0))
        ttk.Button(snapshot,text='读取静止位置',takefocus=False,command=self.read_position).pack(side='left')
        self.position_text=tk.StringVar(value='锁定底盘、三轴停稳后可读取标定数据')
        ttk.Label(snapshot,textvariable=self.position_text).pack(side='left',padx=8)
        w.protocol('WM_DELETE_WINDOW',self.close)
        w.bind('<FocusOut>',lambda e:w.after_idle(self.check_focus))
    def position_ready(self,now):
        s=self.client.status
        ctrl=self.app.ctrl
        return (not self.app.armed and not self.app.test_wheel and not self.busy()
                and ctrl and s and s['ok'] and s['ready']==7 and not s['yprobe']
                and 0<=now-self.client.status_at<.5 and len(ctrl.motors)==4
                and all(m.rpm==0 and m.speed_at is not None and 0<=now-m.speed_at<.3
                        for m in ctrl.motors.values()))

    def read_position(self):
        now=time.monotonic()
        if self.position_request:return
        if not self.position_ready(now):
            self.position_text.set('请先准备三轴、锁定底盘并等待停稳')
            return
        try:self.write('UT\r')
        except OSError:
            self.position_text.set('读取失败，请检查连接')
            return
        self.position_text.set('正在核对两次静止读数…')
        self.position_request=(self.bridge,now,None)

    def poll_position(self,now):
        if not self.position_request:return
        bridge,start,first=self.position_request
        if bridge is not self.app.bridge or not self.position_ready(now) or now-start>.65:
            self.position_request=None
            self.position_text.set('读数取消，连接或停稳条件已变化')
            return
        entry=bridge.mechanism_diagnostics
        if not entry or entry[0]<=start:return
        if first is None:
            if now-start<.32:return
            self.write('UT\r')
            self.position_request=(bridge,now,entry[1])
            return
        self.position_request=None
        try:
            yaw,lift,extension=stopped_sample(first,entry[1])
            text=f'静止快照  J {yaw:+.3f} rad   K {lift:+d}   L {extension:+d}  (K/L 每格 0.1°)'
            self.position_text.set(text)
            self.app.log(text)
        except ValueError as exc:self.position_text.set(str(exc))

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
        if (getattr(self.app,'easy',False) and self.app._manual_pause()
                and not self.mouse_session and self.client.intent is None):
            return
        if self.preparing_joint() and self.app._joint_neutral():
            return
        if self.window is not None and self.window.winfo_exists():
            focused=self.window.focus_displayof()
            if not self.mouse_session and not self.preparation.active and self.linked_available() and self.keyboard_eligible():
                return
            if focused is None or focused.winfo_toplevel() is not self.window:
                self.stop()
    def press(self,axis,direction,button):
        if getattr(self.app,"speed_profile","")=="race":return
        if self.preparing_joint() or (axis<3 and manual(self.app.bridge) and not self.app.armed):
            self.app.log('请先松键，按 Enter 解锁整车。')
            return 'break'
        now=time.monotonic()
        self._sampled_at = now
        if self._lift_pending(now):return 'break'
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
        if getattr(self.app,'test_wheel',None):return 'break'
        if button.instate(['disabled']):return 'break'
        if axis < 3 and manual(self.app.bridge) and not self.app._linked_feedback_ok(now):
            return 'break'
        if self.preparation.active or axis==2 and self.preparation.phase in ('failed','cancelled'):
            self.app.log('先完成 ID6 准备，再开始遥控。');return 'break'
        if self.parallel.busy():
            self.app.log('键盘会话正在运行，请松开轴键，有保持时先结束回转保持。');return 'break'
        if axis>=3:self.app.emergency_stop('切换到机构遥控，底盘已锁定')
        try:
            if axis<3:
                self.parallel.sample(set(),False,now)
                self.parallel.sample({axis},direction<0,now,mouse=True)
                accepted=self.parallel.busy()
                if accepted:
                    self.mouse_intent=(axis,self.parallel.values[axis]);self.mouse_session=True
            else:accepted=self.client.press(axis,direction,now)
            if accepted:self.held_button=button
            else:self.app.log('机构拒绝运动：检查就绪状态与限位。')
        except LinkedWriteRefused as exc:self._refused(exc)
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
    def can_release_hold(self,now):
        c=self.parallel
        s=c.status
        return bool(s and s.get('jh')==2 and 0<=now-c.status_at<.5 and
                    s['ok'] and not s['fault'] and s['vd'] and not s['vm'] and
                    c.phase=='active' and c.linked and not c.keys and not any(c.values)
                    and c.zero_sequence is not None and (s['vs']-c.zero_sequence)%65536<32768)

    def release_hold(self):
        if not self.can_release_hold(time.monotonic()):return
        self.app.log('正在结束回转保持，失能后机构可能回移。')
        self.stop()

    def reset(self):
        if getattr(self.app,"speed_profile","")=="race":
            self.app.log("赛速不执行故障复位。先检查现场，锁车切回精细挡。")
            return
        if self.app.armed or getattr(self.app,'test_wheel',None):
            self.app.log('请先锁定底盘，确认停稳后再复位。')
            return
        if not self.fault_locked():
            self.app.log('没有已报告的机构故障，保留当前准备状态。')
            return
        self._save_fault(time.monotonic(),force=True)
        self.stop()
        try:self.client.reset()
        except OSError as exc:self.app.log(str(exc))
    def _prepare_block(self,axis,now):
        if self.preparing_joint():return '正在准备整车，请勿重复使能。'
        s=self.client.status
        if axis not in (1,2) or not s or not 0<=now-self.client.status_at<.5:
            return '等待机构最新反馈，再点准备。'
        if (self.preparation.active or self.app.armed or getattr(self.app,'test_wheel',None)
                or self.client.intent is not None or self.parallel.busy() or s['armed'] or s['va']
                or s['fault'] or s['yprobe'] or not s['ok']):
            return '请先停止底盘和机构并检查机构状态。'
        if self._lift_pending(now):return 'ID5 正在准备，等升降就绪后再点使能。'
        # The ID6 recovery transaction can read back an interrupted mode
        # change even while UM is blocking ordinary motion and UE1.
        if axis==1 and s['busy']:return '机构还在准备或停稳确认中。'
        retry=axis==2 and self.preparation.phase in ('failed','cancelled')
        if s['ready']&(1<<axis) and not retry:
            return f'ID{axis+4} 已就绪，保留现有准备状态。'
        return ''

    def enable_axis(self,axis):
        if getattr(self.app,"speed_profile","")=="race":return
        now=time.monotonic()
        reason=self._prepare_block(axis,now)
        if reason:
            self.app.log(reason)
            return
        # UE1 is asynchronous. Starting the ID6 stop/readback sequence in
        # that window would send US and silently cancel the lift enable.
        try:
            if axis==2:
                # The preparation transaction sends US itself. UX is only
                # for a real emergency, never for regular preparation.
                self.app.emergency_stop('准备 ID6，底盘已锁定',chassis_only=True)
                if not self.preparation.start(self.app.bridge,time.monotonic()):self.app.log(self.preparation.message)
            else:
                self.write(f'UE{axis}\rU?\r')
                if axis==1:self._lift_request=now
        except OSError as exc:self.app.log(str(exc))
    def close(self):
        self.position_request=None
        self.stop()
        if self.window is not None:self.window.destroy();self.window=None
    def _save_fault(self,now,force=False):
        record=self._pending_archive
        if record is None:return
        if not force and now-record['observed']<.75 and not (record['cause'] and record['diagnostics']):
            return
        self._pending_archive=None
        record['summary']=self.fault_text
        save=getattr(self.app,'archive_mechanism_fault',None)
        if save and getattr(self.app,'fault_archive_live',True):save(record)

    def flush_fault(self):
        # The reader can receive UF/UT while the closing controller sends its
        # last stops. Consume that cache once, never write to a closed port.
        if (self._pending_archive and self.fault_requested_at is not None
                and self.bridge is not None and self.bridge is self.app.bridge):
            self._collect_fault(self.bridge)
            self.update_fault_detail(self.bridge)
        self._save_fault(time.monotonic(),force=True)

    def update_fault(self,bridge,now):
        s=self.client.status
        if s is None or not s['fault']:
            if s and self.fault_requested_at is not None:
                self._save_fault(now,force=True)
                missing='、'.join(name for bit,name in ((2,'升降 ID5'),(4,'伸缩 ID6')) if not s['ready']&bit)
                if missing and manual(bridge):
                    self.app.log(f'主控已复位。停稳松键后按 Enter，自动准备{missing}并解锁整车。')
                elif missing:self.app.log(f'主控已复位。确认机构停稳后，手动准备{missing}。')
                else:self.app.log('主控已复位，升降和伸缩仍就绪。请松键，确认停稳后再解锁。')
            self.fault_requested_at=None;self.fault_text='';self.fault_source=None;self.last_fault_detail=None;return
        if self.fault_requested_at is None:
            self.fault_requested_at=now
            motors=getattr(getattr(self.app,'ctrl',None),'motors',{})
            self.wheel_snapshot={str(i):getattr(m,'recent_speed',()) for i,m in motors.items()}
            if self.app.armed or getattr(self.app,'test_wheel',None):
                self.app.emergency_stop('机构故障，底盘停车',chassis_only=True)
            self._pending_archive={'observed':now,'status':s.copy(),'wheels':self.wheel_snapshot,
                                   'cause':None,'diagnostics':None}
            self.fault_query_at=now
            self.write('UF?\r')
            self.write('UT\r')
            self.app.log('机构故障锁定：已请求首发原因与电机快照。')
        self._collect_fault(bridge)
        if not self.fault_text and now-self.fault_query_at>=.5:
            self.write('UF?\r');self.fault_query_at=now

    def _collect_fault(self,bridge):
        record=self._pending_archive
        diag=getattr(bridge,'mechanism_diagnostics',None)
        if record and not record['diagnostics'] and diag and diag[0]>=self.fault_requested_at:
            record['diagnostics']=diag[1]
        entry=getattr(bridge,'mechanism_fault',None)
        if entry is None or entry is self.last_fault_entry or entry[0]<self.fault_requested_at:return
        self.last_fault_entry=entry
        try:
            fields=dict(part.split('=',1) for part in entry[1][3:].split(','))
            source,reason=fields['source'],fields['reason']
            if record and not record['cause']:record['cause']=entry[1]
            self.fault_source=(source,reason)
            names={'COMMAND_TIMEOUT':'指令续租超时','LOOP_LATE':'主控调度超时',
                   'CHASSIS_FEEDBACK':'轮速反馈过期、指令超时或非预期转动','PORT_FAULT':'驱动或通信保护',
                   'NOT_READY':'轴就绪反馈丢失','OUTPUT_BLOCKED':'输出持续未获接收',
                   'OUTPUT_FAILED':'输出命令未获接收','STOP_OUTPUT_FAILED':'停止命令未获接收',
                   'JOG_TIMEOUT':'点动超时','NEGATIVE_LIMIT':'负向限位','POSITIVE_LIMIT':'正向限位'}
            self.fault_text=names.get(reason,reason)
            if reason=='EMERGENCY':self.fault_text='机构急停已触发'
            if reason=='NOT_READY' and fields.get('axis') in ('0','1','2'):
                self.fault_text=('回转','升降 ID5','伸缩 ID6')[int(fields['axis'])]+'就绪反馈丢失'
            if reason=='CHASSIS_FEEDBACK' and fields.get('why') not in (None,'NONE'):
                labels={'CLOSED':'底盘通道关闭','TIMEOUT':'轮速指令超时','MISSING':'缺少轮速反馈',
                        'STALE':'轮速反馈过期','MOTION':'轮速与指令或减速过程不符','POINT':'存在未完成的定位请求'}
                why=fields['why']
                self.fault_text=labels.get(why,why)
                if fields.get('wheel','0')!='0':
                    self.fault_text+=f" ID{fields['wheel']}"
                    if why!='MISSING':
                        self.fault_text+=f" · {fields.get('rpm','?')} RPM · 反馈距故障 {fields.get('age','?')} ms"
                self.app.log(self.fault_text)
                wheel=fields.get('wheel')
                samples=self.wheel_snapshot.get(wheel,())
                trace=' '.join(f'{(t-self.fault_requested_at)*1000:+.0f}ms={target}/{rpm}'
                               for t,target,rpm in samples if 0<=self.fault_requested_at-t<=2.2)
                if trace:
                    self.app.log(f'ID{wheel} 近期轮速（相对电脑发现故障，目标/实测 RPM，FE 为停车应答） {trace}')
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
                    12:'回转位置反馈突变',13:'回转停稳确认超时',14:'回转跟踪误差保护',15:'回转扭矩保护',16:'回转失能后仍在移动，未确认停稳'}
            if yf:
                self.fault_text=faults.get(yf,f'回转驱动保护 {yf}')
                if yf==3 and fields.get('yreg')=='60':
                    bus=int(fields.get('ybus','-1'));uv=int(fields.get('yuv','-1'))
                    voltage=bus_voltage(f"{int(fields.get('yraw','0')):08X}")
                    if voltage is None and bus>=0:
                        voltage=bus/1000
                    reason=supply_problem(voltage,uv/1000 if uv>0 else None)
                    self.fault_text=reason or '回转供电校验未通过，请检查供电'
                    if uv>0:
                        self.fault_text+=f' · 驱动设置 {uv/1000:.1f} V'
                if yf==16:
                    self.fault_text+=f" · {int(fields.get('yfv','0'))/1000:+.3f} rad/s"
                if yf==6:
                    peak=max(abs(int(fields.get('yfv','0')))/1000,abs(int(fields.get('ypeak','0')))/1e6)
                    self.fault_text+=f' · 记录峰值 {peak:.3f}rad/s'
                self.app.log(f'机构驱动细节：{self.fault_text}（yf={yf}）')
            elif fields.get('cf')=='1':
                code=fields.get('cr','0')
                why={'1':'控制循环延迟','2':'总线关闭或错误被动','3':'接收溢出',
                     '4':'发送超时','5':'发送失败','6':'接收失败'}.get(code,'通信保护')
                self.fault_text='CAN2 '+why
                self.app.log(self.fault_text+f" · 发送方 {fields.get('co','?')} · 代码 {code}")
            elif fields.get('fr') in ('1','2','3'):
                axis={'1':'升降 ID5','2':'伸缩 ID6'}.get(fields.get('fa'),'机构')
                why={'1':'超速','2':'位置跟踪误差超限','3':'编码器跟踪异常'}[fields['fr']]
                self.fault_text=f'{axis} {why}'
                if fields['fr']=='1':
                    self.fault_text+=f" · {int(fields['fs'])/10:+.1f} RPM"
                self.app.log(self.fault_text)
        except (ValueError,KeyError):self.app.log('机构驱动快照格式无效。')

    def _record_receipt(self, event, at, identity):
        token, seq, sent = identity
        self.app._record_event('axis_receipt', {
            'event': event, 'token': token, 'seq': seq,
            'wait_ms': round(1000*(at-sent), 2),
        })

    def _receive_axis(self, packet, *, status=False, same_poll=False):
        at, line = packet
        c = self.parallel
        pending = self._queried_vector
        before = c.in_flight
        c.receive(line, at, sample_before_close=same_poll)
        if pending and (not c.in_flight or pending != (c.token, c.sequence, c.last_send)):
            self._queried_vector = None
            if (before and c.phase == 'active' and not c.in_flight
                    and pending == (c.token, c.sequence, c.last_send)):
                self._redundant_query = not status
                self._record_receipt('status' if status else 'compact', at, pending)

    def _receive_updates(self, bridge):
        entry = getattr(bridge, 'mechanism_status', None)
        ack = getattr(bridge, 'mechanism_ack', None)
        status_new = entry is not None and entry is not self.last_status
        ack_new = ack is not None and ack is not self.last_ack
        # Both cached replies can change between two key scans. Process a
        # timely compact receipt before a later full status in the *same*
        # active session. Both are checked before sampling or sending motion.
        ack_first = (status_new and ack_new and self.parallel.linked
                     and self.parallel.phase == 'active' and ack[0] < entry[0])
        if ack_first:
            self._receive_axis(ack)
        if status_new:
            self.last_status = entry
            self.client.receive(entry[1], entry[0])
            same_poll = manual(bridge) and self.app.armed and not self.mouse_session
            previous = (self.parallel.status or {}).get('ymax')
            self._receive_axis(entry, status=True, same_poll=same_poll)
            if previous != (self.parallel.status or {}).get('ymax'):
                self.apply_speed_profile()
        if ack_new:
            self.last_ack = ack
            self.client.receive(ack[1], ack[0])
            if not ack_first:
                self._receive_axis(ack)

    def _link_timeout(self, token, sequence):
        if self.app.armed and manual(self.app.bridge):
            # Terminate the wheel and axis sessions together. A stalled
            # keyboard still uses the ordinary input-expiry stop path.
            at = time.monotonic()
            pending = (token, sequence, self.parallel.last_send)
            last = self.parallel.last_tick
            stale = last is not None and at - last >= INPUT_MAX_AGE
            self.app.emergency_stop(
                f'三轴指令确认超时（序号 {sequence:04X}）', chassis_only=stale)
            self._queried_vector = None
            self._record_receipt('timeout', at, pending)

    def _poll_status(self, now, linked_keys):
        # A single missing UK,V can otherwise expire before the next 5 Hz
        # poll. Advance a read only. The usual full-status parser must prove
        # the exact token and sequence before the original 120 ms deadline.
        # Never resend UV, treat a release as proof, or alter the lease.
        normal = now - self.last_query >= .2
        c = self.parallel
        # An on-time UK,V can cross a query already on the wire. Keep
        # one read in reserve for the next sequence in that case. No
        # more than two early reads in any half second, one per vector.
        history = self._early_queries
        available = (not history or now - history[-1] >= .5
                     or self._redundant_query and (len(history) < 2 or now - history[0] >= .5))
        early = (not normal and available and linked_keys and c.phase == 'active'
                 and c.linked and c.keyboard_hold and c.compact_active and c.in_flight
                 and c.status and c.status.get('sr') and c.status.get('jh')
                 and self.last_query < c.last_send and .045 <= now - c.last_send < .085)
        if normal or early:
            self.write('U?\r')
            self.last_query = now
            if early:
                history.append(now)
                self._redundant_query = False
                self._queried_vector = (c.token, c.sequence, c.last_send)
                self._record_receipt('query', now, self._queried_vector)

    def tick(self):
        if getattr(self.app, 'ignore_can2', False):
            return
        started=time.monotonic()
        try:
            bridge=None if getattr(self.app,'easy_chassis_only',False) else self.app.bridge
            if bridge is not self.bridge:
                self._save_fault(time.monotonic(),force=True)
                self._lift_request=None
                self.preparation.cancel('ID6 准备已取消：串口连接改变',send=False)
                self.client=ManualClient(self.write)
                self.parallel=keyboard_client(self.write,self.prepare_keyboard,self._link_timeout)
                self.apply_speed_profile()
                self.release_required=False
                self.held_button=None;self.bridge=bridge;self.last_status=None;self.last_ack=None
                self._queried_vector=None
                self._early_queries.clear()
                self._redundant_query=False
                self.fault_requested_at=None;self.last_fault_entry=None;self.fault_text=''
                self.fault_source=None;self.last_fault_detail=None
                self.mouse_intent=None;self.mouse_session=False
            now=time.monotonic()
            if bridge is not None and bridge.alive:
                self._receive_updates(bridge)
                self.update_fault(bridge,now)
                self.update_fault_detail(bridge)
                self._save_fault(now)
                if self.preparing_joint():self.app.unlock.tick(now)
                preparing=self.preparation.active
                if preparing:
                    self.check_focus()
                    self.preparation.tick(bridge,now)
                    if not self.preparation.active:self.app.log(self.preparation.message)
                self._sampled_at = time.monotonic()
                self.check_hold()
                # An axis timer can run first after an input gap, a lost
                # EN1 proof or a driver rejection. Check before UBH and UV.
                now=self._sampled_at
                if self.app.armed and manual(bridge) and not self.app._linked_feedback_ok(now):
                    return
                timing=self.check_keyboard(now)
                self.client.tick(now)
                linked_keys = manual(bridge) and self.app.armed and not self.mouse_session
                self.parallel.tick(time.monotonic(), prompt_edges=linked_keys)
                if linked_keys and self.app.armed:
                    self.app._fine_neutral()
                    if not self.app.armed:
                        return
                # Never put diagnostic reporting ahead of a key release.
                if timing:
                    for observation in timing:
                        self.app._record_event('reversal_timing',observation)
                if not preparing:
                    self._poll_status(time.monotonic(), linked_keys)
                if self.mouse_session:
                    s=self.parallel.status
                    if not self.parallel.busy():
                        self.mouse_intent=None;self.mouse_session=False;self.held_button=None
                    elif self.mouse_intent is None and s and self.parallel.phase=='active' and not s['vm'] and not s['busy']:
                        self.parallel.cancel();self.mouse_session=False
            else:
                if self.preparing_joint():self.app.unlock.cancel('串口已断开',stop=False)
                self.preparation.cancel('ID6 准备已取消：串口未连接',send=False)
                self.held_button=None;self.mouse_intent=None;self.mouse_session=False;self.client.intent=None;self.client.status=None
                self.parallel.cancel(send=False);self.parallel.status=None
            if self.window is not None and self.window.winfo_exists():
                self.poll_position(now)
                s=self.client.status
                fresh=s is not None and now-self.client.status_at<.5
                if fresh and s['fault']:summary='机构故障锁定'+(' · '+self.fault_text if self.fault_text else ' · 正在读取原因')
                elif fresh and s['yprobe']:summary='主控为调试验证固件 · 日常运动已禁用'
                elif self._lift_pending(now):summary='升降 ID5 正在停稳与准备，确认后可准备 ID6'
                elif self.preparation.active:summary=self.preparation.message
                elif self.mouse_session:summary='鼠标单轴平滑遥控中 · 松手停' if self.mouse_intent else '鼠标松手 · 平滑停车 / 停稳确认中'
                elif self.parallel.busy():
                    if fresh and s.get('jh')==2:summary='回转位置保持中 · J 继续转动 · K/L 与底盘可联动'
                    else:summary='键盘并行准备中' if self.parallel.phase=='arming' else '键盘并行会话 · J/K/L 独立按住，空格全停'
                elif self.client.intent:summary='单轴连续遥控中' if self.client.continuous else '单轴限时点动中'
                elif fresh and s['busy']:summary='准备 / 停稳确认中'
                elif fresh and s['ready']&7!=7:summary='先使能 ID5 / ID6，等待三轴准备完成后遥控'
                elif fresh and s['vec']!=7:summary='主控固件不支持三轴平滑遥控，请更新固件'
                elif self.preparation.phase in ('failed','cancelled'):summary=self.preparation.message
                elif fresh and self.release_required:summary='请先松开全部 J / K / L，再按所需方向 · 无需复位'
                elif fresh:summary='已连接 · 鼠标单轴 / J/K/L 三轴平滑遥控待命'
                else:summary='未连接或固件不支持'
                unit = '整车' if manual(bridge) else '底盘'
                self.drive_label.configure(text=(unit + ('已解锁 · 可联动' if self.app.armed else '已锁定')) if self.linked_available() else '联动不可用')
                self.summary.set(summary)
                for axis,btn in enumerate(self.prepare_buttons,1):
                    btn.state(['disabled'] if self._prepare_block(axis,now) else ['!disabled'])
                self.release_button.state(['!disabled'] if self.can_release_hold(now) else ['disabled'])
                for a,pair in enumerate(self.buttons):
                    safe=fresh and bool(s['ready']&(1<<a)) and not s['fault'] and not s['yprobe'] and not self.preparation.active
                    if self.preparing_joint() or (a<3 and manual(bridge) and not self.app.armed):safe=False
                    if a==2 and self.preparation.phase in ('failed','cancelled'):safe=False
                    intent=self.mouse_intent if self.mouse_session else self.client.intent
                    held=intent is not None and intent[0]==a
                    prepared=a>=3 or (fresh and s['ready']&7==7 and s['vec']==7)
                    ready=safe and prepared and not self._lift_pending(now) and not s['busy'] and not s['armed'] and not s['va'] and not self.parallel.busy() and self.client.intent is None
                    if fresh and s['fault']:label='故障锁定'
                    elif fresh and s['yprobe']:label='辨识固件 · 禁用'
                    elif held:label='遥控中 · 松手停'
                    elif a<3 and self.parallel.busy() and self.parallel.values[a]:label='键盘遥控中'
                    elif a==0 and fresh and s.get('jh')==2:label='位置保持中'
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
        except LinkedWriteRefused as exc:
            self._refused(exc)
        except Exception as exc:
            if self.app.armed and manual(self.app.bridge):
                self.app.emergency_stop(f'机构遥控异常：{exc}')
            else:
                self.stop();self.app.log(f'机构遥控：{exc}')
        finally:
            # On Windows the old 20 ms request often sampled every 31 ms.
            # Poll the live EN1 keyboard sooner. UV still waits for a matching
            # reply and uses the existing 40 ms keepalive and input deadline.
            interval = 10 if manual(self.app.bridge) and self.app.armed and not self.mouse_session else 20
            self.app.root.after(max(1,interval-round(1000*(time.monotonic()-started))),self.tick)
