"""键盘开车：像玩游戏一样用键盘控制四轮麦克纳姆小车（经 STM32 串口转 CAN）。

    W / S       前进 / 后退            ↑ / ↓   前进 / 后退
    A / D       左平移 / 右平移         ← / →   原地左转 / 右转
    Q / E       原地左转 / 右转
    1 / 2 / 3   换挡（低 / 中 / 高速）
    Enter       解锁 / 锁定（解锁后按键才会让车动）
    空格 / Esc   急停并锁定

按住才走；松开按键由驱动加速度缓停，空格 / Esc 立即 FE 停车并锁定。
窗口不在前台、界面卡住、串口断开都会自动停车。
第一次使用先把车架空，在右侧逐个“测试”轮子校准方向。
用法：python keyboard_drive.py
驾驶窗口失焦或进入参数输入框时会停车锁定，松开方向键后再按 Enter 解锁。
"""
import argparse
import collections
import ctypes
from datetime import datetime
import json
import threading
from dataclasses import asdict
import os
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import ttk
import serial
import drive
import console_theme
import x42s
from sensor_view import ImuPanel, SensorWindow
import ops_display
import heading_assist
import line_assist
import race_line
import manual_line
from precision_line import PrecisionLine
from race_session import RaceSession
from line_monitor import Monitor
import ops_guard
from linked_unlock import LinkedUnlock, ReversalHint
from canvas_frame import CanvasFrame
from strafe_stabilizer import StrafeStabilizer
from wheel_sync import WheelSync
from fine_balance import FineBalance, FineMemory
from ops_track import TrackPanel, BodyFrame
from sensor_log import SessionRecorder, marker_payload, session_metadata
CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'drive_config.json')
PROJECT_ROOT = Path(__file__).resolve().parents[1]
RECORDING_ROOT = PROJECT_ROOT / 'recordings'
RACE_REVIEW = PROJECT_ROOT / 'validation_race_20261230' / '遥控轨迹与实测复盘.html'
EXPERIMENTS = {'静止': 'static', '前进': 'forward', '后退': 'backward', '左移': 'left', '右移': 'right', '左转': 'ccw', '右转': 'cw', '矩形': 'rectangle', '自定义': 'custom'}
MARKER_PHASES = {'起点': 'start', '终点': 'end', '备注': 'note'}
TICK_MS = 40
TEST_SECONDS = 1.5
LINK_SPEEDS = (20, 30, 40)
SPEED_LABELS = {"linked": "联动", "fine": "精细", "original": "原挡", "race":"赛速"}
TYPING_CLASSES = ('TEntry', 'Entry', 'TSpinbox', 'Spinbox', 'TCombobox', 'Text')
FONT = 'Microsoft YaHei UI'

# Match the existing 10/20 ms Tk control periods without changing any lease.
# Do not request global resolution on pre-2004 Windows 10.
EN1_TIMER_MS = 2


def _en1_timer_api():
    if sys.platform != 'win32' or sys.getwindowsversion().build < 19041:
        return None
    try:
        api = ctypes.WinDLL("winmm.dll", winmode=0x800)  # System32 only
        for func in (api.timeBeginPeriod, api.timeEndPeriod):
            func.argtypes = (ctypes.c_uint,)
            func.restype = ctypes.c_uint
        return api
    except (AttributeError, OSError, TypeError):
        return None


def typing_focus(root):
    """焦点在输入框里时，字母和数字是在打字，不能当驾驶按键。"""
    try:
        w = root.focus_get()
    except (KeyError, tk.TclError):
        return False
    return w is not None and w.winfo_class() in TYPING_CLASSES

class KeyReader:
    """现在按住了哪些驾驶动作。

    Windows 上直接读物理按键状态（GetAsyncKeyState）：不受输入法、按键连发、
    漏掉 KeyRelease 的影响。只在本窗口处于前台时读，在别的程序里打字不会开车。
    其他系统退回到 Tk 的 KeyPress / KeyRelease 事件。
    """

    def __init__(self, root):
        self.root = root
        self.win = sys.platform == 'win32'
        self.held = set()
        self.panel_focus = lambda: False
        if self.win:
            u = self.user32 = ctypes.windll.user32
            u.GetAsyncKeyState.restype = ctypes.c_short
            u.GetForegroundWindow.restype = ctypes.c_void_p
            u.GetAncestor.restype = ctypes.c_void_p
            u.GetAncestor.argtypes = (ctypes.c_void_p, ctypes.c_uint)
        else:
            root.bind_all('<KeyPress>', lambda e: self.held.add(e.keysym.lower()), add='+')
            root.bind_all('<KeyRelease>', lambda e: self.held.discard(e.keysym.lower()), add='+')

    def focused(self):
        """本程序窗口是否在前台。"""
        if self.win:
            top = self.user32.GetAncestor(self.root.winfo_id(), 2)
            return (bool(top) and top == self.user32.GetForegroundWindow()) or self.panel_focus()
        return self.root.focus_displayof() is not None

    def actions(self):
        if not self.focused() or typing_focus(self.root):
            self.held.clear()
            return set()
        if self.win:
            keys = [k for k, vk in drive.VK.items() if self.user32.GetAsyncKeyState(vk) & 32768]
        else:
            keys = self.held
        return {drive.KEY_ACTIONS[k] for k in keys if k in drive.KEY_ACTIONS}

def disable_ime(root):
    """中文输入法会把空格、数字吞成候选词，驾驶窗口里把它关掉。"""
    if sys.platform != 'win32':
        return
    try:
        user32, imm32 = (ctypes.windll.user32, ctypes.windll.imm32)
        user32.GetAncestor.restype = ctypes.c_void_p
        user32.GetAncestor.argtypes = (ctypes.c_void_p, ctypes.c_uint)
        imm32.ImmAssociateContextEx.argtypes = (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint)
        hwnd = user32.GetAncestor(root.winfo_id(), 2)
        imm32.ImmAssociateContextEx(hwnd, None, 1)
    except (AttributeError, OSError):
        pass

class App:
    ignore_can2 = False
    easy = False
    easy_chassis_only = False
    _neutral_required = False
    _easy_pending = None

    def _easy_manual(self):
        return self.easy and not self.require_fused and ops_guard.manual(self.bridge)

    def _wheel_power(self):
        if getattr(self.bridge, 'monitor_voltage', False):
            return self.bridge.wheel_trip if getattr(self.bridge, 'wheel_trip', None) else ops_guard.wheel_supply_issue(self.ctrl.motors, required=True)

    def _control_press(self, event):
        if self.armed and self._easy_manual() and event.widget is not self.canvas:
            self._neutral_required = True

    def _manual_pause(self):
        if not self._easy_manual() or not self.armed or self.test_wheel:
            return False
        if not self.keys.focused() or typing_focus(self.root):
            self._neutral_required = True
        elif self._neutral_required and self._joint_neutral():
            self._neutral_required = False
        return self._neutral_required

    def __init__(self, root, *, offline=False, fused=False, ignore_can2=False, easy=False):
        if ignore_can2 and (not fused or offline):
            raise ValueError('仅底盘模式需要 --ops50 且不能与 --offline 同用')
        self.ignore_can2 = ignore_can2
        self.easy = bool(easy)
        self.easy_chassis_only = False
        self._easy_arm_deadline = 0.0
        self.offline=offline
        self.require_fused=fused or offline
        self.root = root
        self.cfg = drive.DriveConfig.load(CONFIG_PATH)
        self.planner = drive.WheelTrajectory()
        self.heading = PrecisionLine()
        self.race = RaceSession()
        self.race_notice = ""
        self.lines = Monitor()
        self.binding = ops_guard.DriveBinding()
        self.sync = WheelSync()
        self.strafe_stabilizer = StrafeStabilizer()
        self._start_pending = True
        self._strafe_start = None
        self._fine_start = None
        self._fine_balance = None
        self.fine_balance_enabled = False
        self.fine_history = FineMemory()
        self._last_motion = -float('inf')
        self._wheel_release = None
        self.tick_ms = TICK_MS
        self._timer_api = _en1_timer_api()
        self._timer_on = False
        root.bind('<Destroy>', self._release_timer, add='+')
        self._next_render = 0.0
        self.bridge = None
        self._connection_problem = ''
        self.ctrl = None
        self.sensor_window = None
        self.recorder = None
        self.fault_archive_live = False
        self._fault_file_lock = threading.Lock()
        self._recorders = []
        self._recorded_state = None
        self._recording_error_shown = False
        self.armed = False
        self._bias_hold = False
        self.gear = 1
        self.speed_profile = "original"
        self.test_wheel = None
        self.sent = {mid: 0 for mid in drive.WHEEL_ID.values()}
        self.speeds = {w: 0 for w in drive.WHEELS}
        self.requested_speeds = {w: 0 for w in drive.WHEELS}
        self.active = set()
        self._log_queue = collections.deque()
        self._last_block = None
        self._return_down = False
        self._ready = False
        self.keys = KeyReader(root)
        root.title('键盘开车 · 麦克纳姆四轮（STM32 串口转 CAN）')
        console_theme.install(self)
        self._build_top()
        self._build_body()
        self._build_bottom()
        from mechanism_panel import MechanismPanel
        self.mechanisms = MechanismPanel(self)
        self.unlock = LinkedUnlock(self)
        self.reverse_hint = ReversalHint()
        self.keys.panel_focus = self.mechanisms.drive_focus
        root.title('整车遥控  |  四轮同步与三轴联动')
        self._ready = True
        if self.ignore_can2:
            self.btn_axes.state(['disabled'])
            self.shortcuts.configure(text='仅底盘 · WASD / QE   J K L 禁用   空格 / Esc 急停')
            self._next_gate_check = 0.
        console_theme.update_controls(self)
        if not self.offline:
            if self.easy:
                root.bind('<ButtonPress-1>', self._control_press, add='+')
            root.bind_all('<space>', lambda e: self.emergency_stop())
            root.bind_all('<Escape>', lambda e: self.emergency_stop())
            root.bind_all('<Return>', self._return_press)
            root.bind_all('<KeyRelease-Return>', self._return_release)
            for i in range(3):
                root.bind_all(str(i + 1), lambda e, i=i: self.set_gear(i))
        root.protocol('WM_DELETE_WINDOW', self.on_close)
        if self.offline:
            from ops_review import Review
            self.review=Review(self)
            self.review.update()
        else:
            root.after(200, lambda: disable_ime(root))
            self.log('连接后核对模式与速度。停稳松键后按 Enter 解锁，空格 / Esc 急停。')
        root.after(self.tick_ms, self.tick)

    def _build_top(self):
        th=console_theme
        top=tk.Frame(self.root,bg=th.CARD,height=56,padx=16)
        top.pack(fill='x')
        top.pack_propagate(False)
        tk.Label(top,image=self.logo,bg=th.CARD,bd=0).pack(side='left',padx=(0,11))
        tk.Label(top,text='智能搬运',bg=th.CARD,fg=th.INK,font=th.font(21,True)).pack(side='left')
        th.rule(top,True)
        tk.Label(top,text='实测复盘' if self.offline else '整车遥控',bg=th.CARD,fg=th.SUB,font=th.font(15)).pack(side='left')
        self.btn_conn=ttk.Button(top,text='连接',width=6,style='Main.TButton',
                                 takefocus=False,command=self.toggle_connect)
        self.btn_conn.pack(side='right')
        ports=[] if self.offline else x42s.list_ports()
        self.var_port=tk.StringVar(value='COM9' if 'COM9' in ports else ports[0] if ports else '')
        self.port_select=ttk.Combobox(top,textvariable=self.var_port,values=ports,width=9,font=th.font(14,True,th.MONO))
        if not self.offline:
            self.port_select.pack(side='right',padx=(10,8))
            ttk.Label(top,text='串口',style='Hint.TLabel').pack(side='right')
            if self.easy:
                self.var_easy_mode=tk.StringVar(value='整车控制（四轮+机械臂）')
                self.easy_mode_select=ttk.Combobox(
                    top,textvariable=self.var_easy_mode,
                    values=('整车控制（四轮+机械臂）','仅底盘控制','严格OPS50赛速门禁'),
                    state='readonly',width=19,font=th.font(12),takefocus=False)
                self.easy_mode_select.pack(side='right',padx=(6,10))
                ttk.Label(top,text='模式',style='Hint.TLabel').pack(side='right')
        self.lbl_conn=ttk.Label(top,text='未连接',foreground=th.SUB)
        self.lbl_conn.pack(side='right',padx=(0,20))
        self.status_dot=tk.Label(top,text='●',font=th.font(12),fg='#92a2b4',bg=th.CARD)
        self.status_dot.pack(side='right',padx=(18,3))
        tk.Frame(top,width=1,bg=th.EDGE).pack(side='right',fill='y',pady=18)
        self.btn_axes=ttk.Button(top,text='机构详情',style='Plain.TButton',takefocus=False,command=lambda:self.mechanisms.open())
        self.btn_axes.pack(side='right',padx=(2,12))
        self.btn_review=ttk.Button(top,text='离线历史复盘' if self.easy else '轨迹复盘与路线',style='Plain.TButton',takefocus=False,command=self._open_race_review)
        self.btn_review.pack(side='right')
        th.rule(self.root)
        modes=self.modes=tk.Frame(self.root,bg=th.PAGE,padx=16,height=48)
        modes.pack(fill='x')
        modes.pack_propagate(False)
        tk.Label(modes,text='驾驶模式',bg=th.PAGE,fg=th.INK,font=th.font(14,True)).pack(side='left',padx=(0,12))
        self.var_profile=tk.StringVar(value='')
        self.profile_buttons={}
        self._race_display=False
        for key,label in (('fine','精细  12 / 8'),('linked','联动  20 / 30 / 40'),
                          ('original','原挡'),('race','赛速  800 mm')):
            button=ttk.Radiobutton(modes,text=label,value=key,variable=self.var_profile,
                                   style='Mode.TRadiobutton',takefocus=False,state='disabled',
                                   command=self._change_speed_profile)
            button.pack(side='left',padx=(0,2))
            self.profile_buttons[key]=button
        self.shortcuts=tk.Label(modes,text=th.SHORTCUTS,bg=th.PAGE,fg=th.SUB,font=th.font(13))
        self.shortcuts.pack(side='right')

    def _build_body(self):
        th=console_theme
        body=tk.Frame(self.root,bg=th.PAGE)
        body.pack(fill='both',expand=True,padx=16)
        self.canvas=tk.Canvas(body,width=388,height=430,bg=th.CARD,highlightthickness=0,takefocus=True)
        self.canvas.pack(side='left',fill='y')
        self._display=CanvasFrame(self.canvas)
        self.canvas.bind('<Button-1>',lambda e:self.canvas.focus_set())
        self.track=TrackPanel(body,self.log,RECORDING_ROOT / 'ops_tracks',self.canvas.focus_set)
        self.track.plot.configure(height=240)
        self.track.preview_fused=self.require_fused
        self.track._key=None
        self.track.on_clear=self.lines.clear
        options=self.options=ttk.Notebook(body,takefocus=False,width=282,height=387,style="Rail.TNotebook")
        options.pack(side='left',fill='y',padx=(12,0))
        self.ops_tab=ops_display.OpsPanel(options)
        side=ttk.Frame(options,padding=(10,5,10,2))
        options.add(side,text='四轮')
        cal=ttk.LabelFrame(side,text=' 轮向校准 · 仅限架空测试 ',padding=(8,4))
        cal.pack(fill='x')
        cal.columnconfigure(0,weight=1)
        self.var_rev = {}
        self._single_buttons = []
        for r, w in enumerate(drive.WHEELS):
            ttk.Label(cal, text=f'{drive.WHEEL_NAME[w]} ID{drive.WHEEL_ID[w]}', width=9).grid(row=r, column=0, sticky='w')
            v = self.var_rev[w] = tk.BooleanVar(value=self.cfg.reverse[w])
            v.trace_add('write', self._on_setting)
            ttk.Checkbutton(cal, text='反向', variable=v, takefocus=False).grid(row=r, column=1, padx=6)
            test = ttk.Button(cal, text='测试', style='Small.TButton', width=6, takefocus=False, command=lambda w=w: self.test_one(w))
            test.grid(row=r,column=2,pady=0)
            self._single_buttons.append(test)
        self.var_swap = tk.BooleanVar(value=self.cfg.strafe_swap)
        self.var_swap.trace_add('write', self._on_setting)
        ttk.Checkbutton(cal, text='按 A 往右走时勾上（左右对调）', variable=self.var_swap, takefocus=False).grid(row=4, column=0, columnspan=3, sticky='w', pady=(6, 0))
        spd = ttk.LabelFrame(side, text=' 原挡速度与上限 · RPM ', padding=(8,4))
        spd.pack(fill='x', pady=3)
        spd.columnconfigure(0,weight=1)
        rows = [(f'{i + 1} 档', self.cfg.gears[i], 1, 600, 5) for i in range(3)]
        rows += [('单轮上限', self.cfg.max_rpm, 5, 600, 10), ('加速度档', self.cfg.acc, 1, 255, 1)]
        spin_vars = []
        for r, (label, value, lo, hi, step) in enumerate(rows):
            ttk.Label(spd, text=label).grid(row=r, column=0, sticky='w')
            v = tk.IntVar(value=value)
            v.trace_add('write', self._on_setting)
            ttk.Spinbox(spd, from_=lo, to=hi, increment=step, textvariable=v, width=8,font=th.font(12)).grid(row=r, column=1, padx=6, pady=1)
            spin_vars.append(v)
        self.var_gear, (self.var_max, self.var_acc) = (spin_vars[:3], spin_vars[3:])
        ttk.Label(spd, text='转向力度').grid(row=5, column=0, sticky='w')
        self.var_rot = tk.DoubleVar(value=self.cfg.rot_ratio)
        self.var_rot.trace_add('write', self._on_setting)
        ttk.Scale(spd, from_=0.1, to=1.0, variable=self.var_rot, length=100, takefocus=False).grid(row=5, column=1, padx=6)
        self.btn_enable=ttk.Button(side,text='使能四轮电机',style='Small.TButton',takefocus=False,command=self.enable_all)
        self.btn_enable.pack(side='left',anchor='n',fill='x',expand=True,padx=(0,6),pady=1)
        ttk.Button(side,text='保存设置',style='Small.TButton',state='disabled' if self.offline else 'normal',takefocus=False,command=self.save_config).pack(side='right',anchor='n',fill='x',expand=True,pady=1)
        self.imu_panel = ImuPanel(body)
        self.imu_panel.refresh(None)
        model = ttk.Frame(options, padding=(5,4,5,2))
        options.add(model, text='横移')
        ttk.Label(model, text='机构参考图', style='Hint.TLabel').pack(anchor='w')
        image_path = PROJECT_ROOT / 'assets' / 'v2_mechanism_reference.png'
        if image_path.is_file():
            self.model_image = tk.PhotoImage(file=str(image_path))
            ttk.Label(model, image=self.model_image).pack()
        lateral = ttk.LabelFrame(model, text=' 横移设置 · RPM / 微调百分比 ', padding=6)
        lateral.pack(fill='x', pady=(3, 0))
        self.var_strafe = tk.IntVar(value=self.cfg.strafe_rpm)
        self.var_trim_a = tk.IntVar(value=self.cfg.strafe_a_pct)
        self.var_trim_d = tk.IntVar(value=self.cfg.strafe_d_pct)
        for row, (label, var, lo, hi, step) in enumerate((
                ('横移上限', self.var_strafe, 5, 120, 5),
                ('A 左移微调 %', self.var_trim_a, -12, 12, 1),
                ('D 右移微调 %', self.var_trim_d, -12, 12, 1))):
            ttk.Label(lateral, text=label).grid(row=row, column=0, sticky='w')
            ttk.Spinbox(lateral, textvariable=var, from_=lo, to=hi, increment=step,
                        width=6,font=th.font(12)).grid(row=row, column=1, padx=6, pady=1)
            var.trace_add('write', self._on_lateral)
        ttk.Label(lateral, text='偏前调负，偏后调正，0 为关闭').grid(
            row=3, column=0, columnspan=2, sticky='w', pady=(4, 0))
        self.profile_label = ttk.Label(model, text='连接后核对驾驶模式', foreground='#126459')
        self.profile_label.pack(anchor='w')

    def _build_bottom(self):
        th=console_theme
        bottom=tk.Frame(self.root,bg=th.CARD)
        bottom.pack(fill='x',padx=16,pady=(10,10))
        row=self.action_row=tk.Frame(bottom,bg=th.CARD,padx=12,height=55)
        row.pack(fill='x')
        row.pack_propagate(False)
        self.btn_arm=th.action(row,'解锁驾驶   Enter',self.toggle_arm,th.BLUE)
        self.btn_arm.pack(side='left',ipadx=14,ipady=6)
        self.btn_stop=th.action(row,'急停   空格 / Esc',self.emergency_stop,th.RED)
        self.btn_stop.pack(side='left',padx=(10,12),ipadx=14,ipady=6)
        self.btn_reset=ttk.Button(row,text='复位故障锁',takefocus=False,command=self._reset_fault,state='disabled')
        self.btn_reset.pack(side='left')
        self.btn_record=ttk.Button(row,text='开始记录',style='Soft.TButton',takefocus=False,command=self.toggle_recording)
        self.btn_record.pack(side='right')
        self.lbl_record=ttk.Label(row,text='未记录',anchor='e',style='Hint.TLabel')
        self.lbl_record.pack(side='right',padx=12)
        self.line_label=ttk.Label(row,text='',anchor='center',width=1,font=th.font(13,True))
        self.line_label.pack(side='left',fill='x',expand=True,padx=10)
        th.rule(bottom)
        marks=ttk.Frame(self.options,padding=(16,12))
        self.options.add(marks,text='打点')
        self.mark_tab=marks
        self.var_case=tk.StringVar(value='静止')
        self.var_phase=tk.StringVar(value='起点')
        self.var_distance=tk.StringVar()
        self.var_yaw=tk.StringVar()
        self.var_note=tk.StringVar()
        ttk.Label(marks,text='测量标记',font=th.font(16,True)).pack(anchor='w')
        ttk.Label(marks,text='记录中可标记起点、终点或备注',style='Hint.TLabel').pack(anchor='w',pady=(4,14))
        for name,var,values in (('方向',self.var_case,EXPERIMENTS),('阶段',self.var_phase,MARKER_PHASES),
                                ('尺量 mm',self.var_distance,None),('转角 °',self.var_yaw,None),('备注',self.var_note,None)):
            field=ttk.Frame(marks)
            field.pack(fill='x',pady=6)
            ttk.Label(field,text=name,width=9,style='Hint.TLabel').pack(side='left')
            if values:
                control=ttk.Combobox(field,textvariable=var,values=list(values),state='readonly',width=12,
                                     font=th.font(),takefocus=False)
            else:
                control=ttk.Entry(field,textvariable=var,width=12,font=th.font())
            control.pack(side='left',fill='x',expand=True)
        self.btn_mark=ttk.Button(marks,text='保存标记',style='Main.TButton',takefocus=False,command=self.add_marker)
        self.btn_mark.pack(fill='x',pady=(12,0))
        ttk.Label(marks,text='输入数值前请先锁定底盘。',style='Hint.TLabel').pack(anchor='w',pady=10)
        status=tk.Frame(bottom,bg=th.CARD,padx=12)
        status.pack(fill='x',pady=(5,0))
        ttk.Label(status,text='反馈',font=th.font(12,True)).pack(side='left',padx=(0,12))
        self.ops_label=ttk.Label(status,text='待连接',anchor='w',width=1,font=th.font(12))
        self.supply_label=ttk.Label(status,anchor='e',font=th.font(12))
        self.supply_label.pack(side='right',padx=(8,0))
        self.ops_label.pack(side='left',fill='x',expand=True)
        log=tk.Frame(bottom,bg=th.CARD,padx=12,height=36)
        log.pack_propagate(False)
        log.pack(fill='x',pady=(2,8))
        ttk.Label(log,text='日志',font=th.font(12,True)).pack(side='left',anchor='n',padx=(0,12))
        self.txt=tk.Text(log,height=2,width=1,wrap='char',state='disabled',bg=th.CARD,fg=th.SUB,
                         highlightthickness=0,bd=0,takefocus=False,font=th.font(12))
        scroll=ttk.Scrollbar(log,command=self.txt.yview)
        scroll.pack(side='right',fill='y')
        self.txt.configure(yscrollcommand=scroll.set)
        self.txt.pack(side='left',fill='both',expand=True)

    def _open_race_review(self):
        # Never transfer focus or launch another process during a live session.
        if self.bridge or self.ctrl or self.armed or self.test_wheel or self.unlock.pending:
            return
        if self.easy:
            import subprocess
            try:
                viewer = subprocess.Popen([sys.executable, '-B', str(Path(__file__).resolve()), '--offline'])
            except OSError as exc:
                self.log(f'无法打开离线复盘 {exc}')
                return
            self.root.withdraw()

            def resume():
                code = viewer.poll()
                if code is None:
                    self.root.after(200, resume)
                    return
                self.root.deiconify()
                self.canvas.focus_set()
                if code:
                    self.log(f'离线复盘异常退出，返回码 {code}')

            self.root.after(200, resume)
            return
        if not RACE_REVIEW.is_file():
            self.log('未找到实测复盘，请检查 validation_race_20261230 文件夹。')
            return
        try:
            os.startfile(str(RACE_REVIEW))
        except (OSError,AttributeError) as exc:
            self.log(f'无法打开离线报告 {exc}')

    def toggle_recording(self):
        if self.recorder is not None and self.recorder.snapshot()['accepting']:
            self._stop_recording('operator_stop')
            return
        if not self.bridge or not self.bridge.alive:
            self.log('记录未开始：请先连接主控串口。')
            return
        if self.armed or self.test_wheel:
            self.log('记录未开始：先停车并锁定驾驶，再建立记录文件。')
            return
        if any((not r.snapshot()['finished'] for r in self._recorders)):
            self.log('上一份记录仍在写盘，请稍候。')
            return
        try:
            metadata = session_metadata(PROJECT_ROOT, self.bridge.port_name, asdict(self.cfg), self.bridge.sensor_supported)
            metadata['profile'] = 'EN1' if ops_guard.manual(self.bridge) else 'OP2'
            if self.ignore_can2:
                metadata['ignore_can2'] = True
            if getattr(self.bridge,'ops50',False):
                metadata.update(ops50=True, scope='EN1 + OPS50 manual keyboard drive',
                                ops_axes='wire X forward, Y right at power-up. web X=wire Y, web Y=wire X',
                                line_sign='positive left of travel, mm. yaw CCW deg',
                                line_motors='[id,[host_s,count],[host_s,target,rpm],target] signed motor values')
            recorder = SessionRecorder(RECORDING_ROOT, metadata)
            self.recorder = recorder
            self._recorders.append(recorder)
            self._recorded_state = None
            self._recording_error_shown = False
            self.bridge.attach_recorder(recorder)
            recorder.record('lifecycle', {'event': 'recording_attached', 'port': self.bridge.port_name})
            self.log('记录目录：' + str(recorder.directory))
        except (OSError, ValueError, AttributeError) as exc:
            self.log('记录未开始：' + str(exc))
            if self.recorder is not None:
                self.recorder.stop('attach_failed')
        self._refresh_recording()
        self.canvas.focus_set()

    def _stop_recording(self, reason):
        recorder = self.recorder
        if recorder is None:
            return
        if self.bridge is not None:
            detach = getattr(self.bridge, 'detach_recorder', None)
            if detach:
                detach(recorder)
        recorder.stop(reason)
        self._refresh_recording()

    def archive_mechanism_fault(self, row):
        # Called from the UI thread after taking immutable wheel snapshots.
        # Never make the driving tick or serial reader wait for disk I/O.
        profile = 'offline' if self.bridge is None else ('EN1' if ops_guard.manual(self.bridge) else 'OP2')
        record = dict(row, captured_at=datetime.now().astimezone().isoformat(timespec='milliseconds'),
                      profile=profile)
        self._record_event('mechanism_fault', record)
        path = RECORDING_ROOT / 'mechanism_faults.jsonl'

        def persist():
            try:
                line = json.dumps(record, ensure_ascii=False, allow_nan=False)
                with self._fault_file_lock:
                    path.parent.mkdir(parents=True, exist_ok=True)
                    with path.open('a', encoding='utf-8') as file:
                        file.write(line + '\n')
                self.log(f'已记录机构故障快照 · {path.name}')
            except (OSError, ValueError, TypeError) as exc:
                self.log(f'无法保存机构故障快照 · {exc}')

        worker = threading.Thread(target=persist, name='mechanism-fault-log', daemon=False)
        try:
            worker.start()
        except RuntimeError as exc:
            self.log(f'无法启动机构故障记录 · {exc}')
        return worker

    def _record_event(self, kind, payload):
        if self.recorder is None:
            return False
        try:
            return self.recorder.record(kind, payload)
        except Exception:
            return False

    def add_marker(self):
        if self.recorder is None or not self.recorder.snapshot()['accepting']:
            self.log('未打点：请先开始记录。')
            return
        try:
            payload = marker_payload(EXPERIMENTS[self.var_case.get()], MARKER_PHASES[self.var_phase.get()], self.var_distance.get(), self.var_yaw.get(), self.var_note.get())
        except (ValueError, KeyError) as exc:
            self.log('未打点，输入无效：' + str(exc))
            return
        payload['armed'] = self.armed
        if self._record_event('marker', payload):
            self.log('已打点：' + self.var_case.get() + ' / ' + self.var_phase.get())
            self.canvas.focus_set()
        else:
            self.log('打点未写入：记录队列已满或文件发生错误。')

    def _record_control_state(self):
        if self.recorder is None or not self.recorder.snapshot()['accepting']:
            return
        state = {'armed': self.armed, 'gear': self.gear + 1, 'actions': sorted(self.active), 'wheel_target_rpm': dict(self.speeds), 'motor_target_rpm': dict(self.sent), 'drive_config': asdict(self.cfg), 'test_wheel': self.test_wheel[0] if self.test_wheel else None, 'foreground': self.keys.focused(), 'typing': typing_focus(self.root)}
        manual = ops_guard.manual(self.bridge)
        state['profile'] = 'EN1' if manual else 'OP2'
        if manual:
            state['fine_mode'] = self.speed_profile == "fine"
            state['speed_profile'] = self.speed_profile
            state['gear_limit_rpm'] = self._gear_rpm(self.gear)
            parallel = self.mechanisms.parallel
            state['axis_efforts'] = list(parallel.axis_efforts)
            if self.ignore_can2:
                state['axis_efforts'] = [0,0,0]
            if self.speed_profile == 'race':
                state['race_segment'] = dict(keys=sorted(self.race.keys),goal_mm=self.race.LENGTH_MM,
                                             blocked=self.race.blocked,note=self.race.note,
                                             stopped_by=self.race_notice)
                state['axis_efforts'] = [0,0,0]
            state['axis_request'] = list(parallel.values)
            state['axis_phase'] = parallel.phase
            # Expose untransmitted key changes separately from accepted writes.
            # A write is not a motor measurement. None denotes no active vector.
            state['axis_sent'] = (list(parallel.last_vector)
                                  if parallel.phase == 'active' and parallel.last_send >= parallel.arm_at
                                  else None)
            state['axis_ack_pending'] = parallel.in_flight
            state['axis_release_required'] = self.mechanisms.release_required
            state['encoder_assist'] = {'span_counts':self.sync.span,'trim_rpm':self.sync.reduction.copy(),
                                       'samples':self.sync.samples,'state':self.sync.status()}
        state['bias_hold'] = self._bias_hold
        state['ops_assist'] = {'enabled': self.armed and (not manual or getattr(self.bridge,'ops50',False)), 'target_mdeg': self.heading.ref,
                               'error_deg': self.heading.error, 'trim_rpm': self.heading.applied,
                               'cross_mm': self.heading.cross_mm, 'cross_trim': self.heading.cross_applied,
                               'fallback': self.heading.reason}
        if getattr(self.bridge,'ops50',False) and self.heading.engaged:
            state['line_assist'] = self.heading.telemetry()
        if state != self._recorded_state and self._record_event('control_state', state):
            self._recorded_state = state

    def _refresh_recording(self):
        if self.recorder is None:
            return
        state = self.recorder.snapshot()
        self.btn_record.configure(text='结束记录' if state['accepting'] else '开始记录')
        if state['error']:
            self.lbl_record.configure(text='记录失败；遥控未受影响', foreground='#b33a30')
            if not self._recording_error_shown:
                self._recording_error_shown = True
                self.log('写盘失败：' + state['error'])
                self._stop_recording('disk_error')
        else:
            mode = '记录中' if state['accepting'] else '已结束' if state['finished'] else '正在保存'
            self.lbl_record.configure(text=f"{mode}  {state['written']}条  丢{state['dropped']}", foreground='#b33a30' if state['dropped'] else '#20733b')

            diag = state.get('linked')
            if (diag and state['finished'] and not self.armed and not self.test_wheel
                    and getattr(self, '_reported_recorder', None) is not self.recorder):
                self._reported_recorder = self.recorder
                turns = '/'.join(map(str, diag['direction_changes']))
                notes = ['记录有缺失'] if state['dropped'] or diag['overflows'] else []
                timing = diag.get('reversal_timing')
                if timing and any(timing['short']):
                    risks = '/'.join(map(str, timing['short']))
                    notes.append(f"J/K/L 换向行程偏小风险 {risks} 次，"
                                 f"其中 J 停稳等待偏晚 {timing['late_j']} 次，按键估算")
                reads = diag.get('wheel_rechecks')
                if reads:
                    notes.append(f"轮反馈补读 {reads['cycles']} 轮，位置 {reads['position_batches']} 组，"
                                 f"状态 {reads['status_reads']} 条")
                checks = diag.get('receipt_checks')
                if checks:
                    notes.append(f"三轴补查 {checks['query']} 次，短回包确认 {checks['compact']} 次，"
                                 f"状态确认 {checks['status']} 次，指令超时 {checks['timeout']} 次")
                if diag['first_alert']:
                    notes.append('首次提示 ' + diag['first_alert'])
                if diag['first_fault'] and diag['first_fault'] != diag['first_alert']:
                    notes.append('首个机构故障 ' + diag['first_fault'])
                message = (f"联动记录 · J/K/L 指令换向 {turns} · 改键等回包 {diag['changed_while_pending']} 次"
                           f" · 提示松键 {diag['release_prompts']} 次 · 拦截 {diag['blocked']} 次"
                           f" · 写失败 {diag['write_errors']} 次 · 主动锁车 {diag['manual_locks']} 次"
                           f" · 其他停车 {diag['stop_events']} 次"
                           f" · 机构故障 {diag['faults']} 次")
                self.log(' · '.join([message, *notes]))

    def show_sensors(self):
        if self.sensor_window is None or not self.sensor_window.exists():
            self.sensor_window = SensorWindow(self.root)
        else:
            self.sensor_window.window.lift()
        self.sensor_window.refresh(self.bridge)

    def log(self, msg):
        self._log_queue.append(time.strftime('%H:%M:%S ') + msg + '\n')

    def _flush_log(self):
        if not self._log_queue:
            return
        self.txt.configure(state='normal')
        while self._log_queue:
            self.txt.insert('end', self._log_queue.popleft())
        self.txt.see('end')
        self.txt.configure(state='disabled')

    def _on_lateral(self, *_):
        try:
            limit, a, d = (int(self.root.getvar(str(v))) for v in
                           (self.var_strafe, self.var_trim_a, self.var_trim_d))
        except (tk.TclError, TypeError, ValueError, OverflowError):
            return False
        if not (5 <= limit <= 120 and -12 <= a <= 12 and -12 <= d <= 12):
            return False
        self.cfg.strafe_rpm, self.cfg.strafe_a_pct, self.cfg.strafe_d_pct = limit, a, d
        return True

    def _lateral_ready(self):
        if self._on_lateral():
            return True
        self.log('横移设置无效，请输入 5～120 RPM 的上限和 −12～12 的整数微调值。')
        return False

    def _on_setting(self, *_):
        if not self._ready:
            return
        try:
            gears = [v.get() for v in self.var_gear]
            max_rpm, acc, rot = (self.var_max.get(), self.var_acc.get(), self.var_rot.get())
            reverses = {w: self.var_rev[w].get() for w in drive.WHEELS}
            strafe_swap = self.var_swap.get()
        except (tk.TclError, ValueError):
            return
        calibration_changed = (
            strafe_swap != self.cfg.strafe_swap
            or any(reverses[w] != self.cfg.reverse[w] for w in drive.WHEELS)
        )
        if ops_guard.manual(self.bridge) and (acc!=10 or max_rpm>120) and (self.armed or self.test_wheel):
            self.emergency_stop(reason='超出 EN1 速度配置范围',chassis_only=True)
        if calibration_changed and (self.armed or self.test_wheel):
            # 方向映射在 _send() 里直接翻电机符号；先 FE 停车并锁定，再换映射，
            # 避免运行中的整形器输出被新的反向/左右对调立即改写。
            self.emergency_stop(reason='方向校准设置变更')
        for w in drive.WHEELS:
            self.cfg.reverse[w] = bool(reverses[w])
        self.cfg.strafe_swap = bool(strafe_swap)
        self.cfg.gears, self.cfg.max_rpm, self.cfg.acc, self.cfg.rot_ratio = (gears, max_rpm, acc, rot)
        self.cfg.clamp()
        if self.ctrl:
            self.ctrl.acc = self.cfg.acc

    def save_config(self):
        if getattr(self,'offline',False):
            self.log('离线复盘不保存驾驶设置。')
            return
        if not self._lateral_ready():
            return
        self._on_setting()
        try:
            self.cfg.save(CONFIG_PATH)
            self.log(f'设置已保存到 {os.path.basename(CONFIG_PATH)}')
        except OSError as e:
            self.log(f'保存失败：{e}')

    def _check_chassis_gate(self):
        # Use the same, user-owned gate as the read-only checker.
        tools = str(PROJECT_ROOT / 'tools')
        if tools not in sys.path:
            sys.path.insert(0, tools)
        from check_all_motors_readonly import check_hardware_gate
        check_hardware_gate()
        self._next_gate_check = time.monotonic() + .25

    def toggle_connect(self):
        if getattr(self,'offline',False):
            self.log('本窗口仅离线复盘，串口已禁用。')
            return
        if self.ctrl:
            self.disconnect()
            return
        self.track.exit_playback()
        self._connection_problem = ''
        port = self.var_port.get().strip()
        try:
            if self.easy:
                easy_mode = self.var_easy_mode.get() if hasattr(self, 'var_easy_mode') else '整车控制（四轮+机械臂）'
                self.easy_chassis_only = (easy_mode == '仅底盘控制')
                self.require_fused = (easy_mode == '严格OPS50赛速门禁')
                self.track.preview_fused = self.require_fused
                if self.easy_chassis_only and self.mechanisms.window is not None:
                    self.log('请关闭机构详情后连接仅底盘模式')
                    return
            if self.ignore_can2:
                self._check_chassis_gate()
            self.bridge = x42s.SlcanBridge(port)
            if self.ignore_can2:
                self.bridge.open_channel(require_drive=True,require_fused=True,ignore_can2=True)
            elif getattr(self,'require_fused',False):
                self.bridge.open_channel(require_drive=True,require_fused=True)
            elif self.easy:
                self.bridge.open_channel(require_drive=True,require_fused=False,optional_ops50=True,
                                         chassis_only=self.easy_chassis_only)
            else:
                self.bridge.open_channel(require_drive=True)
            self.ctrl = x42s.MotorController(self.bridge, list(drive.WHEEL_ID.values()), acc=self.cfg.acc, log=self.log)
        except Exception as e:
            self._connection_problem = str(e)
            self.log(f'连接失败：{e}')
            if self.bridge:
                self.bridge.close()
            self.bridge = self.ctrl = None
            return
        if self.easy:
            self.btn_axes.state(['disabled' if self.easy_chassis_only else '!disabled'])
        self.ctrl.ops_guard = self.binding
        self.fault_archive_live = True
        self._reset_speed_profile()
        self.track.new_session()
        if getattr(self.bridge,'ops50',False) or getattr(self.bridge,'_optional_ops50',False):
            self.track.swap = True
            self.lines = Monitor()
            self.track.on_clear = self.lines.clear
            self.track.guide = None
            self.ops_tab.select()
            if not (self.recorder and self.recorder.snapshot()['accepting']):
                self.toggle_recording()
        self.sent = {mid: 0 for mid in self.sent}
        self.btn_conn.configure(text='断开')
        self.btn_review.configure(state='disabled')
        console_theme.update_controls(self)
        if self.ignore_can2:
            self.profile_label.configure(text='仅底盘 · OPS50 · 忽略 CAN2')
            self.log('只允许四轮与 OPS50。机构未监测，请确认已机械固定。主控故障锁止仍有效。')
        elif self._easy_manual():
            mode = '仅底盘' if self.easy_chassis_only else '整车'
            self.profile_label.configure(text=mode+' · EN1 手动')
            self.log(f'{mode}已连接 {port} · 联动 2 档 {self._gear_rpm(self.gear)} RPM · 松键后 Enter 解锁')
        elif ops_guard.manual(self.bridge):
            self.profile_label.configure(text='EN1 + OPS 50 Hz' if getattr(self.bridge,'ops50',False) else 'EN1  ·  四轮与三轴')
            self.log(f'已连接 {port}，按 Enter 一起解锁四轮和三轴。当前{SPEED_LABELS[self.speed_profile]} {self._gear_rpm(self.gear)} RPM。' + ('OPS 精细挡、联动挡与原挡 20～80 RPM 支持八向纠偏，松键制动。' if getattr(self.bridge,'ops50',False) else '无 OPS 定位。'))
        else:
            self.profile_label.configure(text='OP2  ·  单键平移自动保向')
            self.log(f'已连接 {port}，OP2 常联。等待四轮零速更新后按 Enter。X/Y 待外部标定。')
        self.canvas.focus_set()

    def disconnect(self):
        self._easy_pending = None
        self.unlock.cancel(stop=False)
        if hasattr(self, 'mechanisms') and not self.easy_chassis_only:
            try:
                self.mechanisms.stop()
            except OSError:
                pass
        if getattr(self.bridge,'ops50',False):
            self.lines.end(self._record_event)
            self.track.guide = None
            self.line_label.configure(text='')
        self._record_event('lifecycle', {'event': 'disconnect_requested'})
        was_connected = self.ctrl is not None
        self._set_armed(False)
        self.test_wheel = None
        for resource in (self.ctrl, self.bridge):
            if not resource:
                continue
            try:
                resource.close()
            except Exception as exc:  # noqa: BLE001 - continue closing later resources
                self._record_event('lifecycle', {'event': 'disconnect_error', 'error': str(exc)})
                self.log(f'关闭连接时报错：{exc}')
        self.profile_label.configure(text='连接后核对驾驶模式')
        if self.fault_archive_live:
            self.mechanisms.flush_fault()
        self.fault_archive_live = False
        self._stop_recording('disconnect')
        self.ctrl = self.bridge = None
        if self.easy:
            self.easy_chassis_only = False
            self.btn_axes.state(['!disabled'])
        self._reset_speed_profile()
        self.btn_conn.configure(text='连接')
        self.btn_review.configure(state='normal')
        console_theme.update_controls(self)
        if was_connected:
            self.log('遥控已断开，请以现场停稳情况为准。')

    def on_close(self):
        if self.offline:
            self.root.destroy()
            return
        self.disconnect()
        self._on_setting()
        try:
            self.cfg.save(CONFIG_PATH)
        except OSError:
            pass
        self._close_log_deadline = time.monotonic() + 2.0
        self._close_after_logs()

    def _close_after_logs(self):
        if any((not r.snapshot()['finished'] for r in self._recorders)) and time.monotonic() < self._close_log_deadline:
            self.root.after(40, self._close_after_logs)
        else:
            self.root.destroy()

    def enable_all(self):
        if self.ignore_can2 or self.easy_chassis_only:
            return
        if self.unlock.pending:
            return
        if not self.ctrl:
            self.log('先连接串口')
            return
        if self.armed or self.test_wheel or self.mechanisms.busy():
            self.log('请先锁定底盘、确认机构停稳，再使能四轮。')
            return
        if not self._ops_ready():
            return
        if self._supply_blocked():
            return
        self.ctrl.enable_all(True)
        self.log('已给四个电机发使能')

    def _ops_ready(self, *, bind=False, linked=False):
        if bind:
            issue = (ops_guard.wheel_issue(self.ctrl.motors, at_rest=True)
                     or self.binding.begin(self.bridge, linked=linked, chassis_only=self.ignore_can2 or self.speed_profile=='race'))
            if not issue:
                self.ctrl.ops_guard = self.binding
        else:
            issue, _ = ops_guard.startup(self.bridge,allow_disabled=True)
            if not issue and ops_guard.manual(self.bridge):
                issue = ops_guard.wheel_issue(self.ctrl.motors,at_rest=True)
        if issue:
            self.log('底盘保持锁定 · ' + issue)
        return not issue

    def _release_timer(self, event):
        if event.widget is self.root:
            self._control_timer(False)

    def _control_timer(self, enabled):
        if not self._timer_api or self._timer_on == enabled:
            return
        try:
            change = self._timer_api.timeBeginPeriod if enabled else self._timer_api.timeEndPeriod
            if change(EN1_TIMER_MS) == 0:
                self._timer_on = enabled
        except OSError:
            # Timing is best effort. Never block a stop or extend a lease.
            pass

    def _set_armed(self, on):
        self.armed = on
        self._neutral_required = False
        self._bias_hold = False
        self.fine_history = FineMemory()
        self._wheel_release = None
        # Keep prior EN1 builds on their original cadence. A shorter polling
        # period alone can align repeated releases with a delayed UV reply.
        recent = bool(on and ops_guard.manual(self.bridge)
                      and (self.mechanisms.client.status or {}).get('sr'))
        fast_feedback = recent or (on and (self.ignore_can2 or self.easy_chassis_only))
        self._control_timer(fast_feedback)
        if self.ctrl is not None:
            self.ctrl.feedback_session = object() if fast_feedback else None
        from mechanism_panel import LINK_AXIS_EFFORTS
        measured = bool(recent and self.mechanisms.client.status.get("jh") == 1
                        and self.speed_profile in ("linked", "fine")
                        and self.mechanisms.parallel.axis_efforts == LINK_AXIS_EFFORTS)
        self.reverse_hint = ReversalHint(measured=measured)
        if not on:
            self.binding.end()
            if getattr(self.bridge, 'axis_watch', None) is not None:
                self.bridge.axis_watch = None
        else:
            self.race_notice = ""
        self.race = RaceSession()
        self._reset_planner()
        self._refresh_profiles()
        self._record_event('operator_action', {'action': 'arm' if on else 'lock'})
        if on:
            self._watch_translation()
        console_theme.update_controls(self)

    def _get_strafe_stabilizer(self):
        stab = getattr(self, 'strafe_stabilizer', None)
        if stab is None:
            stab = StrafeStabilizer()
            self.strafe_stabilizer = stab
        return stab

    def _reset_planner(self, now=None):
        """Drop all shaping state so a lock/unlock gap never resumes old motion."""
        self.heading.reset()
        self.sync.reset()
        self._get_strafe_stabilizer().reset_leg()
        self.planner.reset(time.monotonic() if now is None else now)
        self._start_pending = True
        self._strafe_start = None
        self._fine_start = None
        self._fine_balance = None

    def _enforce_drive_feedback(self, now):
        """Lock and FE-stop if any wheel's own fresh feedback is missing."""
        issue = self.ctrl.drive_issue(now) if self.ctrl else '底盘未连接'
        if not issue:
            issue = self.binding.check(self.bridge)
        if not issue:
            issue = ops_guard.wheel_issue(self.ctrl.motors)
        if issue is None:
            return True
        self.requested_speeds = {w: 0 for w in drive.WHEELS}
        self.speeds = {w: 0 for w in drive.WHEELS}
        self.emergency_stop(reason=f'驱动反馈异常：{issue}', chassis_only=(issue == ops_guard.INPUT_EXPIRED))
        return False

    def _linked_feedback_ok(self, sampled_at):
        """Both EN1 timers and mouse entry must apply the same stop decision."""
        if not self._easy_manual() and (not self.keys.focused() or typing_focus(self.root)):
            self.emergency_stop("驾驶窗口失焦或正在输入", chassis_only=True)
            return False
        now = time.monotonic()
        if not 0 <= now - sampled_at < ops_guard.INPUT_MAX_AGE:
            self.emergency_stop(ops_guard.INPUT_EXPIRED, chassis_only=True)
            return False
        if self.ignore_can2:
            issue = ops_guard.wheel_supply_issue(self.ctrl.motors)
            if (issue or not getattr(self.bridge,'ignore_can2',False)
                    or any(self.mechanisms.key_down(k) for k in (27,32,74,75,76))):
                self.emergency_stop(issue or '仅底盘模式已停车，机构按键禁用', chassis_only=True)
                return False
            return self._enforce_drive_feedback(now)
        if self.speed_profile == 'race':
            if any(self.mechanisms.key_down(k) for k in (27,32,74,75,76)):
                self.emergency_stop('赛速底盘已停，机构键无效')
                return False
            if (not getattr(self.bridge,'axis_watch',None)
                    or self.mechanisms.bridge is not self.bridge
                    or not self.mechanisms.linked_available()
                    or not ops_guard.chassis_only_status_ok(self.mechanisms.parallel.status,
                        observed_done=getattr(self.bridge.axis_watch,'done_at',None) is not None)):
                self.emergency_stop('赛速机构观察异常')
                return False
            if any(abs(m.rpm or 0)>race_line.WHEEL_TRIP_RPM for m in self.ctrl.motors.values()):
                self.emergency_stop('赛速轮速超限')
                return False
            return self._enforce_drive_feedback(now)
        if self._easy_manual():
            issue = self._wheel_power()
            if issue or any(self.mechanisms.key_down(k) for k in (27,32)):
                self.emergency_stop(issue or '键盘急停')
                return False
            if self.easy_chassis_only:
                return self._enforce_drive_feedback(now)
        if not self.mechanisms.joint_feedback_ok():
            self.emergency_stop('整车联动反馈异常')
            return False
        return self._enforce_drive_feedback(now)

    def _reset_speed_profile(self):
        # Every new EN1 connection starts at the on-vehicle preset, including
        # after an original-speed session. Never rewrite the user's settings.
        manual = ops_guard.manual(self.bridge)
        self._next_render = 0.0
        # Keep the last measurement visibly historical while disconnected.
        # On reconnect discard its value, but a failed preflight still needs
        # a successful fresh reading before EN1 can use a warm start.
        if self.bridge:
            self.unlock.last_supply = None
        self._show_supply()
        if self.easy and manual and not getattr(self.bridge, "ops50", False):
            self.speed_profile = "linked"
            self.gear = 1
        else:
            self.speed_profile = ("fine" if getattr(self.bridge,"ops50",False) else "linked") if manual else "original"
            self.gear = 2 if manual else 1
        self.race = RaceSession()
        self.race_notice = ""
        self.var_profile.set(self.speed_profile if manual else "")
        self.mechanisms.apply_speed_profile()
        self._refresh_profiles()

    def _refresh_profiles(self):
        enabled = (ops_guard.manual(self.bridge) and not self.armed and not self.test_wheel
                   and not self.unlock.pending)
        race = self.speed_profile=='race'
        if self._race_display != race:
            self._race_display = race
            self.shortcuts.configure(text=('按住 WASD   仅底盘   Enter 解锁   空格/Esc 急停' if race
                                           else console_theme.SHORTCUTS))
            for control in [self.btn_axes,*self._single_buttons]:
                control.state(['disabled' if race or self.ignore_can2 or self.easy_chassis_only else '!disabled'])
        if self.easy and not self.ignore_can2:
            self.shortcuts.configure(text=console_theme.SHORTCUTS if not race else '赛速 · WASD   空格 / Esc 急停')
        if self.ignore_can2 or self.easy_chassis_only:
            self.shortcuts.configure(text='仅底盘 · J K L 禁用   Enter 解锁   空格 / Esc 急停')
        for kind,button in self.profile_buttons.items():
            allow = enabled and (kind != 'race' or getattr(self.bridge,'ops50',False)) and not (self.ignore_can2 and kind=='linked')
            button.state(["!disabled" if allow else "disabled"])

    def _change_speed_profile(self):
        selection = self.var_profile.get()
        manual = ops_guard.manual(self.bridge)
        panel = self.mechanisms
        if (not manual or not self.ctrl or selection not in SPEED_LABELS
                or self.armed or self.test_wheel or self.unlock.pending
                or panel.busy() or (self.ignore_can2 and selection=='linked')
                or (not self.ignore_can2 and not self.easy_chassis_only and (panel.bridge is not self.bridge or not panel.linked_available()
                    or not panel.parallel.status["ok"] or panel.parallel.status["vm"]))
                or not self._joint_neutral()):
            self.var_profile.set(self.speed_profile if manual else "")
            self.log("切换模式需要 EN1，先锁定整车、松开所有控制键，等待四轮和三轴停稳。")
            return
        if selection == "race" and (
                not getattr(self.bridge,"ops50",False) or not heading_assist.calibrated(self.cfg)
                or self.cfg.max_rpm<80 or self.cfg.strafe_rpm<80 or self.cfg.strafe_a_pct
                or self.cfg.strafe_d_pct or panel.window is not None or panel.mouse_session):
            self.var_profile.set(self.speed_profile)
            self.log("赛速需关闭机构详情，使用 OPS50、标准轮向、加速度 10、上限至少 80 RPM、横移微调为零。")
            return
        if not self._ops_ready():
            # Keep the wheel-specific reason reported by _ops_ready. Never
            # queue the selection while waiting for a new stationary proof.
            self.var_profile.set(self.speed_profile)
            return
        if selection != self.speed_profile:
            self.speed_profile = selection
            self._refresh_profiles()
            self.race = RaceSession()
            self.race_notice = ""
            self.gear = 1 if selection == "original" or self._easy_manual() else 2
            panel.apply_speed_profile()
            self._reset_planner()
            if selection == "race":
                self.log("仅底盘验证，按住 WASD 最长 800 mm，松手立即发零速。直行上限 80，横移与斜向 72 RPM。")
                self.log("横移和左前、右后曾推进不足。请先确认升降可靠固定、四周有净空且能随时断电。")
            elif self.ignore_can2:
                self.log(f"仅底盘 · {SPEED_LABELS[selection]} · 上限 {self._gear_rpm(self.gear)} RPM")
            else:
                yaw, lift, extend = panel.parallel.axis_efforts
                self.log(f"{SPEED_LABELS[selection]} · 底盘 {self._gear_rpm(self.gear)} RPM · "
                         f"J {yaw / 10000:g} rad/s · K/L {lift / 100:g} / {extend / 100:g} RPM")
        self.canvas.focus_set()

    def _gear_rpm(self, i, *, turn=False):
        rpm = self.cfg.gears[i]
        if self.ignore_can2:
            rpm = min(rpm, race_line.LIMIT)
        if ops_guard.manual(self.bridge):
            if self.speed_profile == "race":
                return 0 if turn else min(self.cfg.max_rpm,race_line.request_rpm(self.active))
            if self.speed_profile == "fine":
                return min(rpm, 8 if turn else 12)
            if self.speed_profile == "linked":
                rpm = min(rpm, LINK_SPEEDS[i])
            if not turn and self._manual_range(i) and manual_line.course(self.active):
                rpm = min(rpm,race_line.request_rpm(self.active))
        return rpm

    def _manual_range(self,i):
        rpm = self.cfg.gears[i]
        if self.ignore_can2:
            rpm = min(rpm, race_line.LIMIT)
        if self.speed_profile == 'linked':
            rpm = min(rpm, LINK_SPEEDS[i])
        return (ops_guard.manual(self.bridge) and getattr(self.bridge,'ops50',False)
                and self.speed_profile in ('original','linked') and 20<=rpm<=80)

    def _watch_translation(self):
        if self.ctrl:
            self.binding.watch_translation(self.ctrl.motors,self.ignore_can2 or self._manual_range(self.gear))

    def _joint_neutral(self):
        return (self.keys.focused() and not typing_focus(self.root) and not self.keys.actions()
                and not any(self.mechanisms.key_down(vk) for vk in (ord('J'), ord('K'), ord('L'), 27, 32)))

    def _drive_input_ready(self):
        if not self._lateral_ready():
            return
        if not self.keys.focused() or typing_focus(self.root) or self.keys.actions():
            self.log('请回到驾驶窗口，退出参数输入并松开全部方向键后重试。')
            return False
        return True

    def _return_press(self, event):
        if self._return_down:
            return
        self._return_down = True
        if self.easy:
            try:
                self.canvas.focus_set()
            except Exception:
                pass
            self.toggle_arm()
            return
        if not typing_focus(self.root) and (event.widget.winfo_toplevel() is self.root or self.mechanisms.drive_focus()):
            self.toggle_arm()

    def _return_release(self, event):
        self._return_down = False

    def _reset_fault(self):
        if self.ignore_can2 or self.easy_chassis_only:
            return
        if self.speed_profile == 'race':
            self.log('赛速不复位故障，请停稳、核对现场并断开重连。')
            return
        if self.ctrl and self.mechanisms.fault_locked() and not self.armed and not self.test_wheel:
            self.mechanisms.reset()
            self.log('已请求复位。等待主控确认，复位后仍需按 Enter 解锁。')

    def toggle_arm(self):
        if getattr(self,'offline',False):
            return
        if self.unlock.pending:
            self.unlock.cancel('已取消整车准备')
            return
        if self.armed:
            self.emergency_stop('手动锁定整车' if ops_guard.manual(self.bridge) else '手动锁定底盘', chassis_only=True)
            return
        if not self.ctrl:
            self.log('先连接串口')
            return
        if self.test_wheel:
            self.emergency_stop('结束单轮测试', chassis_only=True)
            return
        if hasattr(self, 'mechanisms') and self.mechanisms.busy() and not self.mechanisms.drive_compatible():
            reason = self.mechanisms.drive_block_reason()
            if reason != self._last_block:
                self.log(reason)
                self._last_block = reason
            return
        self._last_block = None
        if self.easy:
            try:
                self.canvas.focus_set()
            except Exception:
                pass
        if not self._drive_input_ready():
            return
        if self.easy_chassis_only:
            if self._easy_pending:
                self.emergency_stop("已取消底盘准备")
                return
            self._easy_pending = object()
            self._easy_arm_deadline = time.monotonic() + 1.8
            self._easy_chassis_unlock(self._easy_pending)
            return
        if self.ignore_can2:
            try:
                self._check_chassis_gate()
            except (OSError, RuntimeError) as exc:
                self.log(str(exc))
                return
            if (not getattr(self.bridge,'ignore_can2',False) or not self._joint_neutral()
                    or self.bridge.errors or not heading_assist.calibrated(self.cfg)):
                self.log('仅底盘保持锁定，请检查按键、轮向配置与串口拒绝记录。')
                return
            issue = (self.unlock.rest.issue(time.monotonic(),self.bridge,self.ctrl.motors)
                     or ops_guard.wheel_supply_issue(self.ctrl.motors))
            if issue:
                self.log(issue)
                return
        elif ops_guard.manual(self.bridge):
            self.unlock.start()
            return
        if not self._ops_ready():
            return
        self._reset_planner()
        off = [mid for mid, m in self.ctrl.motors.items() if m.enabled is not True]
        if off and self.mechanisms.busy():
            self.log('请先松开机构键并停稳，再使能车轮。')
            return
        for mid in off:
            self.ctrl.enable(mid, True)
        if off:
            self.log('已给电机 ID ' + '、'.join(map(str, off)) + ' 发使能；等待有效反馈后再次按 Enter 解锁。')
            return
        issue = self.ctrl.drive_issue()
        if issue:
            self.log(f'无法解锁：{issue}。不会输出非零转速，请检查供电、CAN 和反馈。')
            return
        if not heading_assist.calibrated(self.cfg):
            self.log('驾驶需要原轮向、加速度 10 和最高 120 RPM，请检查配置。')
            return
        if not self._ops_ready(bind=True):
            return
        self._set_armed(True)
        if not self.mechanisms.drive_focus():self.canvas.focus_set()
        self.log(f'已解锁：按住 WASD / QE 开车，松手由驱动缓停，空格 / Esc 立即停。现在 {self.gear + 1} 档')

    def emergency_stop(self, reason=None, *, chassis_only=False):
        """Lock and stop wheels. Explicit emergency actions also stop the arm."""
        self._easy_pending = None
        joint = ops_guard.manual(self.bridge) and (self.armed or self.unlock.pending)
        # Chassis-only race stops take priority over observation, UI and log work.
        # stop_all clears periodic targets under the same lock as its FE writes.
        early = self.speed_profile == 'race' and self.armed and self.ctrl is not None
        stop_error = None
        if early:
            try:
                self.ctrl.stop_all()
            except Exception as exc:
                stop_error = exc
        self.unlock.cancel(stop=False)
        if not self.ignore_can2 and not self.easy_chassis_only and (not chassis_only or joint) and hasattr(self, 'mechanisms'):
            try:
                if chassis_only or reason and reason.startswith('切换到机构'):
                    self.mechanisms.stop()
                else:
                    getattr(self.mechanisms,'emergency_stop',self.mechanisms.stop)()
            except OSError:
                pass
        if self.speed_profile == 'race':
            self.race_notice = reason or '手动急停'
            if self.armed:
                segment_id = self.race.monitor_id if self.race.keys or self.race.release is not None else None
                try:
                    watch = self.binding._axis_watch
                    sample = watch.read() if watch else None
                    self._record_event('race_stop',dict(reason=self.race_notice,run=segment_id,keys=sorted(self.race.keys),
                        feedback=self.heading.telemetry(),axes=sample[1] if sample else None,
                        first_event=watch.first_event() if watch else None,
                        current_rpm={i:m.rpm for i,m in self.ctrl.motors.items()} if self.ctrl else {}))
                except Exception:
                    self._record_event('race_stop',dict(reason=self.race_notice,run=segment_id,telemetry_unavailable=True))
        event = {'action': 'emergency_stop'}
        if reason:
            event['reason'] = reason
        self._record_event('operator_action', event)
        was_moving = any(self.speeds.values())
        self._set_armed(False)
        self.test_wheel = None
        self.requested_speeds = {w: 0 for w in drive.WHEELS}
        self.speeds = {w: 0 for w in drive.WHEELS}
        if self.ctrl:
            try:
                if stop_error is not None:
                    raise stop_error
                if not early:
                    self.ctrl.stop_all()
            except Exception as exc:  # noqa: BLE001 - log, disconnect, never recurse
                self._record_event('operator_action', {'action': 'stop_write_failed', 'error': str(exc)})
                self.log(f'停车指令写入失败：{exc}。遥控已锁定，请现场确认停车，必要时切断电机电源。')
                self.disconnect()
                return
            self.sent = {mid: 0 for mid in self.sent}
            if reason:
                self.log(f'{reason}：已下发立即停止并锁定。松开所有按键后按 Enter 重新解锁')
            else:
                self.log('急停：已立即停止全部电机并锁定' if was_moving else '已锁定')
        if reason is None:
            self.canvas.focus_set()

    def set_gear(self, i):
        if typing_focus(self.root):
            return
        if self.unlock.pending:
            if not self.easy:
                self.unlock.cancel("准备期间更换挡位，请松键后再按 Enter")
                return
        if self.speed_profile=='race':
            return
        if self.armed and self._manual_range(i)!=self._manual_range(self.gear):
            if self.active or any(self.sent.values()) or not self._fresh_standstill(time.monotonic()):
                self.log('请松键停稳后切换纠偏速度范围')
                return
        self.gear = i
        if self.armed:
            self._watch_translation()
        self.log(f'{i + 1} 档：{self._gear_rpm(i)} RPM')

    def test_one(self, wheel):
        if self.ignore_can2 or self.easy_chassis_only:
            return
        if self.speed_profile=='race':
            if self.armed:
                self.emergency_stop('赛速不允许单轮测试')
            else:
                self.log('赛速不允许单轮测试')
            return
        if self.unlock.pending:
            return
        if hasattr(self, 'mechanisms') and self.mechanisms.busy():
            self.log('机构未停止，禁止单轮测试。')
            return
        if not self.ctrl:
            self.log('先连接串口')
            return
        if self.armed or self.test_wheel:
            self.emergency_stop('退出当前驾驶或测试，请重新点击测试', chassis_only=True)
            return
        if not self._drive_input_ready():
            return
        if not self._ops_ready():
            return
        if self._supply_blocked():
            return
        if ops_guard.manual(self.bridge) and (self.cfg.max_rpm>120 or self.cfg.acc!=10):
            self.log('EN1 需要加速度 10 和最高 120 RPM。')
            return
        mid = drive.WHEEL_ID[wheel]
        if self.ctrl.motors[mid].enabled is not True:
            self.ctrl.enable(mid, True)
            self.log(f'已给 ID{mid} 发使能；等待有效反馈后再次点“测试”。')
            return
        issue = self.ctrl.drive_issue()
        if issue:
            self.log(f'不能测试：{issue}。不会输出非零转速。')
            return
        if not self._ops_ready(bind=True):
            return
        self.test_wheel = (wheel, time.monotonic() + TEST_SECONDS)
        if ops_guard.manual(self.bridge):
            self.log(f'测试{drive.WHEEL_NAME[wheel]}（ID{mid}）{TEST_SECONDS:g} 秒，单轮限 10 RPM。')
            return
        self.log(f'测试{drive.WHEEL_NAME[wheel]}（ID{mid}）{TEST_SECONDS:g} 秒：轮子顶部应当往车头方向转，往车尾转就勾上它的“反向”再测一次。')

    def _diagnostic_stop(self):
        # Diagnostic latches also matter when locked or still preparing.
        # Stop in the GUI owner, never in the serial reader or inside its lock.
        health=getattr(self.bridge,'can2_health',None)
        reason=getattr(self.ctrl,'worker_fault',None) or (health.issue() if health is not None else None)
        if getattr(self,'ignore_can2',False) and self.bridge and time.monotonic() >= self._next_gate_check:
            try:
                self._check_chassis_gate()
            except (OSError, RuntimeError) as exc:
                reason = str(exc)
        if not reason:
            return False
        self._connection_problem=reason
        if self.armed or self.unlock.pending or self.test_wheel or self.mechanisms.busy():
            self.emergency_stop(reason)
        if self.bridge:
            self.disconnect()
        self.log('通信异常，已断开。'+reason)
        return True

    def tick(self):
        if getattr(self,'offline',False):
            self.review.update()
            self._flush_log()
            self.root.after(40,self.tick)
            return
        started = time.monotonic()
        try:
            if self.bridge and (not self.bridge.alive):
                self.log('串口断开了（调试器拔出？）。单片机的掉线保护会让电机停下。')
                self.disconnect()
            if self._diagnostic_stop():
                return
            # A release can go to a different window after Alt+Tab.
            if self._return_down and self.keys.win and not self.keys.user32.GetAsyncKeyState(13) & 32768:
                self._return_down = False
            # A descheduled key scan must not renew its own input lease.
            sampled_at = time.monotonic()
            self.active = self.keys.actions()
            if getattr(self.bridge,'ops50',False):
                self.unlock.track_rest(sampled_at)
            self._drive(sampled_at)
            self._record_control_state()
            if getattr(self.bridge,'ops50',False) and self.ctrl:
                running = self.race.keys if self.speed_profile=='race' else self.active
                if self.heading.waiting or self._bias_hold:
                    running = set()  # retain the full braking tail of the last line
                self.lines.update(self.bridge, self.ctrl.motors, running, self.armed,
                                  self._record_event, self._line_mode(), self.heading.cross_applied,
                                  anchor=self.heading.anchor if self.heading.tracking else None)
                if self.race.keys and self.lines.current:
                    self.race.monitor_id = self.lines.current['run']
            # Poll keys and update targets independently of the heavier Tk plots.
            if ops_guard.manual(self.bridge):
                if started < self._next_render:
                    return
                self._next_render = started + .070
            self._refresh_recording()
            self._redraw()
            self.imu_panel.refresh(self.bridge)
            self.ops_tab.refresh(self.bridge)
            manual = ops_guard.manual(self.bridge)
            if manual:
                problem,_ = self.bridge.encoder_link.check()
                feedback = problem or self._wheel_status()
                msg = 'EN1  无 OPS 手动    ·    ' + feedback + '    ·    无绝对航向或地面定位'
                color = '#a33724' if problem else '#126459'
                notice = self.reverse_hint.text(started)
                if notice and self.armed and not problem:
                    msg += '    ·    ' + notice
                    color = '#99520a'
                chart = tuple((w,drive.WHEEL_ID[w],self.cfg.reverse[w],
                               self.ctrl.motors[drive.WHEEL_ID[w]].recent_speed,
                               self.sync.reduction[w]) for w in drive.WHEELS)
                if getattr(self.bridge,'ops50',False) or getattr(self.bridge,'_optional_ops50',False):
                    msg,color = ops_display.label(self.bridge)
                    if problem:
                        msg, color = problem+' · '+msg, '#a33724'
                    else:
                        msg = feedback+' · '+msg
                    self.track.guide = self.lines.overlay()
                    self.track.update(self.bridge, self.armed or bool(self.test_wheel))
                    self._show_line()
                else:
                    self.track.manual(chart,feedback,self.armed or bool(self.test_wheel))
            else:
                msg,color = ops_display.label(self.bridge)
                self.track.update(self.bridge, self.armed or bool(self.test_wheel))
            if self.track.linked:
                msg = '实车联动回放    点击重播或上段 / 下段，拖动进度条，右键暂停或继续    ·    只读电机反馈，无地面定位'
                color = '#146258'
            elif self.track.comparison:
                msg = '离线对照    两轮短时降速测试    ·    点重播，拖动进度条或右键暂停    ·    轮差仅表示电机行程一致性'
                color = '#146258'
            elif self.track.playback:
                msg = '离线回放    拖动轨迹进度条跳转  ·  右键轨迹区暂停或继续  ·  滚轮缩放  ·  不发送控制指令'
                color = '#146258'
            if self.armed and (not manual or getattr(self.bridge,'ops50',False)):
                msg += '    ·    ' + self.heading.status()
                if self.heading.reason:
                    color = '#A33724'
            self.ops_label.configure(text=msg,foreground=color)
            self._show_supply()
            if self.sensor_window is not None and self.sensor_window.exists():
                self.sensor_window.refresh(self.bridge)
            self._flush_log()
        except (serial.SerialException, OSError) as e:
            self.log(f'串口错误：{e}')
            self.disconnect()
        except Exception:
            if self.armed or self.test_wheel:
                self.emergency_stop('遥控界面异常')
            raise
        finally:
            interval = 20 if ops_guard.manual(self.bridge) else self.tick_ms
            self.root.after(max(1, interval-round(1000*(time.monotonic()-started))), self.tick)

    def _supply_blocked(self):
        if self._easy_manual():
            issue = self._wheel_power()
            if issue:
                self.log(issue)
                return True
        if ops_guard.manual(self.bridge) and self.unlock.supply_notice:
            self.log('上次供电预检未通过，保持锁定。检查供电后用 Enter 重新预检。')
            return True
        return False

    def _show_supply(self):
        if self.ignore_can2 or self.easy_chassis_only:
            samples = [m.bus_sample for m in self.ctrl.motors.values()] if self.ctrl else []
            issue = ops_guard.wheel_supply_issue(self.ctrl.motors) if self.ctrl else None
            value = (f"四轮最低 {min(s[1] for s in samples)/1000:.3f} V" if samples and all(samples)
                     else '四轮电压 · 未测')
            self.supply_label.configure(text=issue or value,foreground='#a33724' if issue else '#506070')
            return
        check = self.unlock.last_supply
        text, color = '', '#506070'
        if self.unlock.phase.startswith('power_'):
            text, color = '回转供电 · 正在预检', '#99520a'
        elif check:
            tag = '上次预检' if self.bridge else '历史预检'
            state = dict(low='偏低', high='偏高', invalid='未确认', ok='通过')[check['result']]
            volts = check['volts']
            value = ''
            if volts is not None:
                digits = 6 if check['result'] != 'ok' and round(volts, 3) in (20., 28.) else 3
                value = f' {volts:.{digits}f} V'
            text = f"{tag} {check['local_time']}{value} · {state}"
            if self.bridge:
                color = '#126459' if check['result']=='ok' else '#a33724'
        elif ops_guard.manual(self.bridge):
            text = '回转供电 · 未测' + ('，需复检' if self.unlock.supply_notice else '')
        self.supply_label.configure(text=text, foreground=color)

    def _line_mode(self):
        if self.heading.engaged:
            return self.heading.phase
        if self.heading.reason or self.heading.ref is None:
            return '监测'
        return '限减' if self.heading.cross_applied else '保向'

    def _show_line(self):
        line = self.lines.current or self.lines.last
        color = '#126459'
        if self.speed_profile=='race' and self.race_notice:
            msg,color = '已锁定 · ' + self.race_notice,'#a33724'
        elif self.armed and self._bias_hold:
            msg,color = '零偏保护制动 · 松开方向键，等四轮零速更新后重新按键', '#a33724'
        elif self.armed and self.lines.zero_age is not None and self.lines.zero_age>=42:
            remaining=max(0,52-int(self.lines.zero_age))
            msg = f'距零偏保护制动约 {remaining} 秒，请松开方向键停稳，等待零偏更新'
            color = '#a33724'
        elif not self.armed and not line and self.bridge and getattr(self.bridge,'ops50',False):
            msg,color = ops_display.standstill_label(self.bridge)
            if not self.unlock.rest.window.still() and '已更新' in msg:
                msg,color = 'OPS 零偏已更新 · 等待车身连续停稳', '#99520a'
        elif not self.track.trace.live:
            msg, color = '等待连续有效的 OPS 数据', '#99520a'
        elif self.speed_profile=='race' and self.race.settled:
            d = self.race.settled
            travel = (f"沿线差 {d['along_error']:+.1f}" if d['distance_stop']
                      else f"松键行程 {d['along']:.1f}")
            msg = f"上段 {d['keys']} 停稳   {travel} mm   偏线 {d['cross']:+.1f} mm   偏航 {d['yaw']:+.2f}°"
            if abs(d['cross'])>2 or abs(d['along_error'] or 0)>5:
                color = '#a33724'
        elif line and line['phase']=='数据中断':
            msg, color = '数据中断，本段落点无效', '#a33724'
        elif line:
            x,y = ((end-start)/100 for start,end in zip(line['origin'],line['end']))
            if self.track.body_view:
                frame=BodyFrame(*line['origin'],line['raw'],line['heading'],line['tick0'])
                right,forward=frame.project(x,y)
                delta=f'向右 {right:+.1f}   向前 {forward:+.1f}'
            else:
                if self.track.swap:
                    x,y = y,x
                delta=f'ΔX {x:+.1f}   ΔY {y:+.1f}'
            msg = f"{line['keys']}  {line['phase']}   {delta}   最大偏线 {line['peak']:.1f} mm"
            if abs(line['cross'])>2 or line['phase']=='未确认停稳':
                color = '#a33724'
        else:
            msg = 'WASD 单向或斜向平移   ·   偏线为正表示偏向行进方向左侧'
        self.line_label.configure(text=msg,foreground=color)

    def _wheel_status(self):
        """A wheel feedback indicator only, never a grant or a station arrival."""
        at = self._wheel_release
        if not self.armed or self.active or at is None or not ops_guard.manual(self.bridge):
            return self.sync.status()
        now = time.monotonic()
        motors = self.ctrl.motors
        if not self._fresh_standstill(now, after=at):
            return '四轮缓停 · 等待零速反馈'
        mask = self.bridge.encoder_link.observed_still_mask(at)
        if mask is None:
            return '等待松键后的轮端确认'
        waiting = []
        for i, motor in sorted(motors.items()):
            a, b = motor.position_pair
            if (not mask & (1 << (i-1)) or not a or not b or a[0] <= at
                    or not .080 <= b[0] - a[0] < .360 or not 0 <= now - b[0] < .360
                    or abs(a[1] - b[1]) > 48):
                waiting.append(str(i))
        if waiting:
            return '等编码器停稳 · ID ' + '、'.join(waiting)
        return '四轮反馈稳定'

    def _fresh_standstill(self, now, *, after=None):
        cutoff = self._last_motion if after is None else max(after, self._last_motion)
        if len(self.ctrl.motors) != 4:
            return False
        for motor in self.ctrl.motors.values():
            first, last = motor.zero_pair
            if (motor.rpm != 0 or motor.target_rpm or motor.zero_resends
                    or motor.finish_after is not None or first is None or last is None
                    or first <= cutoff or not .05 <= last-first < .18
                    or not 0 <= now-last < .15):
                return False
        return True

    def _shape_launch(self, requested, shaped, now):
        """Short launch profile measured on this wheel map with acceleration 10."""
        if self._start_pending:
            self._start_pending = False
            if (self.speed_profile == "fine" and ops_guard.manual(self.bridge)
                    and self.active in ({"forward"}, {"back"})
                    and self.cfg.acc == 10 and self.cfg.reverse == drive.DriveConfig().reverse
                    and abs(requested["LF"]) == 12 and len(set(requested.values())) == 1
                    and not any(shaped.values()) and self._fresh_standstill(now)
                    and self.bridge.encoder_link.check(start=True)[0] is None):
                self._fine_start = (self.active.copy(), requested.copy())
                if getattr(self, "fine_balance_enabled", False):
                    self.fine_history.pending = None
                    self._fine_balance = FineBalance(now, self.active, self.ctrl.motors, self.fine_history)
                return shaped
            if (self.active in ({'forward'}, {'back'}) and ops_guard.manual(self.bridge)
                    and self.speed_profile != "fine" and self.cfg.acc == 10 and not any(shaped.values())
                    and 20 <= abs(requested['LF']) <= 120 and len(set(requested.values())) == 1
                    and self._fresh_standstill(now)
                    and self.bridge.encoder_link.check(start=True)[0] is None):
                self.planner.prime_straight_start()
                return shaped
            if (self.active not in ({'left'}, {'right'}) or self.cfg.acc != 10
                    or self.cfg.strafe_swap or self.cfg.reverse != drive.DriveConfig().reverse
                    or not 40 <= abs(requested['LF']) <= 80
                    or len({abs(v) for v in requested.values()}) != 1
                    or not self._fresh_standstill(now)):
                return shaped
            self._strafe_start = (now, requested.copy(), self.active.copy())
        if self._fine_start is not None:
            keys, initial = self._fine_start
            if initial is None or self.active != keys or requested != initial:
                self._fine_start = None
            elif shaped == initial:
                # Seven recorded short approaches hit 12 RPM for exactly
                # one scan before release. Qualify only the last 11 -> 12
                # step. No deferred target: the next poll reads the keys
                # again. Neutral bypasses this path and resets everything.
                # Keep the key identity for the stop-only check until
                # the next chassis scan. None consumes this qualification
                # now, so continued input still advances on that scan.
                self._fine_start = (keys, None)
                return {w: (11 if v > 0 else -11) for w, v in shaped.items()}
            return shaped
        if self._strafe_start is None:
            return shaped
        start, initial, keys = self._strafe_start
        age = now-start
        if self.active != keys or requested != initial or self.cfg.acc != 10:
            self._strafe_start = None
            self.planner.resume_from(self.speeds, requested, now)
            return self.speeds.copy()
        if age < .07 or not all(shaped.values()):
            return dict.fromkeys(drive.WHEELS, 0)
        # F6 at acc=10 lagged far behind the unbounded target during short
        # strafes. Match the measured ramp, retaining the selected cruise speed.
        peak = max(map(abs, shaped.values()))
        if peak >= 12:
            limit = 12 + round(54 * max(0.0, age - .20))
            if limit >= abs(initial['LF']):
                self._strafe_start = None
                return shaped
            return {w: max(-limit, min(limit, rpm)) for w, rpm in shaped.items()}
        # All four start together. On D, ID3 consistently moves before ID2.
        # Keep ID3 engaged at a lower initial target until the other wheels catch up.
        launch = {w: 12 if v > 0 else -12 for w, v in requested.items()}
        # At higher requests a second reduced tick increased net runout.
        if 'right' in keys and age < (.15 if requested['LF'] == 40 else .11):
            launch['RF'] = -4
        return launch

    def _fine_neutral(self):
        """Only observe a straight fine-mode release between chassis scans.

        The paired axis timer already checks the EN1 lease and sends its
        own release first. Never publish a held key or renew its deadline
        here. A real neutral runs the same guarded zero path as tick().
        """
        if (not self.armed or not self.ctrl or self.test_wheel
                or self.speed_profile != "fine" or not ops_guard.manual(self.bridge)
                or self._fine_start is None or self.active != self._fine_start[0]
                or self.active not in ({"forward"}, {"back"})
                or len(self.sent) != 4 or any(abs(v) != 11 for v in self.sent.values())):
            return
        sampled_at = time.monotonic()
        if self.keys.actions():
            return
        self.active = set()
        self._drive(sampled_at)
        self._record_control_state()

    def _race_drive(self, now, sampled_at):
        stopped = (now-self._last_motion>.35 and self._fresh_standstill(now)
                   and self.bridge.encoder_link.check(start=True)[0] is None)
        previous_result = self.race.settled
        try:
            requested,output = self.race.step(
                time.monotonic(),self.active,self.cfg,self.bridge,self.ctrl.motors,
                self.planner,self.sync,self.heading,stopped)
        except ValueError as exc:
            self.emergency_stop('赛速保护 · '+str(exc))
            return
        self.requested_speeds,self.speeds = requested,output
        if any(output.values()):
            self._wheel_release = None
            self._last_motion = now
        elif any(self.sent.values()):
            self._wheel_release = now
        self._send(output,sampled_at=sampled_at)
        if self.race.settled is not None and self.race.settled is not previous_result:
            self._record_event('race_settled',dict(self.race.settled,run=self.race.monitor_id))

    def _bias_brake(self):
        # Firmware expires the estimator at 60 s. A learning flag can outlive
        # its block by ~3 s. Reserve time to coast and reacquire a full block.
        # This is an ordinary neutral, never a renewal of the original lease.
        if not getattr(self.bridge,'ops50',False) or not ops_guard.manual(self.bridge):
            return False
        age=self.lines.zero_age
        if age is not None and age>=52:
            if not self._bias_hold:
                self._record_event('bias_brake',dict(age=age,keys=sorted(self.active)))
            self._bias_hold=True
        elif self._bias_hold and not self.active and age==0. and not ops_guard.startup(self.bridge)[0]:
            self._bias_hold=False
        return self._bias_hold

    def _drive(self, sampled_at=None):
        now = time.monotonic()
        if sampled_at is None:
            sampled_at = now
        zero = {w: 0 for w in drive.WHEELS}
        if self._manual_pause():
            self.active = set()
        elif (self.armed or self.test_wheel) and (
                not self.keys.focused() or typing_focus(self.root)):
            self.emergency_stop('驾驶窗口失焦或正在输入', chassis_only=True)
            return
        if self.test_wheel and now >= self.test_wheel[1]:
            self.binding.end()
            self.test_wheel = None
        if self.test_wheel:
            if not self._enforce_drive_feedback(now):
                return
            self._reset_planner(now)
            w = self.test_wheel[0]
            test_rpm=min(10,self.cfg.gears[0]) if ops_guard.manual(self.bridge) else self.cfg.gears[0]
            speeds = {k: test_rpm if k == w else 0 for k in drive.WHEELS}
            self.requested_speeds = speeds
            self.speeds = speeds
        elif self.armed and self.ctrl:
            if ops_guard.manual(self.bridge):
                if not self._linked_feedback_ok(sampled_at):
                    return
            elif not self._enforce_drive_feedback(now):
                return
            if self.speed_profile=='race':
                if not ops_guard.manual(self.bridge) or not getattr(self.bridge,'ops50',False):
                    self.emergency_stop('赛速定位连接已变化')
                    return
                return self._race_drive(now,sampled_at)
            vx, vy, wz = drive.axes_from_actions(self.active)
            requested = (zero.copy() if self._bias_brake() else
                drive.wheel_speeds(vx, vy, wz, self._gear_rpm(self.gear, turn=bool(wz)), self.cfg))
            self.requested_speeds = requested
            balance = getattr(self, "fine_balance_enabled", False)
            if balance and self.active and (
                    self.speed_profile != "fine" or not ops_guard.manual(self.bridge)
                    or self.active not in ({"forward"}, {"back"}) or self.cfg.acc != 10
                    or self.cfg.reverse != drive.DriveConfig().reverse
                    or (self._fine_balance and self._fine_balance.keys != self.active)
                    or self.fine_history.pending is not None):
                self.fine_history = FineMemory()
                self._fine_balance = None
            if not any(requested.values()):
                if ops_guard.manual(self.bridge) and any(self.sent.values()):
                    self._wheel_release = now
                    if balance and not self.active:
                        self.fine_history.release(self._fine_balance, now)
                elif (not self.active and balance
                      and self.fine_history.pending is not None):
                    at, _ = self.fine_history.pending
                    self.fine_history.collect(now, self.ctrl.motors,
                        self._fresh_standstill(now, after=at)
                        and self.bridge.encoder_link.observed_still_mask(at) == 15)
                # 松手/零请求：清整形状态并立即下发 0，仍由驱动内部加速度缓停。
                self._reset_planner(now)
                if self.active:
                    self.heading.reason = '等待零偏更新和松键' if self._bias_hold else '请松开方向键'
                self.speeds = zero
            else:
                try:
                    fused = bool(getattr(self.bridge,'ops50',False) and ops_guard.manual(self.bridge))
                    normal = (fused and self._manual_range(self.gear) and
                              manual_line.supported(self.cfg,self.active,requested))
                    path = normal or (fused and self.speed_profile=="fine" and not balance
                            and line_assist.supported(self.cfg,self.active,requested))
                    if fused:
                        signature = (frozenset(self.active),tuple(requested.items()),path,normal)
                        if self.heading.input_id not in (None,signature):
                            # Continue from the actual trimmed output. Never snap
                            # back to the untrimmed shape across key changes.
                            if self.heading.used or self.heading.manual_active:
                                self.planner.resume_from(self.speeds,requested,now)
                            self.sync.reset()
                            self.heading.reset()
                        self.heading.input_id=signature
                    planned = self.planner.update(requested, now)
                    self.speeds = self._shape_launch(requested, planned, now)
                    motors = self.ctrl.motors
                    stopped = (now - self._last_motion > .35 and len(motors) == 4 and
                               all(m.rpm == 0 and not m.target_rpm and not m.zero_resends
                                   and m.finish_after is None for m in motors.values()))
                    if ops_guard.manual(self.bridge):
                        if stopped:
                            stopped = self.bridge.encoder_link.check(start=True)[0] is None
                        if path:
                            correct = self.heading.manual if normal else self.heading.control
                            self.speeds = correct(
                                time.monotonic(),self.active,self.cfg,requested,self.speeds,self.bridge,motors,self.sync,stopped)
                            if self.heading.line_fault:
                                reason=self.sync.fault or self.heading.line_fault
                                self.emergency_stop('OPS 纠偏保护 · '+reason)
                                return
                        else:
                            self.speeds = self.sync.apply(
                                now, self.active, self.cfg, requested, self.speeds, motors, stopped)
                            stab = self._get_strafe_stabilizer()
                            if self._easy_manual() and self.active in ({'left'}, {'right'}):
                                self.speeds = stab.apply(
                                    now, self.active, self.cfg, requested, self.speeds, self.bridge)
                            elif stab.status().active:
                                stab.reset_leg()
                        if self.sync.fault:
                            self.emergency_stop('四轮反馈异常 · '+self.sync.fault)
                            return
                        if self._fine_balance is not None:
                            if (self.speed_profile != "fine"
                                    or not self.sync.tracking or any(self.sync.reduction.values())):
                                self._fine_balance = None
                            else:
                                self.speeds = self._fine_balance.apply(
                                    now, self.active, self.cfg, requested, self.speeds, motors)
                    if not path and (not ops_guard.manual(self.bridge) or fused):
                        self.speeds = self.heading.apply(
                            now, self.active, self.cfg, requested, self.speeds, self.bridge, stopped)
                        if self.heading.reason in heading_assist.FAULTS:
                            self.emergency_stop('OPS ' + self.heading.reason, chassis_only=not ops_guard.manual(self.bridge))
                            return
                except ValueError as exc:
                    self.requested_speeds = zero
                    self.speeds = zero
                    self.emergency_stop(reason=f'平滑器时间异常：{exc}')
                    return
        else:
            self._reset_planner(now)
            self.requested_speeds = zero
            self.speeds = zero
        if not self.ctrl:
            return
        if any(self.speeds.values()):
            self._wheel_release = None
            self._last_motion = now
        timed = (self.armed or self.test_wheel) and ops_guard.manual(self.bridge)
        self._send(self.speeds, sampled_at=sampled_at if timed else None)

    def _send(self, speeds, *, sampled_at=None):
        if self.speed_profile=='race' and self.armed:
            self.ctrl.feed(.11)
        else:
            self.ctrl.feed()
        targets = drive.motor_targets(speeds, self.cfg)
        changed = {mid: rpm for mid, rpm in targets.items() if self.sent.get(mid) != rpm}
        if changed or sampled_at is not None:
            if self.ctrl.set_targets(changed, sampled_at=sampled_at) is False:
                reason = ops_guard.INPUT_EXPIRED if self.binding.input_expired() else '四轮发送保护触发'
                self.emergency_stop(reason, chassis_only=True)
                return
            self.sent.update(changed)

    def _banner(self):
        if not self.ctrl:
            if getattr(self,'_connection_problem',''):
                return ('连接受阻 · 请查看下方日志', '#a33023')
            return ('未连接 · 离线试键', '#52667e')
        if self.test_wheel:
            return (f'单轮测试：{drive.WHEEL_NAME[self.test_wheel[0]]}', '#ffb300')
        if not self.armed:
            if self.mechanisms.fault_locked():
                if '回转供电' in self.mechanisms.fault_text:
                    return ('故障锁定 · 请先断电检查供电', '#ff8a80')
                return ('故障锁定 · 排除原因并停稳后点“复位故障锁”', '#ff8a80')
            if self.unlock.pending:
                return ('整车准备中 · Enter 取消', '#ffd54f')
            issue, _ = ops_guard.startup(self.bridge, allow_disabled=ops_guard.manual(self.bridge))
            issue = issue or ops_guard.wheel_issue(self.ctrl.motors, at_rest=True)
            if issue:
                return ('已锁定 · ' + issue, '#ffb85e')
            if ops_guard.manual(self.bridge):
                if self.ignore_can2 or self.easy_chassis_only:
                    return ('已锁定 · Enter 仅解锁四轮', '#ffcf73')
                if self.unlock.supply_notice:
                    return ('供电预检未通过 · 整车保持锁定', '#ffb85e')
                if self.speed_profile == "race":
                    return ('赛速已锁定 · Enter 仅解锁底盘', '#ffcf73')
                return ('已锁定 · Enter 一起解锁四轮与三轴', '#64e0c9')
            return ('OPS 就绪 · 按 Enter 解锁', '#64e0c9')
        if self._neutral_required:
            return ('零速保持 · 回到驾驶区，松开全部控制键再操作', '#ffb300')
        if not self.keys.focused():
            return ('窗口不在前台：已停车', '#ffb300')
        if typing_focus(self.root):
            return ('正在改参数：点一下这里回到驾驶', '#ffb300')
        if ops_guard.manual(self.bridge):
            if self.speed_profile == 'race':
                return ('按住 WASD 平移 · 松键制动 · 空格急停', '#ffcf73')
            if self.ignore_can2 or self.easy_chassis_only:
                return ('仅底盘 · WASD / QE · 空格急停', '#ffcf73')
            return ('整车已解锁 · WASD / QE + JKL · 空格急停', '#66bb6a')
        return ('驾驶中：按住走，松手缓停，空格/Esc 立即停', '#66bb6a')

    def _preview_keys(self):
        # The disconnected preview never mutates held keys or command state.
        # Use physical key names, including arrow aliases, to reveal rollover.
        if (getattr(self,'offline',False) or self.bridge is not None or self.ctrl is not None or not self.keys.win
                or not self.keys.focused() or typing_focus(self.root)):
            return ()
        arrows = {"up": "↑", "down": "↓", "left": "←", "right": "→"}
        keys = [(arrows.get(k, k.upper()), vk) for k, vk in drive.VK.items()]
        keys.extend((("Shift", 16), ("J", 74), ("K", 75), ("L", 76)))
        return tuple(label for label, vk in keys if self.mechanisms.key_down(vk))

    def _easy_chassis_unlock(self, request, phase='inspect'):
        """One enable per wheel. A cancelled request must never rearm later."""
        if request is not self._easy_pending or not self.easy_chassis_only:
            return
        if (not self.ctrl or not self.bridge or self.armed or not self._joint_neutral()
                or not self.bridge.alive or self.bridge.errors or not heading_assist.calibrated(self.cfg)):
            self.emergency_stop('底盘准备中止，请松键并检查连接和配置')
            return
        issue, proof = ops_guard.startup(self.bridge,allow_disabled=True)
        issue = issue or self._wheel_power() or ops_guard.wheel_issue(self.ctrl.motors,at_rest=True)
        if time.monotonic() >= self._easy_arm_deadline or getattr(self.bridge,'wheel_trip',None):
            self.emergency_stop(issue or '四轮准备超时')
            return
        if not issue:
            off = [mid for mid,m in self.ctrl.motors.items() if m.enabled is not True]
            if off and phase == 'inspect':
                try:
                    for mid in off:
                        self.ctrl.enable(mid, True)
                except (OSError, x42s.BridgeError) as exc:
                    self.emergency_stop(f'四轮使能失败：{exc}')
                    return
                phase = 'enable'
            elif off and phase == 'enable':
                try:
                    self._refresh_enabled(off)
                except (OSError, x42s.BridgeError) as exc:
                    self.emergency_stop(f'四轮状态查询失败：{exc}')
                    return
                phase = 'polled'
            elif not off and proof and not self.ctrl.drive_issue():
                self._easy_pending = None
                if self._ops_ready(bind=True):
                    self._set_armed(True)
                    self.canvas.focus_set()
                    self.log(f'仅底盘已解锁 · WASD / QE · {self._gear_rpm(self.gear)} RPM')
                else:
                    self.emergency_stop('四轮同步状态已变化')
                return
        # Normal status polling runs once a second. Request fresh 3C after
        # enabling, without changing EN1 proof requirements or resending F3.
        self.root.after(50, lambda: self._easy_chassis_unlock(request, phase))

    def _refresh_enabled(self, off):
        for mid in off:
            self.bridge.send(mid << 8, x42s.frame_read(x42s.READ_STATUS))

    def _redraw(self):
        console_theme.redraw(self)


def main(argv=None):
    parser = argparse.ArgumentParser(description='键盘开车：用键盘控制四轮麦克纳姆小车', allow_abbrev=False)
    parser.add_argument('--easy',action='store_true',help='统一顺畅控制界面（单入口整合整车/仅底盘/严格OPS50/复盘）')
    parser.add_argument('--ignore-can2',action='store_true',help='仅 OPS50 底盘，禁用全部机构控制')
    parser.add_argument('--ops50',action='store_true',help='要求 EN1 和 50 Hz OPS 双重保护')
    parser.add_argument('--offline',action='store_true',help='只读历史复盘，不枚举或打开串口')
    args = parser.parse_args(argv)
    if args.easy and (args.ignore_can2 or args.ops50 or args.offline):
        parser.error('--easy 通过窗口选择模式，请单独使用')
    if args.ignore_can2 and (not args.ops50 or args.offline):
        parser.error('--ignore-can2 必须搭配 --ops50，不能搭配 --offline')
    root = tk.Tk()
    app = App(root, offline=args.offline, fused=args.ops50, ignore_can2=args.ignore_can2, easy=args.easy)
    if args.offline:
        root.mainloop()
        return
    if args.easy:
        root.title('智能搬运  |  统一控制界面（四轮 + 机械臂 + OPS 定位）')
        app.log('统一控制界面已就绪：顶部可切换【整车控制 / 仅底盘控制 / 严格OPS50赛速门禁】，点【连接】后直接按 Enter 解锁，空格 / Esc 急停。')
        app.track.update(None,False)
    elif args.ops50:
        root.title('智能搬运  |  整车遥控与 OPS 实时轨迹  ·  EN1 + OPS 50 Hz')
        if args.ignore_can2:
            root.title('智能搬运  |  仅底盘 OPS50 · 忽略 CAN2 · 机构控制禁用')
        app.log('默认精细挡。连接自动记录，可点结束记录。蓝色虚线为目标，青色为实际轨迹，偏线正值表示向行进方向左侧偏。')
        app.track.update(None,False)
        app.ops_tab.select()
    elif not app.track.show_linked(overview=True):
        app.track.compare(overview=True)
    root.mainloop()
if __name__ == '__main__':
    main()
