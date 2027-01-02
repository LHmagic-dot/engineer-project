"""Native Tk styling and read-only chassis rendering. No transport or control state."""
from pathlib import Path
import tkinter as tk
from tkinter import ttk

import drive
import ops_guard
import heading_assist

ASSETS=Path(__file__).resolve().parents[1]/'assets'
INK='#142941'
SUB='#53677f'
MUTED='#63788f'
BLUE='#215ddd'
PAGE='#edf2f7'
CARD='#ffffff'
EDGE='#d9e2ec'
TEAL='#087965'
RED='#c6293e'
FONT='Microsoft YaHei UI'
MONO='Consolas'


def font(px=13,bold=False,face=FONT):
    return (face,-px,'bold' if bold else 'normal')


def install(app):
    root=app.root
    root.configure(bg=PAGE)
    root.resizable(True,True)
    root.minsize(1180,690)
    root.geometry('1260x'+str(735 if root.winfo_screenheight()>=800 else 690))
    app.logo=tk.PhotoImage(master=root,file=str(ASSETS/'console_mark.png'))
    app.robot=tk.PhotoImage(master=root,file=str(ASSETS/'chassis_plan.png'))
    root.iconphoto(True,app.logo)
    s=ttk.Style(root)
    s.theme_use('clam')
    root.option_add('*TCombobox*Listbox.font',font())
    root.option_add('*TCombobox*Listbox.selectBackground',BLUE)
    s.configure('.',font=font(),background=CARD,foreground=INK,bordercolor=EDGE,
                focuscolor=BLUE,selectbackground=BLUE,selectforeground='white')
    s.configure('TLabel',background=CARD,foreground=INK,font=font())
    s.configure('TFrame',background=CARD)
    s.configure('Page.TFrame',background=PAGE)
    s.configure('Hint.TLabel',foreground=SUB,font=font(12))
    s.configure('Data.TLabel',foreground=INK,font=font(15,True,MONO))
    s.configure('TLabelframe',bordercolor=EDGE,relief='solid',borderwidth=1)
    s.configure('TLabelframe.Label',font=font(12,True),background=CARD,foreground=SUB)
    s.configure('TCheckbutton',indicatorbackground='white',indicatormargin=(0,0,5,0),font=font(12))
    s.map('TCheckbutton',background=[('active',CARD)],indicatorbackground=[('selected',BLUE)])
    s.layout('Rail.TNotebook.Tab',[('Notebook.padding',{'sticky':'nswe',
                'children':[('Notebook.label',{'sticky':'nswe'})]})])
    s.configure('Rail.TNotebook',borderwidth=0,background=CARD,tabmargins=(0,0,0,0))
    s.configure('Rail.TNotebook.Tab',background='#e0e8f1',foreground=SUB,borderwidth=0,
                padding=(21,10),font=font(14,True),anchor='center')
    s.map('Rail.TNotebook.Tab',background=[('selected',CARD),('active','#f4f8fd')],
          foreground=[('selected',BLUE),('active',INK)],padding=[('selected',(21,10))],expand=[('selected',(0,0,0,0))])
    s.configure('Mode.TRadiobutton',background='#dce5ef',foreground=SUB,padding=(15,7),
                relief='flat',borderwidth=0,font=font(13,True))
    s.layout('Mode.TRadiobutton',[('Radiobutton.padding', {'sticky':'nswe',
                'children':[('Radiobutton.label',{'sticky':'nswe'})]})])
    s.map('Mode.TRadiobutton',background=[('selected',BLUE),('disabled','#e4ebf3'),
          ('active','#d6e3f5')],foreground=[('selected','white'),('disabled','#63768d'),('active',BLUE)])
    for key,bg,fg,hot,pad,pt,bd in (
            ('TButton',CARD,INK,'#eaf1fd',(10,6),13,1),
            ('Plain.TButton',CARD,SUB,'#edf3fb',(10,6),13,0),
            ('Soft.TButton','#edf3ff',BLUE,'#dfeaff',(12,7),13,0),
            ('Main.TButton',BLUE,'white','#184abe',(16,7),13,0),
            ('Small.TButton','#f0f4f9',INK,'#e4ecf6',(6,3),12,0)):
        s.configure(key,background=bg,foreground=fg,bordercolor=EDGE,lightcolor=bg,
                    darkcolor=bg,focuscolor=bg,padding=pad,relief='flat',borderwidth=bd,
                    font=font(pt,key in ('Main.TButton','Soft.TButton')),anchor='center')
        s.map(key,background=[('disabled','#f3f5f8'),('pressed',hot),('active',hot)],
              foreground=[('disabled','#8796a9')],bordercolor=[('active','#bfcee2')],
              lightcolor=[('active',hot)],darkcolor=[('active',hot)])
    for name in ('TEntry','TSpinbox','TCombobox'):
        s.configure(name,fieldbackground='#f8fafc',padding=(6,1 if name=='TSpinbox' else 4),borderwidth=1,
                    bordercolor=EDGE,lightcolor='#f8fafc',darkcolor='#f8fafc',
                    arrowcolor=SUB,arrowsize=13,insertcolor=BLUE)
        s.map(name,bordercolor=[('focus',BLUE)],fieldbackground=[('readonly','#f6f9fc')])
    s.configure('Horizontal.TScale',background=BLUE,troughcolor='#dae3ef',sliderlength=14)
    s.configure('Vertical.TScrollbar',background=EDGE,borderwidth=0,arrowsize=11,
                troughcolor='#f6f8fb',arrowcolor=SUB)


def rule(parent,vertical=False):
    line=tk.Frame(parent,bg=EDGE,height=1,width=1)
    if vertical:
        line.pack(side='left',fill='y',pady=15,padx=12)
    else:
        line.pack(fill='x')
    return line


def action(parent,text,command,color):
    return tk.Button(parent,text=text,command=command,font=font(15,True),bg=color,
                     fg='white',activebackground='#9b1c30' if color==RED else '#174aba',
                     activeforeground='white',disabledforeground='#657a90',bd=0,relief='flat',
                     takefocus=False,cursor='hand2',highlightthickness=0,overrelief='flat')


def reconfigure(widget, **kw):
    # UI-owner only. Avoid issuing the same Tcl calls on every scan.
    if getattr(widget,'_display_options',None)!=kw:
        widget.configure(**kw)
        widget._display_options=kw


def update_controls(a):
    connected=bool(a.ctrl)
    if getattr(a,'offline',False):
        return
    live=a.armed or a.unlock.pending or bool(a.test_wheel)
    problem=bool(getattr(a,'_connection_problem',''))
    if connected:
        name='已连接'
        color=TEAL
    elif problem:
        name='连接受阻'
        color=RED
    else:
        name='未连接'
        color=SUB
    reconfigure(a.lbl_conn,text=name,foreground=color)
    reconfigure(a.status_dot,fg=color if connected or problem else '#92a2b4')
    reconfigure(a.port_select,state='disabled' if connected else 'normal')
    if hasattr(a,'easy_mode_select'):
        reconfigure(a.easy_mode_select,state='disabled' if connected else 'readonly')
    reconfigure(a.btn_conn,text='断开' if connected else '连接',
                style='Soft.TButton' if connected else 'Main.TButton')
    pending = a.unlock.pending or bool(getattr(a,'_easy_pending',None))
    reconfigure(a.btn_arm,text='锁定驾驶   Enter' if a.armed else
                '取消准备   Enter' if pending else '解锁驾驶   Enter',
                state='normal' if connected else 'disabled',
                bg='#ab5802' if a.armed or pending else BLUE if connected else '#dce5ef')
    for btn in (a.btn_enable,*a._single_buttons):
        reconfigure(btn,state='disabled' if not connected or live or a.speed_profile=='race' or getattr(a,'ignore_can2',False) or getattr(a,'easy_chassis_only',False) else 'normal')
    reconfigure(a.btn_mark,state='normal' if a.recorder and a.recorder.snapshot()['accepting'] else 'disabled')

SHORTCUTS='WASD 移动      Q / E 旋转      J K L 机构      1 / 2 / 3 换挡'


def wheel(c,a,name,x,y,record=None):
    mid=drive.WHEEL_ID[name]
    target=a.speeds[name]
    motor=a.ctrl.motors[mid] if a.ctrl else None
    actual=None
    issue=''
    if record:
        sign=-1 if record.reverse[name] else 1
        target=sign*record.current.target[mid-1]
        actual=sign*record.current.actual[mid-1]
    if motor:
        if not motor.online:
            issue='离线'
        elif motor.rpm is not None:
            actual=-motor.rpm if a.cfg.reverse[name] else motor.rpm
        if motor.fault_text:
            issue=motor.fault_text
    c.create_text(x,y-24,text=f'{drive.WHEEL_NAME[name]}  ID{mid}',fill=INK,
                  font=font(13,True),anchor='w')
    for i,(label,rpm) in enumerate((('目标',target if motor or record else None),('实测',actual))):
        cy=y+i*20
        c.create_text(x,cy,text=label,fill=SUB,font=font(12),anchor='w')
        color=MUTED if rpm is None else BLUE if not i else TEAL
        c.create_text(x+68,cy,text='—' if rpm is None else f'{rpm:+d}',fill=color,
                      font=font(15,True,MONO),anchor='e')
    if issue:
        c.create_text(x,y+38,text=issue,fill=RED,font=font(11,True),anchor='w')


def key(c,x,y,label,active=False,*,axis=False,direction=0):
    if axis:
        fill=('#8cd8ff' if active else '#4fd1c5' if direction>0 else '#ffbe67'
              if direction<0 else '#37474f')
        fg=INK if active or direction else CARD
        group='axis_key'
    else:
        fill=BLUE if active else '#edf2f8'
        fg=CARD if active else INK
        group='drive_key'
    c.create_rectangle(x,y,x+30,y+28,fill=fill,outline='',tags=group)
    c.create_text(x+15,y+14,text=label,fill=fg,font=font(15,True,MONO),tags=group+'_label')


def render(a,detail,gear,rpm,caption,banner,tone,detected,axis_rates,mode,bias,correction,record=None):
    """Refresh only retained primitives, leaving control sampling independent."""
    c=a._display.begin()
    h=a.canvas.winfo_height()
    if h<350:h=434
    w=388
    cx=w//2
    cy=175+(h-434)//2
    preview=a.bridge is None and a.ctrl is None
    race=a.speed_profile=='race' and not preview
    c.create_text(16,22,text='底盘状态',fill=INK,font=font(16,True),anchor='w')
    if record:
        banner='历史反馈'
    elif preview and not a._connection_problem:
        banner='离线浏览' if getattr(a,'offline',False) else '离线试键'
    elif not a.armed and not a.test_wheel and not a.unlock.pending and not a._connection_problem:
        if a.mechanisms.fault_locked():
            banner='故障锁定'
        else:
            banner='已锁定'
    elif a.armed:
        banner='仅底盘' if race else '驾驶中'
    c.create_text(w-16,22,text=banner,fill=tone,font=font(13,True),anchor='e')
    c.create_text(cx,51,text=detail,fill=RED if tone==RED else SUB,font=font(12),
                  width=w-30,justify='center')
    c.create_image(cx,cy,image=a.robot)
    for name,side,front in (('LF',-1,-1),('RF',1,-1),('LR',-1,1),('RR',1,1)):
        wheel(c,a,name,17 if side<0 else w-86,cy+55*front,record)
    vx,vy,wz=drive.axes_from_actions(a.active) if a.armed else (0,0,0)
    if vx or vy:
        c.create_line(cx,cy,cx-vy*30,cy-vx*30,fill='#54f0df',width=4,
                      arrow='last',arrowshape=(10,12,5),tags='motion')
    elif wz:
        c.create_arc(cx-28,cy-28,cx+28,cy+28,start=40,extent=280,style='arc',outline='#6dd5fc',width=3)
        c.create_text(cx,cy,text='左转' if wz>0 else '右转',fill='white',font=font(13,True))
    else:
        # This display never infers actual ground speed from wheel target RPM.
        c.create_text(cx,cy-2,text='OPS' if record or getattr(a.bridge,'ops50',False) else 'EN1',
                      fill='#9adcf8',font=font(15,True,MONO))
    if mode:
        c.create_text(cx,cy+117,text=mode,fill=BLUE if preview else TEAL,font=font(12,True))
    c.create_text(cx,cy+137,text=bias or axis_rates,fill=SUB,font=font(12))
    if correction:
        c.create_text(cx,cy-25,text=correction,fill='#98e3fc',font=font(10,True,MONO))
    c.create_rectangle(16,h-99,w-16,h-98,fill=EDGE,outline='')
    y=h-81
    for label,action,col,row in (('Q','ccw',0,0),('W','forward',1,0),('E','cw',2,0),
                                  ('A','left',0,1),('S','back',1,1),('D','right',2,1)):
        if not race or action not in ('cw','ccw'):
            key(c,16+col*35,y+row*34,label,label==record.letter if record else action in a.active or label in detected)
    if record:
        c.create_text(188,y+16,text='历史方向',font=font(13,True),fill=INK)
        c.create_text(188,y+48,text='不发指令',font=font(12),fill=SUB)
    elif race:
        c.create_text(188,y+19,text='仅底盘',font=font(13,True),fill=INK)
        c.create_text(188,y+49,text='目标 800 mm',font=font(12),fill=SUB)
    elif getattr(a,'ignore_can2',False):
        c.create_text(188,y+25,text='仅底盘',font=font(13,True),fill=INK)
    elif preview or ops_guard.manual(a.bridge):
        for i,name in enumerate("JKL"):
            value=a.mechanisms.parallel.values[i] if a.armed else 0
            sign='+' if value>0 else '−' if value<0 else ''
            key(c,137+35*i,y,name+sign,name in detected,axis=True,direction=value)
        c.create_text(187,y+48,text='Shift + 新按键反向',fill=SUB,font=font(11))
    c.create_text(w-15,y+14,anchor='e',text=f'{gear}  {rpm} RPM',fill=INK,font=font(15,True))
    c.create_text(w-15,y+47,anchor='e',text=caption,fill=SUB,font=font(11))
    c.finish()


def redraw(a):
    from mechanism_panel import LINK_AXIS_EFFORTS
    preview=a.bridge is None and a.ctrl is None
    detected=a._preview_keys() if preview else ()
    reset=bool(a.ctrl and not a.armed and not a.test_wheel and a.mechanisms.fault_locked())
    a.btn_reset.configure(state='normal' if reset and a.speed_profile!='race' else 'disabled')
    if not a.mechanisms.busy():
        a._last_block=None
    banner,_=a._banner()
    detail=banner
    tone=TEAL if a.armed else SUB
    mode=bias=correction=axis_rates=''
    yaw,lift,extend=LINK_AXIS_EFFORTS
    if reset:
        tone=RED
        detail=a.mechanisms.fault_text or '正在读取首发故障'
    elif preview:
        detail=('请从上方选择实测赛段' if getattr(a,'offline',False) else
                ' + '.join(detected) or '按键可预览，不发送控制指令')
        if a._connection_problem:
            tone=RED
            detail=a._connection_problem[:49]
        mode=f'识别到 {len(detected)} 键' if detected else 'EN1 连接预设'
        if getattr(a,'require_fused',False) and not detected:
            mode='OPS 连接预设 · 精细挡'
    elif ops_guard.manual(a.bridge):
        notice=a.unlock.supply_notice if not a.armed else ''
        if notice:
            tone=RED
        detail=a.unlock.message if a.unlock.pending else notice or banner
        if a.speed_profile=='race' and not a.unlock.pending and not notice:
            detail=a.race.note or a.race_notice or banner
        if not a.armed and ('等待' in banner or '准备' in banner):
            tone='#a45608'
        if a.armed and a.speed_profile!='race' and not getattr(a,'ignore_can2',False):
            detail=a.mechanisms.main_status()
    if not preview and ops_guard.manual(a.bridge):
        yaw,lift,extend=a.mechanisms.parallel.axis_efforts
    if a.speed_profile=='race':
        if a.race.keys:axis_rates=f'地速 {a.heading.velocity:.0f} mm/s'
        else:axis_rates='机构控制关闭'
    elif getattr(a,'ignore_can2',False):
        axis_rates='仅底盘 · 机构控制关闭'
    elif preview or ops_guard.manual(a.bridge):
        competition = not preview and (a.mechanisms.parallel.status or {}).get('ymax') == 15000
        lift_rpm = lift * 240 / 1000 if competition else lift / 100
        extend_rpm = extend * 80 / 1000 if competition else extend / 100
        axis_rates=f'J  {yaw / 10000:g} rad/s      K  {lift_rpm:g} RPM      L  {extend_rpm:g} RPM'
    if getattr(a.bridge,'ops50',False):
        age=a.lines.zero_age
        warn=age is not None and age>=42
        eligible=(heading_assist.calibrated(a.cfg) and not a.cfg.strafe_swap
                  and not a.cfg.strafe_a_pct and not a.cfg.strafe_d_pct)
        mode=('已制动 · 松方向键' if a._bias_hold else '松键等零偏更新' if warn else
              '赛速 · 底盘纠偏' if a.speed_profile=='race' else
              '换向 · 等待停稳' if a.heading.waiting else
              '遥控 · 八向纠偏' if a.heading.manual_active else
              '遥控 · 纠偏待命' if not a.active and a._manual_range(a.gear) and eligible else
              '精细 · 八向纠偏' if a.speed_profile=='fine' and eligible and 8<=a._gear_rpm(a.gear)<=12
              else 'OPS · 轨迹监测')
        if age is not None:
            mode+=f'   ·   零偏 {int(age)} s'
        if a.heading.engaged and not warn:
            correction=f'{a.heading.cross_applied:+d} / {a.heading.applied:+d}'
    if preview:
        ops=getattr(a,'require_fused',False)
        gear='精细' if ops else '联动'
        rpm=min(a.cfg.gears[2],12 if ops else 40)
    else:
        turn=drive.axes_from_actions(a.active)[2] if a.armed else 0
        rpm=a._gear_rpm(a.gear,turn=bool(turn))
        gear={'race':'赛速','fine':'精细','linked':f'联动 {a.gear+1}',
              'original':f'原挡 {a.gear+1}'}[a.speed_profile]
    lateral=min(a.cfg.strafe_rpm,rpm if preview else a._gear_rpm(a.gear))
    caption=f'横移 ≤ {lateral} RPM'
    if a.speed_profile=='race' or a._manual_range(a.gear) and rpm>72:
        caption='横移 / 斜向 ≤ 72 RPM' if lateral>=72 else f'横移 ≤ {lateral} · 斜向 ≤ 72'
    a._refresh_profiles()
    update_controls(a)
    render(a,detail,gear,rpm,caption,banner,tone,detected,axis_rates,mode,bias,correction)
