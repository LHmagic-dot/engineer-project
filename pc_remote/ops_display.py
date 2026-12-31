"""OPS telemetry on the existing bridge. Legacy OP1 is display-only."""
import binascii
import secrets
import threading
import time


def cadence(step, delta, fast):
    # Host reads snapshots. MCU frames and sensor sequence must advance together.
    if fast:
        return 1 <= step <= 9 and abs(delta - 20*step) <= 4
    return 1 <= step <= 2 and 65*step <= delta <= 135*step


class OpsLink:
    """One outstanding query. A missed/invalid response breaks continuity."""
    def __init__(self, fast=False):
        self.fast = fast
        self._lock = threading.Lock()
        self._token = secrets.randbits(16)
        self._sent = None
        self._breaks = 0
        self._progress = None
        self._sample = None

    def _invalidate(self):
        self._sample = None
        self._progress = None
        self._breaks += 1
        self._sent = None

    def request(self, *, skip_pending=False):
        with self._lock:
            if self._sent is not None:
                # Do not replace an in-flight token on the optional half-cycle.
                # On timeout invalidate the session before any subsequent poll.
                if skip_pending and 0 <= time.monotonic()-self._sent < .080:
                    return None
                self._invalidate()
            self._token = (self._token + 1) & 0xffff
            self._sent = time.monotonic()
            return f'P2{self._token:04X}\r'

    def _continuous(self, sent, a):
        if self._sample is None:
            return False
        old_sent, prev = self._sample
        if a[15] != prev[15] or a[17:] != prev[17:] or sent - old_sent >= .230:
            return False
        # A requalification can only establish a NEW drive session. The
        # extended estimator tracks at gain .4 with a 10 mdeg/s innovation
        # gate, and must hold its estimate throughout motion.
        if a[13] and prev[13] and a[7] != prev[7] and max(abs(a[7]),abs(prev[7])) > 10000:
            if a[14] != 2 or abs(a[7]-prev[7]) > 4001:
                return False
        step = (a[2] - prev[2]) & 65535
        delta = (a[1] - prev[1]) & 0xffffffff
        if step == 0:
            # A poll may legitimately hit the same sensor frame. Never allow
            # repeated replies to make a frozen sensor eternally fresh.
            return (self._progress is not None and sent - self._progress < .230
                    and a[1:12] == prev[1:12] and a[16] == prev[16])
        return ((a[16] - prev[16]) & 0xffffffff == step
                and cadence(step, delta, self.fast))

    def accept(self, line):
        with self._lock:
            sent = self._sent
            self._sent = None
            body, _, crc = line.rpartition(',')
            prefix = f'OP2,{self._token:04X},'
            if (sent is not None and 0 <= time.monotonic() - sent < .080
                    and body.startswith(prefix) and body.isascii()
                    and crc == f"{binascii.crc_hqx(body.encode('ascii'), 65535):04X}"):
                decoded = parse('OP1,' + body[len(prefix):])
                if decoded:
                    # Timestamp the request, never make queued data look younger.
                    a = decoded[1]
                    if (not a[12] or not a[13] or not self._continuous(sent, a)
                            or ((a[0]-a[1]) & 0xffffffff) >= 230):
                        self._breaks += 1
                    if self._sample is None or self._sample[1][1:3] != a[1:3]:
                        self._progress = sent
                    elif self._progress is not None and sent - self._progress >= .230:
                        self._invalidate()
                        return None
                    self._sample = (sent, a)
                    return self._sample
            self._invalidate()
            return None

    def read(self):
        with self._lock:
            if self._sent is not None and time.monotonic() - self._sent >= .080:
                self._invalidate()
            return self._breaks, self._sample


def parse(line):
    if not line.startswith('OP1,'):
        return None
    try:
        a=tuple(int(x) for x in line.split(',')[1:])
    except ValueError:
        return None
    if (len(a)!=22 or not 0<=a[2]<65536 or not -180000<=a[6]<180000
        or a[12] not in (0,1) or a[13] not in (0,1) or a[14] not in (0,1,2)
        or any(n<0 or n>0xffffffff for n in a[:2]+a[15:])
        or any(not -2147483648<=n<=2147483647 for n in a[3:12])):
        return None
    return time.monotonic(),a

def label(bridge):
    if not bridge or not bridge.alive:
        return 'OPS    未连接','#506070'
    if not getattr(bridge,'ops_supported',False) and not getattr(bridge,'ops_sample',None):
        return 'OPS    当前固件未提供 OPS 遥测','#975515'
    sample=(bridge.ops_link.read()[1] if getattr(bridge,'ops_v2',False) or getattr(bridge,'ops50',False)
            else getattr(bridge,'ops_sample',None))
    if not sample:
        return 'OPS    等待有效的 PB11 数据','#975515'
    stamp,a=sample
    age=((a[0]-a[1])&0xffffffff)+max(0,time.monotonic()-stamp)*1000
    if not a[12] or age>=260:
        return 'OPS    数据过期或不连续，已隐藏读数','#A33724'
    state=('保持静止 · 核验零偏' if not a[13] else
           ['沿用最近零偏','静止估计','四轮零速更新'][a[14]])
    corrected=f'{a[6]/1000:+.3f}°' if a[13] else '待估计'
    mode = 'EN1 + OPS' if getattr(bridge,'ops50',False) else ('OPS' if getattr(bridge,'ops_v2',False) else 'OPS 只读')
    if getattr(bridge,'ops50',False):
        return (f'OPS  协议 X {a[3]/100:+.2f}  Y {a[4]/100:+.2f} mm  ·  {state}  ·  {age:.0f} ms'
                if age < 185 else 'OPS 已过期，等待新数据'), ('#00695C' if a[13] and age < 185 else '#975515')
    msg=(f'{mode}  待标定 X {a[3]/100:+.2f}   Y {a[4]/100:+.2f} mm     '
         f'原始 {a[5]/1000:+.3f}°    补偿 {corrected}     {state}     '
         f'{age:.0f} ms    段 {a[15]}    断序 {a[17]}   CRC {a[18]}   拒收 {a[19]}')
    return msg,'#00695C' if a[13] and age<230 else '#975515'

def standstill_label(bridge):
    """Show the OPS readiness step independently of any supply preflight."""
    sample = bridge.ops_link.read()[1]
    if sample and bridge.alive:
        stamp, a = sample
        age = ((a[0]-a[1]) & 0xffffffff) + 1000*(time.monotonic()-stamp)
        if a[12] and 0 <= age < 185:
            if not a[13] or a[14] == 1:
                return 'OPS 正在估计零偏 · 保持静止，等待四轮零速更新', '#99520a'
            if a[14] != 2 or abs(a[7]) > 90000:
                return 'OPS 等待四轮零速更新 · 保持静止', '#99520a'
            return 'OPS 零偏已更新 · 偏线为正表示偏向行进方向左侧', '#126459'
    return '等待连续有效的 OPS 数据', '#99520a'


class OpsPanel:
    """Device-native values, plus the axis mapping used by the supplied web app."""
    def __init__(self, notebook):
        from tkinter import ttk
        import console_theme as th
        self.notebook=notebook
        self.frame=ttk.Frame(notebook,padding=(15,4,15,3))
        notebook.add(self.frame,text='定位')
        self.rows=[]
        for i,(label,unit) in enumerate((('定位链路',''),('网页 X / Y','mm'),('协议 X / Y','mm'),
                           ('原始 / 补偿航向','°'),('网页 Vx / Vy','mm/s'),
                           ('网页 Ax / Ay','mm/s²'),('帧数 / 断序 / CRC 错误',''),
                           ('拒收 / 超时 / 接口错误',''))):
            group=ttk.Frame(self.frame)
            group.pack(fill='both',expand=True)
            caption=ttk.Frame(group)
            caption.pack(fill='x')
            ttk.Label(caption,text=label,style='Hint.TLabel').pack(side='left')
            if unit:
                ttk.Label(caption,text=unit,style='Hint.TLabel').pack(side='right')
            value=ttk.Label(group,text='—',font=th.font(13,True) if i==0 else th.font(16,True,th.MONO),
                            foreground=th.INK,width=1,anchor='w')
            value.pack(fill='x')
            if i in (0,5):
                th.rule(self.frame)
            self.rows.append(value)
        ttk.Label(self.frame,text='网页 X / Y 对应协议 Y / X。',style='Hint.TLabel').pack(anchor='w',pady=(3,0))
        self.refresh(None)

    def select(self):
        self.notebook.select(self.frame)

    def refresh(self,bridge,*,recorded=None):
        if bridge is not None and recorded is None and self.notebook.select() != str(self.frame):
            return
        link = getattr(bridge,'ops_link',None)
        sample = link.read()[1] if link and bridge.alive else None
        rows = ['等待连接' if not bridge else '等待有效数据'] + ['—']*7
        if sample or recorded is not None:
            stamp,a = sample if recorded is None else (0.,recorded)
            age = ((a[0]-a[1])&0xffffffff) + ((time.monotonic()-stamp)*1000 if recorded is None else 0.)
            rows[6:] = [' / '.join(str(n) for n in a[i:i+3]) for i in (16,19)]
            if a[12] and 0 <= age < (185 if getattr(bridge,'ops50',False) else 230):
                def pair(i,j,scale):
                    return f'{a[i]/scale:+.2f}  /  {a[j]/scale:+.2f}'
                rows[:6] = [f'在线  ·  {age:.0f} ms' if recorded is None else f'历史帧  ·  {a[2]}',pair(4,3,100),pair(3,4,100),
                            f'{a[5]/1000:+.3f}  /  '+(f'{a[6]/1000:+.3f}' if a[13] else '校准中'),
                            pair(9,8,1000),pair(11,10,1000)]
            else:
                rows[0]='数据过期或中断'
        for i,(widget,text) in enumerate(zip(self.rows,rows)):
            if i==0:
                widget.configure(foreground=('#087965' if text.startswith('在线') else
                                            '#bb3445' if '过期' in text else '#546c87'))
            if widget.cget('text')!=text:
                widget.configure(text=text)
