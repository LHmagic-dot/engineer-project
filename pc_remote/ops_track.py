"""OP2 trajectory and a disconnected viewer. No command, serial or controller access."""
from bisect import bisect_right
import csv
import math
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from pathlib import Path
from tkinter import filedialog
from typing import NamedTuple

from heading_assist import MAX_AGE_MS
from linked_replay import LinkedReplay
from canvas_frame import CanvasFrame

HISTORY = Path(__file__).resolve().parents[1]/'validation_track_20261224'/'实测短行程.csv'
ACTIONS = ('前进','后退','前进','后退','左移','右移','逆时针','顺时针')
MAX_POINTS = 4000
FONT = 'Microsoft YaHei UI'
BG, PLOT, GRID = '#13263b', '#0c1c2e', '#1c334a'
FG, MUTED, TEAL, GOLD, GREEN = '#f4f9fd', '#a8bfd5', '#45e2ce', '#ffbd67', '#b9ef68'


class Point(NamedTuple):
    part: int
    epoch: int
    tick_ms: int
    seq: int
    x_mm: float
    y_mm: float
    raw_deg: float
    heading_deg: float
    vx_mm_s: float
    vy_mm_s: float

    def xy(self, swap):
        return (self.y_mm, self.x_mm) if swap else (self.x_mm, self.y_mm)


class BodyFrame:
    """One rigid transform at the start of a run. No end-point fit or smoothing."""
    def __init__(self,x100,y100,raw,heading,tick):
        self.x,self.y=x100*.01,y100*.01
        self.raw,self.heading=raw*.001,heading*.001
        self.tick=tick
        self.c,self.s=math.cos(math.radians(self.raw)),math.sin(math.radians(self.raw))

    def contains(self,p):
        return ((p.tick_ms-self.tick)&0xffffffff)<0x80000000

    def project(self,dx,dy):
        # Plot horizontal right, vertical forward, in the launch frame.
        return dx*self.s+dy*self.c, dx*self.c-dy*self.s

    def xy(self,x,y):
        return self.project(x-self.x,y-self.y)

    def point(self,p):
        right,forward=self.xy(p.x_mm,p.y_mm)
        return Point(p.part,p.epoch,p.tick_ms,p.seq,forward,right,
                     (p.raw_deg-self.raw+180)%360-180,(p.heading_deg-self.heading+180)%360-180,
                     p.vx_mm_s,p.vy_mm_s)

    def guide(self, g):
        label,phase,gx,gy,dx,dy,along,cross,turn,peak,mode,trim,ex,ey=g[:14]
        right,forward=self.project(dx,dy)
        rx,fy=self.xy(ex*.01,ey*.01)
        return (label,phase,0.,0.,forward,right,along,cross,turn,peak,mode,trim,fy*100,rx*100)


def write_csv(points, folder):
    # Use the device axes even when the plot has exchanged the two axes.
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime('OPS_%Y%m%d_%H%M%S_%f.csv')
    with path.open('x', encoding='utf-8-sig', newline='') as f:
        rows = csv.writer(f)
        rows.writerow(Point._fields)
        rows.writerows(points)
    return path


def read_csv(path):
    """Accept only this viewer's own numeric export. Never run an imported file."""
    if Path(path).stat().st_size > 2_000_000:
        raise ValueError('文件过大')
    result = []
    with Path(path).open(encoding='utf-8-sig', newline='') as f:
        rows = csv.reader(f)
        if tuple(next(rows, ())) != Point._fields:
            raise ValueError('请选择本页导出的轨迹 CSV')
        for row in rows:
            if len(row) != len(Point._fields) or len(result) >= MAX_POINTS:
                raise ValueError('记录格式或数量异常')
            point = Point(*map(int, row[:4]), *map(float, row[4:]))
            if (any(not 0 <= v <= 0xffffffff for v in point[:4]) or point.seq > 65535
                    or any(not math.isfinite(v) or abs(v)>3e6 for v in point[4:])
                    or abs(point.x_mm)>100000 or abs(point.y_mm)>100000
                    or not -180 <= point.heading_deg < 180):
                raise ValueError('记录超出范围')
            result.append(point)
    if not result:
        raise ValueError('没有轨迹点')
    return result


def demo_path():
    """A synthetic rounded route in mm. It has no connection to the live link."""
    knots = [(-490,-170),(-450,160),(-260,240),(-20,210),(175,70),(350,120),
             (460,255),(530,90),(438,-115),(200,-135),(70,-240),(-160,-210),
             (-240,-82),(-155,25),(-10,0),(88,-80)]
    coords = []
    for i in range(len(knots) - 1):
        a,b,c,d = knots[max(i-1,0)],knots[i],knots[i+1],knots[min(i+2,len(knots)-1)]
        for j in range(10):
            s = j / 10
            coords.append(tuple(.5*(2*y + (z-x)*s + (2*x-5*y+4*z-w)*s*s +
                                        (3*y-3*z+w-x)*s*s*s) for x,y,z,w in zip(a,b,c,d)))
    out = []
    for i, ((x,y),(x1,y1)) in enumerate(zip(coords,coords[1:])):
        angle = math.degrees(math.atan2(y1-y,x1-x))
        speed = math.hypot(x1-x,y1-y)*10
        out.append(Point(1,1,i*100,i,round(x,2),round(y,2),angle,angle,speed,0.))
    return out


class Trace:
    def __init__(self):
        self.points = deque(maxlen=MAX_POINTS)
        self.part = 0
        self.origin = None
        self.fast = False
        self.previous = None
        self.state = '未连接'
        self.live = False

    def pause(self, message):
        self.previous = None
        self.live = False
        self.state = message

    def sample(self, bridge):
        if not bridge or not bridge.alive:
            self.pause('已断开' if self.points else '未连接')
            return
        if not (getattr(bridge,'ops_v2',False) or getattr(bridge,'ops50',False)):
            self.pause('需要 OP2')
            return
        self.fast = bool(getattr(bridge, "ops50", False))
        link = bridge.ops_link
        breaks, sample = link.read()
        if sample is None:
            self.pause('等待 OP2' if not self.points else '数据中断')
            return
        sent, a = sample
        elapsed = time.monotonic() - sent
        if not a[12] or elapsed < 0 or ((a[0]-a[1]) & 0xffffffff) + 1000*elapsed >= (185 if self.fast else MAX_AGE_MS):
            self.pause('读数过期')
            return
        if not a[13]:
            self.pause('等待零偏')
            return
        key = (link, breaks, a[15], a[17:])
        self.live, self.state = True, '实时'
        if self.previous is not None and self.previous[0] == key:
            _, seq, tick = self.previous
            step = (a[2]-seq) & 65535
            if not step and tick == a[1]:
                return
            dt = (a[1]-tick)&0xffffffff
            if not ((1 <= step <= 12 and abs(dt - 20*step) <= 4)
                    if getattr(bridge,'ops50',False) else (1 <= step <= 2 and 0 < dt <= 270)):
                self.part += 1
        else:
            self.part += 1
        if self.origin is None or self.origin[0] != (link, a[15]):
            self.origin = ((link,a[15]),a[3]/100,a[4]/100)
        self.previous = (key,a[2],a[1])
        self.points.append(Point(self.part,a[15],a[1],a[2],a[3]/100,a[4]/100,
                                 a[5]/1000,a[6]/1000,a[8]/1000,a[9]/1000))


def timeline(points):
    elapsed = [0.]
    for prev, current in zip(points,points[1:]):
        dt = (current.tick_ms-prev.tick_ms)&0xffffffff
        # Do not play through the minutes between separate experiments.
        if current.part != prev.part or current.epoch != prev.epoch or not 1<=dt<=500:
            dt = 300
        elapsed.append(elapsed[-1]+dt/1000)
    return elapsed


def follows(previous, point):
    # GUI samples a decimated 50 Hz stream. Sequence and MCU time must agree.
    step = (point.seq-previous.seq)&65535
    dt = (point.tick_ms-previous.tick_ms)&0xffffffff
    return step == 1 or (2 <= step <= 12 and abs(dt-20*step) <= 4)


def projection(points, swap, width, height, zoom, minimum=100):
    """Fit both axes at a common mm/pixel scale. Magnification follows the last fix."""
    xs, ys = zip(*(p.xy(swap) for p in points)) if points else ((0,), (0,))
    dx, dy = max(xs)-min(xs), max(ys)-min(ys)
    scale = min((width-90)/max(minimum,dx), (height-86)/max(minimum,dy))
    if zoom > 1:
        cx, cy = xs[-1], ys[-1]
        scale *= zoom
    else:
        cx, cy = (max(xs)+min(xs))/2, (max(ys)+min(ys))/2
    spacing = 60/scale
    power = 10**math.floor(math.log10(spacing))
    grid = min(i*power for i in (1,2,5,10) if i*power >= spacing)
    return width/2-cx*scale, height/2+cy*scale, scale, grid


def read_comparison(folder=HISTORY.parents[1]/'validation_manual_20261226'):
    """Recompute spread from complete measured 0x36 bursts, in motor counts."""
    runs = {}
    with (folder/'trials.csv').open(encoding='ascii',newline='') as f:
        for row in csv.DictReader(f):
            if row['mode'] in ('shadow','biased'):
                runs[int(row['run'])] = row
    anchors = {n:{} for n in runs}
    batch = {n:{} for n in runs}
    traces = {n:[(0,0)] for n in runs}
    with (folder/'events.csv').open(encoding='ascii',newline='') as f:
        for row in csv.DictReader(f):
            n = int(row['run'])
            if n not in runs or row['op']!='36':
                continue
            ms,mid,pos = int(row['ms']),int(row['id']),int(row['value'])
            if ms<0:
                anchors[n][mid] = pos
                continue
            if mid not in anchors[n] or mid in batch[n]:
                raise ValueError('缺少起点或四轮数据不完整')
            batch[n][mid] = (ms,abs(pos-anchors[n][mid]))
            if len(batch[n])==4:
                ts,travel = zip(*batch[n].values())
                if max(ts)-min(ts)>35 or max(ts)<=traces[n][-1][0]:
                    raise ValueError('时间戳异常')
                traces[n].append((max(ts),max(travel)-min(travel)))
                batch[n].clear()
    result = {}
    for n,row in runs.items():
        if (set(anchors[n])!={1,2,3,4} or len(traces[n])<2
                or traces[n][-1][1]!=int(row['spread']) or int(row['rpm'])!=14):
            raise ValueError('轮端回放记录与实测摘要不符')
        result[row['action'],row['mode']] = traces[n]
    return tuple((result[action,'shadow'],result[action,'biased'])
                 for action in ('forward','back','left','right'))


def deviation_marker(cross):
    """Normalized meter offset. Left of the commanded path is positive."""
    span=next((n for n in (5,10,25,50,100,250,500,1000) if abs(cross)<=n),
              max(1000,math.ceil(abs(cross))))
    return span,-cross/span


def deviation_meter(canvas,width,cross):
    span,portion=deviation_marker(cross)
    mid=width/2
    radius=mid-78
    y=37
    color='#ffb569' if abs(cross)>2 else TEAL
    canvas.create_line(mid-radius,y,mid+radius,y,fill='#49627b',width=2)
    for step in range(-5,6):
        x=mid+radius*step/5
        length=6 if step==0 else 4 if abs(step)==5 else 2
        canvas.create_line(x,y-length,x,y+length,fill=FG if step==0 else MUTED)
    for x,label,anchor in ((12,f'左 {span} mm','w'),(width-12,f'右 {span} mm','e')):
        canvas.create_text(x,y,text=label,fill=MUTED,font=(FONT,-11),anchor=anchor)
    x=mid+portion*radius
    canvas.create_line(mid,y,x,y,fill=color,width=3)
    canvas.create_oval(x-4,y-4,x+4,y+4,fill=color,outline=BG,tags='deviation')


class TrackPanel:
    WIDTH, HEIGHT = 448, 268

    def __init__(self, parent, log, folder, focus):
        self.log, self.folder, self.focus = log, folder, focus
        self.trace = Trace()
        self.guide = None
        self.on_clear = None
        self.playback = None
        self._key = None
        self._connected = self._driving = False
        self.review = None
        self._footer_height=36
        self.swap = False
        self.body_view = True
        self.zoom = 1
        self.frame = tk.Frame(parent, bg=BG)
        self.frame.pack(side='left',padx=(12,0),fill='both',expand=True)
        self.header = tk.Canvas(self.frame, width=self.WIDTH, height=88,
                                bg=BG, highlightthickness=0)
        self.header.pack(fill='x')
        self.plot = tk.Canvas(self.frame, width=self.WIDTH, height=self.HEIGHT,
                              bg=PLOT, highlightthickness=0)
        self.plot.pack(fill='both',expand=True)
        self.plot.bind('<Configure>',self._resize)
        self.footer = tk.Canvas(self.frame, width=self.WIDTH, height=36,
                                bg=BG, highlightthickness=0)
        self.footer.pack(fill='x')
        for widget in (self.plot,self.header,self.footer):
            widget.bind('<Button-1>',lambda _: self.focus())
        self.plot.bind('<MouseWheel>', self._wheel)
        self.plot.bind('<Button-3>', self._pause)
        self.footer.bind('<Button-1>', self._seek)
        self.footer.bind('<B1-Motion>', self._seek)
        self._paused = None
        bar = tk.Frame(self.frame, bg=BG, height=40, width=self.WIDTH)
        bar.pack(fill='x')
        bar.pack_propagate(False)
        self._bar = bar
        self._manual = False
        self.comparison = None
        self.linked = None
        self._note = tk.Label(self.frame,bg=BG,fg=MUTED,font=(FONT,9),
            text='轮速来自电机编码器。轮胎打滑或轮径偏差会影响实际路径。')
        self.buttons = {}
        for i,(label,command) in enumerate((
                ('联动',self.show_linked),('对照',self.compare),('演示',self.demo),('实测',self.history),('回放',self.load),('换轴',self.exchange),
                ('全图',self.magnify),('清空',self.clear),('导出',self.save))):
            btn = tk.Button(bar, text=label, command=command, font=(FONT,9),
                            takefocus=False, relief='flat', bd=0, bg='#213c56' if i<5 else '#1b344d',
                            activebackground='#355271', fg=FG, activeforeground=FG,
                            disabledforeground='#8096ad',cursor='hand2')
            btn.place(x=5+49*i, y=4, width=46, height=29)
            self.buttons[label] = btn
        self.update(None, False)

    def _set_footer(self,height):
        if height!=self._footer_height:
            self.footer.configure(height=height)
            self._footer_height=height

    def _resize(self,event):
        if event.width<100 or event.height<80:
            return
        if (self.WIDTH,self.HEIGHT)==(event.width,event.height):
            return
        self.WIDTH,self.HEIGHT=event.width,event.height
        self._key=None
        for i,button in enumerate(self.buttons.values()):
            x=7+round((self.WIDTH-12)*i/9)
            right=7+round((self.WIDTH-12)*(i+1)/9)
            button.place_configure(x=x,width=right-x-3)

    def new_session(self):
        self.exit_playback()
        self.trace.pause('等待 OP2')
        self.body_view = True
        self.trace.origin = None
        self.zoom = 1
        self._key = None

    def exit_playback(self):
        self.review=None
        self._set_footer(36)
        if self.linked is not None:
            self.linked = None
            self.buttons['联动'].configure(text='联动')
            self.buttons['换轴'].configure(text='还原轴' if self.swap else '换轴')
            self._zoom_text()
        self.comparison = None
        self.buttons['对照'].configure(text='对照')
        self.playback = None
        self._key = None
        self.buttons['演示'].configure(text='演示')

    def play(self, points, label):
        if self._connected or self._driving:
            return
        self.exit_playback()
        self.zoom = 1
        self._times = timeline(points)
        self._paused = None
        self.playback = (points, label, time.monotonic())
        self.buttons['演示'].configure(text='退出')
        self._key = None
        self.focus()

    def demo(self):
        if self.playback is not None:
            self.exit_playback()
            self.focus()
        elif not self._connected and not self._driving:
            self.play(demo_path(),'模拟演示')

    def history(self):
        if self._connected or self._driving:
            return
        try:
            self.play(read_csv(HISTORY),'历史实测')
            self.log('12 月 24 日实测短行程 · 8 段独立采样，间隔压缩，坐标单位 mm。')
        except (OSError,csv.Error,ValueError) as exc:
            self.log('实测记录读取失败 · '+str(exc)[:100])

    def show_linked(self, overview=False):
        if self._connected or self._driving:
            return False
        if self.linked and not overview:
            self.linked.select(0)
            self._key = None
            self.focus()
            return True
        try:
            trace = LinkedReplay(overview)
        except (OSError, ValueError) as exc:
            self.log('联动回放不可用 · ' + str(exc)[:96])
            return False
        self.exit_playback()
        self.linked = trace
        self.buttons['联动'].configure(text='重播')
        self.buttons['换轴'].configure(text='上段')
        self.buttons['全图'].configure(text='下段')
        for label, button in self.buttons.items():
            button.configure(state='disabled' if label in ('清空','导出') else 'normal')
        self.focus()
        return True

    def compare(self, overview=False):
        if self._connected or self._driving:
            return
        try:
            pairs=read_comparison()
        except (OSError,csv.Error,ValueError,KeyError,TypeError) as exc:
            self.log('缺少有效的四轮对照记录 · '+str(exc)[:80])
            return
        self.exit_playback()
        self.comparison=pairs
        self._end=max(curve[-1][0] for pair in pairs for curve in pair)
        self._cursor=self._end if overview else 0
        self._playing=not overview
        self._began=time.monotonic()
        self.buttons['对照'].configure(text='重播')
        self._key=None
        self.focus()

    def _pause(self, event):
        if self.linked:
            self.linked.toggle()
            self._key = None
            return
        if self.comparison:
            if self._cursor==self._end:
                self._cursor=0
            self._playing=not self._playing
            self._began=time.monotonic()-self._cursor*.003
            self._key=None
            return
        if self.playback:
            pts,name,start = self.playback
            if self._paused is None:
                self._paused = time.monotonic()
            else:
                self.playback = (pts, name, start+time.monotonic()-self._paused)
                self._paused = None
            self._key = None

    def _seek(self, event):
        self.focus()
        if self.linked:
            self.linked.seek((event.x-12)/(self.WIDTH-24))
            self._key = None
            return
        if self.comparison:
            frac=min(1.,max(0.,(event.x-12)/(self.WIDTH-24)))
            self._cursor=round(frac*self._end)
            self._began=time.monotonic()-self._cursor*.003
            self._key=None
            return
        if self.playback:
            fraction = min(1.,max(0.,(event.x-10)/(self.WIDTH-20)))
            pts,name,_ = self.playback
            now = self._paused if self._paused is not None else time.monotonic()
            self.playback = (pts,name,now-fraction*self._times[-1])
            self._key = None

    def load(self):
        if self._connected or self._driving:
            return
        path = filedialog.askopenfilename(parent=self.frame,title='回放导出的 OPS 轨迹',
            initialdir=str(self.folder if self.folder.exists() else self.folder.parent.parent),
            filetypes=[('轨迹 CSV','*.csv')])
        if path:
            try:
                self.play(read_csv(path),'文件回放')
            except (ValueError, OSError, csv.Error) as exc:
                self.log('回放失败 · ' + str(exc)[:100])
        self.focus()

    def exchange(self):
        if self.linked:
            self.linked.select(-1)
            self.focus()
            return
        if self.review or (self.trace.fast and not self.playback and not self.comparison):
            # Body, vendor map, protocol map. The saved CSV always uses raw axes.
            if self.body_view:
                self.body_view,self.swap = False,True
            elif self.swap:
                self.swap = False
            else:
                self.body_view,self.swap = True,True
            self._key = None
        else:
            self.swap = not self.swap
        self.buttons['换轴'].configure(text='还原轴' if self.swap else '换轴')
        self.focus()

    def _wheel(self, event):
        if self._manual or self.comparison or self.linked:return
        self.zoom = min(16,max(1,self.zoom * 2 if event.delta>0 else self.zoom//2))
        self._zoom_text()

    def magnify(self):
        if self.linked:
            self.linked.select(1)
            self.focus()
            return
        self.zoom = self.zoom*2 if self.zoom<8 else 1
        self._zoom_text()
        self.focus()

    def _zoom_text(self):
        self.buttons['全图'].configure(text=f'×{self.zoom}' if self.zoom>1 else '全图')

    def clear(self):
        if self._driving or self.playback is not None or self.linked:
            return
        self.trace = Trace()
        self.guide = None
        if self.on_clear:
            self.on_clear()
        self.zoom = 1
        self._key = None
        self.log('已清空轨迹，下一有效点作为相对起点。设备原点不变。')
        self.focus()

    def save(self):
        if self._driving or self.playback is not None or self.linked or not self.trace.points:
            return
        try:
            path = write_csv(tuple(self.trace.points),self.folder)
            self.log('已导出设备原轴轨迹 · ' + str(path))
        except OSError as exc:
            self.log('轨迹导出失败 · ' + str(exc))
        self.focus()

    def _draw_comparison(self):
        if self._playing:
            self._cursor=min(self._end,round((time.monotonic()-self._began)/.003))
            if self._cursor>=self._end:
                self._playing=False
        key=('AB',self._cursor//25,self._playing,self._cursor==self._end)
        if key==self._key:
            return
        self._key=key
        p,top,foot=self.plot,self.header,self.footer
        for label in self.buttons:
            enabled=label in ('联动','对照','演示','实测','回放')
            self.buttons[label].configure(state='normal' if enabled else 'disabled')
        for canvas in (p,top,foot):
            canvas.delete('all')
        def label(c,x,y,msg,color=FG,size=9,bold=False,right=False):
            c.create_text(x,y,anchor='e' if right else 'w',text=msg,fill=color,
                          font=(FONT,size,'bold' if bold else 'normal'))
        w,h=self.WIDTH,self.HEIGHT
        old,new=map(sum,zip(*((a[-1][1],b[-1][1]) for a,b in self.comparison)))
        label(top,13,20,'四轮行程差',FG,13,True)
        label(top,126,21,'14 RPM  ·  扰动实测',MUTED)
        label(top,w-13,20,f'平均减少 {1-new/old:.1%}',TEAL,11,True,True)
        for x,color,title in ((14,GOLD,'关闭同步'),(117,TEAL,'开启同步')):
            top.create_line(x,54,x+18,54,fill=color,width=2)
            label(top,x+23,54,title)
        label(top,w-13,54,'最大轮差  /  编码器计数',MUTED,9,False,True)
        left,right=59,w-104
        def xat(ms):return left+(right-left)*ms/self._end
        for i in (0,500,1000,1500,2000,2500):
            x=xat(i)
            p.create_line(x,0,x,h,fill=GRID)
        peak=max(1,max(y for pair in self.comparison for curve in pair for _,y in curve))
        for i,((before,after),name) in enumerate(zip(self.comparison,('前进','后退','左移','右移'))):
            y=(i+.5)*h/4
            label(p,13,y,name,FG,11,True)
            p.create_line(left,y+22,right,y+22,fill='#38505a')
            if i:p.create_line(0,y-h/8,w,y-h/8,fill=GRID)
            for j,(curve,color) in enumerate(((before,GOLD),(after,TEAL))):
                pts=[(ms,v) for ms,v in curve if ms<=self._cursor]
                xy=[(xat(ms),y+22-45*v/peak) for ms,v in pts]
                if len(xy)>1:p.create_line(*xy,fill=color,width=2)
                x,yy=xy[-1]
                p.create_oval(x-2,yy-2,x+2,yy+2,fill=color,outline='')
                label(p,w-13,y-10+j*21,f'{pts[-1][1]:,}',color,11,True,True)
            if self._cursor==self._end:
                pct=1-after[-1][1]/before[-1][1]
                label(p,w-63,y,f'↓{pct:.0%}',GREEN,9,True,True)
        x=xat(self._cursor)
        p.create_line(x,0,x,h,fill='#91aab0',dash=(2,4))
        state='回放结束' if self._cursor==self._end else '慢放中' if self._playing else '已暂停'
        label(foot,12,10,'离线对照  ·  '+state,MUTED)
        label(foot,w-12,10,f'{self._cursor/1000:.2f} / {self._end/1000:.2f} s',FG,9,False,True)
        x=12+(w-24)*self._cursor/self._end
        foot.create_line(12,27,w-12,27,fill=GRID,width=3)
        foot.create_line(12,27,x,27,fill=TEAL,width=3)
        foot.create_oval(x-4,23,x+4,31,fill=TEAL,outline='')

    def manual(self, rows, status, driving):
        """Read-only EN1 plot. Never insert motor counts in a ground track."""
        if not self._manual:
            self.exit_playback()
            self._bar.pack_forget()
            self._note.pack(fill='x',ipady=9)
            self._manual_frames = tuple(CanvasFrame(c) for c in (self.plot,self.header,self.footer))
            self._manual = True
        self._connected,self._driving=True,driving
        now=time.monotonic()
        key=('manual',rows,status,driving,int(now*5))
        if key==self._key:return
        self._key=key
        p,top,foot=(c.begin() for c in self._manual_frames)
        def text(c,x,y,s,color=FG,size=9,bold=False,right=False):
            c.create_text(x,y,text=s,fill=color,anchor='e' if right else 'w',
                          font=(FONT,size,'bold' if bold else 'normal'))
        w,h=self.WIDTH,self.HEIGHT
        text(top,14,21,'四轮同步',FG,14,True)
        text(top,114,22,'EN1   /   无 OPS',TEAL,10,True)
        text(top,w-14,22,'驾驶中' if driving else '已锁定',GREEN if driving else GOLD,10,True,True)
        text(top,14,54,status,MUTED,10)
        text(top,w-14,54,'前滚为正   RPM',MUTED,9,False,True)
        lanes=[]
        for label,mid,rev,history,trim in rows:
            k=-1 if rev else 1
            samples=[(t,k*target,k*v) for t,target,v in history if v!='FE' and 0<=now-t<=2.]
            lanes.append((label,mid,samples,trim))
        peak=max([10]+[max(abs(u),abs(v)) for _,_,samples,_ in lanes for _,u,v in samples])
        peak=math.ceil(peak/10)*10
        left,right=72,w-87
        for i in range(5):
            x=left+(right-left)*i/4
            p.create_line(x,0,x,h,fill=GRID)
        names={'LF':'左前','RF':'右前','LR':'左后','RR':'右后'}
        for i,(label,mid,samples,trim) in enumerate(lanes):
            y=(i+.5)*h/4
            text(p,13,y-8,names[label],FG,11,True)
            text(p,13,y+11,f'ID {mid}',MUTED)
            p.create_line(left,y,right,y,fill='#36525e')
            if i:p.create_line(0,i*h/4,w,i*h/4,fill=GRID)
            for j,color in ((1,GOLD),(2,TEAL)):
                # One Tk line per continuous stretch instead of a line for
                # each pair of samples. Gaps still break the trace.
                path=[]
                last=None
                for t,target,measured in samples:
                    if last is not None and not 0 <= t-last < .24:
                        if len(path)>=4:
                            p.create_line(*path,fill=color,width=2 if j==2 else 1)
                        path=[]
                    x=right-(now-t)/2*(right-left)
                    v=y-(target if j==1 else measured)*24/peak
                    path.extend((x,v))
                    last=t
                if len(path)>=4:
                    p.create_line(*path,fill=color,width=2 if j==2 else 1)
                if last is not None and now-last<.24:
                    p.create_oval(x-2,v-2,x+2,v+2,fill=color,outline='')
            live=samples and now-samples[-1][0]<.24
            text(p,w-14,y-9,f'{samples[-1][2]:+d}' if live else '—',TEAL if live else MUTED,12,True,True)
            text(p,w-14,y+12,f'减 {trim}' if trim else '无修正',GOLD if trim else MUTED,9,False,True)
        for x,color,title in ((14,GOLD,'目标'),(87,TEAL,'实测')):
            foot.create_line(x,18,x+19,18,fill=color,width=2)
            text(foot,x+25,18,title)
        text(foot,w-14,18,f'最近 2 秒     ±{peak} RPM',MUTED,9,False,True)

        for frame in self._manual_frames:
            frame.finish()

    def update(self, bridge, driving):
        if self._manual:
            self._manual_frames = ()
            self._manual = False
            self._note.pack_forget()
            self._bar.pack(fill='x')
            self._key=None
        connected = bridge is not None
        self._connected, self._driving = connected, driving
        if (connected or driving) and (self.playback is not None or self.comparison or self.linked):
            self.exit_playback()
        if self.linked:
            key = self.linked.advance()
            if key != self._key:
                self.linked.draw(self.header, self.plot, self.footer, self.WIDTH)
                self._key = key
            return
        if self.comparison:
            self._draw_comparison()
            return
        if self.playback is None:
            self.trace.sample(bridge)
            live, state = self.trace.live, self.trace.state
            data = self.trace.points
            count = len(data)
        else:
            data, state, start = self.playback
            now = self._paused if self._paused is not None else time.monotonic()
            count = bisect_right(self._times, max(0.,now-start)+1e-6)
            live = True
            if state=='历史实测':
                part=data[count-1].part
                if 1 <= part <= len(ACTIONS):
                    state += f'  {part}/8  {ACTIONS[part-1]}'
            if self._paused is not None:
                state += ' · 暂停'
            elif count == len(data):
                state += ' · 完成'
        if self.review is not None:
            count=max(1,count)
            self.review.index=count-1
        current = data[count-1] if count else None
        key = (connected,driving,self.body_view,self.swap,self.zoom,state,count,self.guide,current,live)
        if self._key == key:
            return
        self._key = key
        self._zoom_text()
        if self.review or (self.trace.fast and not self.playback):
            self.buttons['换轴'].configure(text='网页轴' if self.body_view else '协议轴' if self.swap else '车头轴')
        for label in ('换轴','全图'):
            self.buttons[label].configure(state='normal')
        for label in ('联动','对照','演示','实测','回放'):
            self.buttons[label].configure(state='disabled' if connected or driving else 'normal')
        for label in ('清空','导出'):
            self.buttons[label].configure(state='disabled' if driving or self.playback or not count else 'normal')
        if (self.trace.fast and self.body_view and live and self.guide and len(self.guide)>=17
                and not self.playback and count):
            # Limit per-frame work to the currently visible segment.
            begin=self.guide[16]
            visible=[]
            for p in reversed(data):
                if p.part!=current.part or ((p.tick_ms-begin)&0xffffffff)>=0x80000000:
                    break
                visible.append(p)
            self.draw(list(reversed(visible)) if visible else [current],state,live)
        else:
            self.draw(list(data)[:count],state,live)

    def draw(self, points, state, live):
        p, top, bottom = self.plot, self.header, self.footer
        for canvas in (p, top, bottom):
            canvas.delete('all')
        w,h = self.WIDTH,self.HEIGHT
        def text(c,x,y,value,color=FG,size=9,align='w',bold=False,mono=False):
            family = 'Consolas' if mono else FONT
            c.create_text(x,y,anchor=align,text=value,fill=color,
                          font=(family,size,'bold' if bold else 'normal'))
        fast = self.review is not None or (self.trace.fast and not self.playback)
        guide = self.review.current.guide if self.review else self.guide if fast and points and live else None
        body = bool(guide and len(guide)>=17 and self.body_view)
        swap = True if body else self.swap
        if body:
            frame=BodyFrame(guide[2],guide[3],*guide[14:17])
            points=[frame.point(p) for p in points if frame.contains(p)]
            if not points:
                guide=None
            else:
                guide=frame.guide(guide)
        elif guide:
            guide=guide[:14]
        self._set_footer(58 if guide and self.playback else 51 if guide else 36)
        now = points[-1] if points and live else None
        tone = GOLD if self.playback else TEAL if live else GOLD if points else MUTED
        offline=not self._connected and not self.playback
        is_fast=fast or (offline and getattr(self,'preview_fused',False))
        title=('起步车头朝上' if body else '起步后车头朝上' if fast and self.body_view else
               '网页坐标' if fast and swap else '协议坐标' if fast else
               '离线回放' if self.playback else '实时轨迹')
        text(top,15,19,'OPS',TEAL,12,bold=True)
        text(top,57,19,title,FG,11,bold=True)
        if self.review:
            state='历史回放  ·  '+self.review.key
        elif fast and now:
            state='在线  ·  序号 '+str(now.seq)
        text(top,w-15,19,'●  '+state,tone,9,'e',True)
        x,y=now.xy(swap) if now else (None,None)
        axes=('Y','X') if self.swap else ('X','Y')
        for col,(name,value,suffix) in enumerate((
                (axes[0],x,'mm'),(axes[1],y,'mm'),('航向',now.heading_deg if now else None,'°'))):
            at=16+col*(w-14)//3
            if col:
                top.create_line(at-13,41,at-13,78,fill='#2a4058')
            if body:name=('向右','向前','相对航向')[col]
            elif is_fast and col<2:name=('X','Y')[col]
            text(top,at,45,name+'  '+suffix,MUTED,9)
            text(top,at,69,'—' if value is None else f'{value:+.2f}',
                 GOLD if col==2 else FG,16 if len(f'{value or 0:+.2f}')<=9 else 13,'w',True,True)

        is_history = self.playback and self.playback[1]=='历史实测'
        fit=points
        if body and now:
            # Include the true key-down origin, even if two GUI scans are skipped.
            fit=[now._replace(x_mm=0.,y_mm=0.),*points]
        ox,oy,s,grid = projection(fit,swap,w,h,self.zoom,4 if is_history else (40 if fast else 100))
        step = s*grid
        for center,extent,vertical in ((ox,w,True),(oy,h,False)):
            first = math.ceil(-center/step)
            last = math.floor((extent-center)/step)
            for k in range(first,last+1):
                pos = round(center + k*step)
                coords = (pos,0,pos,h) if vertical else (0,pos,w,pos)
                p.create_line(*coords,fill='#385866' if k==0 else GRID)
                if points and vertical and 45<pos<w-26:
                    text(p,pos,h-10,f'{k*grid:g}',MUTED,8,'center',mono=True)
                if points and not vertical and 25<pos<h-26:
                    text(p,6,pos,f'{-k*grid:g}',MUTED,8,mono=True)
        if guide:
            label, phase, gx, gy, dx, dy, along, cross, turn, peak, mode, trim, ex0, ey0 = guide
            if swap:
                gx, gy, dx, dy, ex0, ey0 = gy, gx, dy, dx, ey0, ex0
            startx, starty = ox+gx*.01*s, oy-gy*.01*s
            footx, footy = startx+dx*along*s, starty-dy*along*s
            reach = max(w,h)*1.25
            # Draw the reference even when the origin lies outside a zoomed view.
            p.create_line(footx-dx*reach,footy+dy*reach,footx+dx*reach,footy-dy*reach,
                          fill='#84baff',width=2,dash=(7,6),tags='target_line')
            p.create_oval(startx-5,starty-5,startx+5,starty+5,outline='#84baff',width=2)
            if abs(cross*s) >= 3:
                p.create_line(footx,footy,ox+ex0*.01*s,oy-ey0*.01*s,
                              fill='#ff986d',width=2,dash=(3,3),tags='normal_error')
                p.create_rectangle(footx-3,footy-3,footx+3,footy+3,fill='#84baff',outline=PLOT)
        if not points:
            x0,y0=w/2,h/2-26
            # Instrument reticle only. Never invent a track, a position or a live fix.
            for radius,outline,fill in ((44,'#1b354e','#102439'),(32,'#244a66','#122d43'),
                                        (22,'#32677d','#13364b')):
                p.create_oval(x0-radius,y0-radius,x0+radius,y0+radius,
                              outline=outline,fill=fill,width=1)
            for dx,dy in ((-1,0),(1,0),(0,-1),(0,1)):
                p.create_line(x0+dx*28,y0+dy*28,x0+dx*40,y0+dy*40,fill='#4a92ab',width=2)
            p.create_polygon(x0,y0-15,x0-11,y0+11,x0,y0+6,x0+11,y0+11,
                             fill=TEAL,outline='')
            text(p,w/2,y0+67,'等待 OPS 定位',FG,12,'center',True)
            hint='离线可查看实测轨迹，或选择演示' if not self._connected else '请保持静止，等待补偿航向有效'
            text(p,w/2,y0+91,hint,MUTED,9,'center')
        else:
            # Only join consecutive fixes from the same segment. Bound drawing
            # work even for a CSV containing thousands of detached segments.
            segments, coords, previous, last_part = [], [], None, None
            for point in points:
                px,py=point.xy(swap)
                pixel=(round(ox+s*px),round(oy-s*py))
                if (previous is None or point.part != last_part or point.epoch != previous.epoch
                        or not follows(previous, point)
                        or not 0 < (point.tick_ms-previous.tick_ms)&0xffffffff <= 270):
                    coords=[]
                    segments.append(coords)
                if not coords or coords[-2:] != list(pixel):
                    coords.extend(pixel)
                previous,last_part=point,point.part
            for line in segments[-128:]:
                if len(line)>=4:
                    p.create_line(*line,fill='#13444c' if live else '#233943',width=5,
                                  joinstyle='round',capstyle='round')
                    color = TEAL if line is segments[-1] else '#419f9f'
                    p.create_line(*line,fill=color if live else '#6e8c96',width=2,
                                  joinstyle='round',capstyle='round')
                else:
                    px,py=line
                    p.create_oval(px-2,py-2,px+2,py+2,fill=MUTED,outline='')
            sx,sy=segments[-min(128,len(segments))][:2]
            p.create_oval(sx-5,sy-5,sx+5,sy+5,outline=TEAL,fill=PLOT,width=2)
            ex,ey=segments[-1][-2:]
            if math.hypot(ex-sx,ey-sy)>46:
                text(p,sx,sy-16,'起点' if len(points)<MAX_POINTS and len(segments)<=128 else '首点',TEAL,8,'center')
            if now:
                # Reflect both unit vectors along with the world axes. Raw
                # heading and exported coordinates are always device-native.
                # OPS50 world X/Y correspond to forward/right. Positive yaw
                # turns left. The sensor integrates world position with raw yaw.
                yaw = math.radians(-now.raw_deg if fast else now.heading_deg)
                for angle,color,length in ((yaw+math.pi/2,GREEN,23),(yaw,GOLD,33)):
                    dx,dy=math.cos(angle),math.sin(angle)
                    if swap:
                        dx,dy=dy,dx
                    p.create_line(ex,ey,ex+dx*length,ey-dy*length,fill=color,
                                  width=2,arrow='last',arrowshape=(8,10,4))
                p.create_oval(ex-5,ey-5,ex+5,ey+5,fill=GOLD,outline=PLOT,width=1)
            else:
                p.create_oval(ex-5,ey-5,ex+5,ey+5,outline=MUTED,width=2)
                text(p,w/2,18,'轨迹已暂停 · 保留历史点',GOLD,9,'center',True)
        if guide:
            p.create_rectangle(8,26,149,68,fill=BG,outline='#284853')
            text(p,16,37,label+'  '+phase+'  ·  '+mode[:6],FG,9,bold=True)
            p.create_line(16,56,37,56,fill='#84baff',width=2,dash=(4,3))
            text(p,42,56,'目标',MUTED,8)
            p.create_line(79,56,100,56,fill=TEAL,width=2)
            text(p,105,56,'实测',MUTED,8)
        text(p,12,14,'↑ 前    → 右' if body or is_fast and not points and self.body_view else '↑ Y    → X' if fast else '↑ '+axes[1]+'    → '+axes[0],MUTED,9)
        text(p,w-12,14,f'{grid:g} mm / 格',MUTED,8,'e')
        speed = math.hypot(now.vx_mm_s,now.vy_mm_s) if now else None
        if not points:
            text(bottom,14,17,'地速  —  mm/s',MUTED,9)
            text(bottom,w/2,17,'偏线  —  mm',MUTED,9,'center')
            text(bottom,w-15,17,'偏航  —  °',MUTED,9,'e')
            return
        if self.playback:
            end=10+(w-20)*self._times[len(points)-1]/max(.001,self._times[-1])
            pos=self._footer_height-5
            bottom.create_line(10,pos,w-10,pos,fill='#375571',width=3)
            bottom.create_line(10,pos,end,pos,fill=TEAL,width=3)
            bottom.create_oval(end-4,pos-4,end+4,pos+4,fill=TEAL,outline='')
        if guide:
            deviation_meter(bottom,w,cross)
            text(bottom,11,15,f'沿线 {along:+.1f} mm',TEAL,10,bold=True)
            text(bottom,w//3+5,15,f'偏线 {cross:+.1f} mm','#ff986d' if abs(cross)>2 else FG,10,bold=True)
            text(bottom,w-12,15,f'偏航 {turn:+.2f}°',GOLD,10,'e',True)
            return
        if fast:
            if now and self.trace.origin:
                _,x0,y0 = self.trace.origin
                if self.swap: x0,y0=y0,x0
                text(bottom,12,17,f'ΔX {x-x0:+.2f}',TEAL,11,bold=True,mono=True)
                text(bottom,w//3+5,17,f'ΔY {y-y0:+.2f}',TEAL,11,bold=True,mono=True)
                text(bottom,w-12,17,f'{speed:.1f} mm/s',FG,10,'e',True,True)
            else:
                text(bottom,12,17,'当前位姿不可用  ·  灰色轨迹仅供回看',GOLD,9)
            return
        text(bottom,12,17,f'{len(points)} 点',FG,9,bold=True)
        text(bottom,92,17,'速度 —' if speed is None else f'{speed:.1f} mm/s',MUTED,9)
        text(bottom,w*.55,17,'➜ +X',GOLD,9)
        text(bottom,w*.7,17,'➜ +Y',GREEN,9)
        text(bottom,w-12,17,'换轴' if self.swap else '原轴',TEAL,9,'e')

