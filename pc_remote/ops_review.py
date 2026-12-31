"""OPS50 archive viewer. No port, motion simulator, command or device binding."""
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import time
from typing import NamedTuple
from zipfile import ZipFile, BadZipFile
import tkinter as tk
from tkinter import ttk

from ops_track import Point, timeline
import console_theme as th


ROOT=Path(__file__).resolve().parents[1]/'validation_race_20261230'
SOURCE='900190555719b1188bcbb1494854adb7a2cf0b2ded6fd9eb80015f500bd073ff'
WARM='2baf7aa72e87234d978f1692a8d7d41dce354ef326f5f62cd221295cb105f548'
REPORT='ac0b69bf4c2462c32a2e678b6136839cf86a9bfa57e0ea40e8b820399e86b8c1'
CASES={'ZW01':'前进 · 到距','ZS02':'后退 · 到距','ZD01':'右移 · 中止','ZS01':'后退 · 中止',
       'ZW02':'前进 · 中止','ZW03':'前进 · 中止','ZH01':'前进 · 中止'}


class Sample(NamedTuple):
    ops: tuple
    actual: tuple
    target: tuple
    guide: tuple


class Segment:
    def __init__(self,key):
        if key not in CASES:
            raise ValueError('未知赛段')
        # Display the original recording with its own motor orientation and report.
        archive,expected=('warm_evidence.zip',WARM) if key=='ZH01' else ('evidence.zip',SOURCE)
        raw=(ROOT/archive).read_bytes()
        report_data=(ROOT/'实车分段.csv').read_bytes()
        if hashlib.sha256(raw).hexdigest()!=expected or hashlib.sha256(report_data).hexdigest()!=REPORT:
            raise ValueError('赛段或停稳记录校验失败')
        with ZipFile(io.BytesIO(raw)) as z:
            log=[json.loads(x) for x in z.read(key+'.jsonl').splitlines()]
            self.reverse=json.loads(z.read('reference/drive_config.json'))['reverse']
        with io.StringIO(report_data.decode('utf-8-sig'),newline='') as f:
            report,=[r for r in csv.reader(f) if r[0]==key]
        self.key,self.label,self.letter=key,CASES[key],report[2]
        self.complete=report[4]=='到距停稳'
        self.settled=tuple(float(v) for v in report[5:8])
        self.reason='' if self.complete else f'{report[12]}  {report[13]} RPM'
        base,=[r[3] for r in log if r[0]=='origin']
        (dx,dy),=[r[2] for r in log if r[0]=='bounds']
        self.index=0
        self.points=[]
        self.frames=[]
        seen=set()
        peak=0.
        for i,r in enumerate(log):
            if r[0] not in ('origin','move','coast'):
                continue
            a=r[3]
            if a[1] in seen:
                continue
            seen.add(a[1])
            if len(a)!=22 or not a[12] or not a[13] or a[15]!=base[15]:
                raise ValueError('轨迹含无效位姿')
            x,y=(a[3]-base[3])*.01,(a[4]-base[4])*.01
            along,cross=dx*x+dy*y,dy*x-dx*y
            turn=((a[6]-base[6]+180000)%360000-180000)*.001
            peak=max(peak,abs(cross))
            phase={'origin':'起点','move':'行驶','coast':'制动'}[r[0]]
            if r[0]=='move' and i+1<len(log) and log[i+1][0]=='state':
                phase=log[i+1][2]['phase']
            guide=(self.letter,phase,*base[3:5],dx,dy,along,cross,turn,peak,'回放',0,
                   *a[3:5],base[5],base[6],base[1])
            self.points.append(Point(1,a[15],a[1],a[2],a[3]*.01,a[4]*.01,a[5]*.001,
                                     a[6]*.001,a[8]*.001,a[9]*.001))
            self.frames.append(Sample(tuple(a),tuple(r[5]),tuple(r[6]),guide))
        if not self.frames or self.complete and any(abs(x-y)>.001 for x,y in
                    zip(self.frames[-1].guide[6:9],self.settled)):
            raise ValueError('轨迹与停稳记录不符')

        self.errors=[r.guide[7] for r in self.frames]
        self.speeds=[math.hypot(p.vx_mm_s,p.vy_mm_s) for p in self.points]
        self.times=timeline(self.points)
        self.peak,self.peak_rpm,self.command_peak=float(report[10]),int(report[9]),int(report[8])
        self.variant,self.target=report[1],float(report[3])
        self.rms=math.sqrt(sum(v*v for v in self.errors)/len(self.errors))
        if abs(peak-self.peak)>.001 or self.times[-1]<=0:
            raise ValueError('偏线峰值或时间轴与记录不符')

    @property
    def current(self):
        return self.frames[self.index]


class Review:
    """Reuse the dashboard. Never inject replay values into live bridge fields."""
    def __init__(self,a):
        self.app=a
        self.btns={}
        self.last='ZW01'
        a.root.title('智能搬运  |  实测复盘  ·  纯离线，串口禁用')
        for child in a.modes.winfo_children():
            child.pack_forget()
        tk.Label(a.modes,text='历史赛段',fg=th.INK,bg=th.PAGE,font=th.font(14,True)).pack(side='left',padx=(0,12))
        for key,title in CASES.items():
            btn=ttk.Button(a.modes,text=f'{key}  {title[:2]}',takefocus=False,command=lambda k=key:self.choose(k))
            btn.pack(side='left',padx=(0,4))
            self.btns[key]=btn
        tk.Label(a.modes,text='2026.12.30    /    7 段实测',bg=th.PAGE,fg=th.SUB,
                 font=th.font(13)).pack(side='right')
        for child in a.action_row.winfo_children():
            child.pack_forget()
        self.play=ttk.Button(a.action_row,text='重播',width=5,takefocus=False,
                             style='Main.TButton',command=self.toggle)
        self.play.pack(side='left')
        self.details=ttk.Label(a.action_row,foreground=th.INK,font=th.font(13,True))
        self.details.pack(side='left',padx=(16,5))
        self.when=ttk.Label(a.action_row,font=th.font(14,True,th.MONO),foreground=th.SUB)
        self.when.pack(side='right')
        self.outcome=ttk.Label(a.action_row,font=th.font(13,True))
        self.outcome.pack(side='right',padx=18)
        self._panels(a)
        for button in (a.btn_axes,a.btn_mark,a.btn_enable,*a._single_buttons):
            button.state(['disabled'])
        a.btn_conn.configure(text='仅回放',state='disabled')
        a.port_select.configure(state='disabled')
        a.lbl_conn.configure(text='离线 · 串口禁用',foreground=th.SUB)
        a.log('历史实测回放。拖动轨迹下方的进度线跳转，右键暂停或继续。滚轮缩放，切换坐标不会改写记录。')
        self.choose(self.last)

    def _panels(self,a):
        # Training and calibration controls do not belong to an archived session.
        for tab in a.options.tabs()[1:]:
            a.options.forget(tab)
        def sheet(name):
            panel=tk.Canvas(a.options,bg=th.CARD,highlightthickness=0,width=265,height=378)
            a.options.add(panel,text=name)
            return panel
        self.trend=sheet('趋势')
        self.report=sheet('明细')
        self.trend.configure(cursor='crosshair')
        self.trend.bind('<Button-1>',self.seek)
        self.trend.bind('<B1-Motion>',self.seek)
        self._drawn=None
        a.options.select(self.trend)
        a.btn_axes.pack_forget()
        a.btn_conn.pack_forget()
        a.status_dot.configure(fg=th.BLUE)

    def seek(self,event):
        p=self.app.track
        s=p.review
        if s is None or not p.playback:
            return
        width=max(265,self.trend.winfo_width())
        fraction=max(0.,min(1.,(event.x-41)/(width-61)))
        p._paused=p.playback[2]+fraction*s.times[-1]
        p._key=None
        self.update()

    def _panels_update(self,s):
        tab=self.app.options.select()
        sheet=self.trend if tab==str(self.trend) else self.report if tab==str(self.report) else None
        if sheet is None:
            self._drawn=None
            return
        w,h=max(265,sheet.winfo_width()),max(378,sheet.winfo_height())
        state=(sheet,s,w,h)
        if state!=self._drawn:
            self._drawn=state
            sheet.delete('all')
            if not s:
                sheet.create_text(w/2,h/2,text='选择上方实测赛段',font=th.font(14),fill=th.SUB)
            elif sheet is self.report:
                self._report(s,w,h)
            else:
                self._plot(s,w,h)
            self._cursor=None
        if s and sheet is self.trend and self._cursor!=s.index:
            self._cursor=s.index
            self._indicate(s,w,h)

    def _report(self,s,w,h):
        c=self.report
        ink=th.TEAL if s.complete else th.RED
        c.create_text(16,23,text=s.key+'   '+s.label,fill=ink,font=th.font(15,True),anchor='w',tags='case')
        c.create_text(16,47,text=s.variant,fill=th.SUB,font=th.font(12),anchor='w')
        gap=(h-90)/10
        x,y,z=s.settled
        rows=[('行程目标',f'{s.target:.0f} mm'),('停稳沿线',f'{x:.2f} mm'),
              ('停稳偏线',f'{y:+.2f} mm'),('停稳偏航',f'{z:+.3f}°'),
              ('连续段偏线峰值',f'{s.peak:.2f} mm'),('偏线均方根',f'{s.rms:.2f} mm'),
              ('实测地速峰值',f'{max(s.speeds):.1f} mm/s'),('四轮指令峰值',f'{s.command_peak} RPM'),
              ('四轮反馈峰值',f'{s.peak_rpm} RPM'),('首个异常',s.reason or '无')]
        for j,(label,value) in enumerate(rows):
            y=64+j*gap
            if j in (0,4,7,9):
                c.create_line(15,y,w-15,y,fill=th.EDGE)
            c.create_text(16,y+gap/2,text=label,font=th.font(12),fill=th.SUB,anchor='w')
            c.create_text(w-16,y+gap/2,text=value,font=th.font(13,True),
                          fill=ink if j==9 else th.INK,anchor='e')
        c.create_text(16,h-13,text='峰值与均方根取连续 OPS 采样' if s.complete else '停稳读数单列，未补画制动路径',
                      anchor='w',font=th.font(12),fill=th.SUB)

    def _plot(self,s,w,h):
        c=self.trend
        left,right=41,w-20
        span=(h-64)/2
        self._charts=[]
        limit=next((v for v in (2,3,5,10,15,25,50) if v>=s.peak),math.ceil(s.peak))
        vmax=100*max(1,math.ceil(max(s.speeds)/100))
        for j,(label,vals,lo,hi,tone) in enumerate((
                ('偏线   mm',s.errors,-limit,limit,th.BLUE),
                ('OPS 地速   mm/s',s.speeds,0,vmax,th.TEAL))):
            base=6+j*span
            top,end=base+39,base+span-16
            c.create_text(16,base+14,text=label,font=th.font(13,True),fill=th.INK,anchor='w')
            if j==0:
                c.create_text(w-18,base+14,text='左正 · 右负',anchor='e',fill=th.SUB,font=th.font(11))
            self._charts.append((top,end,lo,hi,tone,vals))
            for k in range(5):
                x=left+(right-left)*k/4
                c.create_line(x,top,x,end,fill='#edf2f7')
            for v in (lo,(lo+hi)/2,hi):
                y=end-(end-top)*(v-lo)/(hi-lo)
                c.create_line(left,y,right,y,fill='#92a7bb' if v==0 else th.EDGE,dash=() if v==0 else (3,3))
                c.create_text(left-7,y,text=f'{v:g}',anchor='e',font=th.font(11,False,th.MONO),fill=th.SUB)
            xy=[(left+t/s.times[-1]*(right-left),end-(end-top)*(v-lo)/(hi-lo))
                for t,v in zip(s.times,vals)]
            c.create_line(*xy,width=2,fill=tone,tags='measured',joinstyle='round')
        y=h-55
        c.create_text(left,y,text='0 s',anchor='w',fill=th.SUB,font=th.font(11,False,th.MONO))
        c.create_text(right,y,text=f'{s.times[-1]:.2f} s',anchor='e',fill=th.SUB,font=th.font(11,False,th.MONO))
        c.create_line(16,h-39,w-16,h-39,fill=th.EDGE)
        c.create_text(w/2,h-20,text='拖动曲线查看同一时刻的轮速与位置',fill=th.SUB,font=th.font(12))

    def _indicate(self,s,w,h):
        c=self.trend
        c.delete('pointer')
        x=41+s.times[s.index]/s.times[-1]*(w-61)
        for j,(top,end,lo,hi,tone,values) in enumerate(self._charts):
            val=values[s.index]
            y=end-(end-top)*(val-lo)/(hi-lo)
            c.create_line(x,top,x,end,fill='#7b90ac',dash=(3,2),tags='pointer')
            c.create_oval(x-4,y-4,x+4,y+4,outline='white',width=1,fill=tone,tags='pointer')
            c.create_text(w-92 if not j else w-18,top-25,text=f'{val:+.2f}' if not j else f'{val:.1f}',
                          anchor='e',fill=tone,font=th.font(15,True,th.MONO),tags='pointer')

    def choose(self,key):
        p=self.app.track
        if self.app.bridge or self.app.ctrl or self.app.armed or not self.app.offline:
            return
        try:
            data=Segment(key)
        except (OSError,ValueError,KeyError,BadZipFile) as exc:
            self.app.log('离线读取失败 · '+str(exc))
            return
        self.last=key
        p.play(data.points,'实测回放')
        p.review=data
        p.swap=p.body_view=True
        p._paused=p.playback[2]+p._times[-1]
        self.app.log(f'{key}  {data.label}。'+('到距后有停稳记录。' if data.complete else
                     '保护触发前的最后一帧与停后独立读数分开显示。触发读数为 '+data.reason+'。'))

    def toggle(self):
        p=self.app.track
        if p.review is None:
            self.choose(self.last)
        if p.review is None:
            return
        if p.review.index==len(p.review.points)-1:
            p.playback=(*p.playback[:2],time.monotonic())
            p._paused=None
            p._key=None
        else:
            p._pause(None)

    def update(self):
        a=self.app
        p=a.track
        p.update(None,False)
        seg=p.review
        self._panels_update(seg)
        for key,b in self.btns.items():
            th.reconfigure(b,style='Main.TButton' if seg and key==seg.key else 'TButton')
        if seg is None:
            th.reconfigure(self.play,text='赛段')
            th.reconfigure(self.details,text='离线浏览  ·  选择上方赛段查看四轮与 OPS 同步数据')
            th.reconfigure(self.when,text='')
            th.reconfigure(self.outcome,text='')
            a.ops_tab.refresh(None)
            a.ops_label.configure(text='离线浏览 · 当前未选中实车赛段')
            a._redraw()
            return
        end=seg.index==len(seg.points)-1
        row=seg.current
        g=row.guide
        th.reconfigure(self.play,text='重播' if end else '继续' if p._paused is not None else '暂停')
        th.reconfigure(self.when,text=f"{p._times[seg.index]:.2f} / {p._times[-1]:.2f} s")
        label='到距停稳' if end and seg.complete else '最后连续帧' if end else g[1]
        th.reconfigure(self.details,text=f'{seg.key}    {label}      沿线 {g[6]:.2f} mm      本段最大偏线 {g[9]:.2f} mm')
        final='停稳' if seg.complete else '保护中止  ·  停后另读'
        x,y,z=seg.settled
        th.reconfigure(self.outcome,text=f'{final}   {x:.2f} mm   /   偏线 {y:+.2f} mm   /   {z:+.2f}°',
                       foreground=th.TEAL if seg.complete else th.RED)
        a.ops_tab.refresh(None,recorded=row.ops)
        a.ops_label.configure(text='历史反馈   ·   '+('到距后记录至停稳' if seg.complete else
            '触发保护   '+seg.reason+'。图中只显示保护前连续采样。')+'   ·   偏线以行进方向左侧为正')
        th.render(a,'历史记录  /  '+seg.label,'指令峰值',seg.command_peak,'当时实发','仅回放',th.BLUE,(),
                  '四轮转速已按当时轮向换算，单位 RPM',label,'','',record=seg)
