"""Offline two-point calibration and preview. No transport, output or homing."""
from dataclasses import dataclass
import math
from extension_prepare import fields

def require_numbers(*values):
    if not all(type(x) in (int,float) and math.isfinite(x) for x in values):
        raise ValueError("需要有限的数值")

@dataclass(frozen=True)
class LinearAxis:
    """Two measured points from the same homed reference. Counts are signed 0.1°."""
    c0: int
    mm0: float
    c1: int
    mm1: float

    def __post_init__(self):
        require_numbers(self.c0,self.mm0,self.c1,self.mm1)
        if type(self.c0)!=int or type(self.c1)!=int or self.c0==self.c1 or self.mm0==self.mm1:
            raise ValueError("标定点必须有不同的整数读数和实测位移")

    def counts(self, mm):
        require_numbers(mm)
        if not min(self.mm0,self.mm1)<=mm<=max(self.mm0,self.mm1):
            raise ValueError("目标超出已测区间")
        return round(self.c0+(mm-self.mm0)*(self.c1-self.c0)/(self.mm1-self.mm0))

@dataclass(frozen=True)
class ArmFrame:
    lift: LinearAxis
    extension: LinearAxis
    yaw_zero_rad: float
    yaw_min_deg: float
    yaw_max_deg: float

    def __post_init__(self):
        require_numbers(self.yaw_zero_rad,self.yaw_min_deg,self.yaw_max_deg)
        if not (isinstance(self.lift,LinearAxis) and isinstance(self.extension,LinearAxis)
                and self.yaw_min_deg<self.yaw_max_deg):
            raise ValueError("需要两轴标定和有效的回转区间")

    def preview(self, yaw_deg, height_mm, extension_mm):
        require_numbers(yaw_deg)
        if not self.yaw_min_deg<=yaw_deg<=self.yaw_max_deg:
            raise ValueError("回转角超出已测区间")
        return (self.yaw_zero_rad+math.radians(yaw_deg),
                self.lift.counts(height_mm),self.extension.counts(extension_mm))

def stopped_sample(first,second):
    """Read a pair of UT snapshots from the same connection, ~300 ms apart."""
    samples=[]
    try:
        for line in (first,second):
            d=fields(line,'UT')
            if (not d or any(int(d[k]) for k in ('pf','cf','yf','stop','s0','s1'))
                    or d['sv']!='03' or d['pv']!='03' or d['ys']!='9'
                    or d['yv']!='1' or abs(int(d['yvel']))>=10):
                raise ValueError
            stamps=[int(d[k]) for k in ('st0','st1','pt0','pt1','yrx')]
            counts=[]
            for i in '01':
                sign=int(d['pn'+i])
                magnitude=int(d['pm'+i])
                if sign not in (0,1) or not 0<=magnitude<=0xffffffff:raise ValueError
                counts.append(-magnitude if sign else magnitude)
            samples.append((stamps,(int(d['yp']),*counts)))
        (t0,p0),(t1,p1)=samples
        if not all(0<((y-x)&0xffffffff)<800 for x,y in zip(t0,t1)):raise ValueError
        if any(abs(x-y)>2 for x,y in zip(p0,p1)):raise ValueError
        return (p1[0]/1000,p1[1],p1[2])
    except (ValueError,KeyError,TypeError) as exc:
        raise ValueError("两次反馈未更新或机构未停稳") from exc
