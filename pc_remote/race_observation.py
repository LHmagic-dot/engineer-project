"""Read-only compact K/L telemetry on the OPS50 bridge, for chassis-only runs."""
import binascii
import re
import secrets
import threading
import time


WHEEL_TRIP_RPM = 85


def decode(line, token):
    body, _, crc = line.rpartition(',')
    if (not body.isascii() or not body.startswith(f'UO,{token:04X},')
            or crc != f'{binascii.crc_hqx(body.encode("ascii"),65535):04X}'):
        return None
    fields = body.split(',')[2:]
    if len(fields)!=20 or any(not re.fullmatch(r'-?[0-9]{1,10}',s) for s in fields):
        return None
    d=dict(zip(('tick unsafe sv pv moving s0 st0 pn0 pm0 pt0 s1 st1 pn1 pm1 pt1 '
                'ys yv yp yvel yrx').split(),map(int,fields)))
    for k,x in d.items():
        if k in ('unsafe','pn0','pn1','yv'):
            valid=x in (0,1)
        elif k in ('sv','pv'):
            valid=0<=x<=3
        elif k in ('yp','yvel'):
            valid=-2147483648<=x<=2147483647
        elif k in ('s0','s1'):
            valid=-32768<=x<=32767
        else:
            valid=0<=x<=4294967295
        if not valid:
            return None
    return d


def positions(d):
    return tuple(d['pm'+k]*(-1 if d['pn'+k] else 1) for k in '01')


def sample_age_issue(d, host_delay):
    """Use the request time as a conservative upper bound on transport delay."""
    if not 0 <= host_delay < .160:
        return '机构观察中断'
    keys=('st0','pt0','st1','pt1')+(('yrx',) if d['yv'] else ())
    for key in keys:
        if ((d['tick']-d[key]) & 0xffffffff)+host_delay*1000 >= 380:
            return '回转反馈延迟' if key=='yrx' else '升降或伸缩反馈延迟'
    return None


def issue(d,reference=None):
    if d['unsafe']:
        return '机构忙或有故障'
    if d['sv']!=3 or d['pv']!=3:
        return '升降或伸缩反馈延迟'
    age_issue=sample_age_issue(d,0.)
    if age_issue:
        return age_issue
    for i,label in (('0','升降 ID5'),('1','伸缩 ID6')):
        if d['s'+i]:
            return f"{label} 非零速度 {d['s'+i]/10:+.1f} RPM"
    if reference and d['moving']!=reference['moving']:
        return '两次回读间出现过升降或伸缩速度'
    if d['yv']:
        if abs(d['yvel'])>3:
            return '回转反馈异常'
    elif d['ys'] or d['yrx'] or d['yvel']:
        return '回转状态异常'
    if reference:
        if positions(d)!=positions(reference):
            return '升降或伸缩位置变化'
        if d['yv']!=reference['yv'] or d['ys']!=reference['ys'] or abs(d['yp']-reference['yp'])>3:
            return '回转状态变化'
    return None


class AxisWatch:
    """One outstanding read, monotone times and latched failure after binding."""
    def __init__(self,*,done_at=None,observe_done=False):
        # A supervised session can pin the already disabled DM_DONE position
        # and the steppers' cumulative nonzero sample count. The keyboard
        # may enter this path after Enter plus a matched idle supply reply.
        self.observe_done=bool(observe_done or done_at is not None)
        self.done_at=done_at
        self.lock=threading.Lock()
        self.token=secrets.randbits(16)
        self.sent=self.latest=self.reference=self.fault=None
        self._initial_count=self._first_event=None
        self._still_positions={}

    def _check_sample(self,d):
        why=issue(d,self.reference)
        if why:
            return why
        if not self.observe_done:
            if d['ys'] or d['yv'] or d['yrx'] or d['yp'] or d['yvel']:
                return '回转未保持初始空闲状态'
            return None
        if self.done_at is None:
            self.done_at=(d['yp'],d['moving'])
        if (d['ys']!=9 or d['yv']!=1 or abs(d['yvel'])>1
                or (d['yp'],d['moving'])!=self.done_at or d['pm0'] or d['pm1']):
            return '已停机的机构读数发生变化'

    def _latch(self,why,*,axes=None,wheel=None):
        # Called while holding self.lock. Later zero readings may be useful
        # for diagnostics, but cannot replace the original event or rearm.
        if not why or self.fault:
            return
        self.fault=why
        delta=None
        if axes is not None and self._initial_count is not None:
            delta=(axes['moving']-self._initial_count)&0xffffffff
        self._first_event=dict(reason=why,received_at=time.monotonic(),
                               axes=dict(axes) if axes is not None else None,
                               counter_delta=delta,wheel=wheel)

    def first_event(self):
        with self.lock:
            if self._first_event is not None:
                event=self._first_event.copy()
                if event['axes'] is not None:
                    event['axes']=event['axes'].copy()
                return event

    def _preflight_issue(self,d):
        # The first cold sweeps legitimately lack some channels. Wait for
        # completion before binding, but do not forget a transient during
        # the warm-up delay. Old cached replies cannot establish readiness.
        if d['unsafe']:
            return '机构忙或有故障'
        if d['ys'] or d['yv'] or d['yrx'] or d['yp'] or d['yvel']:
            return '回转未保持初始空闲状态'
        for i,label in (('0','升降 ID5'),('1','伸缩 ID6')):
            if d['sv']&(1<<int(i)) and d['s'+i] and ((d['tick']-d['st'+i])&0xffffffff)<380:
                return f"{label} 非零速度 {d['s'+i]/10:+.1f} RPM"
            # A fresh signed position can change and return before the next Tk
            # scan. Keep the first live magnitude even during a partial sweep.
            if d['pv']&(1<<int(i)) and ((d['tick']-d['pt'+i])&0xffffffff)<380:
                actual=positions(d)[int(i)]
                if self._still_positions.setdefault(i,actual)!=actual:
                    return f"{label} 准备期间位置变化"
        if d['moving']!=self._initial_count:
            return '准备期间出现过升降或伸缩速度'

    def _reject(self,why,*,wheel=None):
        self._latch(why,wheel=wheel)
        self.latest=None
        self.sent=None

    def wheel_speed(self, motor_id, rpm):
        # Catch a transient 0x35 response even if the next GUI frame is late.
        if abs(rpm) > WHEEL_TRIP_RPM:
            with self.lock:
                self._reject(f'ID{motor_id} 轮速 {rpm} RPM 超限',wheel=(motor_id,rpm))

    def request(self):
        with self.lock:
            now=time.monotonic()
            if self.sent is not None:
                if 0<=now-self.sent<.085:
                    return
                self._reject('机构观察请求超时')
            self.sent=now
            self.token=(self.token+1)&65535
            return f'UO?{self.token:04X}\r'

    def accept(self,line):
        with self.lock:
            now=time.monotonic()
            d=decode(line,self.token)
            if not d or self.sent is None or not 0<=now-self.sent<.085:
                self._reject('机构观察回包无效')
                return
            if self.latest and not 0<((d['tick']-self.latest[1]['tick'])&0xffffffff)<160:
                self._reject('机构观察时间不连续')
                return
            self.latest=(self.sent,d)
            self.sent=None
            if self._initial_count is None:
                self._initial_count=d['moving']
            if not self.fault:
                if self.reference or self.observe_done:
                    why=self._check_sample(d) or sample_age_issue(d,now-self.latest[0])
                else:
                    why=self._preflight_issue(d)
                self._latch(why,axes=d)

    def read(self):
        with self.lock:
            if self.latest and not 0<=time.monotonic()-self.latest[0]<.160:
                self._reject('机构观察中断')
            return self.latest

    def bind(self):
        with self.lock:
            if self.fault or self.reference is not None:
                return self.fault or '重复机构观察绑定'
            if not self.latest or not 0<=time.monotonic()-self.latest[0]<.120:
                return '等待机构观察'
            d=self.latest[1]
            why=self._check_sample(d) or sample_age_issue(d,time.monotonic()-self.latest[0])
            if not why:
                self.reference=d
            else:
                self._latch(why,axes=d)
            return why

    def check(self):
        with self.lock:
            now=time.monotonic()
            if not self.reference:
                return '未绑定机构观察'
            if not self.latest or not 0<=now-self.latest[0]<.160 or (
                    self.sent is not None and not 0<=now-self.sent<.085):
                self._reject('机构观察超时')
            elif not self.fault:
                stamp,d=self.latest
                self._latch(sample_age_issue(d,now-stamp),axes=d)
            return self.fault
