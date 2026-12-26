"""OPS telemetry on the existing bridge. Legacy OP1 is display-only."""
import binascii
import secrets
import threading
import time


class OpsLink:
    """One outstanding query. A missed/invalid response breaks continuity."""
    def __init__(self):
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
        return (step <= 2 and (a[16] - prev[16]) & 0xffffffff == step
                and 65 * step <= delta <= 135 * step)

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
    sample=(bridge.ops_link.read()[1] if getattr(bridge,'ops_v2',False)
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
    mode = 'OPS' if getattr(bridge,'ops_v2',False) else 'OPS 只读'
    msg=(f'{mode}  待标定 X {a[3]/100:+.2f}   Y {a[4]/100:+.2f} mm     '
         f'原始 {a[5]/1000:+.3f}°    补偿 {corrected}     {state}     '
         f'{age:.0f} ms    段 {a[15]}    断序 {a[17]}   CRC {a[18]}   拒收 {a[19]}')
    return msg,'#00695C' if a[13] and age<230 else '#975515'
