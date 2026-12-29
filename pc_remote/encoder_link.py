"""EN1 request/reply guard for the dedicated encoder-only STM32 profile."""
import binascii
import re
import secrets
import threading
import time
from typing import NamedTuple


class Proof(NamedTuple):
    tick: int
    generation: int
    speed: int
    position: int
    healthy: int
    enabled: int
    still: int
    granted: int


class EncoderLink:
    # One in-flight request. Bits 0..3 always correspond to CAN addresses 1..4.
    FORMAT = re.compile(r'EN1,[0-9A-F]{4},[0-9A-F]{8},[0-9A-F]{4},(?:[0-9A-F],){5}[01]')

    def __init__(self):
        self._lock = threading.Lock()
        self._token = secrets.randbits(16)
        self._pending = self._sample = None
        self._version = 0

    def _break(self):
        self._version += 1
        self._pending = self._sample = None

    def request(self):
        with self._lock:
            now = time.monotonic()
            if self._pending is not None:
                if 0 <= now-self._pending < .080:
                    return None
                self._break()
            self._token = (self._token + 1) & 65535
            self._pending = now
            return f'PE{self._token:04X}\r'

    def accept(self, line):
        with self._lock:
            sent, self._pending = self._pending, None
            body, _, crc = line.rpartition(',')
            if (sent is None or not 0 <= time.monotonic()-sent < .080
                    or not self.FORMAT.fullmatch(body)
                    or not body.startswith(f'EN1,{self._token:04X},')
                    or crc != f"{binascii.crc_hqx(body.encode('ascii'),65535):04X}"):
                self._break()
                return
            p = Proof(*(int(s,16) for s in body.split(',')[2:]))
            if p.granted and p.speed & p.position & p.healthy & p.enabled != 15:
                self._break()
                return
            if self._sample is not None:
                at, old = self._sample
                if (not 0 <= sent-at < .230 or not 0 < (p.tick-old.tick)&0xffffffff < 230
                        or old.generation != p.generation or (old.granted and not p.granted)):
                    self._version += 1
            self._sample = (sent,p)

    def observed_still_mask(self, after):
        """Display only. Never issue a query, authorize drive or mutate a lease."""
        with self._lock:
            now = time.monotonic()
            if self._sample is None or (self._pending is not None
                    and not 0 <= now - self._pending < .080):
                return None
            sent, p = self._sample
            if (not after < sent <= now or now - sent >= .230 or not p.granted
                    or p.speed & p.position & p.healthy & p.enabled != 15):
                return None
            return p.still

    def check(self, *, start=False, allow_disabled=False):
        with self._lock:
            now = time.monotonic()
            if self._pending is not None and not 0 <= now-self._pending < .080:
                self._break()
            if self._sample is None or not 0 <= now-self._sample[0] < .230:
                return '等待有效的四轮 EN1 回包', None
            _, p = self._sample
            for mask, text in ((p.speed,'轮速'),(p.position,'位置'),(p.healthy,'驱动状态')):
                if mask != 15:
                    ids = '、'.join(str(i+1) for i in range(4) if not mask & (1<<i))
                    return f'检查 ID {ids} 的{text}反馈', None
            if start and p.still != 15:
                ids = '、'.join(str(i+1) for i in range(4) if not p.still & (1<<i))
                return f'等待 ID {ids} 的零速和编码器停稳确认，请保持松键', None
            if p.enabled != 15:
                if start and allow_disabled:
                    return None, None  # May request enable, cannot bind to drive.
                return '车轮未使能，停稳后按 Enter 请求使能', None
            if not p.granted:
                return '等待主控确认四轮停稳', None
            return None, (self,self._version,p.generation)
