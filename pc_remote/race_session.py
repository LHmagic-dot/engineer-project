"""Held-key race segments. Pure computation and read-only guard queries.

No serial writer. A held key can start only one segment. A release or change
of direction always requests zero, including during approach and braking.
"""
import math

import drive
import ops_guard
from heading_assist import angle, feedback
from line_assist import ZERO
from line_monitor import course, project
from race_line import request_rpm
from wheel_sync import WheelSync


class RaceSession:
    LENGTH_MM = 800.
    CHORD_TIME = .080
    TIME_LIMIT = 9.7

    def __init__(self):
        self.keys = self.pending = frozenset()
        self.blocked = False
        self.note = ''
        self.release = None

    @staticmethod
    def _idle():
        return ZERO.copy(), ZERO.copy()

    def _release(self, now, keys, note):
        self.blocked = bool(keys)
        self.pending = frozenset()
        if self.keys:
            self.keys = frozenset()
            self.release = now
        self.note = note
        return self._idle()

    @staticmethod
    def _coast(now, bridge, heading):
        sample = feedback(bridge, now)
        if not sample or sample[0] != heading.segment:
            raise ValueError('制动中定位失效')
        a = sample[1]
        s, e = project(heading.origin,heading.vector,a)
        if (abs(angle(a[6]-heading.ref)) >= 3000 or abs(e) >= 32
                or math.hypot(s,e) >= 930 or s < -3):
            raise ValueError('制动超出赛段范围')

    def step(self, now, keys, cfg, bridge, motors, planner, sync, heading, stopped):
        keys = frozenset(keys)
        if self.release is not None:
            self._coast(now,bridge,heading)
            self.blocked = bool(keys)
            if not stopped or now-self.release < .5:
                if now-self.release >= 2.1:
                    raise ValueError('制动后四轮未确认停稳')
                return self._idle()
            self.release = None
            heading.reset()
            sync.reset()
            planner.reset(now)
        if self.blocked or not keys:
            return self._release(now,keys,'请松开全部方向键' if keys else '松键制动' if self.keys else '')
        if self.keys and keys!=self.keys:
            return self._release(now,keys,'变向请先松键停稳')
        if not course(keys):
            return self._release(now,keys,'赛速仅限平移，请松键')
        if not self.keys:
            # Reject, never queue, a press during coast or a stale standstill.
            if not stopped or ops_guard.startup(bridge)[0]:
                return self._release(now,keys,'等待停稳与零偏更新后重新按键')
            if self.pending != keys:
                if self.pending and not self.pending < keys:
                    return self._release(now,keys,'组合键已变，请松键重按')
                self.since,self.pending = now,keys
                self.note = '确认平移方向'
                return self._idle()
            if not 0 <= now-self.since < .18:
                return self._release(now,keys,'按键间隔过长，请松键')
            if now-self.since < self.CHORD_TIME:
                return self._idle()
            heading.reset()
            sync.reset()
            planner.reset(now)
            self.keys,self.pending = keys,frozenset()
            self.start = now
            self.note = ''
            batch = WheelSync.coherent(motors,now)
            if not batch:
                raise ValueError('起步缺少同步编码器')
            self.origin = {w:x for w,(_,x) in batch.items()}
        if not 0 <= now-self.start < self.TIME_LIMIT:
            raise ValueError('赛段超时')
        peak = request_rpm(keys)
        goal = drive.wheel_speeds(*drive.axes_from_actions(keys),peak,cfg)
        planned = planner.update(goal,now)
        output = heading.translate(now,keys,cfg,goal,planned,bridge,motors,sync,stopped,
                                   distance=self.LENGTH_MM)
        if heading.reason or sync.fault:
            raise ValueError(heading.reason or sync.fault)
        if abs(heading.cross_mm)>=26 or abs(heading.error)>=2.45 or heading.along < -2.:
            raise ValueError('偏线或航向超出赛段范围')
        if heading.velocity>=385 or math.hypot(heading.along,heading.cross_mm)>=850:
            raise ValueError('地面速度或赛段行程异常')
        moved = max(abs(motors[drive.WHEEL_ID[w]].position-x) for w,x in self.origin.items())
        if moved >= (300000 if keys <= {'forward','back'} else 525000):
            raise ValueError('轮端行程达到保护上限')
        if moved >= 3300 and math.hypot(heading.along,heading.cross_mm)<1.3:
            raise ValueError('轮转与地面推进不符')
        if heading.finished:
            return self._release(now,keys,'到距制动，松键后才可再次起步')
        if any(abs(v)>peak or (v and goal[w]*v<=0 and not
               (len(keys)==2 and not goal[w] and abs(v)<=19 and heading.along>=12))
               for w,v in output.items()):
            raise ValueError('轮组方向或限幅异常')
        return goal,output
