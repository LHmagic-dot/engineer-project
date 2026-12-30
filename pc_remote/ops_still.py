"""Read-only OPS and wheel rest evidence. Neither queries nor controls a device."""
from collections import deque
import math
from heading_assist import angle, feedback
from ops_display import cadence


class GroundWindow:
    def __init__(self, span_ms):
        self.span = span_ms
        self.poses = deque(maxlen=32)

    def clear(self):
        self.poses.clear()

    def add(self, row):
        if self.poses:
            prev = self.poses[-1]
            steps = (row[2]-prev[2]) & 65535
            dt = (row[1]-prev[1]) & 0xffffffff
            same = row[15] == prev[15] and row[17:] == prev[17:]
            if same and not steps and row[1:12] == prev[1:12] and row[16] == prev[16]:
                return
            if (not same or (row[16]-prev[16]) & 0xffffffff != steps
                    or not cadence(steps,dt,True)):
                self.clear()
        self.poses.append(row)
        while len(self.poses)>3 and ((row[1]-self.poses[1][1])&0xffffffff)>=self.span:
            self.poses.popleft()

    def still(self):
        rows = self.poses
        if len(rows)<3 or ((rows[-1][1]-rows[0][1]) & 0xffffffff)<self.span:
            return False
        last = rows[-1]
        return all(math.dist(a[3:5],last[3:5])<=100 and abs(angle(a[6]-last[6]))<=120
                   for a in rows)


class SupplyRest:
    """Accumulate during the locked display. Never queue an unlock while waiting."""
    def __init__(self):
        self.window = GroundWindow(400)
        self.tag = None

    def observe(self, now, bridge):
        sample = feedback(bridge,now) if getattr(bridge,'ops50',False) else None
        if not sample or sample[1][14]!=2:
            self.window.clear()
            self.tag = None
            return
        tag = (bridge.ops_link,sample[0])
        if tag!=self.tag:
            self.window.clear()
            self.tag = tag
        self.window.add(sample[1])

    def issue(self, now, bridge, motors):
        self.observe(now,bridge)
        if not self.window.still():
            return '请保持静止，等待 OPS 连续停稳后再按 Enter'
        if set(motors)!={1,2,3,4}:
            return '等待四轮反馈'
        for mid,m in motors.items():
            # A zero reply must not overwrite a brief movement in the same scan.
            speeds=[(t,u,r) for t,u,r in m.recent_speed if type(r) is int and now-t<=.55]
            if (len(speeds)<4 or speeds[-1][0]-speeds[0][0]<.30
                    or not 0<=now-speeds[-1][0]<.24
                    or any(r or u for _,u,r in speeds)
                    or any(not 0<b[0]-a[0]<.24 for a,b in zip(speeds,speeds[1:]))):
                return f'供电预检前等待 ID{mid} 连续零速'
            a,b=m.position_pair
            if (not a or not b or not 0<b[0]-a[0]<.36
                    or not 0<=now-b[0]<.36 or abs(a[1]-b[1])>48):
                return f'供电预检前等待 ID{mid} 编码器停稳'
        return ''
