"""Distance-aware OPS translation for the 75 mm competition chassis.

Pure computation. The caller owns authorization, input expiry and stop.
No timing loop, command writer, automatic restart or mechanism output.
Wheel units below refer to chassis coordinates, before electrical reversal.
"""
from collections import deque
import math

import drive
from heading_assist import calibrated
from line_assist import LineAssist, ZERO, clamp, dead
from line_monitor import course
from race_observation import WHEEL_TRIP_RPM
from traction_control import MM_PER_RPM_S, TractionLimit
from wheel_sync import WheelSync, COUNTS_PER_RPM_S

MM_PER_COUNT = MM_PER_RPM_S / COUNTS_PER_RPM_S
LIMIT = 80
# ID2 reported 88 RPM on an 80 RPM diagonal. Keep the independent trip
# unchanged and reserve command headroom on both diagonal wheel pairs.
DIAGONAL_LIMIT = 72
# ZD01 read 86 RPM on ID3 at a lateral command of 80. Keep the trip at 85.
STRAFE_LIMIT = 72


def request_rpm(active):
    if len(active)==2:
        return DIAGONAL_LIMIT
    return STRAFE_LIMIT if active in ({'left'}, {'right'}) else LIMIT


def valid(cfg, active, requested):
    if not (course(active) and calibrated(cfg) and not cfg.strafe_a_pct
            and not cfg.strafe_d_pct and cfg.strafe_rpm >= LIMIT):
        return False
    peak = request_rpm(active)
    ref = drive.wheel_speeds(*drive.axes_from_actions(active), peak, cfg)
    return max(map(abs,ref.values())) == peak and requested == ref


def approach(prev, target, step):
    return prev + clamp(target-prev,step)


class RaceLine(LineAssist):
    """80 RPM test profile. Fixed travel is only for a supervised segment.

    The keyboard validation preset also requires a continuously held key.
    Its caller must request zero on release, even during a planned ramp.
    """
    def reset(self):
        super().reset()
        self.last_call = None
        self.distance = None
        self.finished = self.braking = False
        self.velocity = self.v_inst = self.travel_pred = 0.
        self.limit = self.grip = self.side_rate = 0.
        self.axial_bias = 0.
        self.pairs = deque(maxlen=6)
        self.motion_window = deque(maxlen=14)
        self.lease_keys = None
        self.disagreement = 0
        self.settle_scale = 1.
        self.settle_history = deque(maxlen=4)
        self.adapted_braking = False
        self.race_active = False
        self.traction = TractionLimit()
        self.last_issue = -math.inf
        self.held_base = self.held_out = None

    def telemetry(self):
        d = super().telemetry()
        if self.race_active:
            d.update(race=True, ground_mm_s=round(self.velocity,1),
                     rate_limit=round(self.limit,2), predicted_mm=round(self.travel_pred,2),
                     grip=round(self.grip,4), axial_bias=round(self.axial_bias,5), braking=self.braking, done=self.finished,
                     settle_scale=round(self.settle_scale,4), adapted_braking=self.adapted_braking,
                     traction_ratio=self.traction.ratio, traction_cap=self.traction.cap,
                     traction_events=self.traction.interventions)
        return d

    def observe(self,batch,progress,step):
        """Compare coincident wheel and ground increments, ignoring UART skew."""
        if not self.race_active:
            return super().observe(batch,progress,step)
        stamp=min(t for t,_ in batch.values())
        # Use actual signed encoder deltas, never the virtual sync deficit.
        mean=sum(progress.values())*MM_PER_COUNT/len(progress)
        p=(progress.get('RF',0)+progress.get('LR',0))*.5*MM_PER_COUNT
        q=(progress.get('LF',0)+progress.get('RR',0))*.5*MM_PER_COUNT
        old=next((r for r in reversed(self.pairs) if stamp-r[0]>=.34),None)
        self.pairs.append((stamp,mean,self.along,self.cross_mm,p,q))
        if old is None:
            return
        elapsed=stamp-old[0]
        ds,dc=self.along-old[2],self.cross_mm-old[3]
        implied=(mean-old[1])*(.70710678 if len(progress)==2 else 1.)
        if elapsed>.68:
            self.settle_history.clear()
            self.settle_scale=1.
            self.grip=self.axial_bias=0.
            return
        blocked=implied>20 and ds<max(3.,implied*.20)
        # A diagonal uses just one pair. If the short OPS/speed window has
        # already limited it and two longer encoder windows still show poor
        # progress, do not spend the entire segment spinning at the cap.
        if (len(progress)==2 and not self.braking and self.traction.cap is not None
                and implied>20 and ds<implied*TractionLimit.DIAGONAL_TRIGGER):
            blocked=True
        self.disagreement=self.disagreement+1 if blocked else 0
        if self.disagreement>=2 or (implied>50 and ds<2.):
            self.line_fault='轮转与地面推进不符'
            return
        if self._axial():
            # Both signed motor pairs have already been projected in the
            # direction of travel. Their ground distances are ds+dc and
            # ds-dc, including in reverse. Only learn in a coherent cruise
            # or acceleration window. Freeze during braking and scale the
            # correction down with rate. Never carry it into another run.
            if not self.braking:
                dp,dq=p-old[4],q-old[5]
                if (elapsed<=.60 and min(dp,dq)>=32 and ds>=30
                        and abs(self.error)<1. and abs(dc)<.12*ds):
                    a,b=(ds+dc)/dp,(ds-dc)/dq
                    if .65<min(a,b) and max(a,b)<1.30:
                        observed=clamp((a-b)/max(a,b),.075)
                        self.axial_bias+=.46*(observed-self.axial_bias)
                        return
                self.axial_bias*=.5
            return
        # For either strafe direction, the RF/LR pair produces ds-dn and
        # the LF/RR pair produces ds+dn. Their ratio changes with contact.
        # Use it only as a bounded feedforward while both are observable.
        if self.unit[0]:
            return
        dp,dq=p-old[4],q-old[5]
        self._observe_settling(elapsed,ds,dc,dp,dq)
        if self.braking:
            return
        if min(dp,dq)>=12 and ds>=8 and abs(self.error)<1.8:
            a,b=(ds-dc)/dp,(ds+dc)/dq
            if .3<max(a,b)<1.65 and min(a,b)>-.25:
                self.grip += .52*(clamp((b-a)/max(a,b),.85)-self.grip)
                return
        self.grip*=.70

    def _axial(self):
        return bool(self.unit and self.unit[0] and not self.unit[1]
                    and self.distance is not None and self.distance>=600.)

    def _remember(self,now,base,output):
        # Apply the same bound to wheels returning from a trim. Record the
        # effective differential, not an earlier unbounded intermediate value.
        if (self.race_active and self.unit and not self.braking
                and (self._axial() or not self.unit[0])):
            prior=self.held_out or ZERO
            # Lateral recovery needs both pairs to respond. Clamp only
            # increases after the yaw, cross-track and encoder reductions.
            step=2 if self._axial() else 4
            output={w:clamp(v,abs(prior[w])+step) for w,v in output.items()}
        return super()._remember(now,base,output)

    def _observe_settling(self,elapsed,ds,dc,dp,dq):
        """Estimate lateral mm per peak wheel RPM from coherent half-second windows.

        No change in cruise or initial braking. Require four consistent
        overlapping windows, each ending on a new four-wheel sweep. Only
        at or below 60 RPM allow a 26% scale change, retaining 0.15 recovery
        margin over the observed ratio. Never increase the braking limit.
        """
        wheel=max(dp,dq)
        good=(elapsed<=.60 and abs(self.cross_mm)<5. and abs(dc)<4.
              and abs(self.error)<1.8 and min(dp,dq)>0.)
        stable=good and wheel>13. and .32*wheel<ds<.72*wheel
        if stable:
            weak=(ds-dc)/dp if self.grip>0 else (ds+dc)/dq
            self.settle_history.append(weak)
        else:
            self.settle_history.clear()
        if (self.braking and self.limit<=60. and abs(self.grip)>.20
                and len(self.settle_history)==4
                and max(self.settle_history)-min(self.settle_history)<.11):
            self.adapted_braking=True
            self.settle_scale=max(.74,min(1.,ds/wheel+.15))
        elif not (good and 3.<=wheel<14. and .28*wheel<ds<.78*wheel):
            self.settle_scale=1.

    def _spinning(self, motors, requested, cfg):
        """Catch lost ground travel between 5 Hz position bursts.

        Require at least three fresh poses, two distinct measured speed reads
        on every driven wheel and sustained rotation in the commanded direction.
        Slow final settling is outside this test. Encoder checks remain active.
        """
        targets = drive.motor_targets(requested,cfg)
        primary = [(motors[i],1 if v>0 else -1) for i,v in targets.items() if v]
        speed = min(m.rpm * direction for m,direction in primary)
        if speed < 20:
            self.motion_window.clear()
            return False
        tick = self.previous[1]
        times = tuple(m.speed_at for m,_ in primary)
        self.motion_window.append((tick, self.along, speed, times))
        if len(self.motion_window)<3:
            return False
        window = self.motion_window
        while len(window)>3 and ((tick-window[1][0]) & 0xffffffff) >= 140:
            window.popleft()
        start, along, _, stamps = window[0]
        span = (tick-start) & 0xffffffff
        if not 140<=span<=310 or any(a<=b for a,b in zip(times,stamps)):
            return False
        k = MM_PER_RPM_S * (math.sqrt(.5) if len(primary)==2 else 1.)
        implied = min(row[2] for row in window) * k * span * .001
        return implied>=9. and self.along-along < max(.85,implied*.08)

    AXIAL_FEED = .80

    def _response(self, lateral, diag):
        """Error, normal speed, diagonal gate and quiet band in mm and mm/s."""
        return dead(self.cross_mm,.65), self.side_rate if lateral else self.cross_rate, 1.2, .7

    def _advance_race(self, dt, rate):
        f,l=self.unit
        lateral=not f
        diag=bool(f and l)
        # Cross-track is measured in mm. Account for the limited time available
        # to recover before turn-in. The rate term uses only fresh pose deltas.
        err,normal_rate,diag_gate,quiet_gate=self._response(lateral,diag)
        response=2./MM_PER_RPM_S if not diag else math.sqrt(2.)/MM_PER_RPM_S
        # Strafe traction can change within one 200 ms wheel sweep. The
        # short OPS derivative handles the onset. Update feedforward only
        # from paired encoder sweeps, never extrapolate a missing sweep.
        kd,kp,ki = (.60,3.6,1.25) if lateral else (.24,2.75,.95)
        correction=(kp*err+kd*clamp(normal_rate,125))*response
        feed=self._pair_feed(rate,err,normal_rate) if lateral else 0.
        if self._axial() and abs(self.error)<1.:
            feed=self.AXIAL_FEED*self.axial_bias*rate
            if feed*err<0 and abs(err)>1.:
                feed=0.
        cap=max(0,min(rate-2,int(rate*(.66 if lateral else .24))))
        raw=correction+feed+self.integral
        if self.braking:
            self.integral *= max(0.,1-dt/350.)
        elif err*raw<=0 or abs(raw)<cap:
            self.integral+=ki*response*clamp(err,15)*dt/1000.
        if err*self.integral<0:
            self.integral*=max(0.,1-dt/400.)
        self.integral=clamp(self.integral,cap*.46)
        if diag and (self.along<12 or abs(self.cross_mm)<diag_gate):
            raw=0.
        if abs(self.cross_mm)<quiet_gate and abs(normal_rate)<2.5:
            raw=feed+self.integral if not diag else 0.
        # A wheel pair may recover faster than the overlapping position
        # windows. Once OPS has crossed the line and is rapidly departing
        # against the learned sign, retire stale trim before it drives drift.
        if lateral and self._departing(normal_rate):
            raw=correction+self.integral
            if self.cross_trim*self.grip>0:
                self.cross_trim=round(self.cross_trim*.25)
        step=max(1,min(9,round((.15 if lateral else .067)*dt)))
        self.cross_trim=round(approach(self.cross_trim,clamp(raw,cap),step))
        yaw=4.8*dead(self.error,.12)-.52*clamp(self.rate,10)
        if abs(self.error)<.14 or self.error*yaw<=0:
            yaw=0.
        self.trim=round(approach(self.trim,clamp(yaw,min(9,rate//6)),max(1,round(dt*.023))))

    def _departing(self,normal_rate):
        return (self.grip*normal_rate<0 and abs(normal_rate)>45.
                and self.cross_mm*self.grip<0 and abs(self.cross_mm)>2.)

    def _recovering(self,feed,normal_rate):
        """Retire old pair imbalance before a fast crossing in lateral cruise.

        Four coherent encoder windows must first show a sustained asymmetry.
        Project the OPS normal velocity just one 100 ms interval. This test
        may only remove feedforward, never change a goal or a travel limit.
        """
        history=self.settle_history
        return (not self.braking and self.limit>=60. and self.along>100.
                and abs(self.grip)>.32 and self.cross_trim*feed>0
                and feed*normal_rate<0 and abs(normal_rate)>36.
                and len(history)==4 and max(history)-min(history)<.12
                and (self.cross_mm+.10*normal_rate)*math.copysign(1.,feed)<-.60)

    def _pair_feed(self,rate,err,normal_rate):
        feed=self.grip*.89*rate
        # A wheel pair may regain contact within the final approach. Do
        # not continue the earlier asymmetry against measured OPS recovery.
        if self.adapted_braking and ((err*feed<0 and abs(err)>1)
                                     or (normal_rate*feed<0 and abs(normal_rate)>11)):
            return 0.
        if self._recovering(feed,normal_rate):
            # Remove the old differential completely only after a confirmed
            # crossing. _remember still limits each actual wheel's recovery.
            self.cross_trim=0 if self._departing(normal_rate) else round(self.cross_trim*.25)
            return 0.
        # Before the first complete encoder windows, act only on a measured
        # departure. A decreasing error must immediately remove this term.
        if (self.along<70 and abs(self.cross_mm)>1.5 and abs(self.side_rate)>2
                and self.cross_mm*self.side_rate>0 and feed*self.cross_mm>=0):
            feed=math.copysign(max(abs(feed),.20*rate),self.cross_mm)
        return feed

    def _finish_lead(self):
        if self._axial() and self.braking and self.limit<=16:
            return .090
        return .120 if self.adapted_braking and self.limit<=16 else .060

    def _brake_floor(self):
        if (self._axial() and self.limit<=16 and abs(self.cross_mm)<3.
                and abs(self.error)<1. and 0.<self.velocity<46.):
            return 6.
        # Only inside the subtractive bound min(previous, ...). If the
        # profile is already slower, no change may make it speed up again.
        if (not self.unit[0] and self.settle_scale<.9 and abs(self.cross_mm)<3.
                and abs(self.error)<1.8 and 0.<self.velocity<50.):
            return 12.
        return 4.

    def _minimum_mix(self):
        return 4 if self.adapted_braking else 6

    def _speed_scale(self,diagonal):
        base=MM_PER_RPM_S*(math.sqrt(.5) if diagonal else 1.)
        if (self.braking and not self.unit[0] and self.limit<=60.
                and abs(self.cross_mm)<5. and abs(self.error)<1.8):
            # Restore the nominal stopping envelope continuously by 14 RPM.
            return base*max(self.settle_scale,min(1.,1.-(self.limit-14.)*.025))
        return base

    def _motion(self,now,elapsed,age,dt,prior_s):
        f,l=self.unit
        diagonal=bool(f and l)
        scale=self._speed_scale(diagonal)
        if dt:
            self.v_inst=(self.along-prior_s)*1000./dt
            self.velocity+=dt/(85.+dt)*(self.v_inst-self.velocity)
        # Bound extrapolation by the last pose and a short, measured delay.
        # Never use integration in place of missing OPS/encoder authority.
        v=max(0.,.65*self.v_inst+.35*self.velocity)
        self.travel_pred=self.along+min(.145,age)*min(380.,v)
        cruise = DIAGONAL_LIMIT if diagonal else STRAFE_LIMIT if not f else LIMIT
        limit=float(cruise)
        if self.distance is not None:
            left=self.distance-self.travel_pred
            # v*tau + v^2/(2*a) <= remaining. The ramp is not restarted if
            # a late packet, recoil or noise increases the remaining estimate.
            # Emm acc=10 is nominally 12.3 ms per RPM. Frequent F6 updates
            # and driver load leave less braking authority. Reserve margin.
            decel=scale*(38. if self._axial() else 41.)
            delay=.17
            if left<=max(.85,v*self._finish_lead()) or self.along>=self.distance:
                self.finished=True
                self.phase='到距制动'
                return 0
            # Join two braking arcs continuously. Taper the last 32 RPM
            # to avoid a second acceleration step as the chassis settles.
            knee=32.*scale
            slow=scale*26.
            leading=.5*knee*knee*(1./slow-1./decel)
            if left<=delay*knee+knee*knee/(2*slow):
                bound=(math.sqrt((slow*delay)**2+2*slow*left)-slow*delay)/scale
            else:
                bound=(math.sqrt((decel*delay)**2+2*decel*(left-leading))-decel*delay)/scale
            if bound<self.limit:
                self.braking=True
            if self.braking:
                limit=min(self.limit,max(self._brake_floor(),bound))
        accel=54.
        decel_rate=(41. if self._axial() else 44.) if self.limit>=32. else 29.
        self.limit=approach(self.limit,limit,elapsed*(decel_rate if self.braking else accel))
        self.phase='进站制动' if self.braking else '巡航' if self.limit>=cruise-.5 else '加速'
        return round(self.limit)

    def translate(self,now,active,cfg,requested,planned,bridge,motors,sync,stopped,*,distance=None):
        if self.line_fault or self.finished:
            return ZERO.copy()
        self.engaged=self.race_active=True
        if (not getattr(bridge,'ops50',False) or not getattr(bridge,'encoder_v1',False)
                or not valid(cfg,active,requested)):
            return self._fault('赛速轮组配置不符')
        if (set(motors)!={1,2,3,4} or any(m.speed_at is None or m.rpm is None or
                not 0<=now-m.speed_at<.24 for m in motors.values())):
            return self._fault('轮速反馈延迟')
        if any(abs(m.rpm)>WHEEL_TRIP_RPM for m in motors.values()):
            return self._fault('轮速异常')
        if (set(planned)!=set(requested) or
                any(type(x)!=int or abs(x)>abs(requested[w]) or x*requested[w]<0
                    for w,x in planned.items())):
            return self._fault('赛速整形方向不符')
        if self.lease_keys is None:
            if not stopped or any(m.rpm or m.target_rpm for m in motors.values()):
                return self._fault('赛速须从停稳起步')
            if distance is not None and not 100<=distance<=2200:
                return self._fault('赛段距离无效')
            self.lease_keys=frozenset(active)
            self.distance=distance
            self.last_call=now
        if active!=self.lease_keys or distance!=self.distance:
            return self._fault('变向请松键停稳')
        elapsed=now-self.last_call
        if not 0<=elapsed<.085:
            return self._fault('控制周期异常')
        self.last_call=now
        prior_s,prior_n=self.along,self.cross_mm
        dt=self._read(now,course(active),bridge,max_mm_ms=.43)
        if self.line_fault:
            return ZERO.copy()
        if dt:
            if self._spinning(motors,requested,cfg):
                return self._fault('轮转与地面推进不符')
            self.side_rate=(40.*self.side_rate+1000.*(self.cross_mm-prior_n))/(40.+dt)
        if self.along< -3 or abs(self.cross_mm)>36 or abs(self.error)>=3:
            return self._fault('偏离赛段')
        if dt and abs(self.along-prior_s) > .39*dt+1.5:
            return self._fault('地面速度过大')
        if not WheelSync.coherent(motors,now):
            return self._fault('编码器不同步')
        if not sync.tracking and (sync.samples or sync.fault):
            return self._fault('编码器不同步')
        # Never pair the last position with the timestamp of a newer RX frame.
        peak=self._motion(now,elapsed,self.pose_age,dt,prior_s)
        if self.finished:
            return ZERO.copy()
        return self._apply_translation(now,active,cfg,requested,planned,motors,sync,stopped,dt,peak)

    def _allow_hold(self, dt):
        return True

    def _apply_translation(self,now,active,cfg,requested,planned,motors,sync,stopped,dt,peak):
        self.traction.update(tick=self.previous[1],dt=dt,s=self.along,e=self.cross_mm,
                             unit=self.unit,motors=motors,requested=requested,cfg=cfg,
                             peak=peak,braking=self.braking)
        if self.traction.cap is not None and not self.braking:
            self.phase='限制空转'
        peak=self.traction.bound(peak)
        # The existing planner/launch and the distance profile are both upper
        # bounds. Neither can reverse a wheel or amplify another correction.
        shaped={w:clamp(v,peak) for w,v in planned.items()}
        # Avoid accumulating several acceleration steps into a single UART
        # update. Bound only increases. Stops, caps and reductions always win.
        launching=self._axial() and self.phase=='加速'
        if launching:
            for w,v in shaped.items():
                shaped[w]=clamp(v,abs((self.held_base or ZERO)[w])+2)
        base=sync.apply(now,active,cfg,requested,shaped,motors,stopped,path=self,rolling=self.rolling)
        if sync.fault or self.line_fault or not sync.tracking:
            return self._fault(self.line_fault or sync.fault or '编码器不同步')
        self.tracking=True
        rate=min(abs(shaped[w]) for w,v in requested.items() if v)
        if dt and sync.samples and rate>=6:
            self._advance_race(dt,rate)
        # Check every input/feedback tick, coalesce nonzero target changes.
        # At 115200 the slow UT read must not pile up behind four ACKs at
        # every Tk tick. Never coalesce release, brake-to-zero or faults.
        if (now-self.last_issue<.036 and self._allow_hold(dt) and self.held_out and any(self.held_out.values())
                and (not launching or max(map(abs,shaped.values()))<
                     max(map(abs,self.held_base.values()))+2)
                and ((self.traction.cap is None and not (self.braking and self._axial()))
                     or max(map(abs,self.held_out.values()))<=peak)
                and rate>0 and all(abs(self.held_out[w])<=abs(planned[w]) or
                                  not requested[w] for w in requested)):
            return self._remember(now,self.held_base,self.held_out.copy())
        self.last_issue=now
        self.held_base=base.copy()
        if not sync.samples or rate<self._minimum_mix():
            self.trim=self.cross_trim=self.applied=self.cross_applied=0
            output=self._remember(now,base,base)
            self.held_out=output.copy()
            return output
        self.cross_trim=clamp(self.cross_trim,max(0,int(rate*(.66 if not self.unit[0] else .24))))
        self.trim=clamp(self.trim,rate//6)
        # An auxiliary diagonal is never driven through a live polarity change.
        if self.unit[0] and self.unit[1] and self.cross_trim*self.last_aux<0:
            idle=[motors[drive.WHEEL_ID[w]] for w,x in requested.items() if not x]
            if any(m.rpm or m.target_rpm or m.speed_at<=self.zero_since for m in idle):
                self.cross_trim=0
        output=self._mix(base,shaped,now)
        self.held_out=output.copy()
        return output
