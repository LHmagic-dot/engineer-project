"""One explicit EN1 request prepares the stationary chassis and the two X axes.

No velocity/direction intent is queued here. When all checks pass, fresh
operator input is still required. This transaction never issues a fault reset.
"""

import math
import re
import struct
import time

import heading_assist
import ops_guard
import race_observation
from extension_prepare import fields
from ops_still import SupplyRest


def bus_voltage(raw):
    """Decode the 0x3C register as float32 without rounding at the boundary."""
    if not isinstance(raw, str) or not re.fullmatch("[0-9A-F]{8}", raw):
        return None
    value = struct.unpack(">f", bytes.fromhex(raw))[0]
    return value if math.isfinite(value) and 0 < value < 1000 else None


def supply_problem(volts, uv=None):
    # Same independent floor and ceiling as read_value() in the DM guard.
    # The authoritative UV + 1 check still runs inside the full MCU precheck.
    if volts is None:
        return "回转供电读数无效"
    minimum = max(20.0, uv + 1.0) if uv is not None else 20.0
    if volts < minimum:
        digits = 6 if round(volts, 3) == round(minimum, 3) else 3
        return f"回转供电 {volts:.{digits}f} V 低于启动下限 {minimum:.3f} V"
    if volts > 28.0:
        digits = 6 if round(volts, 3) == 28.0 else 3
        return f"回转供电 {volts:.{digits}f} V 高于启动上限 28.000 V"
    return ""


class ReversalHint:
    """Advisory only. Use the sampled key vector, never turn it into a delayed move."""

    # At the linked preset both 0.55 s reversal runs had small J excursions.
    # This display-only margin sits below the 0.73 s successful longer holds.
    SHORT_PRESS = (0.70, 0.50, 0.50)

    # Only for the measured EN1 jh=1/sr=1 preset. The 450+75 ms group
    # missed pre-release J travel, while 450+175/200 ms worked. Limit the
    # credit for idle time: a long gap cannot make a tiny press effective.
    # UY showed 200..260 ms from first opposite command to 8 mrad. Retain
    # 40 ms (observed longest scan 37.23 ms) when a fresh status still
    # reported phase 2 for J. These estimates never affect a write.
    MIN_CYCLE = 0.600
    IDLE_CREDIT = 0.170
    YAW_AFTER_WAIT = 0.300

    def __init__(self, *, measured=False):
        self.measured = measured
        self.yaw_wait = float("-inf")
        self.previous = [0, 0, 0]
        self.last_direction = [0, 0, 0]
        self.released = [float("-inf")] * 3
        self.reversing = [None] * 3
        self.visible_until = [float("-inf")] * 3

    def _short(self, i, now, since):
        duration = now - since
        if not self.measured:
            return 0 <= duration < self.SHORT_PRESS[i]
        credit = min(self.IDLE_CREDIT, max(0.0, since - self.released[i]))
        late = (i == 0 and since <= self.yaw_wait <= now
                and now - self.yaw_wait < self.YAW_AFTER_WAIT)
        return duration >= 0 and (duration + credit < self.MIN_CYCLE or late)

    def sample(self, values, now, *, waiting=0, received=None):
        if (self.measured and waiting & 1 and received is not None
                and 0 <= now - received < 0.120
                and self.reversing[0] is not None
                and received >= self.reversing[0]):
            self.yaw_wait = max(received, self.yaw_wait)
        observed = []
        for i, value in enumerate(values):
            if value == self.previous[i]:
                continue
            if self.previous[i]:
                since = self.reversing[i]
                if since is not None:
                    risk = self._short(i, now, since)
                    if risk:
                        self.visible_until[i] = now + 2.2
                    if self.measured and since <= now:
                        waited = (round(1000 * (now - self.yaw_wait))
                                  if i == 0 and since <= self.yaw_wait <= now else None)
                        observed.append(dict(axis="JKL"[i], risk=risk,
                                             hold_ms=round(1000 * (now - since)),
                                             gap_ms=round(1000 * (since - self.released[i])),
                                             last_wait_ms=waited))
                self.released[i] = now
            self.reversing[i] = None
            if value:
                if (
                    self.last_direction[i] * value < 0
                    and 0 <= now - self.released[i] < 0.35
                ):
                    self.reversing[i] = now
                self.last_direction[i] = value
            self.previous[i] = value
        return observed

    def text(self, now):
        axes = "/".join(k for k, until in zip("JKL", self.visible_until) if now < until)
        if not axes:
            return ""
        if self.measured:
            return f"{axes} 换向可能偏短 · 空载参考间隔 0.2 秒、反向 0.55 秒 · 留足制动行程"
        if axes == "J":
            return "J 反向短按，摆幅可能偏小。等回转停稳后再按。"
        return f"{axes} 反向短按可能未完成，等轴停稳后再按。松键不追加动作。"


class LinkedUnlock:
    def __init__(self, app):
        self.app = app
        self.supply_notice = ""
        self.last_supply = None
        self.rest = SupplyRest()
        self._checking_supply = False
        self.phase = ""
        self.message = ""
        self.bound = None

    @property
    def pending(self):
        return bool(self.phase)

    def cancel(self, reason="", *, stop=True):
        if not self.pending:
            return
        if self._checking_supply:
            self._record_supply(None, "回转供电未确认，预检中断")
        active = self.phase in ("lift", "extend")
        self.phase = ""
        self.bound = None
        self.message = reason
        self.app._set_armed(False)
        if active and stop:
            self.app.mechanisms.stop()
        if reason:
            self.app.log("整车保持锁定 · " + reason)

    def _phase(self, name, now, message):
        self.phase = name
        self.changed = now
        self.message = message
        self.app.log("整车准备 · " + message)

    def start(self):
        app = self.app
        if self.pending or app.armed or app.test_wheel or not app.ctrl:
            return
        now = time.monotonic()
        self.bridge = app.bridge
        self.errors = getattr(self.bridge, "errors", 0)
        # Keep a failed check latched until a new, matched idle response.
        self.started = self.last_tick = now
        self.bound = None
        self.phase = "inspect"
        self.race = getattr(app,"speed_profile","")=="race"
        self.voltage_checked = False
        self._expect_done = None
        self.message = "检查四轮与机构"
        app.btn_arm.configure(text="取消准备（Enter）", bg="#9e6408")
        self.tick(now)

    def tick(self, now):
        if not self.pending:
            return
        try:
            self._advance(now)
        except (OSError, ValueError, RuntimeError) as exc:
            self.cancel("准备已中断 · " + str(exc))

    def track_rest(self, now):
        app = self.app
        self.rest.observe(now, app.bridge if not app.armed and not app.test_wheel else None)

    def _record_supply(self, volts, reason=""):
        result = ("invalid" if volts is None else "low" if volts < 20.0
                  else "high" if volts > 28.0 else "ok")
        self._checking_supply = False
        self.supply_notice = reason
        self.last_supply = dict(result=result, volts=volts, reason=reason,
                                local_time=time.strftime("%H:%M:%S"))
        self.app._record_event("supply_check", self.last_supply.copy())

    def _supply_stop(self, reason, volts=None):
        self._record_supply(volts, reason)
        self.cancel(reason)

    def _check_supply(self, panel, status, now):
        """Poll the single in-flight precheck without blocking either GUI timer."""
        if not status.get("vp") or now - self.started >= .85:
            self._supply_stop("回转供电未确认，请检查通信后重试")
            return False
        if self.phase == "power_idle":
            # A read holds the CAN2 diagnostic slot for 150 ms. Require a
            # fresh unbusy U response after the result, never a timed unlock.
            if panel.client.status_at <= self.changed or status["busy"]:
                return False
            self._record_supply(self._matched_voltage)
            self.phase = "inspect"
            return True
        entry = getattr(self.bridge, "mechanism_readback", None)
        if not entry or not self.changed < entry[0] <= now:
            return False
        reply = fields(entry[1], "UNR")
        if not reply or reply.get("ok") != "1":
            self._supply_stop("回转供电查询被拒绝，请确认车辆停稳")
            return False
        if (reply.get("reg") != "60"
                or not re.fullmatch("[0-9]{1,10}", reply.get("at", ""))
                or int(reply["at"]) > 0xffffffff):
            self._supply_stop("回转供电查询应答异常")
            return False
        at = int(reply["at"])
        if self.phase == "power_request":
            if reply.get("valid") != "0" or reply.get("raw") != "00000000":
                self._supply_stop("回转供电查询应答异常")
            elif now - self.changed >= .115:
                self.request_at = at
                self._phase("power_result", now, "读取回转供电")
                panel.write("UNR?\r")
            return False
        # The CAN2 adapter admits replies only within [0, 100) ms.
        # Serial arrival alone cannot distinguish an older cached sample.
        if (reply.get("valid") != "1" or ((at - self.request_at) & 0xffffffff) >= 100):
            self._supply_stop("回转供电回包无效，请检查 CAN2")
            return False
        voltage = bus_voltage(reply.get("raw"))
        reason = supply_problem(voltage)
        if reason:
            self._supply_stop(reason, voltage)
            return False
        self._matched_voltage = voltage
        self._phase("power_idle", now, f"回转供电 {voltage:.3f} V，等待静止确认")
        panel.write("U?\r")
        return False

    def _advance(self, now):
        app = self.app
        panel = app.mechanisms
        br = self.bridge
        if (
            br is not app.bridge
            or not br
            or not br.alive
            or not app.ctrl
            or app.test_wheel
            or app.armed
            or not ops_guard.manual(br)
            or getattr(br, "errors", 0) != self.errors
        ):
            return self.cancel("连接或控制状态已变化")
        tick_limit = 1.5 if getattr(app, "easy", False) else 0.25
        if now - self.started >= 12 or not 0 <= now - self.last_tick < tick_limit:
            return self.cancel("准备超时，请检查反馈后重试")
        self.last_tick = now
        if getattr(app, "easy", False):
            try:
                app.canvas.focus_set()
            except Exception:
                pass
            if app.keys.actions() or any(
                app.mechanisms.key_down(vk) for vk in (ord('J'), ord('K'), ord('L'), 27, 32)
            ):
                return self.cancel("请松开方向键和 J/K/L 后再按 Enter")
        elif not app._joint_neutral():
            return self.cancel("先松开方向键和 J/K/L，回到控制页再按 Enter")
        if not heading_assist.calibrated(app.cfg):
            return self.cancel("需要原轮向、加速度 10 和单轮上限不超过 120 RPM")
        s = panel.client.status
        if (
            not s
            or not 0 <= now - panel.client.status_at < 0.5
            or panel.bridge is not br
        ):
            return self.cancel("等待三轴在线状态")
        if (
            s["yprobe"]
            or not s.get("mix")
            or s["vec"] != 7
            or not s["xhost"]
            or not s.get("uack")
            or not s.get("jh")
        ):
            return self.cancel("当前固件未确认三轴联动能力")
        if (
            s["fault"]
            or s["armed"]
            or s["va"]
            or panel.parallel.busy()
            or panel.client.intent
        ):
            return self.cancel(panel.drive_block_reason())
        rejected = getattr(br, "mechanism_rejection", None)
        if not s["ok"] or (rejected and rejected[0] >= self.started):
            return self.cancel("主控拒绝准备指令，检查供电、驱动与停稳状态")
        issue, proof = ops_guard.startup(br, allow_disabled=True)
        issue = issue or ops_guard.wheel_issue(app.ctrl.motors, at_rest=True)
        if issue:
            return self.cancel(issue)
        checked = False
        if self.phase.startswith("power_"):
            if getattr(br, "ops50", False):
                issue = self.rest.issue(now, br, app.ctrl.motors)
                if issue:
                    return self.cancel(issue)
            checked = self._check_supply(panel, s, now)
            if not checked:
                return
        if self.race:
            if (getattr(app,"speed_profile","")!="race" or not getattr(br,"ops50",False)
                    or not s.get("vp") or not s.get("sr")
                    or app.cfg.max_rpm<80 or app.cfg.strafe_rpm<80
                    or app.cfg.strafe_a_pct or app.cfg.strafe_d_pct):
                return self.cancel("赛速需要 OPS50、供电检测、标准轮向与 80 RPM 轮速上限")
            if self._expect_done is None:
                self._expect_done = s.get("js")==9
            if (s.get("js")==9) != self._expect_done:
                return self.cancel("准备期间回转状态改变")
            if checked:
                self.voltage_checked=True
        if self.phase == "inspect":
            if s["busy"] or panel.preparation.active or panel._lift_pending(now):
                return self.cancel("机构正忙，请等待停稳后再按 Enter")
            if not s["ready"] & 1:
                return self.cancel("回转未就绪，请检查 CAN2 与供电")
            off = [
                i for i, motor in app.ctrl.motors.items() if motor.enabled is not True
            ]
            # Check before a new enable, including a chassis re-enable with
            # already prepared axes. An all-ready vehicle retains warm Enter.
            # Older firmware keeps its independent on-board interlock.
            if self.supply_notice and not s.get("vp"):
                return self.cancel("上次供电预检未通过，当前无法复测")
            if (not checked and s.get("vp")
                    and (self.supply_notice or self.race or off or s["ready"] & 7 != 7)):
                if getattr(br, "ops50", False):
                    issue = self.rest.issue(now, br, app.ctrl.motors)
                    if issue:
                        self.message = issue
                        return self.cancel(issue)
                self._checking_supply = True
                self._phase("power_request", now, "使能前核对回转供电")
                panel.write("UNR3C\r")
                return
            if off:
                self._phase("wheels", now, "等待四轮使能确认")
                for i in off:
                    app.ctrl.enable(i, True)
                return
        if self.phase == "wheels":
            if now - self.changed >= 1.7:
                return self.cancel("四轮使能确认超时")
            if not proof or not all(
                m.enabled is True for m in app.ctrl.motors.values()
            ):
                return
        if not proof or self.bound is not None and proof != self.bound:
            return self.cancel("四轮连续反馈已变化")
        self.bound = proof
        issue = app.ctrl.drive_issue(now)
        if issue:
            return self.cancel(issue)
        if self.race:
            # A race-speed chassis test must not enable or command the arm.
            if (not self.voltage_checked or not ops_guard.chassis_only_status_ok(s,observed_done=self._expect_done)
                    or panel.window is not None or panel.mouse_session):
                return self.cancel("机构状态或供电未确认")
            if self.phase!="observe":
                self._phase("observe", now, "仅底盘 · 等待升降和伸缩静止回读")
                self._quiet_sample=None
                self._observation=race_observation.AxisWatch(observe_done=self._expect_done)
                br.axis_watch=self._observation
                return
            if now-self.changed>2.8 or br.axis_watch is not self._observation:
                return self.cancel("观察超时，请核对赛速固件与机构反馈")
            sample=br.axis_watch.read()
            if br.axis_watch.fault:
                return self.cancel(br.axis_watch.fault)
            if not sample or now-self.changed<.40:
                return
            d=sample[1]
            why=race_observation.issue(d,self._quiet_sample)
            if why:return self.cancel(why)
            if self._quiet_sample is None:
                self._quiet_sample=d
                return
            if ((d["tick"]-self._quiet_sample["tick"])&0xffffffff)<700 or any(
                    d[k]==self._quiet_sample[k] for k in ("pt0","pt1","st0","st1")):
                return
            if self._expect_done and (d['yrx']==self._quiet_sample['yrx'] or
                    br.axis_watch.done_at!=(d['yp'],d['moving'])):
                return self.cancel("缺少独立的回转停机确认")
            if (not app._joint_neutral() or br.axis_watch.bind() or
                    not app._ops_ready(bind=True) or app.binding.check(br,controller=app.ctrl)):
                return self.cancel("赛速反馈或按键变化，请停稳后重试")
            self.phase=self.message=""
            self.bound=None
            app._set_armed(True)
            app.log("赛速仅限底盘平移 · 按住 WASD，换向前松键停稳，空格或 Esc 急停。")
            return
        if self.phase == "lift":
            if now - self.changed >= 1.6:
                return self.cancel("升降 ID5 准备超时")
            if (
                panel.client.status_at <= self.changed
                or s["busy"]
                or not s["ready"] & 2
            ):
                return
            panel._lift_pending(now)
        if self.phase == "extend":
            if panel.preparation.active:
                self.message = panel.preparation.message
                return
            if panel.preparation.phase != "done":
                return self.cancel(panel.preparation.message or "ID6 准备已取消")
            if (
                panel.client.status_at <= self.changed
                or s["busy"]
                or s["ready"] & 7 != 7
            ):
                if now - panel.preparation.requested > 2:
                    return self.cancel("三轴最终确认超时")
                return
        if s["busy"] or not s["ready"] & 1:
            return self.cancel("机构未停稳或回转离线")
        if not s["ready"] & 2:
            self._phase("lift", now, "等待升降 ID5 停稳、使能")
            panel._lift_request = now
            panel.write("UE1\rU?\r")
            return
        if not s["ready"] & 4 or panel.preparation.phase in ("failed", "cancelled"):
            self._phase("extend", now, "核对伸缩 ID6 的停稳、模式与使能")
            if not panel.preparation.start(br, now):
                self.cancel(panel.preparation.message)
            return
        if not app._joint_neutral() or not app._ops_ready(bind=True, linked=True):
            return self.cancel("输入或反馈变化，请松键后重试")
        self.phase = ""
        self.message = ""
        self.bound = None
        panel.parallel.sample(set(), False, now)
        app._set_armed(True)
        if not panel.drive_focus():
            app.canvas.focus_set()
        app.log(
            f"整车已解锁 · WASD / QE 与 J / K / L 可直接联动 · {app._gear_rpm(app.gear)} RPM"
        )
