"""One explicit EN1 request prepares the stationary chassis and the two X axes.

No velocity/direction intent is queued here. When all checks pass, fresh
operator input is still required. This transaction never issues a fault reset.
"""

import time

import heading_assist
import ops_guard


class LinkedUnlock:
    def __init__(self, app):
        self.app = app
        self.phase = ""
        self.message = ""
        self.bound = None

    @property
    def pending(self):
        return bool(self.phase)

    def cancel(self, reason="", *, stop=True):
        if not self.pending:
            return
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
        self.started = self.last_tick = now
        self.bound = None
        self.phase = "inspect"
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
        if now - self.started >= 12 or not 0 <= now - self.last_tick < 0.25:
            return self.cancel("准备超时，请检查反馈后重试")
        self.last_tick = now
        if not app._joint_neutral():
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
        if self.phase == "inspect":
            if s["busy"] or panel.preparation.active or panel._lift_pending(now):
                return self.cancel("机构正忙，请等待停稳后再按 Enter")
            if not s["ready"] & 1:
                return self.cancel("回转未就绪，请检查 CAN2 与供电")
            off = [
                i for i, motor in app.ctrl.motors.items() if motor.enabled is not True
            ]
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
        if not app._joint_neutral() or not app._ops_ready(bind=True):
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
