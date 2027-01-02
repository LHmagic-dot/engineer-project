"""Paired EN1/OPS50 trials. Default: inspect geometry without opening a port."""
from __future__ import annotations

import argparse
from collections import deque
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'pc_remote'), str(ROOT / 'tools')]

from serial.tools.list_ports import comports
import drive
import ops_guard
import x42s
from check_all_motors_readonly import check_hardware_gate
from heading_assist import angle, feedback
from line_monitor import course, project, world_vector
from ops_navigator import SegmentRunner
from ops_still import SupplyRest
from ops_turn import TurnRunner
from race_line import MM_PER_RPM_S, request_rpm
from sensor_log import SessionRecorder
from wheel_sync import WheelSync

IDS = (1, 2, 3, 4)
PERIOD = .036  # Leave scheduler overhead inside 40 ms, P2 due after 34 ms.
CFG = drive.DriveConfig(strafe_rpm=80)
PAIRS = (
    ('forward', 'back', 600, 80),
    ('left', 'right', 500, 72),
    ('forward_right', 'back_left', 400, 72),
    ('forward_left', 'back_right', 400, 72),
    ('turn+', 'turn-', 90, 28),
)


GROUPS = dict(zip(('1', '2', '3A', '3B', '4'), PAIRS))


def select_pairs(groups):
    if not groups or any(g not in GROUPS for g in groups) or len(set(groups)) != len(groups):
        raise ValueError('组号缺失、重复或无效')
    return tuple(pair for name, pair in GROUPS.items() if name in groups)


def runner_for(name, distance, rpm):
    if name in ('turn+', 'turn-'):
        return TurnRunner(distance if name == 'turn+' else -distance, relative=True,
                          max_rpm=rpm, max_drift_mm=26)
    runner = SegmentRunner(name, distance)
    if request_rpm(runner.keys) != rpm:
        raise ValueError('比赛转速配置已变化')
    return runner


def required_clearance(pairs=PAIRS):
    """Nominal centre excursion from common start, front/rear/left/right."""
    points = [(0., 0.)]
    for out, back, distance, rpm in pairs:
        x = y = 0.
        for name in (out, back):
            runner = runner_for(name, distance, rpm)
            if isinstance(runner, SegmentRunner):
                f, l = course(runner.keys)
                x, y = x + f * distance, y + l * distance
                points.append((x, y))
        if math.hypot(x, y) > .001:
            raise ValueError('未配对的路线')
    return tuple(max(0., *v) for v in zip(*[(x, -x, y, -y) for x, y in points]))


def check_space(clear, pairs=PAIRS):
    # The operator supplies usable centre travel AFTER chassis sweep, braking
    # and site margins have been deducted. Allow for heading and cross error.
    if (not clear or len(clear) != 4 or any(not math.isfinite(a) or a <= b + 26
            for a, b in zip(clear, required_clearance(pairs)))):
        raise ValueError('净空不足或未确认，禁止开串口')


def require_ok(reason):
    if reason:
        raise RuntimeError(reason)


def voltage_issue(motors):
    if set(motors) != set(IDS) or not all(m.bus_sample for m in motors.values()):
        return '四轮 0x24 电压不齐'
    return ops_guard.wheel_supply_issue(motors)


def check_diag(bridge):
    # The diagnostic firmware can veto raw F3/F6 upstream of CanBridge_Send.
    # Probe RAM once before entering the isolated (no U commands) session.
    if bridge._command('V', 'V') != 'V1013' or bridge._command('L3', 'L') != 'LENC1OPS50':
        raise RuntimeError('主控版本或 OPS50 能力不符')
    bridge.probe_lift_trace()


class Leg:
    """One bounded runner plus independent limits throughout the braking tail."""
    def __init__(self, name, distance, rpm, start):
        self.name, self.rpm, self.start = name, rpm, start
        self.runner = runner_for(name, distance, rpm)
        self.turn = isinstance(self.runner, TurnRunner)
        self.vector = None if self.turn else world_vector(course(self.runner.keys), start[5])
        self.peak = 0.
        self.window = deque(maxlen=16)
        self.worst = None
        self.turn_anchor = None

    def telemetry(self, row, motors):
        r = self.runner
        data = dict(leg=self.name, phase=r.phase, pose=row, fault=r.fault,
                    rpm={i: m.rpm for i, m in motors.items()},
                    counts={i: m.position for i, m in motors.items()})
        yaw = angle(row[6] - self.start[6]) * .001
        if self.turn:
            cross = math.dist(self.start[3:5], row[3:5]) * .01
            sign = 1 if r.requested_yaw_deg > 0 else -1
            # During the turn test deviation from the intended swept arc.
            deviation = max(0., -sign * yaw, sign * yaw - abs(r.requested_yaw_deg))
            if r.phase in ('settling', 'done'):
                deviation = abs(yaw - r.requested_yaw_deg)
            # Don't wait for the turn timeout if encoders advance while
            # OPS still reports a stationary heading. Reset on yaw progress.
            if self.turn_anchor is None or sign*(yaw - self.turn_anchor[0]) > .12:
                self.turn_anchor = yaw, data['counts']
            data['turn_without_progress'] = max(
                abs(data['counts'][i] - self.turn_anchor[1][i]) for i in IDS)
        else:
            along, cross = project(self.start[3:5], self.vector, row)
            deviation = abs(yaw)
            data.update(along_mm=along, axial_bias=r.heading.axial_bias,
                        traction_cap=r.heading.traction.cap,
                        control_ratio=r.heading.traction.ratio)
            if len(r.keys) == 2:
                self.diagonal(row[1], along, data)
        self.peak = max(self.peak, abs(cross))
        data.update(cross_mm=cross, peak_cross_mm=self.peak, yaw_deg=yaw, deviation_deg=deviation)
        return data

    def diagonal(self, tick, along, data):
        # Same time interval for both speeds. Keep low-speed observations
        # even before the controller's 19 RPM traction estimator is active.
        ids = (1, 3) if self.name in ('forward_left', 'back_right') else (2, 4)
        wheel = sum(abs(data['rpm'][i]) for i in ids) * .5 * MM_PER_RPM_S / math.sqrt(2)
        w = self.window
        if w and tick == w[-1][0]:
            return
        w.append((tick, along, wheel))
        while len(w) > 2 and (tick - w[1][0]) & 0xffffffff >= 140:
            w.popleft()
        span = (tick - w[0][0]) & 0xffffffff
        if not 140 <= span <= 310:
            return
        ground = (along - w[0][1]) * 1000 / span
        theory = sum((a[2]+b[2])*.5*((b[0]-a[0]) & 0xffffffff)
                     for a, b in zip(w, list(w)[1:])) / span
        ratio = ground / theory if theory > 0 else None
        data.update(ground_mm_s=ground, theoretical_mm_s=theory, traction_ratio=ratio)
        if (theory * span >= 9000 and self.runner.phase == 'running'
                and (self.worst is None or ratio < self.worst['traction_ratio'])):
            self.worst = dict(ground_mm_s=ground, theoretical_mm_s=theory,
                              traction_ratio=ratio, rpm=data['rpm'], tick=tick)

    def step(self, now, bridge, motors, row, record):
        r = self.runner
        stopped = not ops_guard.wheel_issue(motors, at_rest=True)
        _, output = r.step(now, CFG, bridge, motors, stopped)
        data = self.telemetry(row, motors)
        data['output'] = output
        if not record('trial_sample', data):
            raise RuntimeError('遥测写入失败')
        require_ok(r.fault)
        if data.get('turn_without_progress', 0) >= 3300:
            raise RuntimeError('转向轮转与 OPS 航向推进不符')
        if data['peak_cross_mm'] >= 26 or data['deviation_deg'] >= 2.45:
            raise RuntimeError('偏线、转向中心或航向超限')
        if not self.turn and len(r.keys) == 2 and data['traction_cap'] is not None:
            raise RuntimeError('对角轮触发空转限幅')
        if set(output) != set(drive.WHEELS) or any(type(v) is not int or abs(v) > self.rpm
                                                 for v in output.values()):
            raise RuntimeError('轮速目标异常')
        return drive.motor_targets(output, CFG)


class Trial:
    def __init__(self, bridge, ctrl, log, clear):
        self.bridge, self.ctrl, self.log, self.clear = bridge, ctrl, log, clear
        self.motors = ctrl.motors
        self.binding = ops_guard.DriveBinding()
        self.origin = None
        self.last = None

    def tick(self, bound):
        if self.last is not None:
            time.sleep(max(0., self.last + PERIOD - time.monotonic()))
        check_hardware_gate()
        b = self.bridge
        require_ok(self.ctrl.worker_fault or b.wheel_trip)
        if not b.alive or b.errors or b.ops_trip or b.wheel_timeout:
            raise RuntimeError('串口、轮速或主控保护触发')
        if self.log.snapshot()['dropped']:
            raise RuntimeError('原始记录丢帧')
        b.poll_ops()
        now = time.monotonic()
        if self.last is not None and not 0 <= now - self.last < .080:
            raise RuntimeError('控制周期异常')
        self.last = now
        if bound:
            require_ok(self.binding.check(b, controller=self.ctrl, sampled_at=now))
            require_ok(voltage_issue(self.motors))
            sample = feedback(b, now)
            if not sample or not WheelSync.coherent(self.motors, now):
                raise RuntimeError('OPS 或编码器数据中断')
            row = sample[1]
            if self.origin is None:
                self.origin = row
            x, y = project(self.origin[3:5], world_vector((1, 0), self.origin[5]), row)
            if any(v >= limit for v, limit in zip((x, -x, y, -y), self.clear)):
                raise RuntimeError('车心超出许可范围')
            return now, row
        return now, None

    def rest(self, *, bound=False, disabled=False):
        start = time.monotonic()
        rest = SupplyRest()
        baseline = {}
        while True:
            now, row = self.tick(bound)
            issue = rest.issue(now, self.bridge, self.motors)
            # A 5 Hz encoder pair can be slightly under 200 ms. Require
            # actual elapsed sample time on all four, also after release.
            for mid, m in self.motors.items():
                sample = m.position_sample
                if sample and sample[0] >= start:
                    first = baseline.setdefault(mid, sample)
                    if abs(first[1] - sample[1]) > 48:
                        raise RuntimeError(f'ID{mid} 停稳期间编码器变化过大')
                    if sample[0] - first[0] >= .2:
                        continue
                issue = issue or '等待 200 ms 编码器停稳'
            issue = (issue or voltage_issue(self.motors)
                     or ops_guard.startup(self.bridge, allow_disabled=disabled)[0]
                     or (not disabled and self.ctrl.drive_issue()))
            if not issue and WheelSync.coherent(self.motors, now):
                return row
            # OPS_BLOCK_MS is 3000 ms after the last wheel movement. Wait
            # for that proof and the additional 400 ms host window at zero.
            if now - start >= 9:
                raise RuntimeError(issue or '未取得同步编码器')

    def run(self, pairs=PAIRS):
        b, c = self.bridge, self.ctrl
        self.rest(disabled=True)
        for i in IDS:
            check_hardware_gate()
            require_ok(voltage_issue(self.motors) or ops_guard.wheel_issue(self.motors, at_rest=True)
                       or ops_guard.startup(b, allow_disabled=True)[0])
            if b.errors:
                raise RuntimeError('使能遭拒')
            c.enable(i, True)
            time.sleep(.005)
        self.rest()
        require_ok(self.binding.begin(b, chassis_only=True))
        self.binding.watch_translation(self.motors, True)
        c.ops_guard = self.binding
        c.feedback_session = object()
        row = self.rest(bound=True)
        for out, back, distance, rpm in pairs:
            for name in (out, back):
                leg = Leg(name, distance, rpm, row)
                while leg.runner.phase != 'done':
                    now, row = self.tick(True)
                    targets = leg.step(now, b, self.motors, row, self.log.record)
                    c.feed(.110)
                    if c.set_targets(targets, sampled_at=now) is False:
                        raise RuntimeError('驱动保护拒绝目标')
                row = self.rest(bound=True)
                result = dict(leg.runner.settled, leg=name, peak_cross_mm=leg.peak,
                              worst_traction=leg.worst,
                              return_mm=math.dist(row[3:5], self.origin[3:5]) * .01)
                if not self.log.record('trial_result', result):
                    raise RuntimeError('结果记录失败')
                print(result, flush=True)
                if name == back and (result['return_mm'] >= 26 or
                                     abs(angle(row[6] - self.origin[6])) >= 2450):
                    raise RuntimeError('未回到原点容差内，终止后续组')


def shutdown(b, c, active):
    """Attempt each stop independently. C and E are verified by isolated close()."""
    failures = []

    def attempt(fn, *args):
        try:
            fn(*args)
        except BaseException as exc:
            failures.append(repr(exc))

    if active:
        if c is not None:
            if c.ops_guard:
                c.ops_guard.end()
            attempt(c.set_targets, dict.fromkeys(IDS, 0))
        for frame in (x42s.frame_speed(0, CFG.acc), x42s.FRAME_STOP):
            for mid in IDS:
                attempt(b.send, mid << 8, frame)
        if c is not None:
            attempt(c.close)
        # close() sends FE. Do this before disable to avoid post-disable E2.
        for mid in IDS:
            attempt(b.send, mid << 8, x42s.frame_enable(False))
    attempt(lambda: b.close(verify_closed=True))
    if failures:
        raise RuntimeError('停车或关桥未完全确认，请现场核查并断电 ' + str(failures))


def live(clear, *, probe_only=False, groups=tuple(GROUPS)):
    pairs = select_pairs(groups)
    if not probe_only:
        check_space(clear, pairs)
    check_hardware_gate()
    if [(p.vid, p.pid, p.serial_number) for p in comports() if p.device == 'COM9'] != [
            (0xfaed, 0x4873, '6AC6ADF0')]:
        raise RuntimeError('COM9 身份不符')
    log = SessionRecorder(ROOT / 'recordings', dict(data_origin='live_serial', port='COM9',
                          clear_mm=clear, plan=pairs))
    b = c = None
    active = False
    reason = 'aborted'
    try:
        print(log.directory, flush=True)
        check_hardware_gate()
        b = x42s.SlcanBridge('COM9')
        b.attach_recorder(log)
        check_diag(b)
        if probe_only:
            reason = 'probe_only'
            return
        check_hardware_gate()
        b.open_channel(require_drive=True, require_fused=True, ignore_can2=True)
        check_hardware_gate()
        active = True
        c = x42s.MotorController(b, IDS, acc=CFG.acc, heartbeat_ms=500, external_poll=True)
        Trial(b, c, log, clear).run(pairs)
        reason = 'completed'
    except BaseException as exc:
        log.record('trial_abort', dict(reason=str(exc)))
        raise
    finally:
        try:
            if b is not None:
                shutdown(b, c, active)
        except BaseException:
            reason = 'shutdown_failed'
            raise
        finally:
            log.stop(reason)
            if not log.wait(5) or not log.snapshot()['complete'] or log.snapshot()['dropped']:
                raise RuntimeError('记录未完整保存，请检查 recordings')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--live', action='store_true', help='现场急停就绪后显式申请实跑')
    mode.add_argument('--probe-only', action='store_true', help='仅读取主控诊断，关桥校验，不开桥')
    p.add_argument('--clear-mm', nargs=4, type=float, metavar=('FRONT', 'REAR', 'LEFT', 'RIGHT'),
                   help='已扣除车身扫掠、制动和现场余量的车心各向许可行程')
    p.add_argument('--groups', nargs='+', choices=tuple(GROUPS), default=tuple(GROUPS),
                   help='按固定顺序执行选定的整组往返，保护中断后不自动继续')
    args = p.parse_args(argv)
    pairs = select_pairs(args.groups)
    print('车心理想行程下限（前、后、左、右 mm）', required_clearance(pairs))
    if args.live or args.probe_only:
        try:
            live(args.clear_mm, probe_only=args.probe_only, groups=args.groups)
        except (RuntimeError, ValueError, OSError, x42s.BridgeError) as exc:
            p.exit(1, f'试验中止 · {exc}\n')
        print('已关桥 FLAGS=00000001')
    else:
        print('仅预览，未打开串口', pairs)


if __name__ == '__main__':
    main()
