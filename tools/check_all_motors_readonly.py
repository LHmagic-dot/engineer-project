"""Strictly read-only, zero-motion communication check for all 7 motors + OPS50.

Enforces collab/HARDWARE_GATE.md before opening any serial port.
Never sends motion, enable, arm, or reset commands. Always closes CAN1 (`C`) on exit.
"""
from __future__ import annotations

import argparse
import binascii
from datetime import datetime
import json
import math
from pathlib import Path
import re
import struct
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[1]
PC_REMOTE = REPO_ROOT / "pc_remote"
if str(PC_REMOTE) not in sys.path:
    sys.path.insert(0, str(PC_REMOTE))

import can2_health  # noqa: E402
from mechanism_client import parse_status  # noqa: E402
import ops_display  # noqa: E402
import race_observation  # noqa: E402

WHEELS = (
    (1, "LR", "左后"),
    (2, "LF", "左前"),
    (3, "RF", "右前"),
    (4, "RR", "右后"),
)

GATE_EXIT_CODE = 10


class GateError(RuntimeError):
    """Raised when collab/HARDWARE_GATE.md does not authorize live hardware access."""


def check_hardware_gate(gate_path: Path | None = None, now: datetime | None = None) -> dict:
    """Validate collab/HARDWARE_GATE.md before touching any COM port."""
    path = Path(gate_path) if gate_path is not None else (REPO_ROOT / "collab" / "HARDWARE_GATE.md")
    if not path.exists():
        raise GateError(f"硬件门禁文件不存在：{path}")

    authorized = None
    expires_raw = None
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, val = line.split(":", 1)
        key = key.strip().lower()
        val = val.strip()
        if key == "authorized":
            authorized = val.lower()
        elif key == "expires":
            expires_raw = val

    if authorized != "yes":
        raise GateError(
            f"硬件门禁未开启（authorized={authorized!r}）。"
            f"请由用户手动编辑 {path} 将 authorized 改为 yes 并设置未来 expires 时间。"
        )
    if not expires_raw or expires_raw == "-":
        raise GateError(f"硬件门禁缺少有效过期时间（expires={expires_raw!r}）。")

    expires_dt = None
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%d %H:%M"):
        try:
            expires_dt = datetime.strptime(expires_raw, fmt)
            break
        except ValueError:
            continue
    if expires_dt is None:
        raise GateError(f"硬件门禁 expires 格式无效：{expires_raw!r}（应为 YYYY-MM-DD HH:MM）。")

    current = now if now is not None else datetime.now()
    if expires_dt <= current:
        raise GateError(
            f"硬件门禁已过期（expires={expires_raw} <= 当前时间 {current:%Y-%m-%d %H:%M}）。"
        )
    return {"authorized": True, "expires": expires_raw}


def _parse_kv_line(line: str, expected_tag: str) -> dict[str, str]:
    parts = line.split(",")
    if not parts or parts[0] != expected_tag:
        raise ValueError(f"预期应答头 {expected_tag}，实际收到：{line!r}")
    out: dict[str, str] = {}
    for cell in parts[1:]:
        if "=" not in cell:
            raise ValueError(f"字段格式异常：{cell!r}（原行：{line!r}）")
        k, v = cell.split("=", 1)
        out[k] = v
    return out


def _decode_ieee_float_u32(hex_word: str) -> float:
    return struct.unpack("<f", struct.pack("<I", int(hex_word, 16)))[0]


def _parse_wheel_speed_frame(line: str, motor_id: int) -> int | None:
    m = re.fullmatch(rf"T00000{motor_id}00535([0-9A-F]{{2}})([0-9A-F]{{4}})6B", line)
    if not m:
        return None
    sign_byte = int(m.group(1), 16)
    if sign_byte not in (0, 1):
        return None
    mag = int(m.group(2), 16)
    return -mag if sign_byte == 1 else mag


def _parse_wheel_pos_frame(line: str, motor_id: int) -> int | None:
    m = re.fullmatch(rf"T00000{motor_id}00736([0-9A-F]{{2}})([0-9A-F]{{8}})6B", line)
    if not m:
        return None
    sign_byte = int(m.group(1), 16)
    if sign_byte not in (0, 1):
        return None
    mag = int(m.group(2), 16)
    return -mag if sign_byte == 1 else mag


class SerialLineClient:
    """Minimal CR-delimited ASCII client for read-only MCU queries."""

    def __init__(self, ser):
        self.ser = ser

    def flush_input(self) -> None:
        if hasattr(self.ser, "reset_input_buffer"):
            self.ser.reset_input_buffer()

    def send_raw(self, cmd: str) -> None:
        payload = (cmd + "\r").encode("ascii")
        written = self.ser.write(payload)
        if written != len(payload):
            raise OSError(f"串口写入不完整：{written}/{len(payload)} ({cmd})")

    def read_line(self, max_bytes: int = 1024) -> str | None:
        raw = self.ser.read_until(b"\r", max_bytes)
        if not raw or not raw.endswith(b"\r"):
            return None
        cleaned = raw[:-1].replace(b"\x07", b"")
        return cleaned.decode("ascii", errors="replace").strip()

    def query(self, cmd: str, accept_prefixes: tuple[str, ...] | None = None, attempts: int = 4) -> str:
        self.send_raw(cmd)
        if accept_prefixes is None:
            line = self.read_line()
            if line is None:
                raise TimeoutError(f"指令 {cmd} 无应答")
            return line
        for _ in range(attempts):
            line = self.read_line()
            if line is None:
                break
            if any(line.startswith(p) for p in accept_prefixes):
                return line
        raise TimeoutError(f"指令 {cmd} 未收到预期应答（前缀 {accept_prefixes}）")

    def query_empty_ack(self, cmd: str) -> None:
        self.send_raw(cmd)
        # slcan commands like C/S6/O reply with bare '\r' (empty line) or '\x07'
        raw = self.ser.read_until(b"\r", 64)
        if not raw:
            raise TimeoutError(f"指令 {cmd} 无应答")
        if b"\x07" in raw:
            raise RuntimeError(f"指令 {cmd} 被主控拒绝（收到 BEL 0x07）")
        if raw != b"\r":
            raise ValueError(f"指令 {cmd} 应答异常：{raw!r}")


def _read_vbus(cli, sleep_fn):
    # MP_QueryYawReadback requires MP_ChassisStill: open bridge, four
    # zero-speed reports younger than 300 ms. Refresh after the OPS survey.
    start = time.monotonic()
    for wid, _, _ in WHEELS:
        line = cli.query(f"T00000{wid}002356B", (f"T00000{wid}00535",))
        if _parse_wheel_speed_frame(line, wid) != 0:
            raise ValueError(f"未确认 ID{wid} 零速：{line}")
    if not 0 <= time.monotonic() - start < .150:
        raise ValueError("四轮零速回读耗时过长")
    req = _parse_kv_line(cli.query("UNR3C", ("UNR,",)), "UNR")
    if (req.get("ok"), req.get("valid"), req.get("reg")) != ("1", "0", "60"):
        raise ValueError(f"电压读取未受理：{req}")
    sleep_fn(.04)
    rep = _parse_kv_line(cli.query("UNR?", ("UNR,",)), "UNR")
    if ((rep.get("ok"), rep.get("valid"), rep.get("reg")) != ("1", "1", "60")
            or not re.fullmatch("[0-9A-F]{8}", rep.get("raw", ""))
            or ((int(rep.get("at", "")) - int(req.get("at", ""))) & 0xffffffff) >= 100):
        raise ValueError(f"电压回包无效或过期：{rep}")
    value = _decode_ieee_float_u32(rep["raw"])
    if not math.isfinite(value):
        raise ValueError(f"电压数值无效：{rep}")
    return value


def _wheel_snapshot(cli, wid):
    speed = cli.query(f"T00000{wid}002356B", (f"T00000{wid}00535",))
    pos = cli.query(f"T00000{wid}002366B", (f"T00000{wid}00736",))
    rpm = _parse_wheel_speed_frame(speed, wid)
    count = _parse_wheel_pos_frame(pos, wid)
    if rpm != 0 or count is None:
        raise ValueError(f"ID{wid} 零速或编码器异常 {speed!r} {pos!r}")
    return count


def _stationary_survey(cli, report, sleep_fn):
    """Sample MCU snapshots, using device ticks and frame counters for the 50 Hz check."""
    if cli.query("LG", ("LG,",)) != "LG,OK":
        raise ValueError("OPS50 绑定失败")
    link = ops_display.OpsLink(fast=True)
    samples = []
    start = next_wheels = time.monotonic()
    sweeps = 0
    while time.monotonic() - start < 13:
        now = time.monotonic()
        if now >= next_wheels:
            next_wheels = now + .14
            for wid, _, _ in WHEELS:
                m = report["motors"][f"ID{wid}"]
                try:
                    p = _wheel_snapshot(cli, wid)
                    m["max_counts"] = max(m["max_counts"], abs(p - m["position"]))
                    if m["max_counts"] > 48:
                        raise ValueError(f"ID{wid} 编码器偏移超过 48 计数")
                except (ValueError, TimeoutError):
                    m["ok"] = False
                    raise
            sweeps += 1
        sample = link.accept(cli.query(link.request().strip(), ("OP2,",)))
        if sample is None:
            raise ValueError("P2 应答校验失败或超过 80 ms")
        a = sample[1]
        samples.append(a)
        if len(samples) > 1 and (a[1] - samples[0][1]) & 0xffffffff >= 10000:
            break
        sleep_fn(max(0., .04 - (time.monotonic() - now)))
    first, last = samples[0], samples[-1]
    ms = (last[1]-first[1]) & 0xffffffff
    frames = (last[16]-first[16]) & 0xffffffff
    seq = (last[2]-first[2]) & 0xffff
    continuous = 10000 <= ms < 13000 and frames == seq and abs(ms-20*frames) <= 4
    for prev, cur in zip(samples, samples[1:]):
        step = (cur[2]-prev[2]) & 0xffff
        dt = (cur[1]-prev[1]) & 0xffffffff
        continuous &= (prev[15] == cur[15] and prev[17:] == cur[17:]
                       and (cur[16]-prev[16]) & 0xffffffff == step
                       and (ops_display.cadence(step, dt, True) if step else prev[1:12] == cur[1:12]))
    valid = all(a[12] and ((a[0]-a[1]) & 0xffffffff) < 80 for a in samples)
    dx, dy = ((last[i]-first[i])*.01 for i in (3, 4))
    peak = max(math.dist(a[3:5], first[3:5])*.01 for a in samples)
    def angle(i):
        return ((last[i]-first[i]+180000) % 360000-180000)*.001
    ok = bool(continuous and valid and last[13] and any(a[14] == 2 for a in samples))
    report["ops50"] = dict(ok=ok, ms=ms, frames=frames, samples=len(samples), sweeps=sweeps,
        continuous=bool(continuous), dx_mm=dx, dy_mm=dy, peak_mm=peak,
        raw_deg=angle(5), corrected_deg=angle(6), first=first, last=last,
        detail=f"{ms} ms, {len(samples)} 次快照, {sweeps} 轮巡检, 帧增量={frames}, 序号增量={seq}, "
               f"连续={bool(continuous)} 有效={valid} 校准={last[13]} 静止={last[14]} "
               f"ΔX={dx:+.2f} ΔY={dy:+.2f} 峰值={peak:.3f} mm 原始/补偿航向变化={angle(5):+.3f}/{angle(6):+.3f}°")
    if not ok:
        report["errors"].append("OPS50 连续性、有效性或静止校准未通过")


def _chassis_check(cli, report, sleep_fn):
    for key, name in (("ID5", "升降"), ("ID6", "伸缩"), ("DM_J4310", "回转")):
        report["motors"][key] = dict(name=f"{name} {key}", bus="CAN2", ok=False,
                                     skipped=True, detail="忽略 CAN2")
    for cmd in ("C", "S6", "O"):
        cli.query_empty_ack(cmd)
    if cli.query("L?", ("L",)) != "LENC1G":
        raise ValueError("开桥后 EN1 复核失败")
    for wid, code, name in WHEELS:
        m = dict(name=f"ID{wid} {name} {code}", bus="CAN1", ok=False, max_counts=0)
        report["motors"][f"ID{wid}"] = m
        try:
            m["position"] = _wheel_snapshot(cli, wid)
            try:
                line = cli.query(f"T00000{wid}002246B", (f"T00000{wid}00",))
                match = re.fullmatch(rf"T00000{wid}00424([0-9A-F]{{4}})6B", line)
                if not match:
                    raise ValueError(f"ID{wid} 0x24 应答异常 {line!r}")
                m["mv"] = int(match[1], 16)
            except TimeoutError:
                report["warnings"].append(f"ID{wid} 未收到可选 0x24 电压回包")
            m["detail"] = f"0 RPM pos={m['position']} VBUS={m.get('mv','N/A')} mV"
            if m.get("mv", 20000) < 20000:
                raise ValueError(f"ID{wid} 电压低于 20 V，{m['detail']}")
            m["ok"] = True
        except (TimeoutError, ValueError) as exc:
            m["detail"] = str(exc)
            report["errors"].append(str(exc))
    if not report["errors"]:
        _stationary_survey(cli, report, sleep_fn)
    diag = _parse_kv_line(cli.query("E", ("E,",)), "E")
    report["can1_esr"] = diag.get("ESR")
    if any(diag.get(k) != "00000000" for k in ("ESR","FAILSAFE")) or any(
            diag.get(k, "00000000") != "00000000" for k in ("WEXP","TXFAIL","RXOVF")):
        report["errors"].append(f"CAN1 轮询后异常：{diag}")


def wheel_details(cli, wid):
    def read(code):
        line = cli.query(f"T00000{wid}002{code}6B", (f"T00000{wid}004{code}",))
        if not re.fullmatch(f"T00000{wid}004{code}[0-9A-F]{{4}}6B", line):
            raise ValueError(f"ID{wid} 应答异常 {line}")
        return int(line[12:16], 16)

    mv, ma = read("24"), read("27")
    cli.send_raw(f"T00000{wid}003437A6B")
    if cli.read_line() != "Z":
        raise ValueError(f"ID{wid} 状态帧无确认")
    data = bytearray()
    for part in range(5):
        line = cli.read_line() or ""
        dlc = 8 if part < 4 else 2
        if not re.fullmatch(f"T00000{wid}0{part}{dlc}43[0-9A-F]{{{2*(dlc-1)}}}", line):
            raise ValueError(f"ID{wid} 系统状态分片异常 {line}")
        data.extend(bytes.fromhex(line[12:]))
    if data[:2] != b"\x1f\x09" or data[-1] != 0x6b or data[-3] & 63 != 3 or data[-2] & 12:
        raise ValueError(f"ID{wid} 状态异常 {data.hex()}")
    if any(data[14:16]) or not 20000 <= int.from_bytes(data[2:4], "big") <= 28000:
        raise ValueError(f"ID{wid} 非零速或系统电压异常 {data.hex()}")
    return dict(mv=mv, phase_ma=ma, enabled=data[-2] & 1, status=data.hex().upper())


def axis_details(cli, axis, sleep_fn):
    for _ in range(5):
        for wid, _, _ in WHEELS:
            if _parse_wheel_speed_frame(cli.query(f"T00000{wid}002356B", (f"T00000{wid}00535",)), wid) != 0:
                raise ValueError("无法确认四轮静止")
        u = parse_status(cli.query(f"UD{axis}", ("U,",)))
        if not u or u["fault"] or u["armed"] or u["va"]:
            raise ValueError("机构非空闲或存在故障")
        if u["ok"]:
            sleep_fn(.09)
            reply = _parse_kv_line(cli.query("UD?", ("UD,",)), "UD")
            if (reply.get("axis") != str(axis) or reply.get("valid") != "1"
                    or not re.fullmatch("250C[0-9A-F]{64}6B", reply.get("hex", ""))):
                raise ValueError(f"UD{axis} 无有效状态")
            raw = bytes.fromhex(reply["hex"])
            mv, bus_ma, phase_ma = struct.unpack_from(">HHH", raw, 2)
            return dict(mv=mv, phase_ma=phase_ma, bus_ma=bus_ma, status=reply["hex"])
        sleep_fn(.15)
    raise ValueError(f"UD{axis} 未受理")


def read_details(cli, report, sleep_fn):
    for i in range(1, 7):
        motor = report["motors"][f"ID{i}"]
        try:
            info = wheel_details(cli, i) if i <= 4 else axis_details(cli, i-4, sleep_fn)
            motor.update(info)
            motor["detail"] += f" {info['mv']}mV 相电流={info['phase_ma']}mA"
            if not 20000 <= info["mv"] <= 28000:
                raise ValueError(f"电压超出 20–28 V 范围 {info['mv']} mV")
        except (ValueError, TimeoutError) as exc:
            motor["ok"] = False
            report["errors"].append(f"ID{i} {exc}")


def run_readonly_check(ser, *, sleep_fn=time.sleep, ignore_can2=False, details=False) -> dict:
    """Execute the 7-motor + OPS50 read-only communication diagnostic."""
    cli = SerialLineClient(ser)
    cli.flush_input()

    report: dict = {
        "overall_ok": False,
        "ignore_can2": ignore_can2,
        "mcu": {},
        "can1_esr": None,
        "can2_esr": None,
        "vbus_v": None,
        "motors": {},
        "ops50": {"ok": False, "detail": "未检查"},
        "warnings": [],
        "errors": [],
    }

    identified = False
    try:
        # --- 1. STM32 handshake & latched fault check ---
        ver = cli.query("V", ("V",))
        cap = cli.query("L3", ("L",))
        identified = ver == "V1013" and cap in ("LENC1OPS50", "LENC1G")
        e_line = cli.query("E", ("E,",))
        e_kv = _parse_kv_line(e_line, "E")
        u_line = cli.query("U?", ("U,",))
        u_stat = parse_status(u_line)
        if not u_stat:
            raise ValueError(f"U? 状态解析失败：{u_line}")
        uf_line = cli.query("UF?", ("UF,",))
        uf_kv = _parse_kv_line(uf_line, "UF")

        is_ops50 = cap == "LENC1OPS50"
        report["mcu"] = {
            "version": ver,
            "capability": cap,
            "can1_flags": e_kv.get("FLAGS"),
            "can1_failsafe": e_kv.get("FAILSAFE"),
            "u_ready_hex": f"{u_stat['ready']:02X}",
            "u_fault": u_stat["fault"],
            "uf_source": uf_kv.get("source"),
            "uf_reason": uf_kv.get("reason"),
        }
        report["can1_esr"] = e_kv.get("ESR")

        if ver != "V1013":
            report["errors"].append(f"固件版本非预期：{ver}")
        if ignore_can2 and not is_ops50:
            report["errors"].append("底盘专用体检需要 EN1 + OPS50")
        if cap not in ("LENC1OPS50", "LENC1G"):
            report["errors"].append(f"固件能力标识非预期：{cap}")
        if e_kv.get("ESR") != "00000000" or e_kv.get("FAILSAFE") != "00000000":
            report["errors"].append(
                f"CAN1 初始状态异常：ESR={e_kv.get('ESR')} FAILSAFE={e_kv.get('FAILSAFE')}"
            )
        if e_kv.get("FLAGS") != "00000001" or e_kv.get("WEXP", "00000000") != "00000000":
            report["errors"].append(f"CAN1 未确认关桥或存在超时：{e_line}")
        if not u_stat["ok"] or u_stat["fault"] or u_stat["armed"] or u_stat["busy"] or u_stat["va"]:
            report["errors"].append(
                f"机构状态异常：{u_line}"
            )
        if any(uf_kv.get(k) != "NONE" for k in ("source", "reason", "why")):
            report["errors"].append(f"主控存在历史故障锁存：{uf_line}")

        # UL? CAN2 RAM diagnostic (present on LENC1OPS50 diagnostic build)
        has_ul_diag = False
        if is_ops50:
            ul_line = cli.query("UL?", ("UL,", "U,"))
            if ul_line.startswith("UL,"):
                has_ul_diag = True
                ul_d = can2_health.trace(ul_line)
                report["mcu"]["ul_at"] = ul_d["at"]
                esr_val = ul_d["esr"]
                report["can2_esr"] = f"{esr_val:08X}"
                if esr_val != 0:
                    rec = (esr_val >> 24) & 0xFF
                    tec = (esr_val >> 16) & 0xFF
                    lec = (esr_val >> 4) & 0x7
                    report["warnings" if ignore_can2 else "errors"].append(
                        f"CAN2 首次错误锁存：ESR={esr_val:08X} (REC={rec}, TEC={tec}, LEC={lec})"
                    )
                else:
                    try:
                        can2_health.confirm_gate(ul_d)
                    except ValueError as exc:
                        report["errors"].append(str(exc))
            else:
                can2_health.identify(ul_line)
                report["can2_esr"] = "N/A (non-diag)"

        # UT and UO? can schedule additional CAN2 reads in MP_GetDiagnostics.
        # A latched fault must stop the check before any such request.
        if report["errors"]:
            reason = "总线或主控预检未通过，未执行设备轮询"
            report["ops50"].update(skipped=True, detail=reason)
            devices = [(f"ID{i}", f"底盘 {cn} {code} (ID{i})", "CAN1 500k") for i, code, cn in WHEELS]
            devices.extend([("ID5", "升降 ID5", "CAN2 1M"), ("ID6", "伸缩 ID6", "CAN2 1M"),
                            ("DM_J4310", "回转 DM-J4310", "CAN2 1M")])
            for key, name, bus in devices:
                report["motors"][key] = dict(bus=bus, name=name, ok=False, skipped=True, detail=reason)
            return report

        if ignore_can2:
            try:
                _chassis_check(cli, report, sleep_fn)
            except (ValueError, TimeoutError, RuntimeError) as exc:
                report["errors"].append(str(exc))
            return report  # finally verifies closure before computing the scoped result

        # --- 2. CAN2 Mechanism Motors (DM-J4310 yaw, ID5 lift, ID6 extend) ---
        ut_line = cli.query("UT", ("UT,",))
        ut_kv = _parse_kv_line(ut_line, "UT")

        # 2a. DM-J4310 Yaw (read-only mode probe + cold/stopped VBUS register 0x3C)
        yaw_ready = bool(u_stat["ready"] & 1)
        ymv = int(ut_kv.get("ymv", "0"))
        ymode = int(ut_kv.get("ymode", "0"))
        yf = int(ut_kv.get("yf", "1"))
        cold = ymv == 0 and ymode == 0 and u_stat.get("js") == 0 and u_stat["ready"] == 1
        yaw_ok = yaw_ready and yf == 0 and (cold or (ymv == 1 and ymode == 3))
        if cold:
            report["warnings"].append("回转冷启动，模式未准备，通信另以 UNR3C 核验")
        if not yaw_ok:
            report["errors"].append(
                f"回转 DM-J4310 通信/状态异常：ready={int(yaw_ready)} ymv={ymv} ymode={ymode} yf={yf}"
            )
        report["motors"]["DM_J4310"] = {
            "bus": "CAN2 1M",
            "name": "回转 DM-J4310",
            "ok": yaw_ok,
            "detail": f"ready={int(yaw_ready)} mode={ymode}(verified={ymv}) fault={yf}",
        }

        # 2b. ID5 (Lift X35) & ID6 (Extend X28) via 3x UO? (or UT fallback)
        uo_samples = []
        if is_ops50:
            for idx in range(9):
                tok = 0x1201 + idx
                line = cli.query(f"UO?{tok:04X}", ("UO,",))
                dec = race_observation.decode(line, tok)
                if not dec:
                    raise ValueError(f"UO? 应答 CRC/格式异常：{line}")
                if dec["unsafe"] or dec["s0"] or dec["s1"] or dec["moving"]:
                    uo_samples.append(dec)
                    break
                if dec["sv"] == dec["pv"] == 3:
                    uo_samples.append(dec)
                    if len(uo_samples) >= 3 and all(
                            dec[key] != uo_samples[0][key] for key in ("st0", "st1", "pt0", "pt1")):
                        break
                else:
                    uo_samples.clear()
                sleep_fn(.12)
            if not uo_samples:
                uo_samples.append(dec)
        else:
            for idx in range(3):
                line = cli.query("UT", ("UT,",))
                kv = _parse_kv_line(line, "UT")
                uo_samples.append(
                    {
                        "tick": 0,
                        "unsafe": int(kv.get("pf", "0")) or int(kv.get("cf", "0")),
                        "sv": int(kv.get("sv", "0"), 16),
                        "pv": int(kv.get("pv", "0"), 16),
                        "s0": int(kv.get("s0", "0")),
                        "st0": int(kv.get("st0", "0")),
                        "pn0": int(kv.get("pn0", "0")),
                        "pm0": int(kv.get("pm0", "0")),
                        "pt0": int(kv.get("pt0", "0")),
                        "s1": int(kv.get("s1", "0")),
                        "st1": int(kv.get("st1", "0")),
                        "pn1": int(kv.get("pn1", "0")),
                        "pm1": int(kv.get("pm1", "0")),
                        "pt1": int(kv.get("pt1", "0")),
                    }
                )
                if idx < 2:
                    sleep_fn(0.11)

        if any(s["unsafe"] or s.get("moving") != uo_samples[0].get("moving") for s in uo_samples):
            report["errors"].append("机构观察异常或出现过非零测速")
        for bit_idx, key_id, name in ((0, "ID5", "升降 ID5 (X35)"), (1, "ID6", "伸缩 ID6 (X28)")):
            bit = 1 << bit_idx
            ready_bit = bool(u_stat["ready"] & (1 << (bit_idx + 1)))
            sv_ok = all((s["sv"] & bit) != 0 for s in uo_samples)
            pv_ok = all((s["pv"] & bit) != 0 for s in uo_samples)
            speeds = [s[f"s{bit_idx}"] for s in uo_samples]
            st_ticks = [s[f"st{bit_idx}"] for s in uo_samples]
            pt_ticks = [s[f"pt{bit_idx}"] for s in uo_samples]
            pos_vals = [
                s[f"pm{bit_idx}"] * (-1 if s[f"pn{bit_idx}"] else 1) for s in uo_samples
            ]
            advancing = len(uo_samples) >= 3 and len(set(st_ticks)) >= 2 and len(set(pt_ticks)) >= 2
            zero_spd = all(v == 0 for v in speeds)
            stable_pos = len(set(pos_vals)) == 1
            axis_ok = sv_ok and pv_ok and advancing and zero_spd and stable_pos
            if not axis_ok:
                report["errors"].append(
                    f"{name} 通信/静止检查异常：sv={int(sv_ok)} pv={int(pv_ok)} "
                    f"advancing={int(advancing)} speeds={[v / 10 for v in speeds]} pos={pos_vals}"
                )
            report["motors"][key_id] = {
                "bus": "CAN2 1M",
                "name": name,
                "ok": axis_ok,
                "detail": (
                    f"ready={int(ready_bit)} sv={int(sv_ok)} pv={int(pv_ok)} "
                    f"rpm={speeds[-1] / 10:+.1f} pos={pos_vals[-1]} advancing={int(advancing)}"
                ),
            }

        # Re-check UL? after CAN2 polling to catch any new CAN2 error
        if has_ul_diag:
            ul_after = can2_health.trace(cli.query("UL?", ("UL,",)))
            report["can2_esr"] = f"{ul_after['esr']:08X}"
            if ul_after["esr"] != 0:
                e_val = ul_after["esr"]
                msg = (
                    f"CAN2 轮询后出现错误：ESR={e_val:08X} "
                    f"(REC={(e_val >> 24) & 0xFF}, TEC={(e_val >> 16) & 0xFF}, LEC={(e_val >> 4) & 0x7})"
                )
                if msg not in report["errors"]:
                    report["errors"].append(msg)

        # --- 3. CAN1 4 Chassis Mecanum Wheels (read-only 0x35 + 0x36) ---
        can_safe_to_open = (
            not report["errors"] and e_kv.get("ESR") == "00000000"
            and e_kv.get("FAILSAFE") == "00000000"
            and (report["can2_esr"] in (None, "00000000", "N/A (non-diag)"))
        )
        if not can_safe_to_open:
            for wid, wcode, wcn in WHEELS:
                report["motors"][f"ID{wid}"] = {
                    "bus": "CAN1 500k",
                    "name": f"底盘 {wcn} {wcode} (ID{wid})",
                    "ok": False,
                    "skipped": True,
                    "detail": "机构或总线预检失败，已跳过 CAN1 开桥",
                }
        else:
            cli.query_empty_ack("C")
            cli.query_empty_ack("S6")
            cli.query_empty_ack("O")

            l_reply = cli.query("L?", ("L",))
            report["mcu"]["l_reply"] = l_reply

            for wid, wcode, wcn in WHEELS:
                wkey = f"ID{wid}"
                wname = f"底盘 {wcn} {wcode} (ID{wid})"
                try:
                    spd_line = cli.query(f"T00000{wid}002356B", (f"T00000{wid}00535",))
                    rpm = _parse_wheel_speed_frame(spd_line, wid)
                    pos_line = cli.query(f"T00000{wid}002366B", (f"T00000{wid}00736",))
                    pos = _parse_wheel_pos_frame(pos_line, wid)
                    if rpm is None or pos is None:
                        raise ValueError(f"帧解析失败：spd={spd_line!r} pos={pos_line!r}")
                    w_ok = rpm == 0
                    if not w_ok:
                        report["errors"].append(f"{wname} 静止时非零转速：{rpm} RPM")
                    report["motors"][wkey] = {
                        "bus": "CAN1 500k",
                        "name": wname,
                        "ok": w_ok,
                        "detail": f"rpm={rpm} pos={pos}",
                    }
                except (TimeoutError, ValueError) as exc:
                    report["errors"].append(f"{wname} 通信失败：{exc}")
                    report["motors"][wkey] = {
                        "bus": "CAN1 500k",
                        "name": wname,
                        "ok": False,
                        "detail": str(exc),
                    }

            e_after = _parse_kv_line(cli.query("E", ("E,",)), "E")
            report["can1_esr"] = e_after.get("ESR")
            if e_after.get("ESR") != "00000000" or e_after.get("FAILSAFE") != "00000000":
                report["errors"].append(
                    f"CAN1 查询后状态异常：ESR={e_after.get('ESR')} FAILSAFE={e_after.get('FAILSAFE')}"
                )

            # --- 4. OPS50 Telemetry Check (5 samples @ ~60ms) ---
            if is_ops50:
                lg_rep = cli.query("LG", ("LG,",))
                if lg_rep != "LG,OK":
                    report["errors"].append(f"OPS50 绑定失败：{lg_rep}")
                    report["ops50"] = {"ok": False, "detail": f"LG 返回 {lg_rep}"}
                else:
                    link = ops_display.OpsLink(fast=True)
                    poses = []
                    for idx in range(5):
                        q = link.request()
                        line = cli.query(q.strip(), ("OP2,",))
                        sample = link.accept(line)
                        if sample is not None:
                            poses.append(sample[1])
                        if idx < 4:
                            sleep_fn(0.06)
                    if len(poses) >= 2:
                        first_p, last_p = poses[0], poses[-1]
                        seq_delta = (last_p[2] - first_p[2]) & 0xFFFF
                        x_mm = last_p[3] * 0.01
                        y_mm = last_p[4] * 0.01
                        yaw_deg = last_p[6] * 0.001
                        cal_ok = bool(last_p[12] and last_p[13])
                        ops_ok = len(poses) == 5 and all(
                            p[12] and ((p[0]-p[1]) & 0xffffffff) < 80 for p in poses
                        ) and all(
                            ((b[16]-a[16]) & 0xffffffff) == ((b[2]-a[2]) & 0xffff)
                            and a[15] == b[15] and a[17:] == b[17:]
                            and ops_display.cadence((b[2]-a[2]) & 0xffff, (b[1]-a[1]) & 0xffffffff, True)
                            for a,b in zip(poses, poses[1:]))
                        if ops_ok and not cal_ok:
                            report["warnings"].append(f"OPS50 尚未校准，零偏估计 {last_p[7]/1000:+.3f} mdeg/s，禁用赛速")
                        if not ops_ok:
                            report["errors"].append(
                                f"OPS50 帧计数或校准状态异常：seq_delta={seq_delta} cal={cal_ok}"
                            )
                        report["ops50"] = {
                            "ok": ops_ok, "cal": cal_ok, "bias_mdeg_s": last_p[7]/1000,
                            "detail": (
                                f"samples={len(poses)}/5 seq_delta={seq_delta} "
                                f"X={x_mm:.2f}mm Y={y_mm:.2f}mm yaw={yaw_deg:.3f}° cal={int(cal_ok)}"
                            ),
                        }
                    else:
                        report["errors"].append(f"OPS50 有效回包不足：{len(poses)}/5")
                        report["ops50"] = {"ok": False, "detail": f"仅收到 {len(poses)}/5 有效帧"}
            else:
                report["ops50"] = {"ok": True, "detail": "当前固件无 OPS50（LENC1G）"}

            if not report["errors"]:
                dm = report["motors"]["DM_J4310"]
                try:
                    if has_ul_diag:
                        can2_health.confirm_gate(can2_health.trace(cli.query("UL?", ("UL,",))))
                    vbus = _read_vbus(cli, sleep_fn)
                    report["vbus_v"] = vbus
                    if not 20.0 <= vbus <= 28.0:
                        raise ValueError(f"母线电压异常：{vbus:.5f} V（需 20–28 V）")
                except (TimeoutError, ValueError) as exc:
                    dm["ok"] = False
                    report["errors"].append(f"VBUS 核验失败：{exc}")

            if details and not report["errors"]:
                read_details(cli, report, sleep_fn)

    finally:
        # An open command may have succeeded even when its ACK was lost.
        if identified:
            report["mcu"]["can1_closed"] = False
            try:
                cli.query_empty_ack("C")
            except (OSError, ValueError, RuntimeError) as exc:
                report["errors"].append(f"CAN1 关桥应答异常：{exc}")
            closed = _parse_kv_line(cli.query("E", ("E,",)), "E")
            report["mcu"]["can1_closed"] = closed.get("FLAGS") == "00000001"
            if not report["mcu"]["can1_closed"]:
                report["errors"].append(f"CAN1 关桥未确认：FLAGS={closed.get('FLAGS')}")
            if closed.get("ESR") != "00000000" or closed.get("FAILSAFE") != "00000000":
                report["errors"].append(f"CAN1 关桥后状态异常：{closed}")
            report["mcu"]["closed_flags"] = closed.get("FLAGS")
            if ignore_can2:
                report["overall_ok"] = (not report["errors"] and report["ops50"]["ok"]
                    and all(report["motors"].get(f"ID{i}", {}).get("ok") for i in range(1,5)))
            elif report.get("can2_esr") == "00000000":
                final = can2_health.trace(cli.query("UL?", ("UL,",)))
                report["can2_esr"] = f"{final['esr']:08X}"
                try:
                    can2_health.confirm_gate(final)
                except ValueError as exc:
                    report["errors"].append(str(exc))

    all_motors_ok = len(report["motors"]) == 7 and all(m["ok"] for m in report["motors"].values())
    report["overall_ok"] = all_motors_ok and report["ops50"]["ok"] and not report["errors"]
    return report


def format_report(report: dict) -> str:
    lines = [
        "=== 四轮 + OPS50 只读体检（忽略 CAN2） ===" if report.get("ignore_can2") else "=== 全车 7 电机 + OPS50 只读通信体检结果 ===",
        f"主控固件: {report['mcu'].get('version')} / {report['mcu'].get('capability')} | "
        f"CAN1 ESR={report['can1_esr']} | CAN2 ESR={report['can2_esr']} | "
        f"母线电压={report['vbus_v'] if report['vbus_v'] is not None else 'N/A'} V",
        f"CAN1 关桥确认: {report['mcu'].get('can1_closed', False)} FLAGS={report['mcu'].get('closed_flags')}",
        "",
        f"{'设备':<20} {'总线':<10} {'状态':<6} {'详情'}",
        "-" * 78,
    ]
    order = ("ID1", "ID2", "ID3", "ID4", "ID5", "ID6", "DM_J4310")
    for k in order:
        m = report["motors"].get(k)
        if not m:
            continue
        badge = "SKIP" if m.get("skipped") else "PASS" if m["ok"] else "FAIL"
        lines.append(f"{m['name']:<18} {m['bus']:<10} {badge:<6} {m['detail']}")
    ops = report["ops50"]
    badge = "SKIP" if ops.get("skipped") else "PASS" if ops["ok"] else "FAIL"
    lines.append(
        f"{'OPS50 定位':<18} {'USART3':<10} {badge:<6} {ops['detail']}"
    )
    for warning in report["warnings"]:
        lines.append(f"警告：{warning}")
    if report["errors"]:
        lines.append("")
        lines.append("发现异常：")
        for err in report["errors"]:
            lines.append(f"  - {err}")
    lines.append("")
    scope = "仅四轮和 OPS50，未验证机构" if report.get("ignore_can2") else "全车只读检查"
    lines.append(f"结论: PASS（{scope}）" if report["overall_ok"] else "结论: FAIL（存在通信或总线异常）")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False,
        description="全车 7 电机 + OPS50 只读零动作通信检测（强制校核 collab/HARDWARE_GATE.md）"
    )
    parser.add_argument("--port", default="COM9", help="串口号（默认 COM9）")
    parser.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    parser.add_argument("--gate", default=None, help="门禁文件路径（默认 collab/HARDWARE_GATE.md）")
    parser.add_argument("--json", action="store_true", help="以 JSON 格式输出完整结果")
    parser.add_argument("--ignore-can2", action="store_true", help="只检查四轮与 OPS50，跳过机构轮询")
    parser.add_argument("--details", action="store_true", help="双 CAN 固件追加轮端状态及 UD 电压电流")
    args = parser.parse_args(argv)

    try:
        check_hardware_gate(Path(args.gate) if args.gate else None)
        if args.gate:
            check_hardware_gate()  # An additional gate cannot authorize a locked project.
    except GateError as exc:
        print(f"[硬件门禁拦截] {exc}", file=sys.stderr)
        return GATE_EXIT_CODE

    import serial  # Imported only AFTER hardware gate passes

    ser = serial.Serial(None, args.baud, timeout=0.30, write_timeout=0.20)
    ser.dtr = ser.rts = False
    ser.port = args.port
    with ser:
        time.sleep(0.15)
        result = run_readonly_check(ser, ignore_can2=args.ignore_can2, details=args.details)

    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        print(format_report(result))
    return 0 if result["overall_ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
