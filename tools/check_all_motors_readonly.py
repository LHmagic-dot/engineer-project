"""Strictly read-only, zero-motion communication check for all 7 motors + OPS50.

Enforces collab/HARDWARE_GATE.md before opening any serial port.
Never sends motion, enable, arm, or reset commands. Always closes CAN1 (`C`) on exit.
"""
from __future__ import annotations

import argparse
import binascii
from datetime import datetime
import json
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


def run_readonly_check(ser, *, sleep_fn=time.sleep) -> dict:
    """Execute the 7-motor + OPS50 read-only communication diagnostic."""
    cli = SerialLineClient(ser)
    cli.flush_input()

    report: dict = {
        "overall_ok": False,
        "mcu": {},
        "can1_esr": None,
        "can2_esr": None,
        "vbus_v": None,
        "motors": {},
        "ops50": {"ok": False, "detail": "未检查"},
        "warnings": [],
        "errors": [],
    }

    bridge_opened = False
    try:
        # --- 1. STM32 handshake & latched fault check ---
        ver = cli.query("V", ("V",))
        cap = cli.query("L3", ("L",))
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
        if cap not in ("LENC1OPS50", "LENC1G"):
            report["errors"].append(f"固件能力标识非预期：{cap}")
        if e_kv.get("ESR") != "00000000" or e_kv.get("FAILSAFE") != "00000000":
            report["errors"].append(
                f"CAN1 初始状态异常：ESR={e_kv.get('ESR')} FAILSAFE={e_kv.get('FAILSAFE')}"
            )
        if u_stat["fault"] or u_stat["armed"] or u_stat["busy"]:
            report["errors"].append(
                f"机构状态异常：fault={u_stat['fault']} armed={u_stat['armed']} busy={u_stat['busy']}"
            )
        if uf_kv.get("source") != "NONE" or uf_kv.get("reason") != "NONE":
            report["errors"].append(
                f"主控存在历史故障锁存：source={uf_kv.get('source')} reason={uf_kv.get('reason')}"
            )

        # UL? CAN2 RAM diagnostic (present on LENC1OPS50 diagnostic build)
        has_ul_diag = False
        if is_ops50:
            ul_line = cli.query("UL?", ("UL,", "U,"))
            if ul_line.startswith("UL,"):
                has_ul_diag = True
                ul_d = can2_health.trace(ul_line)
                esr_val = ul_d["esr"]
                report["can2_esr"] = f"{esr_val:08X}"
                if esr_val != 0:
                    rec = (esr_val >> 24) & 0xFF
                    tec = (esr_val >> 16) & 0xFF
                    lec = (esr_val >> 4) & 0x7
                    report["errors"].append(
                        f"CAN2 存在总线错误：ESR={esr_val:08X} (REC={rec}, TEC={tec}, LEC={lec})"
                    )
            else:
                report["can2_esr"] = "N/A (non-diag)"

        # --- 2. CAN2 Mechanism Motors (DM-J4310 yaw, ID5 lift, ID6 extend) ---
        ut_line = cli.query("UT", ("UT,",))
        ut_kv = _parse_kv_line(ut_line, "UT")

        # 2a. DM-J4310 Yaw (read-only mode probe + cold/stopped VBUS register 0x3C)
        yaw_ready = bool(u_stat["ready"] & 1)
        ymv = int(ut_kv.get("ymv", "0"))
        ymode = int(ut_kv.get("ymode", "0"))
        yf = int(ut_kv.get("yf", "1"))
        vbus_v = None
        vbus_note = "未回读"
        try:
            unr_req = cli.query("UNR3C", ("UNR,",))
            unr_req_kv = _parse_kv_line(unr_req, "UNR")
            if unr_req_kv.get("ok") == "1":
                sleep_fn(0.08)
                unr_rep = cli.query("UNR?", ("UNR,",))
                unr_rep_kv = _parse_kv_line(unr_rep, "UNR")
                if unr_rep_kv.get("valid") == "1" and unr_rep_kv.get("reg") == "60":
                    vbus_v = round(_decode_ieee_float_u32(unr_rep_kv["raw"]), 3)
                    report["vbus_v"] = vbus_v
                    vbus_note = f"{vbus_v:.2f} V"
                else:
                    vbus_note = f"valid={unr_rep_kv.get('valid')}"
            else:
                vbus_note = "UNR3C 未受理（可能不在冷启动/停机窗）"
        except (TimeoutError, ValueError) as exc:
            vbus_note = f"读取失败：{exc}"

        yaw_ok = yaw_ready and (ymv == 1) and (ymode == 3) and (yf == 0)
        if vbus_v is not None and vbus_v < 20.0:
            yaw_ok = False
            report["errors"].append(f"母线电压过低：{vbus_v:.2f} V（需 ≥ 20.0 V）")
        if not yaw_ok and (vbus_v is None or vbus_v >= 20.0):
            report["errors"].append(
                f"回转 DM-J4310 通信/状态异常：ready={int(yaw_ready)} ymv={ymv} ymode={ymode} yf={yf}"
            )
        report["motors"]["DM_J4310"] = {
            "bus": "CAN2 1M",
            "name": "回转 DM-J4310",
            "ok": yaw_ok,
            "detail": f"ready={int(yaw_ready)} mode={ymode}(verified={ymv}) fault={yf} VBUS={vbus_note}",
        }

        # 2b. ID5 (Lift X35) & ID6 (Extend X28) via 3x UO? (or UT fallback)
        uo_samples = []
        if is_ops50:
            for idx in range(3):
                tok = 0x1201 + idx
                line = cli.query(f"UO?{tok:04X}", ("UO,",))
                dec = race_observation.decode(line, tok)
                if not dec:
                    raise ValueError(f"UO? 应答 CRC/格式异常：{line}")
                uo_samples.append(dec)
                if idx < 2:
                    sleep_fn(0.11)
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
            advancing = (len(set(st_ticks)) >= 2) or (len(set(pt_ticks)) >= 2)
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
            e_kv.get("ESR") == "00000000"
            and e_kv.get("FAILSAFE") == "00000000"
            and (report["can2_esr"] in (None, "00000000", "N/A (non-diag)"))
        )
        if not can_safe_to_open:
            for wid, wcode, wcn in WHEELS:
                report["motors"][f"ID{wid}"] = {
                    "bus": "CAN1 500k",
                    "name": f"底盘 {wcn} {wcode} (ID{wid})",
                    "ok": False,
                    "detail": "因总线初始报错，已跳过 CAN1 开桥",
                }
        else:
            cli.query_empty_ack("C")
            cli.query_empty_ack("S6")
            cli.query_empty_ack("O")
            bridge_opened = True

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
                        ops_ok = cal_ok and seq_delta > 0
                        if not ops_ok:
                            report["errors"].append(
                                f"OPS50 帧计数或校准状态异常：seq_delta={seq_delta} cal={cal_ok}"
                            )
                        report["ops50"] = {
                            "ok": ops_ok,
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

    finally:
        if bridge_opened:
            try:
                cli.send_raw("C")
                cli.read_line(64)
            except Exception:
                pass

    all_motors_ok = len(report["motors"]) == 7 and all(m["ok"] for m in report["motors"].values())
    report["overall_ok"] = all_motors_ok and report["ops50"]["ok"] and not report["errors"]
    return report


def format_report(report: dict) -> str:
    lines = [
        "=== 全车 7 电机 + OPS50 只读通信体检结果 ===",
        f"主控固件: {report['mcu'].get('version')} / {report['mcu'].get('capability')} | "
        f"CAN1 ESR={report['can1_esr']} | CAN2 ESR={report['can2_esr']} | "
        f"母线电压={report['vbus_v'] if report['vbus_v'] is not None else 'N/A'} V",
        "",
        f"{'设备':<20} {'总线':<10} {'状态':<6} {'详情'}",
        "-" * 78,
    ]
    order = ("ID1", "ID2", "ID3", "ID4", "ID5", "ID6", "DM_J4310")
    for k in order:
        m = report["motors"].get(k)
        if not m:
            continue
        badge = "PASS" if m["ok"] else "FAIL"
        lines.append(f"{m['name']:<18} {m['bus']:<10} {badge:<6} {m['detail']}")
    ops = report["ops50"]
    lines.append(
        f"{'OPS50 定位':<18} {'USART3':<10} {'PASS' if ops['ok'] else 'FAIL':<6} {ops['detail']}"
    )
    if report["errors"]:
        lines.append("")
        lines.append("发现异常：")
        for err in report["errors"]:
            lines.append(f"  - {err}")
    lines.append("")
    lines.append("结论: PASS（全部正常，未下发任何运动指令）" if report["overall_ok"] else "结论: FAIL（存在通信或总线异常）")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="全车 7 电机 + OPS50 只读零动作通信检测（强制校核 collab/HARDWARE_GATE.md）"
    )
    parser.add_argument("--port", default="COM9", help="串口号（默认 COM9）")
    parser.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    parser.add_argument("--gate", default=None, help="门禁文件路径（默认 collab/HARDWARE_GATE.md）")
    parser.add_argument("--json", action="store_true", help="以 JSON 格式输出完整结果")
    args = parser.parse_args(argv)

    try:
        check_hardware_gate(Path(args.gate) if args.gate else None)
    except GateError as exc:
        print(f"[硬件门禁拦截] {exc}", file=sys.stderr)
        return GATE_EXIT_CODE

    import serial  # Imported only AFTER hardware gate passes

    with serial.Serial(args.port, args.baud, timeout=0.30, write_timeout=0.20) as ser:
        ser.dtr = False
        ser.rts = False
        time.sleep(0.15)
        result = run_readonly_check(ser)

    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        print(format_report(result))
    return 0 if result["overall_ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
