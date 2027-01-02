"""Offline unit tests for tools/check_all_motors_readonly.py (no real serial)."""
import binascii
from datetime import datetime
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "tools", ROOT / "pc_remote"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import check_all_motors_readonly as chk  # noqa: E402


def _crc_frame(body: str) -> bytes:
    crc = binascii.crc_hqx(body.encode("ascii"), 0xFFFF)
    return f"{body},{crc:04X}\r".encode("ascii")


def _float_hex(val: float) -> str:
    return f"{struct.unpack('<I', struct.pack('<f', val))[0]:08X}"


class FakeVehicleSerial:
    """Deterministic fake STM32 EN1 OPS50 serial device for read-only check tests."""

    def __init__(
        self,
        *,
        vbus_v: float = 23.4,
        can2_esr: int = 0,
        missing_wheel: int | None = None,
        lift_rpm10: int = 0,
    ):
        self.vbus_v = vbus_v
        self.can2_esr = can2_esr
        self.missing_wheel = missing_wheel
        self.lift_rpm10 = lift_rpm10
        self.sent: list[str] = []
        self._rx_queue: list[bytes] = []
        self._tick = 10000
        self._ops_seq = 100
        self._ops_frames = 500
        self.closed_can1 = False

    def reset_input_buffer(self):
        self._rx_queue.clear()

    def write(self, data: bytes) -> int:
        cmd = data.decode("ascii").rstrip("\r")
        self.sent.append(cmd)
        self._tick += 100
        self._respond(cmd)
        return len(data)

    def read_until(self, expected: bytes = b"\r", size: int | None = None) -> bytes:
        if not self._rx_queue:
            return b""
        return self._rx_queue.pop(0)

    def _respond(self, cmd: str) -> None:
        if cmd == "V":
            self._rx_queue.append(b"V1013\r")
        elif cmd == "L3":
            self._rx_queue.append(b"LENC1OPS50\r")
        elif cmd == "E":
            self._rx_queue.append(b"E,ESR=00000000,FAILSAFE=00000000,FLAGS=00000001\r")
        elif cmd == "U?":
            self._rx_queue.append(
                b"U,ok=1,ready=07,armed=0,fault=0,axis=255,token=00000000,seq=0000,"
                b"neg=00,pos=00,busy=0,hold=07,vec=07,va=0,vs=0000,vm=00,xhost=1,"
                b"yprobe=0,yctrl=3,ymax=5000,uack=1,mix=1,vd=0,jh=1,vp=1,sr=1,js=0,zw=0\r"
            )
        elif cmd == "UF?":
            self._rx_queue.append(
                b"UF,source=NONE,reason=NONE,axis=255,at=0,mr=NONE,ma=255,mt=0,"
                b"pv=NONE,pa=255,pt=0,why=NONE,wheel=0,rpm=0,age=0\r"
            )
        elif cmd == "UL?":
            body = (
                f"UL,ok=1,id=0,run=0,why=0,total=0,event=0,tx=0,rx=0,"
                f"esr={self.can2_esr:08X},at={self._tick}"
            )
            self._rx_queue.append(_crc_frame(body))
        elif cmd == "UT":
            self._rx_queue.append(
                f"UT,pf=0,cf=0,stop=00,z0=2,z1=2,sv=03,pv=03,s0={self.lift_rpm10},s1=0,"
                f"st0={self._tick - 20},st1={self._tick - 25},pm0=0,pn0=0,pt0={self._tick - 20},"
                f"pm1=0,pn1=0,pt1={self._tick - 25},ys=0,yf=0,yv=0,yp=0,yvel=0,yt=0,yrx=0,"
                f"ymode=3,ymv=1\r".encode("ascii")
            )
        elif cmd == "UNR3C":
            self._rx_queue.append(f"UNR,ok=1,valid=0,reg=60,raw=00000000,at={self._tick}\r".encode("ascii"))
        elif cmd == "UNR?":
            self._rx_queue.append(
                f"UNR,ok=1,valid=1,reg=60,raw={_float_hex(self.vbus_v)},at={self._tick - 97}\r".encode("ascii")
            )
        elif cmd.startswith("UO?"):
            tok = cmd[3:]
            t = self._tick
            body = (
                f"UO,{tok},{t},0,3,3,0,"
                f"{self.lift_rpm10},{t - 20},0,0,{t - 20},"
                f"0,{t - 25},0,0,{t - 25},"
                f"0,0,0,0,0"
            )
            self._rx_queue.append(_crc_frame(body))
        elif cmd in ("C", "S6", "O"):
            if cmd == "C":
                self.closed_can1 = True
            elif cmd == "O":
                self.closed_can1 = False
            self._rx_queue.append(b"\r")
        elif cmd == "L?":
            self._rx_queue.append(b"LENC1G\r")
        elif cmd == "LG":
            self._rx_queue.append(b"LG,OK\r")
        elif cmd.startswith("T00000") and cmd.endswith("002356B"):
            wid = int(cmd[6])
            if wid != self.missing_wheel:
                self._rx_queue.append(f"T00000{wid}005350000006B\r".encode("ascii"))
        elif cmd.startswith("T00000") and cmd.endswith("002366B"):
            wid = int(cmd[6])
            if wid != self.missing_wheel:
                self._rx_queue.append(f"T00000{wid}0073600000012346B\r".encode("ascii"))
        elif cmd.startswith("P2"):
            tok = cmd[2:]
            self._ops_seq = (self._ops_seq + 3) & 0xFFFF
            self._ops_frames += 3
            t = self._tick
            # OP2,<tok>,22 ints matching ops_display.parse
            # a[0]=mcu_tick, a[1]=ops_tick, a[2]=seq, a[3..4]=x,y(0.01mm), a[5..6]=raw/comp yaw(mdeg),
            # a[7]=bias, a[8..11]=vel/acc, a[12]=valid, a[13]=cal, a[14]=still_state(2), a[15]=epoch,
            # a[16]=frames, a[17..21]=zeros
            ops_tick = self._ops_frames * 20
            body = (
                f"OP2,{tok},{ops_tick + 10},{ops_tick},{self._ops_seq},"
                f"0,0,0,0,0,0,0,0,0,1,1,2,1,{self._ops_frames},0,0,0,0,0"
            )
            self._rx_queue.append(_crc_frame(body))


class TestCheckAllMotorsReadonly(unittest.TestCase):
    def test_gate_blocks_when_locked_or_expired(self):
        with tempfile.TemporaryDirectory() as td:
            gate = Path(td) / "HARDWARE_GATE.md"
            gate.write_text("authorized: no\nexpires: -\n", encoding="utf-8")
            with self.assertRaises(chk.GateError):
                chk.check_hardware_gate(gate, now=datetime(2027, 1, 1, 22, 0))

            gate.write_text("authorized: yes\nexpires: 2027-01-01 21:59\n", encoding="utf-8")
            with self.assertRaises(chk.GateError):
                chk.check_hardware_gate(gate, now=datetime(2027, 1, 1, 22, 0))

            gate.write_text("authorized: yes\nexpires: 2027-01-02 02:00\n", encoding="utf-8")
            res = chk.check_hardware_gate(gate, now=datetime(2027, 1, 1, 22, 0))
            self.assertTrue(res["authorized"])

    def test_main_refuses_without_opening_serial(self):
        with tempfile.TemporaryDirectory() as td:
            gate = Path(td) / "HARDWARE_GATE.md"
            gate.write_text("authorized: no\nexpires: -\n", encoding="utf-8")
            with patch.dict(sys.modules, {"serial": None}):
                rc = chk.main(["--port", "COM9", "--gate", str(gate)])
            self.assertEqual(rc, chk.GATE_EXIT_CODE)

    def test_healthy_vehicle_passes_and_sends_only_readonly_commands(self):
        fake = FakeVehicleSerial(vbus_v=23.4)
        res = chk.run_readonly_check(fake, sleep_fn=lambda _: None)
        self.assertTrue(res["overall_ok"], res["errors"])
        self.assertTrue(fake.closed_can1)
        self.assertAlmostEqual(res["vbus_v"], 23.4, places=2)
        self.assertEqual(len(res["motors"]), 7)
        for m in res["motors"].values():
            self.assertTrue(m["ok"], m)
        self.assertTrue(res["ops50"]["ok"])
        i = fake.sent.index("UNR3C")
        self.assertLess(fake.sent.index("O"), i)
        self.assertEqual(fake.sent[i-4:i], [f"T00000{j}002356B" for j in range(1,5)])
        # Ensure zero motion/enable/reset commands were ever transmitted
        forbidden_prefixes = ("UA", "UB", "UH", "UJ", "UW", "UR", "ULOG")
        for cmd in fake.sent:
            self.assertFalse(cmd.startswith(forbidden_prefixes), f"Forbidden cmd: {cmd}")
            if cmd.startswith("T"):
                self.assertIn(cmd[10:12], ("35", "36"), f"Non-readonly CAN frame: {cmd}")

    def test_missing_wheel_fails_and_still_closes_can1(self):
        fake = FakeVehicleSerial(missing_wheel=3)
        res = chk.run_readonly_check(fake, sleep_fn=lambda _: None)
        self.assertFalse(res["overall_ok"])
        self.assertTrue(fake.closed_can1)
        self.assertFalse(res["motors"]["ID3"]["ok"])
        self.assertTrue(res["motors"]["ID1"]["ok"])
        self.assertNotIn("UNR3C", fake.sent)

    def test_can2_esr_error_skips_can1_open_and_fails(self):
        fake = FakeVehicleSerial(can2_esr=0x09000020)
        res = chk.run_readonly_check(fake, sleep_fn=lambda _: None)
        self.assertFalse(res["overall_ok"])
        self.assertNotIn("O", fake.sent)
        self.assertEqual(res["can2_esr"], "09000020")
        self.assertEqual(fake.sent, ["V","L3","E","U?","UF?","UL?","C","E"])
        self.assertTrue(res["mcu"]["can1_closed"])
        self.assertIsNone(res["vbus_v"])
        self.assertEqual(chk.format_report(res).count("SKIP"), 8)

    def test_lost_open_ack_still_closes_and_verifies(self):
        class LostOpenAck(FakeVehicleSerial):
            def _respond(self, cmd):
                super()._respond(cmd)
                if cmd == "O":
                    self._rx_queue.clear()
        fake = LostOpenAck()
        with self.assertRaises(TimeoutError):
            chk.run_readonly_check(fake, sleep_fn=lambda _: None)
        self.assertTrue(fake.closed_can1)
        self.assertEqual(fake.sent[-3:], ["C","E","UL?"])

    def test_close_ack_without_closed_flag_fails(self):
        class StillOpen(FakeVehicleSerial):
            def _respond(self, cmd):
                super()._respond(cmd)
                if cmd == "E" and self.sent[-2:] == ["C","E"]:
                    self._rx_queue[-1] = self._rx_queue[-1].replace(b"FLAGS=00000001", b"FLAGS=00000003")
        res = chk.run_readonly_check(StillOpen(), sleep_fn=lambda _: None)
        self.assertFalse(res["overall_ok"])
        self.assertFalse(res["mcu"]["can1_closed"])

    def test_low_or_invalid_vbus_fails(self):
        for voltage in (19.4, 19.9999, float("nan"), float("inf")):
            with self.subTest(voltage=voltage):
                fake = FakeVehicleSerial(vbus_v=voltage)
                res = chk.run_readonly_check(fake, sleep_fn=lambda _: None)
                self.assertFalse(res["overall_ok"])
                self.assertFalse(res["motors"]["DM_J4310"]["ok"])
                self.assertTrue(fake.closed_can1)

    def test_vbus_needs_fresh_zero_wheels_and_time_matched_reply(self):
        class InvalidProof(FakeVehicleSerial):
            def _respond(self, cmd):
                super()._respond(cmd)
                if case == "moving" and cmd == "T000002002356B" and self.sent.count(cmd) == 2:
                    self._rx_queue[-1] = b"T000002005350000016B\r"
                elif case == "stale" and cmd == "UNR?":
                    self._rx_queue[-1] = f"UNR,ok=1,valid=1,reg=60,raw=41C00000,at={self._tick}\r".encode()
                elif case == "refused" and cmd == "UNR3C":
                    self._rx_queue[-1] = b"UNR,ok=0,valid=0,reg=0,raw=00000000,at=0\r"
        for case in ("moving", "stale", "refused"):
            with self.subTest(case=case):
                fake = InvalidProof()
                res = chk.run_readonly_check(fake, sleep_fn=lambda _: None)
                self.assertFalse(res["overall_ok"])
                self.assertIsNone(res["vbus_v"])
                self.assertTrue(fake.closed_can1)
                if case == "moving":
                    self.assertNotIn("UNR3C", fake.sent)

    def test_nonzero_lift_stops_before_voltage_query(self):
        fake = FakeVehicleSerial(lift_rpm10=1)
        res = chk.run_readonly_check(fake, sleep_fn=lambda _: None)
        self.assertFalse(res["overall_ok"])
        self.assertFalse(res["motors"]["ID5"]["ok"])
        self.assertNotIn("UNR3C", fake.sent)
        self.assertNotIn("O", fake.sent)
        self.assertTrue(fake.closed_can1)

    def test_cold_boot_yaw_and_uncalibrated_ops50_pass_with_warnings(self):
        class ColdBootVehicle(FakeVehicleSerial):
            def _respond(self, cmd: str) -> None:
                if cmd == "U?":
                    self._rx_queue.append(
                        b"U,ok=1,ready=01,armed=0,fault=0,axis=255,token=00000000,seq=0000,"
                        b"neg=00,pos=00,busy=0,hold=07,vec=07,va=0,vs=0000,vm=00,xhost=1,"
                        b"yprobe=0,yctrl=3,ymax=5000,uack=1,mix=1,vd=0,jh=1,vp=1,sr=1,js=0,zw=0\r"
                    )
                elif cmd == "UT":
                    self._rx_queue.append(
                        f"UT,pf=0,cf=0,stop=00,z0=2,z1=2,sv=03,pv=03,s0=0,s1=0,"
                        f"st0={self._tick - 20},st1={self._tick - 25},pm0=0,pn0=0,pt0={self._tick - 20},"
                        f"pm1=0,pn1=0,pt1={self._tick - 25},ys=0,yf=0,yv=0,yp=0,yvel=0,yt=0,yrx=0,"
                        f"ymode=0,ymv=0\r".encode("ascii")
                    )
                elif cmd.startswith("P2"):
                    tok = cmd[2:]
                    self._ops_seq = (self._ops_seq + 3) & 0xFFFF
                    self._ops_frames += 3
                    ops_tick = self._ops_frames * 20
                    body = (
                        f"OP2,{tok},{ops_tick + 10},{ops_tick},{self._ops_seq},"
                        f"0,0,0,0,9500,0,0,0,0,1,0,0,1,{self._ops_frames},0,0,0,0,0"
                    )
                    self._rx_queue.append(_crc_frame(body))
                else:
                    super()._respond(cmd)

        fake = ColdBootVehicle(vbus_v=23.2)
        res = chk.run_readonly_check(fake, sleep_fn=lambda _: None)
        self.assertTrue(res["overall_ok"], res["errors"])
        self.assertTrue(res["motors"]["DM_J4310"]["ok"])
        self.assertTrue(res["ops50"]["ok"])
        self.assertFalse(res["ops50"]["cal"])
        self.assertTrue(any("冷启动" in w for w in res["warnings"]))
        self.assertTrue(any("尚未校准" in w for w in res["warnings"]))


class ChassisSurvey(unittest.TestCase):
    class Vehicle(FakeVehicleSerial):
        def _respond(self, cmd):
            if cmd.startswith("T") and cmd.endswith("002246B"):
                self._rx_queue.append(f"T00000{cmd[6]}004245DC06B\r".encode())
            else:
                super()._respond(cmd)

    def run_check(self, fake):
        now = [0.]
        def sleep(dt):
            now[0] += dt
        with patch.object(chk.time, "monotonic", lambda: now[0]):
            report = chk.run_readonly_check(fake, ignore_can2=True, sleep_fn=sleep)
        self.assertTrue(report["mcu"]["can1_closed"])
        self.assertEqual(fake.sent[-2:], ["C","E"])
        for cmd in fake.sent:
            self.assertRegex(cmd, r"^(?:V|L3|E|U\?|UF\?|UL\?|C|S6|O|L\?|LG|P2[0-9A-F]{4}|T00000[1-4]002(?:24|35|36)6B)$")
        return report

    def test_scoped_survey(self):
        res = self.run_check(self.Vehicle(can2_esr=0x09000020))
        self.assertTrue(res["overall_ok"], res)
        self.assertTrue(res["warnings"])
        for key in ("ID5","ID6","DM_J4310"):
            self.assertTrue(res["motors"][key]["skipped"])
        self.assertEqual(res["motors"]["ID1"]["mv"], 24000)
        self.assertGreaterEqual(res["ops50"]["frames"], 500)

    def test_no_pass_for_missing_wheel_or_ops_gap(self):
        self.assertFalse(self.run_check(self.Vehicle(missing_wheel=2))["overall_ok"])
        class Gap(self.Vehicle):
            def _respond(self, cmd):
                if cmd.startswith("P2") and self._ops_seq == 130:
                    self._ops_seq += 1
                super()._respond(cmd)
        self.assertFalse(self.run_check(Gap())["overall_ok"])

    def test_optional_voltage_cannot_mask_low_voltage(self):
        class Supply(self.Vehicle):
            def _respond(self, cmd):
                if cmd == "T000003002246B":
                    if low:
                        self._rx_queue.append(b"T000003004244E1F6B\r")
                else:
                    super()._respond(cmd)
        for low in (False, True):
            with self.subTest(low=low):
                report = self.run_check(Supply())
                self.assertEqual(report["overall_ok"], not low)
                self.assertEqual(bool(report["warnings"]), not low)


if __name__ == "__main__":
    unittest.main()
