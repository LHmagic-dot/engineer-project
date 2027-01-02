"""Offline unit tests for pc_remote/pi_vision_bridge.py."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
PC_REMOTE = ROOT / "pc_remote"
if str(PC_REMOTE) not in sys.path:
    sys.path.insert(0, str(PC_REMOTE))

from pi_vision_bridge import (  # noqa: E402
    CameraModel,
    FRAME_EOF,
    FRAME_ID_PI_TO_STM32,
    FRAME_SOF,
    PiStreamDecoder,
    STM32_ACK_FRAME,
    VisualAlignConfig,
    VisualDetection,
    VisualOffsetFilter,
    camera_pixel_to_body_mm,
    decode_stm32_ack,
    encode_pi_raw_frame,
    encode_pi_task_frame,
    extract_stm32_acks,
    parse_mcu_q_reply,
)


class PiProtocolTests(unittest.TestCase):
    def test_encode_valid_task_frame_and_roundtrip(self) -> None:
        code = "123+213+312+132"
        frame = encode_pi_task_frame(code)
        self.assertEqual(len(frame), 18)
        self.assertEqual(frame[0], FRAME_SOF)
        self.assertEqual(frame[1], FRAME_ID_PI_TO_STM32)
        self.assertEqual(frame[2:17], code.encode("ascii"))
        self.assertEqual(frame[17], FRAME_EOF)

        dec = PiStreamDecoder()
        # Feed in odd chunk sizes to mimic chunked Raspberry Pi UART writes.
        out = []
        for chunk in (frame[:5], frame[5:13], frame[13:]):
            out.extend(dec.feed(chunk))
        self.assertEqual(out, [code.encode("ascii")])
        self.assertEqual(dec.stats.frames, 1)
        self.assertEqual(dec.stats.bad, 0)
        self.assertEqual(dec.stats.resync, 0)

    def test_encode_rejects_invalid_task_code(self) -> None:
        with self.assertRaises(ValueError):
            encode_pi_task_frame("123+213+456+132")  # batch 2 colors mismatch batch 1
        with self.assertRaises(ValueError):
            encode_pi_task_frame("short")

    def test_embedded_sof_in_payload_is_not_aborted(self) -> None:
        payload = b"AB\xa5CD\xa5EF"
        frame = encode_pi_raw_frame(payload)
        self.assertEqual(len(frame), 18)
        dec = PiStreamDecoder()
        out = dec.feed(frame)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0][: len(payload)], payload)
        self.assertEqual(out[0][len(payload) :], b"\x00" * (15 - len(payload)))
        self.assertEqual(dec.stats.bad, 0)

    def test_sliding_window_resync_after_dropped_byte(self) -> None:
        f1 = encode_pi_task_frame("123+213+312+132")
        f2 = encode_pi_task_frame("321+123+231+321")
        # Drop one byte from f1 so its window fails EOF and embeds f2's SOF inside the 18-byte window.
        corrupted = b"\x00\xff" + f1[:7] + f1[8:] + f2
        dec = PiStreamDecoder()
        out = dec.feed(corrupted)
        self.assertEqual(out, [b"321+123+231+321"])
        self.assertEqual(dec.stats.frames, 1)
        self.assertEqual(dec.stats.bad, 1)
        self.assertEqual(dec.stats.bad_eof, 1)
        self.assertEqual(dec.stats.resync, 1)

    def test_stm32_ack_and_stream_extraction(self) -> None:
        self.assertTrue(decode_stm32_ack(STM32_ACK_FRAME))
        self.assertFalse(decode_stm32_ack(b"\xa5\x02NO\x5a"))
        stream = b"\x11\x22" + STM32_ACK_FRAME + b"\xa5\x99" + STM32_ACK_FRAME + b"\xa5\x02O"
        count, tail = extract_stm32_acks(stream)
        self.assertEqual(count, 2)
        self.assertEqual(tail, b"\xa5\x02O")

    def test_parse_mcu_q_reply(self) -> None:
        empty = parse_mcu_q_reply("Q,last_ok=0,rejected=2,code=-,stack=000,auto=0\r\n")
        self.assertFalse(empty.last_ok)
        self.assertEqual(empty.rejected, 2)
        self.assertIsNone(empty.code)
        self.assertEqual(empty.stack, (0, 0, 0))
        self.assertEqual(empty.auto, 0)

        ok = parse_mcu_q_reply("Q,last_ok=1,rejected=0,code=123+213+312+132,stack=321,auto=0")
        self.assertTrue(ok.last_ok)
        self.assertEqual(ok.code, "123+213+312+132")
        self.assertEqual(ok.stack, (3, 2, 1))

        with self.assertRaises(ValueError):
            parse_mcu_q_reply("INVALID")


class VisualAlignmentTests(unittest.TestCase):
    def test_camera_pixel_to_body_mm(self) -> None:
        model = CameraModel(
            mm_per_px_x=0.25,
            mm_per_px_y=0.20,
            cx_px=320.0,
            cy_px=240.0,
            mount_offset_x_mm=10.0,
            mount_offset_y_mm=-5.0,
            swap_xy=True,
            invert_y=True,
        )
        # du = +40, dv = -50 -> swapped (du=-50, dv=+40) -> dx=-12.5+10=-2.5, dy=-(+8)-5=-13.0
        dx, dy = camera_pixel_to_body_mm(360.0, 190.0, model)
        self.assertAlmostEqual(dx, -2.5, places=6)
        self.assertAlmostEqual(dy, -13.0, places=6)

    def test_visual_filter_locks_rejects_outliers_and_expires(self) -> None:
        cfg = VisualAlignConfig(
            min_confidence=0.65,
            window_size=5,
            min_samples=3,
            max_age_s=0.40,
            max_jitter_mm=3.0,
            max_jump_mm=30.0,
            deadband_mm=1.0,
            max_correction_mm=50.0,
        )
        flt = VisualOffsetFilter(target_color=2, config=cfg)

        # Wrong color & low confidence are rejected.
        self.assertFalse(flt.push(VisualDetection(1.00, 1, 10.0, -4.0, 0.95)))
        self.assertFalse(flt.push(VisualDetection(1.01, 2, 10.0, -4.0, 0.40)))
        self.assertEqual(flt.rejected_color, 1)
        self.assertEqual(flt.rejected_confidence, 1)

        # Warm-up samples.
        self.assertTrue(flt.push(VisualDetection(1.02, 2, 12.0, -6.0, 0.90)))
        self.assertTrue(flt.push(VisualDetection(1.06, 2, 12.5, -5.5, 0.91)))
        res = flt.estimate(1.08)
        self.assertTrue(res.valid)
        self.assertFalse(res.locked)
        self.assertEqual(res.reason, "warming_up")

        # Huge jump outlier is rejected without disturbing the window.
        self.assertFalse(flt.push(VisualDetection(1.09, 2, 95.0, 80.0, 0.99)))
        self.assertEqual(flt.rejected_jump, 1)

        # Third consistent sample achieves lock.
        self.assertTrue(flt.push(VisualDetection(1.10, 2, 11.8, -6.2, 0.92)))
        res = flt.estimate(1.12)
        self.assertTrue(res.valid)
        self.assertTrue(res.locked)
        self.assertEqual(res.reason, "locked")
        self.assertAlmostEqual(res.dx_mm, 12.0, places=3)
        self.assertAlmostEqual(res.dy_mm, -6.0, places=3)

        # Stale samples expire cleanly.
        expired = flt.estimate(2.00)
        self.assertFalse(expired.valid)
        self.assertFalse(expired.locked)
        self.assertEqual(expired.reason, "no_samples")

    def test_deadband_and_saturation(self) -> None:
        cfg = VisualAlignConfig(min_samples=3, deadband_mm=2.0, max_correction_mm=25.0, max_jitter_mm=5.0)
        flt = VisualOffsetFilter(target_color=3, config=cfg)
        for i in range(3):
            flt.push(VisualDetection(0.1 * i, 3, 1.2, -0.8, 0.9))
        r_small = flt.estimate(0.25)
        self.assertTrue(r_small.locked)
        self.assertEqual((r_small.dx_mm, r_small.dy_mm), (0.0, 0.0))

        flt.reset(target_color=4)
        for i in range(3):
            flt.push(VisualDetection(1.0 + 0.05 * i, 4, 30.0, 40.0, 0.9))
        r_sat = flt.estimate(1.15)
        self.assertTrue(r_sat.locked)
        self.assertAlmostEqual(r_sat.dx_mm, 15.0, places=5)
        self.assertAlmostEqual(r_sat.dy_mm, 20.0, places=5)


if __name__ == "__main__":
    unittest.main()
