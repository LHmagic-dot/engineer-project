"""A stop decision cannot supply a speed, direction or restart."""

import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "pc_remote"))
from station_approach import FineApproach


class TestFineApproach(unittest.TestCase):
    def test_predicts_only_a_stop(self):
        for sign in (1, -1):
            a = FineApproach(1.0, sign, (10, 10, 10, 10))
            self.assertFalse(
                a.release(
                    1.55, [(1.545, 10 + sign * d) for d in (1900, 1900, -1900, -1900)]
                )
            )
            sample = [(1.60, 10 + sign * d) for d in (2820, 2800, -2860, -2800)]
            self.assertFalse(a.release(1.62, sample))
            self.assertFalse(a.release(1.70, sample))
            self.assertTrue(a.release(1.79, sample))
            self.assertTrue(a.release(1.795, None))
            self.assertEqual(a.reason, "estimate")

    def test_missing_or_stale_evidence_cannot_extend_the_time_limit(self):
        for sample in (
            None,
            [],
            [None] * 4,
            [(1.3, 0)] * 4,
            [(1.59, 0)] * 3 + [(1.70, 0)],
        ):
            a = FineApproach(1.0, 1, (0, 0, 0, 0))
            self.assertTrue(a.release(1.74, sample))
            self.assertTrue(a.release(1.79, [(1.78, 0)] * 4))
            self.assertEqual(a.reason, "unconfirmed")
        a = FineApproach(1.0, 1, (0, 0, 0, 0))
        self.assertTrue(a.release(1.801, [(1.79, 0)] * 4))
        self.assertEqual(a.reason, "limit")

    def test_a_partial_update_cannot_refresh_an_old_wheel(self):
        samples = [(1.55, 2000), (1.55, 2000), (1.55, -2000), (1.58, -2000)]
        a = FineApproach(1.0, 1, (0, 0, 0, 0))
        self.assertFalse(a.release(1.59, samples))
        self.assertFalse(
            a.release(1.61, [(1.605, x) for t, x in samples[:3]] + samples[3:])
        )
        self.assertEqual(a.batch_at, 1.5575)
        self.assertTrue(a.release(1.792, None))
        self.assertEqual(a.reason, "unconfirmed")

    def test_incomplete_rows_cannot_be_misread_as_a_complete_set(self):
        for rows in [[(1.72,)] * 4, [(None, 555)] * 4, [(1.71, 123, 4)] * 4]:
            a = FineApproach(1, 1, (0, 0, 0, 0))
            self.assertTrue(a.release(1.76, rows))
            self.assertEqual(a.reason, "unconfirmed")

    def test_rejects_direction_error_or_excess_wheel_mismatch(self):
        for values in [(2400, 2400, 2400, -2400), (2400, 3100, -2400, -2400)]:
            a = FineApproach(1.0, 1, (0, 0, 0, 0))
            self.assertTrue(a.release(1.61, [(1.6, x) for x in values]))
            self.assertEqual(a.reason, "spread")
        with self.assertRaises(ValueError):
            FineApproach(1, 0, [0] * 4)
        with self.assertRaises(ValueError):
            FineApproach(1, 1, [0] * 3)


if __name__ == "__main__":
    unittest.main()
