"""Offline unit tests for tools/analyze_can2_id2_history.py."""
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

import analyze_can2_id2_history as an  # noqa: E402


class TestAnalyzeCan2Id2History(unittest.TestCase):
    def test_parses_wheel_vbus_ul_and_uo(self):
        with tempfile.TemporaryDirectory() as td:
            sess = Path(td) / "20270101T161704Z_test"
            sess.mkdir()
            ev = sess / "events.jsonl"
            ev.write_text(
                "\n".join(
                    [
                        '{"line":"T0000010042452556B"}',  # ID1 = 21077 mV
                        '{"line":"T000002004246E566B"}',  # ID2 = 28246 mV (>24500)
                        '{"line":"T0000020042451E36B"}',  # ID2 = 20963 mV
                        '{"line":"UL,ok=1,id=0,run=0,why=0,total=0,event=0,tx=0,rx=0,esr=09000020,at=100,96FE"}',
                        '{"line":"UO,1201,1000,0,3,3,1,1,980,0,0,980,0,975,0,0,975,0,0,0,0,0,ABCD"}',
                    ]
                ),
                encoding="utf-8",
            )
            res = an.scan_recordings(Path(td))
            self.assertEqual(len(res), 1)
            item = res[0]
            self.assertEqual(item["wheels"][1]["med_mv"], 21077)
            self.assertEqual(item["wheels"][2]["max_mv"], 28246)
            self.assertEqual(item["wheels"][2]["over_24500"], 1)
            self.assertEqual(item["ul_esrs"], {"09000020": 1})
            self.assertEqual(item["uo_count"], 1)
            self.assertEqual(item["id5_nonzero"], 1)
            self.assertEqual(item["id6_nonzero"], 0)
            summary = an.format_summary(res)
            self.assertIn("[!]", summary)


if __name__ == "__main__":
    unittest.main()
