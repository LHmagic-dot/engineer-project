"""Compare gains on the same offline models, without opening a port or changing files."""
import itertools
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'pc_remote'), str(ROOT/'tests_offline')]
from test_ops_heading import TestAssist
from heading_assist import HeadingAssist


def compare():
    before = HeadingAssist.KP, HeadingAssist.KD
    print('kp,kd,mean_rms_ratio,worst_rms_ratio,max_total_yaw_variation_rpm,recovery_tail_deg,recovery_variation_rpm,recovery_rms_deg')
    try:
        for kp, kd in itertools.product((1.8,2.2,2.6,3.0,3.4,3.8), (0.,.20,.38,.58,.80)):
            HeadingAssist.KP, HeadingAssist.KD = kp, kd
            mean, worst, variation = TestAssist().simulate()
            tail, changes, rms = TestAssist().recovery_model()
            print(f'{kp},{kd},{mean:.5f},{worst:.5f},{variation:.1f},{tail:.5f},{changes:.1f},{rms:.5f}', flush=True)
    finally:
        HeadingAssist.KP, HeadingAssist.KD = before


if __name__ == '__main__':
    compare()
