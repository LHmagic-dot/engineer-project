"""Tests use signed-axis convention LF, RF, LR, RR at the controller boundary."""
import unittest
from drive import WHEEL_ID
from fine_balance import FineMemory


def logical(arr):
    return {w: arr[i-1] for w, i in WHEEL_ID.items()}


class Calibration(unittest.TestCase):
    def test_requires_both_observations_to_be_fresh(self):
        history = FineMemory()
        for at in (0, 124):
            self.assertTrue(history.observe(-1, at, logical([6630,6520,6520,6510]), logical([0]*4)))
        self.assertTrue(any(history.trim(-1, 149).values()))
        self.assertFalse(history.trim(-1, 151))

    def test_same_session_two_stops_beating_wrong_launch_order(self):
        history = FineMemory()
        self.assertFalse(history.trim(1, 1))
        zero = logical([0]*4)
        # 29 Dec fresh boot, two W/S pairs from the same unloaded car.
        self.assertTrue(history.observe(1, 5, logical((6527,6535,6597,6473)), zero))
        self.assertTrue(history.observe(-1, 20, logical((6543,6451,6431,6440)), zero))
        self.assertFalse(history.trim(1, 25))
        self.assertTrue(history.observe(1, 35, logical((6313,6297,6381,6253)), zero))
        self.assertTrue(history.observe(-1, 50, logical((6529,6431,6479,6469)), zero))
        f,b = history.trim(1, 60),history.trim(-1,60)
        self.assertEqual(f['RR'],0)
        self.assertTrue(0 < f['LF'] <= f['LR'] < f['RF'] <= .076)
        self.assertTrue(.05 < b['LR'] <= .076)
        self.assertEqual({b[w] for w in ('LF','RF','RR')},{0})
        # Old, incomplete and reversed samples must not change the output.
        self.assertFalse(history.trim(1, 500))
        self.assertFalse(history.trim(-1, 40))

    def test_only_two_fresh_zero_speed_sweeps_can_be_learned(self):
        from fine_balance import FineBalance
        import x42s
        m = {i:x42s.MotorState(i) for i in range(1,5)}
        h = FineMemory()
        for motor in m.values():
            motor.position_sample = (.99, 0)
        launch = FineBalance(1, {'forward'}, m, h)
        launch.edge = 1.60
        launch.previous = 11
        launch.last = 1.78
        self.assertFalse(h.release(launch, 1.69))
        self.assertTrue(h.release(launch, 1.8))
        for i, motor in m.items():
            signed = [6500,6495,-6500,-6400][i-1]
            motor.position_pair = ((2.16,signed),(2.36,signed))
            motor.rpm = 0
            motor.speed_at = 2.38
            motor.zero_pair = (2.28,2.38)
        self.assertFalse(h.collect(2.39, m, False))
        m[1].zero_resends = 1
        self.assertFalse(h.collect(2.39, m, True))
        m[1].zero_resends = 0
        m[3].position_pair = ((1.6,0),(2.36,-6500))
        self.assertFalse(h.collect(2.39, m, True))
        m[3].position_pair = ((2.16,-6543),(2.36,-6500))
        self.assertFalse(h.collect(2.39, m, True))
        m[3].position_pair = ((2.16,-6513),(2.36,-6500))
        self.assertTrue(h.collect(2.39, m, True))
        self.assertFalse(h.collect(2.39, m, True))
        self.assertFalse(h.trim(1,3))
        self.assertEqual(len(h.samples[1]),1)

    def test_does_not_chase_flipping_leaders_or_accumulate(self):
        history=FineMemory()
        zero=logical([0]*4)
        for t,d in [(0,[6600,6500,6500,6500]),(10,[6500,6600,6500,6500])]:
            self.assertTrue(history.observe(1,t,logical(d),zero))
        self.assertFalse(any(history.trim(1,12).values()))
        for t in range(15,200,5):
            self.assertTrue(history.observe(1,t,logical([6650,6500,6550,6500]),logical([.082,0,.022,0])))
            self.assertLessEqual(max(history.trim(1,t+1).values()),.076)
        self.assertFalse(history.observe(1,210,logical([6600,6600,0,6500]),zero))
        self.assertFalse(history.trim(1,212))
        self.assertFalse(history.observe(1,215,logical([6300,6662,6450,6550]),zero))
        self.assertFalse(history.observe(1,218,logical([6500]*4),logical([0,.5,0,0])))


if __name__ == "__main__":
    unittest.main()
