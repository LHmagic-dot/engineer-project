"""Replay a second read of neutral, with no steering, serial or hardware."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/"pc_remote"),str(ROOT/"tests_offline")]
from test_fine_cruise import app_for_input
import keyboard_drive as kd
import drive


def plateau(action="forward"):
    app = app_for_input()
    app._fresh_standstill = lambda now: True
    app.active = {action}
    app._shape_launch(dict.fromkeys(drive.WHEELS, 12 if action=="forward" else -12),
                      dict.fromkeys(drive.WHEELS, 0), 1.)
    app.keys.actions = Mock(return_value=set())
    app.sent = {i:(1 if action=="forward" else -1)*(11 if i<=2 else -11) for i in range(1,5)}
    app._record_control_state = Mock()
    app._wheel_release = None
    app._last_motion = 1.776
    return app


class ReleaseTest(unittest.TestCase):
    @patch.object(kd, "typing_focus", return_value=False)
    @patch.object(kd, "time")
    def test_extra_scan_is_stop_only(self, clock, _):
        for k in ("forward","back"):
            app=plateau(k)
            clock.monotonic.return_value=1.802
            app._fine_neutral()
            self.assertEqual(app.writes,[({1:0,2:0,3:0,4:0},1.802)])
            self.assertFalse(app.active)
            self.assertEqual(app._wheel_release,1.802)
            app._fine_neutral()
            self.assertEqual(len(app.writes),1)

    @patch.object(kd, "typing_focus", return_value=False)
    @patch.object(kd, "time")
    def test_observe_neutral_during_the_last_qualified_step(self, clock, _):
        # The first planned 12 still sends 11. A release can occur before
        # the next chassis scan. Only the wheel keys decide whether to stop.
        for sign, action in ((1,"forward"),(-1,"back")):
            high=dict.fromkeys(drive.WHEELS, 12*sign)
            low=dict.fromkeys(drive.WHEELS, 11*sign)
            app=plateau(action)
            self.assertEqual(app._shape_launch(high, high, 1.794), low)
            clock.monotonic.return_value=1.801
            app._fine_neutral()
            self.assertEqual(app.writes, [({1:0,2:0,3:0,4:0},1.801)])
            self.assertEqual(app._wheel_release,1.801)
            self.assertIsNone(app._fine_start)
            app._fine_neutral()
            self.assertEqual(len(app.writes),1)
            for other in ({action},{"back" if sign==1 else "forward"},{"left"},{"cw"}):
                app=plateau(action)
                self.assertEqual(app._shape_launch(high,high,1.794),low)
                app.keys.actions.return_value=other
                clock.monotonic.return_value=1.803
                app._fine_neutral()
                self.assertFalse(app.writes)
                self.assertEqual(app._shape_launch(high,high,1.815),high)
                self.assertIsNone(app._fine_start)
                app.keys.actions.return_value=set()
                app._fine_neutral()
                self.assertFalse(app.writes)

    @patch.object(kd, "typing_focus", return_value=False)
    def test_stale_feedback_does_not_get_a_fresh_input_lease(self, _):
        app=plateau()
        app._linked_feedback_ok=Mock(return_value=False)
        app._fine_neutral()
        app._linked_feedback_ok.assert_called_once()
        self.assertFalse(app.writes)

    def test_no_other_input_can_issue_or_renew_motion(self):
        for mode in ("held","other","turn","locked","blind","ops","test","coast","profile","partial","cruise"):
            app=plateau()
            if mode=="held":app.keys.actions.return_value={"forward"}
            if mode=="other":app.keys.actions.return_value={"back"}
            if mode=="turn":app.active={"cw"}
            if mode=="locked":app.armed=False
            if mode=="blind":app.ctrl=None
            if mode=="ops":app.bridge.encoder_v1=False
            if mode=="test":app.test_wheel=("LF",2.)
            if mode=="coast":app._reset_planner(1.8)
            if mode=="profile":app.speed_profile="linked"
            if mode=="partial":app.sent[1]=10
            if mode=="cruise":app.sent={i:12 for i in range(1,5)}
            before=(app.active.copy(),app.sent.copy())
            app._fine_neutral()
            self.assertEqual((app.active,app.sent),before,mode)
            self.assertFalse(app.writes,mode)

    def test_loss_of_foreground_follows_the_normal_guard(self):
        app=plateau()
        app.keys.focused=lambda:False
        app.emergency_stop=Mock()
        app._fine_neutral()
        app.emergency_stop.assert_called_once()
        self.assertFalse(app.writes)


if __name__ == "__main__":
    unittest.main()
