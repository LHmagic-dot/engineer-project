"""Competition capability negotiation, no device or window."""
from types import SimpleNamespace
import unittest
from mechanism_panel import MechanismPanel, keyboard_client
from mechanism_client import parse_status
from test_parallel_client import status
import can2_health


class ArmProfile(unittest.TestCase):
    def test_live_limits_and_display(self):
        panel = MechanismPanel.__new__(MechanismPanel)
        panel.app = SimpleNamespace(bridge=SimpleNamespace(encoder_v1=True), armed=False)
        panel.window = panel.last_ack = panel.last_status = None
        panel.mouse_session = False
        panel.parallel = keyboard_client(self.fail, self.fail)
        for maximum, profile, efforts, speeds in (
            (5000, 'fine', (650,130,130), ('1.3','1.3')),
            (15000, 'fine', (3000,200,200), ('48','16')),
            (15000, 'linked', (8500,600,600), ('144','48')),
            (15000, 'original', (14000,1000,1000), ('240','80')),
            (1000, 'original', (3500,150,150), ('1.5','1.5')),
        ):
            panel.app.speed_profile = profile
            c = panel.parallel
            c.receive(status(ymax=maximum),0)
            panel.apply_speed_profile()
            self.assertEqual(c.axis_efforts,efforts)
            self.assertIn(f'升降 {speeds[0]} RPM · 伸缩 {speeds[1]} RPM',panel._speed_hint())
            c.values = [min(maximum,efforts[0]),-efforts[1],efforts[2]]
            self.assertTrue(c.safe_values(c.status))
            c.values[1] = 1001 if maximum == 15000 else 251
            self.assertFalse(c.safe_values(c.status))
            c.values = [0,0,0]
        self.assertIsNone(parse_status(status(ymax=15001)))

    def test_linked_wire_commands_and_firmware_change_cancel(self):
        for profile, vector in (('fine','+0BB8+00C8+00C8'),
                                ('linked','+2134+0258+0258'),
                                ('original','+36B0+03E8+03E8')):
            sent = []
            panel = MechanismPanel.__new__(MechanismPanel)
            panel.app = SimpleNamespace(bridge=SimpleNamespace(encoder_v1=True), speed_profile=profile)
            panel.window = None
            c = panel.parallel = keyboard_client(sent.append,lambda: 'drive')
            flags = dict(mix=1,uack=1,jh=1,ymax=15000)
            c.receive(status(**flags),0)
            panel.apply_speed_profile()
            c.sample(set(),False,0)
            c.sample({0,1,2},False,.01)
            self.assertEqual(sent.pop(),'UBH\r')
            c.receive(status(1,1,vd=1,**flags),.02)
            c.tick(.02)
            self.assertEqual(sent.pop(),'UV000000010001'+vector+'\r')
            c.receive(status(1,1,1,vd=1,mix=1,uack=1,jh=1,ymax=5000),.03)
            self.assertEqual(sent,['US\r'])
            self.assertFalse(c.busy())

    def test_normal_firmware_probe(self):
        line = status(ok=0,ready='01',xhost=1,yprobe=0,yctrl=3,ymax=15000,
                      uack=1,mix=1,vd=0,jh=1,vp=1,sr=1,js=0,zw=0)
        self.assertIsNone(can2_health.identify(line))
        with self.assertRaises(ValueError):
            can2_health.identify(line.replace('fault=0','fault=1'))


if __name__ == '__main__':
    unittest.main()
