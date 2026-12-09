import unittest
from mechanism_client import ManualClient, parse_status

class ClientTest(unittest.TestCase):
    def setUp(self):
        self.sent=[]
        self.c=ManualClient(self.sent.append)
        self.c.receive('U,ok=1,ready=3F,armed=0,fault=0,axis=255,token=00000000,seq=0000,neg=00,pos=00,busy=0',0)
    def test_explicit_high_yaw_capability_preserves_old_limits(self):
        self.assertFalse(self.c.press(0,1,0,5000))
        line='U,ok=1,ready=07,armed=0,fault=0,axis=255,token=00000000,seq=0000,neg=00,pos=00,busy=0,hold=07,yprobe=1,ymax=5000'
        self.c=ManualClient(self.sent.append,allow_probe=True);self.c.receive(line,0)
        self.assertFalse(self.c.press(1,1,0,5000))
        self.assertFalse(self.c.press(0,1,0,5001))
        self.assertTrue(self.c.press(0,1,0,5000))
        self.c.receive(line.replace('ymax=5000','ymax=1000'),.01)
        self.assertIsNone(self.c.intent)
        self.assertEqual(self.sent[-1],'US\r')
        self.assertIsNone(parse_status(line.replace('ymax=5000','ymax=9999')))

    def test_no_output_at_construction(self):
        self.assertEqual(self.sent,[])
    def test_handshake_and_release(self):
        self.assertTrue(self.c.press(1,1,0))
        self.c.tick(.4)
        self.assertIn('UA\r',self.sent)
        self.assertFalse(any(x.startswith('UJ') for x in self.sent))
        self.c.receive('U,ok=1,ready=3F,armed=1,fault=0,axis=255,token=00000001,seq=0000,neg=00,pos=00,busy=0',.41)
        self.c.tick(.42)
        self.assertIn('UJ0000000100011+00FA\r',self.sent)
        self.c.release()
        self.assertEqual(self.sent[-1],'US\r')
        n=len(self.sent);self.c.tick(.5)
        self.assertFalse(any(x.startswith('UJ') for x in self.sent[n:]))
    def test_release_before_arm_ack(self):
        self.c.press(1,1,0);self.c.tick(.4);self.c.release()
        self.c.receive('U,ok=1,ready=3F,armed=1,fault=0,axis=255,token=00000001,seq=0000,neg=00,pos=00,busy=0',.41)
        self.c.tick(.42)
        self.assertFalse(any(x.startswith('UJ') for x in self.sent))
    def test_stale_status_and_unknown_axis_block(self):
        self.assertFalse(self.c.press(1,1,1))
        self.assertFalse(self.c.press(6,1,0))
    def test_missing_and_bad_fields_reject(self):
        self.assertIsNone(parse_status('U,ready=3F'))
        self.assertIsNone(parse_status('U,ok=1,ready=FF,armed=1,fault=0,axis=1,token=00000000,seq=0000,neg=00,pos=00,busy=0'))
    def test_ui_gap_disarms(self):
        self.c.press(1,1,0);self.c.tick(.4)
        self.c.receive('U,ok=1,ready=3F,armed=1,fault=0,axis=255,token=00000001,seq=0000,neg=00,pos=00,busy=0',.41)
        self.c.tick(.42);self.c.tick(.6)
        self.assertIsNone(self.c.intent)
        self.assertIn('US\r',self.sent)
    def test_feedback_fault_disarms(self):
        self.c.press(1,1,0)
        self.c.receive('U,ok=0,ready=00,armed=0,fault=1,axis=255,token=00000000,seq=0000,neg=00,pos=00,busy=0',.1)
        self.assertIsNone(self.c.intent)
    def test_only_one_unacknowledged_jog(self):
        self.c.press(1,1,0);self.c.tick(.4)
        self.c.receive('U,ok=1,ready=3F,armed=1,fault=0,axis=255,token=00000001,seq=0000,neg=00,pos=00,busy=0',.41)
        self.c.tick(.42);self.c.tick(.47)
        self.assertEqual(sum(x.startswith('UJ') for x in self.sent),1)
        self.c.receive('U,ok=1,ready=3F,armed=1,fault=0,axis=1,token=00000001,seq=0001,neg=00,pos=00,busy=0',.48)
        self.c.tick(.49)
        self.assertEqual(sum(x.startswith('UJ') for x in self.sent),2)

    def test_continuous_lease_and_lost_capability(self):
        self.c.receive('U,ok=1,ready=07,armed=0,fault=0,axis=255,token=00000000,seq=0000,neg=00,pos=00,busy=0,hold=07',0)
        self.assertTrue(self.c.press(1,1,0));self.c.tick(.4)
        self.c.receive('U,ok=1,ready=07,armed=1,fault=0,axis=255,token=00000001,seq=0000,neg=00,pos=00,busy=0,hold=07',.41)
        for i in range(250):
            t=.42+i*.05;self.c.tick(t)
            self.c.receive(f'U,ok=1,ready=07,armed=1,fault=0,axis=1,token=00000001,seq={self.c.sequence:04X},neg=00,pos=00,busy=0,hold=07',t+.001)
        self.assertIsNotNone(self.c.intent)
        self.assertTrue(any(x.startswith('UH') for x in self.sent))
        self.c.receive(f'U,ok=1,ready=07,armed=1,fault=0,axis=1,token=00000001,seq={self.c.sequence:04X},neg=00,pos=00,busy=0',13)
        self.assertIsNone(self.c.intent)
    def test_bad_hold_mask_rejected(self):
        line='U,ok=1,ready=07,armed=0,fault=0,axis=255,token=00000000,seq=0000,neg=00,pos=00,busy=0'
        self.assertIsNone(parse_status(line+',hold=08'))
        self.assertEqual(parse_status(line)['hold'],0)

    def test_continuous_ack_timeout_and_token_change(self):
        for scenario in ('ack','token'):
            self.setUp()
            self.c.receive('U,ok=1,ready=07,armed=0,fault=0,axis=255,token=00000000,seq=0000,neg=00,pos=00,busy=0,hold=07',0)
            self.c.press(0,1,0);self.c.tick(.4)
            self.c.receive('U,ok=1,ready=07,armed=1,fault=0,axis=255,token=00000001,seq=0000,neg=00,pos=00,busy=0,hold=07',.41)
            self.c.tick(.42)
            if scenario=='ack':
                self.c.tick(.48);self.c.tick(.55)
            else:
                self.c.receive('U,ok=1,ready=07,armed=1,fault=0,axis=0,token=00000002,seq=0001,neg=00,pos=00,busy=0,hold=07',.43)
            self.assertIsNone(self.c.intent)
            self.assertEqual(self.sent[-1],'US\r')

if __name__=='__main__':unittest.main()
