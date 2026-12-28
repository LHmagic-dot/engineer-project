import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pc_remote'))
from mechanism_client import ManualClient,parse_status
from parallel_client import ParallelClient
def status(armed=0,va=0,token=0):
 return f'U,ok=1,ready=07,armed={armed},fault=0,axis=255,token={token:08X},seq=0000,neg=00,pos=00,busy=0,hold=07,vec=07,va={va},vs=0000,vm=00,uack=1'
class CompactAck(unittest.TestCase):
 def manual(self):
  self.sent=[];c=ManualClient(self.sent.append);c.receive(status(),0);self.assertTrue(c.press(0,1,0));c.tick(.4)
  self.assertEqual(self.sent[-1],'UAC\r');c.receive(status(armed=1,token=1),.41);c.tick(.42);return c
 def parallel(self):
  self.sent=[];c=ParallelClient(self.sent.append,lambda:None);c.receive(status(),0);c.sample(set(),False,0);c.sample({0},False,.01)
  self.assertEqual(self.sent[-1],'UBC\r');c.receive(status(va=1,token=1),.02);c.tick(.03);return c
 def test_manual_ack_matches_only_current_intent(self):
  c=self.manual();at=c.status_at;c.receive('UK,H,00000001,0001',.43);self.assertFalse(c.in_flight);self.assertEqual(c.status_at,at)
  c.tick(.47);self.assertTrue(c.in_flight);c.receive('UK,H,00000002,0002',.48);self.assertTrue(c.in_flight)
  c.receive('UK,V,00000001,0002',.48);self.assertTrue(c.in_flight)
  c.release();c.receive('UK,H,00000001,0002',.49);self.assertEqual(c.phase,'idle')
 def test_parallel_compact_ack(self):
  c=self.parallel();at=c.status_at;c.receive('UK,V,00000001,0001',.04);self.assertFalse(c.in_flight);self.assertEqual(c.status_at,at)
  c.tick(.08);c.receive('UK,H,00000001,0002',.09);self.assertTrue(c.in_flight)
 def test_expired_ack_and_missing_full_status_still_cancel(self):
  for make,kind in ((self.manual,'H'),(self.parallel,'V')):
   c=make();sent=c.last_send;c.last_tick=sent+.11;c.receive(f'UK,{kind},00000001,0001',sent+.121)
   self.assertEqual(c.phase,'idle');self.assertEqual(self.sent[-1],'US\r')
   c=make();c.last_tick=c.status_at+.49;c.in_flight=False;c.tick(c.status_at+.501);self.assertEqual(c.phase,'idle')
 def test_invalid_capability_rejected(self):
  self.assertIsNone(parse_status(status()+',uack=2'))
  self.assertIsNone(parse_status(status().replace('uack=1','uack=2')))
 def test_bridge_keeps_ack_separate_from_full_status(self):
  from x42s import SlcanBridge
  b=object.__new__(SlcanBridge);b._record=lambda *args:None;b.mechanism_status=('sentinel',status())
  b._handle_line('UK,V,00000001,0001')
  b._handle_line('USM,ok=1')
  self.assertEqual(b.mechanism_ack[1],'UK,V,00000001,0001');self.assertEqual(b.mechanism_status[0],'sentinel')
 def test_late_full_status_cannot_hide_expired_ack(self):
  for delay in (.12,.121):
   c=self.manual();c.last_tick=c.last_send+.11
   c.receive(status(armed=1,token=1).replace('seq=0000','seq=0001'),c.last_send+delay)
   self.assertEqual(c.phase,'idle');self.assertEqual(self.sent[-1],'US\r')
 def test_high_yaw_vector_requires_current_capability(self):
  sent=[];c=ParallelClient(sent.append,lambda:None,axis_efforts=(5000,150,150))
  c.receive(status()+',ymax=5000',0);c.sample(set(),False,0);c.sample({0},False,.01)
  c.receive(status(va=1,token=1)+',ymax=5000',.02);c.tick(.03)
  self.assertIn('+1388+0000+0000',sent[-1])
  c.receive(status(va=1,token=1)+',ymax=1000',.04);self.assertEqual(c.phase,'idle')
  c.receive(status(),.05);c.sample(set(),False,.05);c.sample({0},False,.06)
  self.assertEqual(c.values[0],1000)
if __name__=='__main__':unittest.main()
