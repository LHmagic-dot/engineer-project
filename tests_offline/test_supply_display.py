"""Stationary preflight, historical display and retries. Serial I/O is mocked."""
import unittest
from unittest.mock import patch

from test_linked_main import linked


def query(ctx, raw='419BB166', at=451, first=True):
    app,panel,br,ctrl,clock,held,writes,update=ctx
    update(on=not first,vp=1)
    app.toggle_arm()
    assert writes[-1]=='UNR3C\r',writes[-3:]
    br.mechanism_readback=(clock()+.008,'UNR,ok=1,valid=0,reg=60,raw=00000000,at=450')
    update(.03,on=not first,vp=1,busy=1)
    update(.10,on=not first,vp=1,busy=1)
    br.mechanism_readback=(clock()+.008,f'UNR,ok=1,valid=1,reg=60,raw={raw},at={at}')
    update(.04,on=not first,vp=1,busy=1)


class SupplyDisplayTest(unittest.TestCase):
    def test_matched_low_result_is_visible_and_logged_once(self):
        with linked('07',False) as ctx:
            app,_,b,_,_,_,writes,update=ctx
            with patch.object(app,'_record_event') as rec:
                query(ctx)
                for _ in range(6):update(.05,vp=1)
                app._show_supply()
                text=app.supply_label.cget('text')
                self.assertIn('19.462 V',text)
                self.assertRegex(text,r'\d\d:\d\d:\d\d')
                self.assertIn('偏低',text)
                events=[args.args[1] for args in rec.call_args_list if args.args[0]=='supply_check']
                self.assertEqual(len(events),1)
                self.assertEqual(events[0]['result'],'low')
                self.assertAlmostEqual(events[0]['volts'],19.46162,places=4)
                self.assertEqual(writes.count('UNR3C\r'),1)
                self.assertFalse(app.armed or app.unlock.pending)

    def test_known_failure_blocks_shortcuts_and_requires_explicit_fresh_retry(self):
        with linked('07',False) as ctx:
            app,_,br,ctrl,t,_,writes,update=ctx
            query(ctx)
            update(vp=1)
            with patch.object(ctrl,'enable_all') as enable:
                app.enable_all()
                enable.assert_not_called()
            with patch.object(app,'_drive_input_ready',return_value=True):
                app.test_one('LF')
                self.assertFalse(app.test_wheel)
            query(ctx,'41C00000',first=False)
            self.assertFalse(app.armed)
            update(.06,vp=1)
            self.assertTrue(app.armed)
            app._show_supply()
            self.assertIn('24.000 V',app.supply_label.cget('text'))
            self.assertFalse(app.unlock.supply_notice)
            self.assertEqual(writes.count('UNR3C\r'),2)
            self.assertFalse(any(f[0] in (0xF3,0xF6) for _,f in br.frames))

    def test_failed_then_cancelled_or_capability_lost_never_unlocks(self):
        with linked('07',False) as ctx:
            app,_,br,ctrl,clock,held,writes,update=ctx
            query(ctx)
            update(vp=1)
            app.toggle_arm()
            self.assertTrue(app.unlock.pending)
            app.toggle_arm()
            self.assertFalse(app.armed or app.unlock.pending)
            update(vp=0)
            app.toggle_arm()
            self.assertFalse(app.armed or app.unlock.pending)
            self.assertIn('供电',app.unlock.supply_notice)
            self.assertEqual(writes.count('UNR3C\r'),2)
            self.assertNotIn('UR\r',writes)

    def test_stale_voltage_is_never_labeled_as_new(self):
        with linked('01',False) as ctx:
            app=ctx[0]
            query(ctx,'41C00000',at=550)
            app._show_supply()
            label=app.supply_label.cget('text')
            self.assertIn('未确认',label)
            self.assertNotIn('24.000',label)
            self.assertFalse(app.armed)

    def test_history_and_new_connection(self):
        with linked('07',False) as ctx:
            app=ctx[0]
            query(ctx)
            b,c=app.bridge,app.ctrl
            app.bridge=app.ctrl=None
            app._reset_speed_profile()
            app._show_supply()
            self.assertIn('历史',app.supply_label.cget('text'))
            self.assertIn('19.462',app.supply_label.cget('text'))
            app.bridge,app.ctrl=b,c
            app._reset_speed_profile()
            app._show_supply()
            self.assertNotIn('19.462',app.supply_label.cget('text'))
            self.assertIn('未测',app.supply_label.cget('text'))

if __name__=='__main__':
    unittest.main()
