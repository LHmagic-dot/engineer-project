"""Offline tests only: synthetic packets, no serial device is opened."""
import math
import time
import unittest
from sensor_view import TelemetryStore, sensor_values

PACKET = ('L2 t=1000 it=990 iv=1 ax=-45000 ay=183000 az=980000 '
          'gx=0 gy=0 gz=1000000 qw=1000000 qx=0 qy=0 qz=0 '
          'ft=995 fc=5 d=200 fx=-200 fy=100 fq=100 tv=1 fv=1')

class SensorTests(unittest.TestCase):
    def test_received_values_and_units(self):
        store = TelemetryStore()
        self.assertTrue(store.accept(PACKET, 10.0))
        data = sensor_values(store.snapshot(), 10.1)
        self.assertTrue(data['imu_live'])
        self.assertTrue(data['flow_live'])
        self.assertAlmostEqual(data['accel'][0], -0.045)
        self.assertAlmostEqual(data['gyro'][2], math.degrees(1.0))
        self.assertAlmostEqual(data['velocity'][0], -0.4)
        self.assertEqual(data['distance'], 200)
        self.assertEqual(data['euler'], (0.0, 0.0, 0.0))

    def test_missing_stale_and_invalid_are_not_zero(self):
        store = TelemetryStore()
        self.assertIsNone(sensor_values(store.snapshot(), 1)['accel'])
        store.accept(PACKET, 10.0)
        data = sensor_values(store.snapshot(), 11.0)
        self.assertFalse(data['imu_live'])
        self.assertIsNone(data['accel'])
        self.assertIsNone(data['velocity'])
        store.accept(PACKET.replace('fv=1','fv=0'), 12.0)
        data = sensor_values(store.snapshot(), 12.0)
        self.assertEqual(data['distance'], 200)
        self.assertIsNone(data['velocity'])

    def test_malformed_does_not_replace_good_sample(self):
        store = TelemetryStore()
        store.accept(PACKET, 10.0)
        self.assertFalse(store.accept('L2 t=1 ax=bad', 11.0))
        self.assertFalse(store.accept('L2 t=1', 11.0))
        self.assertEqual(store.snapshot()['sensors']['t'], 1000)

    def test_localization_calibration_gate(self):
        store = TelemetryStore()
        store.accept('L flags=1 x_mm=999 y_mm=999 yaw_mrad=0 cal=1', 1)
        self.assertIsNone(sensor_values(store.snapshot(), 1)['pose'])
        store.accept('L flags=528 x_mm=1000 y_mm=-500 yaw_mrad=1000 cal=0', 2)
        pose = sensor_values(store.snapshot(), 2)['pose']
        self.assertAlmostEqual(pose[0], 1.0)
        self.assertAlmostEqual(pose[1], -0.5)

    def test_bridge_routes_telemetry_without_eating_can(self):
        import x42s
        bridge = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        bridge.telemetry = TelemetryStore()
        bridge.errors = 0
        seen = []
        bridge.on_frame = lambda i,d: seen.append((i,d))
        bridge._handle_line(PACKET)
        bridge._handle_line('T0000020073600000100006B')
        self.assertEqual(bridge.telemetry.snapshot()['sensors']['d'], 200)
        self.assertEqual(len(seen), 1)
        self.assertEqual(seen[0][0], 0x200)

    def test_long_serial_line_and_overflow_recovery(self):
        import threading
        import x42s
        b = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        b.telemetry=TelemetryStore();b.errors=0;b._running=True
        b._replies=[];b._reply_cv=threading.Condition();b.on_frame=None
        line=PACKET+''.join(f' extra{i}=123456789' for i in range(12))
        self.assertGreater(len(line),256)
        chunks=[b'X'*1025+b'\r',line[:200].encode(),line[200:].encode()+b'\r']
        sizes=[]
        class FakeSerial:
            in_waiting=0
            def read(self, size):
                sizes.append(size)
                if chunks:return chunks.pop(0)
                b._running=False;return b''
        b.ser=FakeSerial();b._read_loop()
        b._handle_line('L DISABLED_OPS_NOT_INSTALLED')
        self.assertIn('L DISABLED_OPS_NOT_INSTALLED',b._replies)
        self.assertEqual(sizes[0],1)
        self.assertEqual(b.errors,1)
        self.assertEqual(b.telemetry.snapshot()['sensors']['d'],200)

    def test_sensor_window_offline_and_actual_snapshot(self):
        import tkinter as tk
        from sensor_view import SensorWindow
        root=tk.Tk();root.withdraw()
        try:
            panel=SensorWindow(root);panel.window.withdraw()
            panel.window.title('离线界面单元测试，非实测数据')
            panel.refresh(None)
            self.assertEqual(panel.labels['accel'].cget('text'),'--')
            class FakeBridge:
                alive=True;sensor_supported=True;port_name='OFFLINE-TEST'
                telemetry=TelemetryStore()
            bridge=FakeBridge();bridge.telemetry.accept(PACKET)
            panel.refresh(bridge);root.update_idletasks()
            self.assertEqual(panel.labels['distance'].cget('text'),'200')
            self.assertIn('-0.045',panel.labels['accel'].cget('text'))
            bridge.alive=False;panel.refresh(bridge)
            self.assertEqual(panel.labels['accel'].cget('text'),'--')
        finally:
            root.destroy()

    def test_polling_does_not_send_motor_commands(self):
        import x42s
        b=x42s.SlcanBridge.__new__(x42s.SlcanBridge);writes=[]
        b._write=writes.append;b.sensor_supported=False;b.request_telemetry()
        self.assertEqual(writes,[])
        b.sensor_supported=True;b.request_telemetry()
        self.assertEqual(writes,['L2\rL\r'])

    def test_explicitly_disabled_flow_never_displays_a_velocity(self):
        store=TelemetryStore();store.accept(PACKET+' fe=0',10)
        values=sensor_values(store.snapshot(),10)
        self.assertTrue(values['imu_live'])
        self.assertFalse(values['flow_enabled'])
        self.assertFalse(values['flow_live'])
        self.assertIsNone(values['velocity'])

    def test_embedded_imu_panel_uses_current_bridge_only(self):
        import tkinter as tk
        from sensor_view import ImuPanel
        root=tk.Tk();root.withdraw()
        try:
            panel=ImuPanel(root);panel.refresh(None)
            self.assertEqual(panel.labels['accel'].cget('text'),'--')
            class Bridge:
                alive=True;sensor_supported=True;port_name='OFFLINE-TEST'
                telemetry=TelemetryStore()
            bridge=Bridge();bridge.telemetry.accept(PACKET+' fe=0')
            panel.refresh(bridge);root.update_idletasks()
            self.assertIn('-0.045',panel.labels['accel'].cget('text'))
            self.assertIn('未启用',panel.labels['flow_mode'].cget('text'))
            self.assertIs(panel.frame.winfo_toplevel(),root)
            bridge.alive=False;panel.refresh(bridge)
            self.assertEqual(panel.labels['accel'].cget('text'),'--')
        finally:root.destroy()

if __name__ == '__main__':
    unittest.main()
