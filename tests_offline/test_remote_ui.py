"""Offline Tk smoke test. Opens only test windows; never creates a serial bridge."""
import sys
import time
from pathlib import Path
import tkinter as tk
import ctypes
from ctypes import wintypes
from PIL import ImageGrab
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pc_remote'))
import keyboard_drive as kd
import x42s

root=tk.Tk()
out=Path(__file__).resolve().parents[1]/'cmake-build-debug'/'ui_checked'
out.mkdir(exist_ok=True)
old=x42s.list_ports
x42s.list_ports=lambda:[]
def isolated(window):
    # Render a mapped window without overlaying the operator's desktop.
    window.attributes("-toolwindow", True)
    window.attributes("-alpha", 0.0)

def capture(window, path):
    # Capture the test's own client area even when another app covers it.
    user32 = ctypes.windll.user32
    user32.GetParent.argtypes = [wintypes.HWND]
    user32.GetParent.restype = wintypes.HWND
    hwnd = user32.GetParent(window.winfo_id())
    assert hwnd
    image = ImageGrab.grab(window=hwnd)
    assert image.width > 0 and image.height > 0
    assert any(hi - lo > 80 for lo, hi in image.getextrema()), path
    image.save(path)

try:
    isolated(root)
    app=kd.App(root)
    root.protocol("WM_DELETE_WINDOW",root.destroy)
    assert app.track.show_linked(overview=True)
    app.track.update(None,False)
    assert app.track.linked.name == "uiglgof40" and not app.track.linked.playing
    root.geometry('+25+25')
    root.update()
    assert app.bridge is None and app.ctrl is None and not app.armed
    app._redraw()
    keys = [app.canvas.itemcget(i, "text") for i in app.canvas.find_withtag("axis_key_label")]
    assert keys == ["J", "K", "L"]
    expected = min(app.cfg.gears[2], kd.LINK_SPEEDS[2])
    labels = [app.canvas.itemcget(i,"text") for i in app.canvas.find_all() if app.canvas.type(i)=="text"]
    assert f"联动  {expected} RPM" in labels and "EN1 连接预设" in labels
    assert not app.armed and app.ctrl is None and app.bridge is None
    assert root.winfo_reqwidth()<=1280 and root.winfo_reqheight()<=800
    root.update();time.sleep(.15);root.update()
    capture(root,out/'chassis_remote_offline.png')
    # Capture a clearly marked offline route. This code never opens a port.
    app.track.buttons['演示'].invoke()
    pts, label, start = app.track.playback
    app.track.playback = (pts,label,start-14.85)
    app.track.update(None,False)
    root.update();time.sleep(.15)
    assert app.track.playback and not app.track.trace.points
    assert app.bridge is None and app.ctrl is None and not app.armed
    capture(root,out/'ops_demo.png')
    app.track.buttons['实测'].invoke()
    pts, label, start = app.track.playback
    assert len(pts)==151 and label=='历史实测'
    app.track.playback = (pts,label,start-19)
    app.track.update(None,False)
    root.update()
    time.sleep(.15)
    capture(root,out/'ops_history.png')
    app.track.buttons['演示'].invoke()
    app.track.update(None,False)
    assert app.track.playback is None
    app.mechanisms.open()
    window=app.mechanisms.window
    isolated(window)
    window.geometry('+40+40');window.update();time.sleep(.15);window.update()
    assert len(app.mechanisms.buttons)==6
    assert app.mechanisms.release_button.instate(["disabled"])
    assert all(b.instate(['disabled']) for pair in app.mechanisms.buttons for b in pair)
    assert window.winfo_reqwidth()<=900 and window.winfo_reqheight()<=600
    for pair in app.mechanisms.buttons:
        for b in pair:assert b.winfo_width()>=60 and b.winfo_height()>=20
    capture(window,out/'mechanisms_locked_offline.png')
    class FakeBridge:
        alive=True
        def __init__(self):
            self.writes=[]
            self.mechanism_status=(time.monotonic(),'U,ok=1,ready=07,armed=0,fault=0,axis=255,token=00000000,seq=0000,neg=38,pos=38,busy=0,hold=07,vec=07')
        def _write(self,text):self.writes.append(text)
    fake=FakeBridge();app.bridge=fake
    app.mechanisms.tick()
    assert app.mechanisms.parallel.axis_efforts==(3500,150,150)
    assert all(not b.instate(['disabled']) for pair in app.mechanisms.buttons[:3] for b in pair)
    assert all(b.instate(['disabled']) for pair in app.mechanisms.buttons[3:] for b in pair)
    assert not any(x.startswith(('UJ','UE','UA')) for x in fake.writes)
    # Shared smooth sessions require all three prepared axes, even for one mouse axis.
    panel=app.mechanisms
    for partial in ('01','03','05','06'):
        fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].replace('ready=07','ready='+partial))
        panel.tick()
        assert all(b.instate(['disabled']) for pair in panel.buttons[:3] for b in pair)
        assert 'ID5' in panel.summary.get() and 'ID6' in panel.summary.get()
        assert all('准备' in label.cget('text') for label in panel.labels[:3])
        fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].replace('ready='+partial,'ready=07'))
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].replace('fault=0','fault=1'))
    panel.tick()
    assert '故障' in panel.summary.get()
    assert all('故障' in label.cget('text') for label in panel.labels[:3])
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].replace('fault=1','fault=0'))
    panel.tick()
    assert all(not b.instate(['disabled']) for pair in panel.buttons[:3] for b in pair)
    # Snapshot control is read-only and unavailable during driving.
    app.armed=True
    before=len(fake.writes)
    panel.read_position()
    assert len(fake.writes)==before
    app.armed=False
    # Both operator windows share control with a negotiated firmware only.
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1]+',mix=1,uack=1')
    panel.tick()
    from unittest.mock import patch
    panel.foreground=lambda w: w is root
    with patch.object(panel.window,'focus_displayof',return_value=root):
        assert panel.keyboard_eligible()
    panel.foreground=lambda w: w is panel.window
    with patch.object(panel.window,'focus_displayof',return_value=panel.window):
        assert panel.drive_focus() and app.keys.focused()
    from types import SimpleNamespace
    # Start the simulated 400 ms read with a fresh status. Window creation
    # and focus tests can consume the unused 100 ms of the status lifetime.
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1])
    panel.tick()
    now=time.monotonic()
    app.ctrl=SimpleNamespace(motors={i:SimpleNamespace(rpm=0,speed_at=now) for i in range(4)})
    before=len(fake.writes)
    panel.read_position()
    stamp=panel.position_request[1]
    line='UT,pf=0,cf=0,yf=0,sv=03,pv=03,ys=9,yv=1,stop=00,s0=0,s1=0,yvel=1,yp=125,pm0=370,pn0=0,pm1=40,pn1=1,st0=200,st1=210,pt0=212,pt1=230,yrx=195'
    fake.mechanism_diagnostics=(stamp+.08,line)
    for m in app.ctrl.motors.values():m.speed_at=stamp+.3
    panel.poll_position(stamp+.33)
    fake.mechanism_diagnostics=(stamp+.39,line.replace('=2','=4').replace('=195','=395'))
    panel.poll_position(stamp+.40)
    assert '+370' in panel.position_text.get() and '-40' in panel.position_text.get()
    assert fake.writes[before:]==['UT\r','UT\r']
    app.ctrl=None
    panel.foreground=lambda w:False
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].split(',mix=')[0])
    panel.tick()
    # A held yaw control must stay enabled while firmware reports busy.
    panel=app.mechanisms;held=panel.buttons[0][1]
    saved_hold=panel.check_hold;saved_keyboard=panel.check_keyboard
    panel.press(0,1,held)
    assert panel.mouse_session and panel.mouse_intent==(0,1000)
    assert panel.parallel.phase=='arming'
    panel.mouse_down=lambda:True
    panel.check_keyboard=lambda now:None
    panel.check_hold=lambda:None
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].replace('busy=0','busy=1').replace('token=00000000','token=00000001')+',va=1,vm=01')
    panel.tick()
    assert not held.instate(['disabled'])
    assert '松手停' in panel.labels[0].cget('text')
    assert all(b.instate(['disabled']) for b in panel.buttons[1])
    panel.stop()
    assert not panel.mouse_session and not panel.parallel.busy()
    panel.check_hold=saved_hold;panel.check_keyboard=saved_keyboard
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].replace('busy=1','busy=0').replace('va=1','va=0').replace('vm=01','vm=00'))
    panel.tick()
    before=len(fake.writes)
    app.mechanisms.enable_axis(1);app.mechanisms.enable_axis(2)
    assert len(fake.writes)==before and not panel.preparation.active
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].replace('ready=07','ready=01'))
    panel.tick()
    app.mechanisms.enable_axis(1);assert fake.writes[-1]=='UE1\rU?\r'
    app.mechanisms.enable_axis(2)
    assert not app.mechanisms.preparation.active and fake.writes[-1]=='UE1\rU?\r'
    fake.mechanism_status=(time.monotonic(),fake.mechanism_status[1].replace('ready=01','ready=03'))
    panel.tick()
    app.mechanisms.enable_axis(2)
    assert app.mechanisms.preparation.active
    assert fake.writes[-1]=='US\rUM?\rUT\rU?\r'
    assert not any(x.startswith('UE2') for x in fake.writes)
    # No jog intent exists while preparing: close must still cancel firmware work.
    assert app.mechanisms.client.intent is None
    app.mechanisms.close();assert fake.writes[-1]=='US\r'
    assert not app.mechanisms.preparation.active
    assert app.mechanisms.window is None
    # Deterministic focus tests avoid relying on the desktop window manager.
    class FocusWindow:
        def __init__(self):self.focused=None;self.destroyed=False
        def winfo_exists(self):return True
        def focus_displayof(self):return self.focused
        def winfo_toplevel(self):return self
        def destroy(self):self.destroyed=True
    focus=FocusWindow();app.mechanisms.window=focus
    app.mechanisms.enable_axis(1);before=len(fake.writes)
    focus.focused=focus;app.mechanisms.check_focus();assert len(fake.writes)==before
    focus.focused=None;app.mechanisms.check_focus();assert fake.writes[-1]=='US\r'
    focus.focused=root;app.mechanisms.enable_axis(2)
    app.mechanisms.check_focus();assert fake.writes[-1]=='US\r'
    # Lost Release events must not leave a continuously renewed intent.
    app.mechanisms.held_button=object()
    app.mechanisms.client.intent=(1,250)
    app.mechanisms.mouse_down=lambda:False
    app.mechanisms.check_hold()
    assert app.mechanisms.client.intent is None and fake.writes[-1]=='US\r'
    app.mechanisms.held_button=object();app.mechanisms.client.intent=(1,250)
    app.mechanisms.mouse_down=lambda:True
    focus.focused=None;app.mechanisms.check_hold()
    assert app.mechanisms.client.intent is None
    assert app.mechanisms.held_button is None
    def broken_write(text):raise OSError('simulated link loss')
    fake._write=broken_write
    app.mechanisms.close();assert focus.destroyed and app.mechanisms.window is None
    app.bridge=None
    print('PASS simulated online UI: three motor axes enabled, servo axes disabled, explicit prepare buttons')
    print('PASS Tk layout, six axes locked, no serial bridge, no armed outputs')
finally:
    x42s.list_ports=old
    # Preserve a pre-existing failure if the test window was closed externally.
    if root.tk.call("info","commands","winfo"):
        root.destroy()
