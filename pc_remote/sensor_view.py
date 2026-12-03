"""Read-only sensor presentation. Values originate only from STM32 L/L2 replies."""
import math
import threading
import time

SENSOR_KEYS = set('t it iv ax ay az gx gy gz qw qx qy qz ft fc d fx fy fq tv fv'.split())
NAV_KEYS = set('flags x_mm y_mm yaw_mrad cal'.split())

class TelemetryStore:
    def __init__(self):
        self._lock = threading.Lock()
        self._data = {'sensors': None, 'nav': None, 'sensors_at': 0.0, 'nav_at': 0.0}

    def accept(self, line, now=None):
        parts = line.strip().split()
        if not parts or parts[0] not in ('L', 'L2'):
            return False
        kind = 'sensors' if parts[0] == 'L2' else 'nav'
        required = SENSOR_KEYS if kind == 'sensors' else NAV_KEYS
        try:
            values = {}
            for item in parts[1:]:
                key, value = item.split('=', 1)
                if key in values or len(value) > 12:
                    return False
                values[key] = int(value)
                if not -4294967295 <= values[key] <= 4294967295:
                    return False
        except (ValueError, TypeError):
            return False
        if not required <= values.keys():
            return False
        if kind == 'sensors' and (values['iv'] not in (0, 1) or values.get('fe', 1) not in (0,1) or values['d'] < 0):
            return False
        with self._lock:
            self._data[kind] = values
            self._data[kind + '_at'] = time.monotonic() if now is None else now
        return True

    def snapshot(self):
        with self._lock:
            return {k: (dict(v) if isinstance(v, dict) else v) for k, v in self._data.items()}

def sensor_values(snapshot, now=None):
    now = time.monotonic() if now is None else now
    out = dict(imu_live=False, flow_live=False, accel=None, gyro=None, quaternion=None,
               euler=None, distance=None, raw_flow=None, velocity=None, quality=None,
               tof_status=None, flow_status=None, imu_age=None, flow_age=None,
               pose=None, flags=None, calibrated=False, nav_live=False, flow_enabled=None)
    p = snapshot.get('sensors')
    if p:
        transit = max(0.0, now - snapshot['sensors_at'])
        ia = ((p['t'] - p['it']) & 0xffffffff) / 1000 + transit
        fa = ((p['t'] - p['ft']) & 0xffffffff) / 1000 + transit
        flow_enabled=p.get('fe',1)!=0
        out.update(imu_age=ia, flow_age=fa if flow_enabled else None, flow_enabled=flow_enabled)
        imu = transit <= .75 and p['iv'] == 1 and ia <= .75
        flow = flow_enabled and transit <= .75 and p['fc'] > 0 and fa <= .75
        q = tuple(p[k] / 1e6 for k in ('qw', 'qx', 'qy', 'qz'))
        norm = sum(x*x for x in q)
        imu = imu and .8 <= norm <= 1.2
        out.update(imu_live=imu, flow_live=flow)
        if imu:
            w, x, y, z = (v/math.sqrt(norm) for v in q)
            angles = (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
                      math.asin(max(-1, min(1, 2*(w*y-z*x)))),
                      math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
            out.update(accel=tuple(p[k]/1e6 for k in ('ax','ay','az')),
                       gyro=tuple(math.degrees(p[k]/1e6) for k in ('gx','gy','gz')),
                       quaternion=q, euler=tuple(math.degrees(v) for v in angles))
        if flow:
            out.update(distance=p['d'], raw_flow=(p['fx'],p['fy']), quality=p['fq'],
                       tof_status=p['tv'], flow_status=p['fv'])
            if p['tv'] == 1 and p['fv'] == 1 and p['d'] >= 80:
                out['velocity'] = (p['fx']*p['d']/100000, p['fy']*p['d']/100000)
    p = snapshot.get('nav')
    if p and now - snapshot['nav_at'] <= .75:
        out.update(flags=p['flags'], calibrated=p['cal']==0, nav_live=True)
        if p['cal'] == 0 and p['flags'] & 512 and not p['flags'] & (1|256|4096):
            out['pose'] = (p['x_mm']/1000, p['y_mm']/1000, math.degrees(p['yaw_mrad']/1000))
    return out

def _vector(values, digits=3):
    return '--' if values is None else ', '.join(f'{v:+.{digits}f}' for v in values)

def _navigation_status(values):
    flags=values['flags']
    if not values['nav_live']:return '等待定位状态'
    if not values['calibrated']:return '未标定，位姿不可用'
    if flags&256:return '连续性丢失'
    if flags&4096:return '不满足平面假设'
    if values['pose'] is None:return '观测不足'
    if flags&8192:return 'IMU + 四轮里程计'
    return '降级里程计' if flags&32 else '融合观测有效'

class ImuPanel:
    """Embedded read-only values; never acquires a port or controls a motor."""
    def __init__(self,parent):
        from tkinter import ttk
        self.frame=ttk.LabelFrame(parent,text=' IMU 实时数据 ',padding=10)
        self.frame.columnconfigure(0,weight=1)
        self.labels={}
        rows=[('state','通信 / 有效性'),('imu_age','数据年龄'),
              ('euler','姿态 Roll / Pitch / Yaw  [°]'),
              ('gyro','角速度 X / Y / Z  [°/s]'),
              ('accel','加速度 X / Y / Z  [g]'),('quaternion','四元数 W / X / Y / Z'),
              ('pose','局部 X / Y / 航向'),('nav_state','定位状态'),
              ('flow_mode','MTF-02P'),('slip','打滑判断')]
        for row,(key,title) in enumerate(rows):
            ttk.Label(self.frame,text=title,foreground='#555555').grid(row=2*row,column=0,sticky='w',pady=(4 if row else 0,0))
            value=ttk.Label(self.frame,text='--',width=34,anchor='w',wraplength=270)
            value.grid(row=2*row+1,column=0,sticky='w')
            self.labels[key]=value

    def refresh(self,bridge):
        connected=bridge is not None and bridge.alive
        supported=connected and getattr(bridge,'sensor_supported',False)
        store=getattr(bridge,'telemetry',None) if supported else None
        values=sensor_values(store.snapshot() if store else {})
        live=values['imu_live']
        state=('未连接' if not connected else '当前固件未提供 IMU 上传' if not supported else
               'IMU 数据新鲜' if live else '等待 IMU / 数据过期')
        self.labels['state'].configure(text=state,foreground='#20733b' if live else '#b33a30')
        age=values['imu_age']
        self.labels['imu_age'].configure(text='--' if age is None else f'{age*1000:.0f} ms')
        for key in ('euler','gyro','accel','quaternion'):
            self.labels[key].configure(text=_vector(values[key],4 if key=='quaternion' else 3))
        pose=values['pose']
        self.labels['pose'].configure(text='--' if pose is None else f'{pose[0]:+.3f} m, {pose[1]:+.3f} m, {pose[2]:+.2f}°')
        self.labels['nav_state'].configure(text=_navigation_status(values))
        flow=values['flow_enabled']
        self.labels['flow_mode'].configure(text='当前未启用' if flow is False else '已启用' if flow else '等待主控状态')
        flags=values['flags']
        slip=('无光流地速，打滑不可判断' if flow is False else
              '不可判断' if flags is None or flags&128 else
              '疑似打滑 / 观测不一致' if flags&64 else '未检测到持续异常')
        self.labels['slip'].configure(text=slip)

class SensorWindow:
    def __init__(self, root):
        import tkinter as tk
        from tkinter import ttk
        self.window = tk.Toplevel(root)
        self.window.title('IMU / MTF-02P 实际数据')
        self.window.minsize(780, 430)
        self.labels = {}
        self.status = ttk.Label(self.window, text='未连接 / 等待 STM32 数据', padding=10)
        self.status.pack(fill='x')
        body = ttk.Frame(self.window, padding=(10,0,10,10))
        body.pack(fill='both', expand=True)
        body.columnconfigure(0, weight=1); body.columnconfigure(1, weight=1)
        groups = [
            ('亚博九轴 IMU · I²C', [('imu_state','通信状态'),('imu_age','数据年龄'),
             ('accel','加速度 XYZ / g'),('gyro','角速度 XYZ / °/s'),
             ('euler','原始 RPY / °'),('quaternion','四元数 WXYZ')]),
            ('MTF-02P · Micolink', [('flow_state','通信状态'),('flow_age','数据年龄'),
             ('distance','原始测距 / mm'),('raw_flow','原始光流 XY'),
             ('velocity','距离缩放 XY / m/s'),('quality','质量值'),
             ('tof_status','测距状态'),('flow_status','光流状态')])]
        for column,(title,rows) in enumerate(groups):
            box = ttk.LabelFrame(body, text=title, padding=10)
            box.grid(row=0,column=column,sticky='nsew',padx=(0,8) if column==0 else (8,0))
            box.columnconfigure(1,weight=1)
            for row,(key,label) in enumerate(rows):
                ttk.Label(box,text=label).grid(row=row,column=0,sticky='w',pady=6)
                self.labels[key]=ttk.Label(box,text='--',anchor='w',wraplength=255)
                self.labels[key].grid(row=row,column=1,sticky='ew',padx=(12,0),pady=6)
        pose=ttk.LabelFrame(body,text='融合定位 · 局部坐标',padding=10)
        pose.grid(row=1,column=0,columnspan=2,sticky='ew',pady=(12,0))
        for row,(key,label) in enumerate([('pose','X / Y / 航向'),('nav_state','有效性'),('slip','打滑判断')]):
            ttk.Label(pose,text=label).grid(row=row,column=0,sticky='w',pady=4)
            self.labels[key]=ttk.Label(pose,text='--')
            self.labels[key].grid(row=row,column=1,sticky='w',padx=15,pady=4)

    def exists(self):
        return bool(self.window.winfo_exists())

    def refresh(self, bridge):
        connected = bridge is not None and bridge.alive
        supported = connected and getattr(bridge,'sensor_supported',False)
        store = getattr(bridge,'telemetry',None) if supported else None
        values = sensor_values(store.snapshot() if store else {})
        title = ('未连接 / 无实时数据' if not connected else
                 '当前固件未提供传感器上传' if not supported else
                 f'共用 {bridge.port_name} · 原始测量不依赖底盘标定')
        self.status.configure(text=title)
        for key in ('accel','gyro','euler','quaternion','raw_flow','velocity'):
            self.labels[key].configure(text=_vector(values[key],4 if key=='quaternion' else 3))
        for key in ('distance','quality','tof_status','flow_status'):
            v=values[key];self.labels[key].configure(text='--' if v is None else str(v))
        for name in ('imu','flow'):
            live=values[name+'_live'];age=values[name+'_age']
            disabled=name=='flow' and values['flow_enabled'] is False
            self.labels[name+'_state'].configure(text='当前未启用' if disabled else '数据新鲜' if live else '等待 / 已过期',foreground='#555555' if disabled else '#20733b' if live else '#b33a30')
            self.labels[name+'_age'].configure(text='--' if age is None else f'{age*1000:.0f} ms')
        flags=values['flags'];pose=values['pose']
        self.labels['pose'].configure(text='--' if pose is None else f'{pose[0]:+.3f} m, {pose[1]:+.3f} m, {pose[2]:+.2f}°')
        state=_navigation_status(values)
        self.labels['nav_state'].configure(text=state,foreground='#20733b' if pose else '#b33a30')
        slip='未启用光流，打滑不可判断' if values['flow_enabled'] is False else '不可判断' if flags is None or flags&128 else '疑似打滑 / 观测不一致' if flags&64 else '未检测到持续异常'
        self.labels['slip'].configure(text=slip,foreground='#b33a30' if flags is not None and flags&64 else '#555555')
