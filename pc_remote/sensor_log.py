"""Bounded passive recording. No serial/device APIs and no actuator commands."""
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import queue
import re
import threading
import time
import uuid

FORMAT = 'stm32-remote-session-v1'
CASES = ('static','forward','backward','left','right','ccw','cw','rectangle','custom')
PHASES = ('start','end','note')


def marker_payload(case, phase, distance_mm='', yaw_deg='', note=''):
    if case not in CASES or phase not in PHASES:
        raise ValueError('Unknown experiment or marker phase')
    def number(value):
        if value is None or str(value).strip() == '':
            return None
        result = float(value)
        if not math.isfinite(result) or abs(result) > 10000000:
            raise ValueError('Reference must be a finite number within range')
        return result
    if len(str(note)) > 256:
        raise ValueError('Marker note is limited to 256 characters')
    return {'case':case,'phase':phase,'reference_distance_mm':number(distance_mm),
            'reference_yaw_deg':number(yaw_deg),'note':str(note),
            'reference_origin':'operator_reported_not_verified'}


def session_metadata(project, port, drive_config, sensor_supported):
    """Called only when beginning a session with driving locked."""
    project = Path(project)
    hashes = {}
    for rel in ('pc_remote/drive.py','pc_remote/drive_config.json','pc_remote/x42s.py',
                'pc_remote/keyboard_drive.py','pc_remote/sensor_log.py',
                'pc_remote/line_monitor.py','pc_remote/line_assist.py','pc_remote/heading_assist.py',
                'pc_remote/ops_track.py','pc_remote/ops_display.py',
                'pc_remote/race_line.py','pc_remote/race_session.py',
                'pc_remote/manual_line.py','pc_remote/ops_still.py',
                'pc_remote/race_observation.py','pc_remote/traction_control.py',
                'Core/Src/ops.c','Core/Src/mechanism_app.c','Core/Inc/mechanism_port.h',
                'pc_remote/mechanism_client.py','pc_remote/mechanism_panel.py',
                'pc_remote/parallel_client.py','pc_remote/linked_unlock.py',
                'pc_remote/ops_guard.py','pc_remote/encoder_link.py','pc_remote/wheel_sync.py',
                'Core/Src/encoder_port.c','Core/Src/dm_j4310_yaw_guard.c',
                'Core/Src/mechanism_parallel.c','Core/Src/mechanism_port.c',
                'Core/Inc/board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h',
                'Core/Inc/nav_config.h','Core/Src/nav_io.c'):
        path = project / rel
        if path.is_file():
            hashes[rel] = hashlib.sha256(path.read_bytes()).hexdigest()
    firmware = {}
    for rel in ('cmake-build-debug/SmartHandling_RC.bin',
                'validation_link_20261226/yaw_reversal/EN1_speed_remote_yaw.bin',
                'validation_link_20261226/priority_release/EN1_linked_release.bin'):
        path = project / rel
        if path.is_file():
            raw = path.read_bytes()
            firmware[rel] = {'bytes':len(raw),'sha256':hashlib.sha256(raw).hexdigest()}
    return {'data_origin':'live_serial','port':str(port),'baud':115200,
            'drive_config':drive_config,'imu_upload_supported':bool(sensor_supported),
            'source_sha256':hashes,'local_firmware_candidates_not_device_verified':firmware,
            'encoder_protocol_assumption':'Emm 0x36 signed-magnitude BE32, 65536 counts/motor rev',
            'encoder_counts_per_rev_assumed':65536,'geometry_calibrated_by_recording':False,
            'imu_mount_operator_description':'bottom central printed enclosure; chip axes unverified',
            'body_axes':'x forward, y left, z up, yaw CCW',
            'wheel_ids':{'LF':2,'RF':3,'LR':1,'RR':4},
            'scope':'passive IMU + wheel remote test; no MTF enable or motor correction',
            'time_semantics':'host_monotonic_ns is PC capture/processing time, not sensor acquisition time',
            'imu_time_semantics':'L2 t/it are uint32 MCU upload/sample-estimate ms; not PC clock',
            'reference_semantics':'markers are manually reported references, never sensor truth'}


class LinkedDiagnostics:
    """Bounded EN1 counters. Run on the log writer or during offline export."""
    _VECTOR = re.compile(r'UV([0-9A-F]{8})[0-9A-F]{4}' + r'([+-][0-9A-F]{4})' * 3 + r'\r')

    def __init__(self, profile=None):
        self.enabled = profile == 'EN1'
        self._waiting = self._release = False
        self._token = None
        self._previous = [0, 0, 0]
        self.stats = {'vectors':0, 'direction_changes':[0,0,0], 'changed_while_pending':0,
                      'release_prompts':0, 'blocked':0, 'write_errors':0, 'manual_locks':0, 'stop_events':0,
                      'faults':0, 'overflows':0, 'first_alert':'', 'first_fault':''}

    def observe(self, kind, p):
        if not isinstance(p, dict):
            return
        s = self.stats
        if kind == 'control_state':
            if p.get('profile') != 'EN1' or 'axis_request' not in p:
                return
            self.enabled = True
            waiting = bool(p.get('axis_ack_pending') and p.get('axis_sent') != p['axis_request'])
            release = bool(p.get('axis_release_required'))
            s['changed_while_pending'] += waiting and not self._waiting
            s['release_prompts'] += release and not self._release
            self._waiting, self._release = waiting, release
            return
        if not self.enabled:
            return
        if kind == 'reversal_timing':
            # Sampled key timing only. Do not classify a hint as a fault,
            # a confirmed vector, or measured physical movement.
            axis, risk = p.get('axis'), p.get('risk')
            hold, gap, wait = p.get('hold_ms'), p.get('gap_ms'), p.get('last_wait_ms')
            if (axis not in ('J','K','L') or type(risk) is not bool
                    or type(hold) is not int or hold < 0
                    or type(gap) is not int or not 0 <= gap <= 350
                    or (wait is not None and (axis != 'J' or type(wait) is not int or not 0 <= wait <= hold))):
                return
            counts = s.setdefault(kind, dict(observed=[0]*3, short=[0]*3, late_j=0))
            index = 'JKL'.index(axis)
            counts['observed'][index] += 1
            counts['short'][index] += risk
            counts['late_j'] += bool(risk and wait is not None and wait < 300)
            return
        if kind == 'wheel_recheck':
            position, status = p.get('position_missing'), p.get('status_missing')
            for ids in (position, status):
                if (not isinstance(ids, list) or len(ids) > 4
                        or any(type(i) is not int or not 1 <= i <= 4 for i in ids)
                        or len(set(ids)) != len(ids)):
                    return
            if not position and not status:
                return
            # A position retry sends four reads but only the missing IDs
            # contribute to the per-wheel counters. No recovery is inferred.
            counts = s.setdefault('wheel_rechecks', dict(cycles=0, position_batches=0, status_reads=0,
                                                        position_by_id=[0]*4, status_by_id=[0]*4))
            counts['cycles'] += 1
            counts['position_batches'] += bool(position)
            counts['status_reads'] += len(status)
            for motor in position:
                counts['position_by_id'][motor-1] += 1
            for motor in status:
                counts['status_by_id'][motor-1] += 1
            return
        if kind == 'axis_receipt':
            # Only confirmed desktop decisions count. A raw U? line or a
            # release receipt cannot establish which packet the UI accepted.
            event = p.get('event')
            if event in ('query', 'compact', 'status', 'timeout'):
                counts = s.setdefault('receipt_checks', dict(query=0, compact=0, status=0, timeout=0))
                counts[event] += 1
            return
        if kind == 'tx_write':
            line = p.get('ascii')
            if not isinstance(line, str) or p.get('accepted_bytes') != len(line):
                return
            if line in ('US\r','UX\r','UBH\r','UBD\r'):
                self._token = None
                return
            match = self._VECTOR.fullmatch(line)
            if not match:
                return
            # Compare consecutive nonzero writes within a single session.
            if self._token != match[1]:
                self._token = match[1]
                self._previous = [0, 0, 0]
            s['vectors'] += 1
            for i in range(3):
                value = int(match[i + 2], 16)
                if value:
                    s['direction_changes'][i] += value * self._previous[i] < 0
                    self._previous[i] = value
            return
        if kind == 'tx_blocked':
            s['blocked'] += 1
            reason = p.get('reason') or '写入前拦截'
        elif kind == 'tx_error':
            s['write_errors'] += 1
            reason = p.get('error') or '串口写入失败'
        elif kind == 'mechanism_fault':
            s['faults'] += 1
            reason = p.get('summary') or '机构故障'
            if not s['first_fault']:
                s['first_fault'] = str(reason)[:160]
        elif kind == 'operator_action' and p.get('action') == 'emergency_stop':
            # Enter uses the same stop path as trips. Keep its record but
            # do not let a normal lock hide the first subsequent alert.
            if p.get('reason') in ('手动锁定整车','手动锁定底盘'):
                s['manual_locks'] += 1
                return
            s['stop_events'] += 1
            reason = p.get('reason') or '主动或保护停车'
        elif kind == 'rx_overflow':
            s['overflows'] += 1
            reason = '串口接收溢出'
        else:
            return
        if not s['first_alert']:
            s['first_alert'] = str(reason)[:160]

    def result(self):
        return self.stats if self.enabled else None


class SessionRecorder:
    def __init__(self, base_directory, metadata, queue_size=4096):
        if metadata.get('data_origin') not in ('live_serial','offline_test','replay'):
            raise ValueError('An explicit data_origin is required')
        if queue_size < 1:
            raise ValueError('queue_size must be positive')
        self.metadata = json.loads(json.dumps(metadata, allow_nan=False))
        self.started_ns = time.monotonic_ns()
        self.metadata.update(format=FORMAT, started_utc=datetime.now(timezone.utc).isoformat(),
                             host_start_monotonic_ns=self.started_ns, queue_capacity=queue_size)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        self.directory = Path(base_directory) / (stamp+'_'+uuid.uuid4().hex[:12])
        self.directory.mkdir(parents=True, exist_ok=False)
        self.path = self.directory/'events.jsonl'
        self._queue = queue.Queue(maxsize=queue_size)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._done = threading.Event()
        self._accepting = True
        self._sequence = 1
        self._accepted = self._written = self._dropped = 0
        self._error = ''
        self._complete = False
        self._linked = None
        self._reason = ''
        self._thread = threading.Thread(target=self._run, name='sensor-log-writer', daemon=True)
        self._thread.start()

    def record(self, kind, payload, host_ns=None):
        # This lock protects only queue/counters; the writer never holds it during I/O.
        with self._lock:
            if not self._accepting or self._error:
                return False
            event = {'seq':self._sequence,'kind':str(kind),
                     'host_monotonic_ns':time.monotonic_ns() if host_ns is None else int(host_ns),
                     'payload':dict(payload)}
            try:
                self._queue.put_nowait(event)
            except queue.Full:
                self._dropped += 1
                return False
            self._sequence += 1
            self._accepted += 1
            return True

    def stop(self, reason='operator_stop'):
        with self._lock:
            if self._accepting:
                self._reason = str(reason)
            self._accepting = False
            self._stop.set()

    def snapshot(self):
        with self._lock:
            return {'accepting':self._accepting,'complete':self._complete,
                    'finished':self._done.is_set(),'accepted':self._accepted,
                    'written':self._written,'dropped':self._dropped,
                    'queued':self._queue.qsize(),'error':self._error,
                    'reason':self._reason,'directory':str(self.directory),'linked':self._linked}

    def wait(self, timeout=None):
        """Offline/teardown helper. Never call from the driving UI tick."""
        return self._done.wait(timeout)

    def _write_line(self, stream, value):
        stream.write(json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',',':'))+'\n')

    def _run(self):
        try:
            diagnostics = LinkedDiagnostics(self.metadata.get('profile'))
            with self.path.open('x', encoding='utf-8', newline='\n') as stream:
                self._write_line(stream, {'seq':0,'kind':'session_start',
                    'host_monotonic_ns':self.started_ns,'payload':self.metadata})
                flushed = time.monotonic()
                while not (self._stop.is_set() and self._queue.empty()):
                    try:
                        event = self._queue.get(timeout=.05)
                    except queue.Empty:
                        event = None
                    if event is not None:
                        self._write_line(stream, event)
                        diagnostics.observe(event['kind'], event['payload'])
                        with self._lock:
                            self._written += 1
                    if time.monotonic()-flushed >= .25:
                        stream.flush()
                        flushed = time.monotonic()
                with self._lock:
                    sequence = self._sequence
                    stats = {'accepted':self._accepted,'written':self._written,
                             'dropped':self._dropped,'reason':self._reason}
                self._write_line(stream, {'seq':sequence,'kind':'session_end',
                    'host_monotonic_ns':time.monotonic_ns(),'payload':stats})
                stream.flush()
            with self._lock:
                self._linked = diagnostics.result()
                self._complete = True
        except Exception as exc:  # Disk/serialization failures must not escape into control.
            with self._lock:
                self._error = f'{type(exc).__name__}: {exc}'
                self._accepting = False
                self._stop.set()
        finally:
            try:
                with (self.directory/'status.json').open('x',encoding='utf-8') as f:
                    state=self.snapshot()
                    state['finished']=True  # wait() is released after this final status write.
                    json.dump(state,f,ensure_ascii=False,indent=2)
            except OSError:
                pass
            self._done.set()
