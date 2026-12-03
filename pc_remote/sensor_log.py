"""Bounded passive recording. No serial/device APIs and no actuator commands."""
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import queue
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
                'pc_remote/mechanism_client.py',
                'Core/Inc/board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h',
                'Core/Inc/nav_config.h','Core/Src/nav_io.c'):
        path = project / rel
        if path.is_file():
            hashes[rel] = hashlib.sha256(path.read_bytes()).hexdigest()
    firmware = {}
    for rel in ('cmake-build-debug/SmartHandling_RC.bin',):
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
                    'reason':self._reason,'directory':str(self.directory)}

    def wait(self, timeout=None):
        """Offline/teardown helper. Never call from the driving UI tick."""
        return self._done.wait(timeout)

    def _write_line(self, stream, value):
        stream.write(json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',',':'))+'\n')

    def _run(self):
        try:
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
