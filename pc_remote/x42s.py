"""PC side of the X42S motor control: slcan serial bridge + ZDT X42S (Emm firmware) CAN protocol.

Frame layout (ZDT manual V1.0.5): extended CAN ID = (address << 8) | packet, data = command bytes,
last byte is the fixed checksum 0x6B. All frames used here fit in one packet.
"""
import logging
import threading
import time

import serial
import serial.tools.list_ports
from sensor_view import TelemetryStore
import ops_display
import can2_health
import re
from encoder_link import EncoderLink

CHECK = 0x6B
COUNTS_PER_REV = 65536  # Emm 0x36 position: 65536 counts per motor shaft revolution


class BridgeError(Exception):
    pass


class SlcanBridge:
    """Talks to the STM32 CAN bridge firmware over a serial port."""

    # Legacy offline bridge adapters may implement only the original L2 interface.
    ops_v2 = ops_supported = ops_trip = encoder_v1 = False
    ops_sample = None
    ops50 = False
    ignore_can2 = False
    wheel_trip = None

    def __init__(self, port, baud=115200):
        self.port_name = port
        self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=0.5)
        self._wlock = threading.Lock()
        self._write_failure = None
        self._replies = []          # non-frame response lines (V..., E..., F...)
        self._reply_cv = threading.Condition()
        self.on_frame = None        # callback(ext_id: int, data: bytes)
        self.wheel_timeout = False
        self.tx_acks = 0
        self.errors = 0
        self.ops_sample = None
        self.ops_supported = False
        self.ops_v2 = False
        self.ops_link = ops_display.OpsLink()
        self.telemetry = TelemetryStore()
        self.sensor_supported = False
        self.mechanism_status = None
        self.mechanism_ack = None
        self.mechanism_diagnostics = None
        self.axis_watch = None
        self.can2_health = None
        self._checking_ul = False
        self.mechanism_fault = None
        self.mechanism_config = None
        self.mechanism_info = None
        self.mechanism_mode = None
        self.mechanism_rejection = None
        self.mechanism_readback = None
        self._recorder = None
        self.recording_errors = 0
        self._running = True
        self._channel_started = False
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    # ------------------------------------------------------------ low level
    def _write(self, text, *, check=None):
        if getattr(self, 'ignore_can2', False):
            # A whole write must consist exclusively of bridge commands, EN1/OPS
            # polls or single-packet wheel commands. No U*, arbitrary CAN or PID.
            if not text.endswith('\r') or not all(_CHASSIS_CMD.fullmatch(s)
                    for s in text[:-1].split('\r')):
                raise BridgeError('仅底盘模式拒绝非四轮指令')
        data = text.encode('ascii')
        with self._wlock:
            # A wheel refresh and a keyboard action can queue behind each
            # other. Reject stale intent here, after acquiring the writer.
            # Never stop recursively while the serial lock is held.
            health=getattr(self,'can2_health',None)
            problem=getattr(self, '_write_failure', None)
            if not problem and health is not None:
                problem=health.issue()
            if getattr(self,'_running',True) is False:
                problem=problem or '串口接收已中断'
            if problem and not can2_health.allowed_when_faulted(text):
                self._record('tx_blocked', {'ascii':text, 'reason':problem})
                if check is not None:
                    return problem
                raise OSError(problem)
            if check is not None:
                reason = check()
                if reason:
                    self._record('tx_blocked', {'ascii':text, 'reason':reason})
                    return reason
            try:
                accepted = self.ser.write(data)
                if accepted != len(data):
                    raise OSError(f'串口写入不完整 {accepted}/{len(data)}')
            except (serial.SerialException, OSError) as exc:
                # Publish before releasing the writer lock. Even a later successful
                # stop cannot prove which bytes from a partial frame reached the MCU.
                if not getattr(self, '_write_failure', None):
                    self._write_failure = f'串口发送中断 · {exc}'
                self._record('tx_error', {'ascii':text,'error':str(exc)})
                raise
            self._record('tx_write', {'ascii':text,'accepted_bytes':accepted})

    def write_guarded(self, text, check):
        return self._write(text, check=check)

    def attach_recorder(self, recorder):
        self._recorder = recorder

    def detach_recorder(self, recorder):
        if getattr(self, '_recorder', None) is recorder:
            self._recorder = None

    def _record(self, kind, payload):
        recorder = getattr(self, '_recorder', None)
        if recorder is not None:
            try:
                recorder.record(kind, payload)
            except Exception:
                self.recording_errors = getattr(self, 'recording_errors', 0) + 1

    def _read_loop(self):
        try:
            self._read_frames()
        except Exception as exc:
            # A failed callback must not leave a dead reader advertising a
            # live connection. Never send commands from the receive thread.
            self._running = False
            self._record('lifecycle', {'event':'serial_reader_failed','error':str(exc)})
            logging.getLogger(__name__).exception('串口接收线程异常，已禁止新动作')
        finally:
            self._running = False

    def _read_frames(self):
        buf = bytearray()
        overflow = False
        while self._running:
            try:
                # Wait for one byte when idle. Never hold a short lease ACK for
                # the entire serial timeout while waiting to fill a 256-byte block.
                chunk = self.ser.read(max(1,min(256,getattr(self.ser,'in_waiting',0))))
            except (serial.SerialException, OSError):
                self._record('lifecycle', {'event':'serial_read_failed'})
                self._running = False
                break
            if chunk:
                self._record('rx_chunk', {'hex':chunk.hex()})
            for b in chunk:
                if b == 0x07:
                    self.errors += 1
                elif b == 0x0D:
                    if not overflow:
                        self._handle_line(buf.decode("ascii", "replace"))
                    buf.clear()
                    overflow = False
                elif not overflow and len(buf) < 1024:
                    buf.append(b)
                elif not overflow:
                    self._record('rx_overflow', {'limit_bytes':1024})
                    overflow = True
                    buf.clear()
                    self.errors += 1

    def _handle_line(self, line):
        self._record('rx_line', {'line':line})
        line = line.strip()
        if line.startswith('UL,') and getattr(self,'can2_health',None) is not None:
            self.can2_health.accept(line)
            return
        if line.startswith('UO,'):
            watch = getattr(self,'axis_watch',None)
            if watch is not None:
                watch.accept(line)
            return
        if line.startswith('EN1'):
            if self.encoder_v1:
                self.encoder_link.accept(line)
            return
        if line in ('W,OPS','W,OPS_LOCK','W,ENC','W,ENC_LOCK','W,ENC_LIMIT'):
            self.ops_trip = True
            return
        if line == 'W,TIMEOUT':
            self.wheel_timeout = True
            return
        if line.startswith('OP2'):
            if self.ops_v2 or self.ops50:
                self.ops_sample = self.ops_link.accept(line)
            return
        if line.startswith('OP1,'):
            if not self.ops_v2:
                self.ops_sample = ops_display.parse(line)
            return
        if line != 'L LEGACY_DISABLED OPS_USE_P?' and line.startswith(('L2 ', 'L ')) and not line.startswith('L RESET') and line != 'L DISABLED_OPS_NOT_INSTALLED':
            if not self.telemetry.accept(line):
                self.errors += 1
            return
        if line.startswith('U,') and not getattr(self,'_checking_ul',False):
            self.mechanism_status = (time.monotonic(),line)
            if 'ok=0' in line.split(','):
                self.mechanism_rejection = self.mechanism_status
            return
        if line.startswith('UK,'):
            self.mechanism_ack = (time.monotonic(),line)
            return
        if line == 'USM,ok=1':
            # A reduction receipt must never displace the UV acknowledgement.
            return
        if line.startswith('UNR,'):
            # Keep the synchronous bench reply below as well.
            self.mechanism_readback = (time.monotonic(), line)
        typed = {'UT,':'mechanism_diagnostics', 'UC,':'mechanism_config',
                 'UI,':'mechanism_info', 'UM,':'mechanism_mode', 'UF,':'mechanism_fault'}
        name = typed.get(line[:3])
        if name is not None:
            setattr(self, name, (time.monotonic(), line))
            # Also retain the existing command queue for synchronous bench tools.
        if line[:1] == "T":
            if (not re.fullmatch(r'T[01][0-9A-Fa-f]{7}[0-8][0-9A-Fa-f]{0,16}',line)
                    or len(line)!=10+2*int(line[9])):
                self.errors+=1
                return
            try:
                ext_id = int(line[1:9], 16)
                dlc = int(line[9])
                data = bytes.fromhex(line[10:10 + 2 * dlc])
            except ValueError:
                return
            if len(data) == dlc and self.on_frame:
                self.on_frame(ext_id, data)
        elif line in ("Z", "z"):
            self.tx_acks += 1
        else:
            with self._reply_cv:
                self._replies.append(line)
                if len(self._replies) > 16:
                    del self._replies[0]
                self._reply_cv.notify_all()

    def _command(self, cmd, prefix, timeout=0.5):
        """Send a command and wait for a reply line starting with prefix ('' = bare OK)."""
        with self._reply_cv:
            self._replies.clear()
        self._write(cmd + "\r")
        deadline = time.monotonic() + timeout
        with self._reply_cv:
            while True:
                for i, line in enumerate(self._replies):
                    if line.startswith(prefix) if prefix else line == "":
                        return self._replies.pop(i)
                left = deadline - time.monotonic()
                if left <= 0:
                    raise BridgeError(f"no reply to {cmd!r}")
                self._reply_cv.wait(left)

    # ----------------------------------------------------------- public API
    def probe_lift_trace(self):
        """Read the RAM latch before starting a session. Never clear it."""
        self._checking_ul = True
        try:
            return can2_health.identify(self._command('UL?', ('UL,', 'U,'), timeout=.30))
        finally:
            self._checking_ul = False

    def open_channel(self, *, require_ops=False, require_drive=False, require_fused=False, ignore_can2=False, optional_ops50=False):
        if ignore_can2 and (not require_fused or require_ops or getattr(self,'axis_watch',None) is not None
                            or getattr(self,'can2_health',None) is not None):
            raise BridgeError('仅底盘模式需要独立的 EN1 + OPS50 连接')
        if getattr(self, 'ignore_can2', False) and not ignore_can2:
            raise BridgeError('切换底盘模式需断开重连')
        self.ignore_can2 = ignore_can2
        self.ops50 = False
        self._optional_ops50 = False
        if require_fused:
            require_drive = True
        self._write("\r\r")
        time.sleep(0.05)
        version = self._command("V", "V")
        if version != "V1013":
            raise BridgeError(f"unexpected firmware version {version!r}")
        protected = require_ops or require_drive
        wanted = ('LOPS2G',) if require_ops else ('LOPS2G','LENC1G')
        if protected:
            # Read capabilities before opening CAN or sending any motor setup.
            answer = self._command('L?',('LOPS2','LENC1','LNAV1','L DISABLED_OPS_NOT_INSTALLED',
                                          'L LEGACY_DISABLED OPS_USE_P?'),timeout=.3)
            if answer not in wanted:
                raise BridgeError('需要带停车保护的四轮固件（'+' / '.join(wanted)+'），未打开 CAN')
        # An OPS50 controller can also be opened via the encoder-only launcher.
        # Probe the board type in both protected EN1 paths without switching
        # the caller's chosen drive mode or enabling OPS on an old controller.
        fused_board=False
        if protected and answer=='LENC1G':
            capability=self._command('L3','L',timeout=.3)
            if capability not in ('LENC1G','LENC1OPS50'):
                raise BridgeError('EN1 能力回读异常，未打开 CAN')
            fused_board=capability=='LENC1OPS50'
        if require_fused and not fused_board:
            raise BridgeError('需要 EN1 + OPS 50 Hz 固件，未打开 CAN')
        if ignore_can2:
            diag = dict(s.split('=',1) for s in self.diagnostics().split(',')[1:])
            if (diag.get('FLAGS') != '00000001' or any(diag.get(k) != '00000000'
                    for k in ('ESR','WEXP','FAILSAFE'))):
                raise BridgeError('CAN1 状态异常，未开桥')
        elif fused_board:
            # Probe only after the protected EN1 OPS50 capability. In particular
            # never send C/S6/O to an already failed diagnostic controller.
            try:
                self.can2_health = self.probe_lift_trace()
            except ValueError as exc:
                raise BridgeError(str(exc)) from exc
        if self.ops_trip or getattr(self, 'wheel_timeout', False):
            raise BridgeError('主控已报停车保护，未打开 CAN')
        self._channel_started = True
        self._command("C", "")
        self._command("S6", "")
        errors_before = self.errors
        self._command("O", "")
        if self.errors != errors_before:
            raise BridgeError("bridge refused to open CAN (HSE clock missing or bus stuck)")
        # The receiver can publish W,ENC_LOCK or W,TIMEOUT during the
        # handshake. Never clear it after O. A fresh bridge starts unlatched.
        if self.ops_trip or getattr(self, 'wheel_timeout', False):
            raise BridgeError('开桥期间主控触发停车保护，禁止驾驶')
        self.ops_v2 = self.ops_supported = False
        self.ops_sample = None
        self.ops_link = ops_display.OpsLink()
        self.encoder_link = EncoderLink()
        self.encoder_v1 = False
        reply = None
        try:
            reply = self._command('L?', ('LOPS2','LENC1','LNAV1','L DISABLED_OPS_NOT_INSTALLED','L LEGACY_DISABLED OPS_USE_P?'), timeout=0.3)
            self.sensor_supported = reply == 'LNAV1'
            self.ops_v2 = reply in ('LOPS2', 'LOPS2G')
            self.ops_supported = self.ops_v2 or reply == 'L LEGACY_DISABLED OPS_USE_P?'
        except BridgeError:
            self.sensor_supported = False  # read-only tools may use older bridges
        if protected and reply != answer:
            self.ops_v2 = False
            raise BridgeError('四轮固件复核失败，禁止驾驶')
        self.encoder_v1 = reply == 'LENC1G'
        if self.ops_trip or getattr(self, 'wheel_timeout', False):
            raise BridgeError('复核期间主控触发停车保护，禁止驾驶')
        if require_fused:
            if self._command('LG','LG,',timeout=.3) != 'LG,OK':
                raise BridgeError('主控拒绝绑定 OPS，禁止驾驶')
            self.ops_link = ops_display.OpsLink(fast=True)
            self.ops50 = self.ops_supported = True
            self._pose_due = 0.0
        elif optional_ops50 and fused_board:
            # Non-blocking OP1 display on EN1 + OPS50 firmware: never bind LG
            # so OPS gyro warm-up never blocks manual unlocking.
            self.ops_supported = True
            self._optional_ops50 = True
            self._pose_due = 0.0

    def poll_ops(self):
        if self.encoder_v1:
            query = self.encoder_link.request()
            if query is not None:
                self._write(query)
            watch = getattr(self,'axis_watch',None)
            if self.ops50 and time.monotonic() >= self._pose_due:
                # Normal OPS display at 10 Hz. Use the existing second slot
                # for chassis-only race feedback. EN1 always goes first.
                query = self.ops_link.request(skip_pending=True)
                if query is not None:
                    self._pose_due = time.monotonic() + (.034 if watch is not None or getattr(self,'ignore_can2',False) else .080)
                    self._write(query)
            elif getattr(self, '_optional_ops50', False) and time.monotonic() >= self._pose_due:
                self._pose_due = time.monotonic() + .080
                self._write('P?\r')
            if watch is not None and self.ops50:
                query = watch.request()
                if query:
                    self._write(query)
            health=getattr(self,'can2_health',None)
            if health is not None and health.due():
                self._write('UL?\r')
        elif self.ops_v2:
            query = self.ops_link.request(skip_pending=True)
            if query is not None:
                self._write(query)

    def request_telemetry(self):
        if self.encoder_v1:
            self.poll_ops()
        elif self.ops_v2:
            self._write(self.ops_link.request())
        elif self.ops_supported:
            self._write('P?\r')
        elif self.sensor_supported:
            self._write('L2\rL\r')

    def diagnostics(self):
        return self._command("E", "E,")

    def send(self, ext_id, data, *, check=None):
        data = bytes(data)
        line = f"T{ext_id:08X}{len(data)}{data.hex().upper()}\r"
        if check is not None:
            return self.write_guarded(line, check)
        self._write(line)

    def keepalive(self):
        self._write("\r")

    @property
    def alive(self):
        return self._running and not getattr(self, '_write_failure', None)

    def close(self, *, verify_closed=False):
        if verify_closed or (getattr(self,'ignore_can2',False) and self._channel_started):
            try:
                self._command('C', '')
                if 'FLAGS=00000001' not in self.diagnostics().split(','):
                    raise BridgeError('CAN1 关桥未确认')
            finally:
                self._running = False
                self._reader.join(timeout=.5)
                self.ser.close()
            return
        try:
            if self._running and self._channel_started:
                self._write("C\r")
                time.sleep(0.1)
        except (serial.SerialException, OSError):
            pass
        self._running = False
        self._reader.join(timeout=0.5)
        self.ser.close()


def list_ports():
    return [p.device for p in serial.tools.list_ports.comports()]


# ---------------------------------------------------------------- Emm protocol
def frame_speed(rpm, acc):
    """F6 dir v_hi v_lo acc sync 6B. Positive rpm -> DIR 0 (CW), negative -> DIR 1 (CCW)."""
    v = min(abs(int(rpm)), 3000)
    return bytes([0xF6, 1 if rpm < 0 else 0, v >> 8, v & 0xFF, acc & 0xFF, 0x00, CHECK])


FRAME_STOP = bytes([0xFE, 0x98, 0x00, CHECK])


def frame_enable(on):
    return bytes([0xF3, 0xAB, 1 if on else 0, 0x00, CHECK])


def frame_heartbeat(ms, save=False):
    return bytes([0x68, 0x38, 1 if save else 0]) + int(ms).to_bytes(4, "big") + bytes([CHECK])


def frame_read(code):
    return bytes([code, CHECK])


READ_SPEED, READ_POSITION, READ_STATUS = 0x35, 0x36, 0x3C
_CHASSIS_CMD = re.compile(
    r'(?:|V|L\?|L3|LG|C|S6|O|E|P[2E][0-9A-F]{4}|T00000[1-4]00'
    r'(?:2(?:24|35|36|3C)6B|8683800000001F46B|4FE98006B|5F3AB0[01]006B|7F60[01][0-9A-F]{6}006B))')


class MotorState:
    def __init__(self, addr):
        self.addr = addr
        self.target_rpm = 0
        self.zero_resends = 0
        self.finish_after = None
        self.zero_pair = (None, None)
        self.rpm = None
        self.bus_sample = None
        self.position = None        # accumulated counts, signed
        self.position_sample = None # immutable (rx time, counts) for synchronous batches
        self.position_pair = (None, None)  # read-only coast display
        self.status_h = None        # 0x3C byte 1: encoder/calibration/protection flags
        self.status_m = None        # 0x3C byte 2: enable/in-position/stall flags
        # Single serial reader publishes immutable samples for GUI fault snapshots.
        self.recent_speed = ()
        self.speed_at = None        # monotonic time of the last validated 0x35
        self.position_at = None     # monotonic time of the last validated 0x36
        self.status_at = None       # monotonic time of the last validated 0x3C
        self.last_ack = None        # (command, status byte)
        self.last_seen = 0.0

    def finish_coast(self, now):
        # Only a stopped wheel can finish a commanded ramp. Never use a cached
        # pre-release zero or count the same 0x35 sample twice.
        if self.finish_after is None or self.target_rpm or self.zero_resends:
            return False
        if now-self.finish_after >= 2.1:
            self.finish_after = None
            return False
        first, last = self.zero_pair
        if (first is None or first <= self.finish_after or
                not 0.05 <= last-first < 0.18 or not 0 <= now-last < 0.15):
            return False
        self.finish_after = None
        return True

    @property
    def online(self):
        return time.time() - self.last_seen < 1.0

    @property
    def enabled(self):
        return None if self.status_m is None else bool(self.status_m & 0x01)

    @property
    def fault_text(self):
        faults = []
        if self.status_h is not None:
            if (self.status_h & 0x03) != 0x03:
                faults.append("编码器/校准未就绪")
            if self.status_h & 0x10:
                faults.append("过热保护")
            if self.status_h & 0x20:
                faults.append("过流保护")
        if self.status_m is not None and self.status_m & 0x0C:
            faults.append("堵转")
        return "、".join(faults)


class MotorController:
    """Runs a 10 Hz loop: refreshes speed commands and polls feedback for each motor."""

    PERIOD = 0.1

    def __init__(self, bridge, addrs, acc=10, heartbeat_ms=500, log=print, *, external_poll=False):
        self.bridge = bridge
        self.external_poll = external_poll  # One owner of the PE/P2 request tokens.
        self.motors = {a: MotorState(a) for a in addrs}
        self.acc = acc
        self.log = log
        self._lock = threading.Lock()
        self._running = True
        self.ops_guard = None
        self.worker_fault = None
        self.feedback_session = None  # Unique to one armed EN1/sr session.
        self._feedback_batch = None  # Written only by the poll worker.
        self._deadman_timeout = None   # set by feed(); None = dead-man switch off
        self._last_feed = 0.0
        bridge.on_frame = self._on_frame
        if heartbeat_ms:
            # Motor-side timeout (not saved to flash): the motor stops by itself if
            # it receives no valid command for this long, e.g. CAN wire pulled.
            for a in addrs:
                bridge.send(a << 8, frame_heartbeat(heartbeat_ms))
                time.sleep(0.01)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # ---------------------------------------------------------------- commands
    def _guard_ok_locked(self):
        if getattr(self,'worker_fault',None):
            return False
        if self.ops_guard is None:
            if getattr(self.bridge,'encoder_v1',False):
                self._stop_all_locked()
                self.log('尚未绑定 EN1 手动会话，已拒绝转速请求')
                return False
            return True
        reason = self.ops_guard.check(self.bridge)
        if not reason:
            return True
        self._stop_all_locked()
        self.log(reason + '，已请求四轮急停')
        return False

    def _motion_issue(self):
        return self.ops_guard.check(self.bridge, controller=self)

    def _send_speed_locked(self, addr, frame):
        # Stops and zero requests must remain unconditional, even after a
        # lease expires. Legacy bridge adapters implement only send(id,data).
        if (self.motors[addr].target_rpm and getattr(self.bridge, 'encoder_v1', False)
                and hasattr(self.bridge, 'write_guarded')):
            reason = self.bridge.send(addr << 8, frame, check=self._motion_issue)
            if reason:
                self._stop_all_locked()
                self.log(reason + '，已请求四轮急停')
                return False
        else:
            self.bridge.send(addr << 8, frame)
        return True

    def set_target(self, addr, rpm):
        with self._lock:
            # This legacy per-wheel interface has no timestamp. EN1 uses
            # set_targets(..., sampled_at=...) even for one wheel.
            if rpm and getattr(self.bridge, 'encoder_v1', False):
                self._stop_all_locked()
                return False
            if rpm and not self._guard_ok_locked():
                return False
            m = self.motors[addr]
            if rpm != m.target_rpm:
                m.finish_after = None
            if rpm == 0 and m.target_rpm != 0:
                m.zero_resends = 3
            m.target_rpm = int(rpm)

    def set_targets(self, targets, *, sampled_at=None):
        """Set several motors at once ({addr: rpm}) and send the changes right away.

        Sending under the lock keeps the order right: the periodic loop can never
        push an older speed after this newer one. Changed motors go out within
        one call instead of waiting up to PERIOD for the next refresh.
        """
        with self._lock:
            try:
                return self._set_targets_locked(targets, sampled_at)
            except Exception as exc:
                # A partly written batch cannot be retried as a valid command.
                # Retire all targets before the periodic writer gets the lock.
                self.worker_fault = self.worker_fault or f'四轮指令发送失败 · {exc}'
                self._running = False
                try:
                    self._stop_all_locked()
                except Exception as stop_error:
                    self.log(f'急停发送失败 · {stop_error}，请立即核对现场并断电。')
                raise

    def _set_targets_locked(self, targets, sampled_at):
        if (sampled_at is None and getattr(self.bridge, 'encoder_v1', False)
                and any(targets.values())):
            self._stop_all_locked()
            return False
        # Pair the EN1 input time with its targets atomically. A periodic
        # refresh that runs first must still check the OLD lease, even
        # when Tk is about to publish a release or a different direction.
        if sampled_at is not None:
            moving = any(targets.get(a, m.target_rpm) for a, m in self.motors.items())
            if self.ops_guard is None or not self.ops_guard.sample_input(sampled_at, moving):
                self._stop_all_locked()
                return False
        for addr, rpm in targets.items():
            if rpm and not self._guard_ok_locked():
                return False
            m = self.motors[addr]
            rpm = int(rpm)
            if rpm == m.target_rpm:
                continue
            m.finish_after = None
            if rpm == 0:
                m.zero_resends = 3
            m.target_rpm = rpm
            if not self._send_speed_locked(addr, frame_speed(rpm, self.acc)):
                return False

    def feed(self, timeout=0.3):
        """Dead-man switch. Call this every UI tick; if the calls stop for longer
        than `timeout` seconds while a motor is commanded to move (UI frozen),
        the loop zeroes every target. Never called = never armed (motor_gui.py)."""
        self._deadman_timeout = timeout
        self._last_feed = time.monotonic()

    def enable_all(self, on=True):
        for a in self.motors:
            self.enable(a, on)
            time.sleep(0.01)

    def stop(self, addr):
        with self._lock:
            self.motors[addr].target_rpm = 0
            self.motors[addr].zero_resends = 0
            self.motors[addr].finish_after = None
        self.bridge.send(addr << 8, FRAME_STOP)

    def stop_all(self):
        """Hold the lock through every FE write, attempt all wheels, then re-raise.

        The periodic speed loop and set_targets() also write under this lock, so
        once this method starts no older speed frame can be sent after it. If one
        wheel's send fails the remaining wheels are still stopped.
        """
        with self._lock:
            self._stop_all_locked()

    def _stop_all_locked(self):
        first_error = None
        for m in self.motors.values():
            m.target_rpm = 0
            m.zero_resends = 0
            m.finish_after = None
        for a in self.motors:
            try:
                self.bridge.send(a << 8, FRAME_STOP)
            except Exception as exc:  # noqa: BLE001 - attempt all wheels
                if first_error is None:
                    first_error = exc
        if first_error is not None:
            raise first_error

    def enable(self, addr, on):
        if not on:
            self.stop(addr)
            time.sleep(0.02)
        self.bridge.send(addr << 8, frame_enable(on))

    def drive_issue(self, now=None):
        """Return a short Chinese reason the drive is unsafe, or None.

        Read-only observation: this never sends a motor command. Each field is
        fresh only from its own validated response type: status <= 1.5 s,
        speed and position <= 0.6 s. ACKs and other response types never
        refresh a measurement. status_h lower 6 bits must read 3
        (calibrated/healthy); bit 7 is a power/marker flag and is ignored.
        status_m bit 0 must be enabled and the stall bits 0x0C must be clear.
        """
        if getattr(self,'worker_fault',None):
            return self.worker_fault
        if getattr(self.bridge, 'wheel_timeout', False):
            return "主控轮速指令超时，请确认停车后断开并重新连接"
        if now is None:
            now = time.monotonic()
        for addr, m in self.motors.items():
            if m.status_at is None or now - m.status_at > 1.5:
                return f"ID{addr} 状态反馈过期"
            if m.speed_at is None or now - m.speed_at > 0.6:
                return f"ID{addr} 转速反馈过期"
            if m.position_at is None or now - m.position_at > 0.6:
                return f"ID{addr} 位置反馈过期"
            if (m.status_h & 0x3F) != 0x03:
                return f"ID{addr} 状态未就绪"
            if not (m.status_m & 0x01):
                return f"ID{addr} 未使能"
            if m.status_m & 0x0C:
                return f"ID{addr} 堵转"
        return None

    # -------------------------------------------------------------- internals
    def _on_frame(self, ext_id, data):
        """只有校验通过的测量帧（0x35/0x36/0x3C）才刷新 last_seen；三字节 ACK 只记录。"""
        if ext_id & 0xFF or not data:
            return
        m = self.motors.get(ext_id >> 8)
        if m is None:
            return
        code = data[0]
        checksum_ok = data[-1] == CHECK
        isolated = getattr(getattr(self,'bridge',None), 'ignore_can2', False)
        if code == 0x24 and isolated:
            if len(data) == 4 and checksum_ok:
                mv = int.from_bytes(data[1:3], 'big')
                # Latch at RX, as for overspeed. A later in-range reply
                # cannot erase a transient before the next control tick.
                if not 20000 <= mv <= 28000 and not getattr(self.bridge, 'wheel_trip', None):
                    self.bridge.wheel_trip = f'ID{m.addr} 轮端电压异常 {mv} mV'
                m.bus_sample = (time.monotonic(), mv)
            else:
                self.bridge.errors += 1
            return
        if code == READ_SPEED and len(data) == 5 and checksum_ok and data[1] in (0, 1):
            v = (data[2] << 8) | data[3]
            m.rpm = -v if data[1] else v
            if isolated:
                from race_observation import WHEEL_TRIP_RPM
                if v > WHEEL_TRIP_RPM and not getattr(self.bridge,'wheel_trip',None):
                    self.bridge.wheel_trip = f'ID{m.addr} 轮速 {m.rpm} RPM 超限'
            watch = getattr(getattr(self, 'bridge', None), 'axis_watch', None)
            if watch is not None:
                watch.wheel_speed(m.addr,m.rpm)
            stamp = time.monotonic()
            m.zero_pair = (m.zero_pair[1],stamp) if not v else (None,None)
            m.speed_at = stamp
            m.recent_speed = (*m.recent_speed[-23:], (stamp, m.target_rpm, m.rpm))
        elif code == READ_POSITION and len(data) == 7 and checksum_ok and data[1] in (0, 1):
            p = int.from_bytes(data[2:6], "big")
            m.position = -p if data[1] else p
            m.position_at = time.monotonic()
            current = (m.position_at, m.position)
            m.position_pair = (m.position_sample, current)
            m.position_sample = current
        elif code == READ_STATUS and len(data) == 4 and checksum_ok:
            m.status_h, m.status_m = data[1], data[2]
            m.status_at = time.monotonic()
        else:
            # 三字节回显是命令 ACK，只说明命令到了电机，不能证明电机还在回数据。
            if len(data) == 3 and data[2] == CHECK:
                m.last_ack = (code, data[1])
                if code == FRAME_STOP[0] and data[1] == 0x02:
                    m.recent_speed = (*m.recent_speed[-23:], (time.monotonic(), m.target_rpm, 'FE'))
                if data[1] != 0x02:
                    # Match EncoderPort_Observe. A later success must not mask
                    # a negative speed/stop/enable ACK during this EN1 session.
                    if code in (0xF6, 0xFE, 0xF3) and getattr(self.bridge,'encoder_v1',False):
                        self.bridge.errors = getattr(self.bridge, 'errors', 0) + 1
                    why = {0xE2: "条件不满足", 0xEE: "命令错误"}.get(data[1], f"0x{data[1]:02X}")
                    self.log(f"ID{m.addr} 拒绝命令 0x{code:02X}：{why}")
            return
        m.last_seen = time.time()

    def _speed_plan(self, now):
        # Called under the same lock as immediate targets and all sends.
        # Once the normal F6 ramp has actually stopped, close out speed mode
        # with one FE per wheel to limit the observed post-stop encoder creep.
        plan = []
        stopped_request = not any(m.target_rpm for m in self.motors.values())
        for m in self.motors.values():
            if m.target_rpm:
                plan.append((m.addr, frame_speed(m.target_rpm, self.acc)))
            elif m.zero_resends > 0:
                m.zero_resends -= 1
                plan.append((m.addr, frame_speed(0, self.acc)))
                if not m.zero_resends:
                    m.finish_after = now
            elif stopped_request and m.finish_coast(now):
                plan.append((m.addr, FRAME_STOP))
        return plan

    def _refresh_locked(self, now):
        # Check each command immediately before the write, not just in Tk.
        plan = self._speed_plan(now)
        for addr, frame in plan:
            if self.motors[addr].target_rpm and not self._guard_ok_locked():
                return []
            if not self._send_speed_locked(addr, frame):
                return []
        return plan

    def _poll_feedback(self, cycle, now):
        # Only a decoded measurement updates *_at. A transmit or its ACK
        # cannot refresh either the host or the independent MCU deadline.
        session = self.feedback_session
        if not getattr(self.bridge, 'encoder_v1', False) or getattr(self.bridge, 'ops_v2', False):
            session = None
        pending, self._feedback_batch = self._feedback_batch, None
        retry = None
        position = cycle % 2 == 0
        status = self.motors if cycle % 10 == 0 else ()
        if session is not None:
            if position:
                self._feedback_batch = (session, cycle, now)
            elif pending is not None:
                prior, step, stamp = pending
                if prior is session and cycle == step + 1 and 0 <= now - stamp <= 1.5 * self.PERIOD:
                    # One chance on the following tick. WheelSync consumes
                    # a complete, tightly timed position batch. Status is
                    # independent per wheel and normally arrives at 1 Hz.
                    missing = [m.addr for m in self.motors.values()
                               if m.position_at is None or m.position_at <= stamp]
                    position = bool(missing)
                    if step % 10 == 0:
                        status = [m.addr for m in self.motors.values()
                                  if m.status_at is None or m.status_at <= stamp]
                    if missing or status:
                        retry = dict(position_missing=missing, status_missing=list(status),
                                     interval_ms=round((now - stamp) * 1000))
        # Speed already has a second regular read inside EN1's 240 ms limit.
        for addr in self.motors:
            self.bridge.send(addr << 8, frame_read(READ_SPEED))
        if position:
            for addr in self.motors:
                self.bridge.send(addr << 8, frame_read(READ_POSITION))
        for addr in status:
            self.bridge.send(addr << 8, frame_read(READ_STATUS))
        if getattr(self.bridge, 'ignore_can2', False) and cycle % 10 == 1:
            for addr in self.motors:
                self.bridge.send(addr << 8, frame_read(0x24))
        if retry is not None:
            # Only records that the read was sent. Acceptance still requires
            # an independently validated measurement in _on_frame.
            record = getattr(self.bridge, '_record', None)
            if record:
                record('wheel_recheck', retry)

    def _loop(self):
        cycle = 0
        tripped = False
        while self._running and self.bridge.alive:
            t0 = time.monotonic()
            try:
                with self._lock:
                    moving = any(m.target_rpm for m in self.motors.values())
                    if (moving and self._deadman_timeout is not None
                            and t0 - self._last_feed > self._deadman_timeout):
                        for m in self.motors.values():
                            if m.target_rpm:
                                m.target_rpm = 0
                                m.zero_resends = 3
                        if not tripped:
                            self.log("控制界面无响应，已自动停车")
                        tripped = True
                    elif t0 - self._last_feed <= (self._deadman_timeout or 0):
                        tripped = False
                    plan = self._refresh_locked(t0)
                # Give OP2 a place ahead of the burst of wheel telemetry. A
                # 10 Hz source and 10 Hz polling can line up a full frame late.
                guarded = getattr(self.bridge,'ops_v2',False) or getattr(self.bridge,'encoder_v1',False)
                external = getattr(self, 'external_poll', False)
                poll = getattr(self.bridge, 'poll_ops', None) if guarded and not external else None
                if poll:
                    poll()
                self._poll_feedback(cycle, time.monotonic())
                if not plan:
                    self.bridge.keepalive()
                if poll:
                    # Same worker, no concurrent reader or extra motor commands.
                    # Skip the extra poll if already late. Keep the wheel cadence.
                    due = t0 + self.PERIOD / 2
                    if time.monotonic() < due:
                        time.sleep(max(0., due - time.monotonic()))
                        if self._running and self.bridge.alive and time.monotonic() - due < .015:
                            poll()
                elif not external and (cycle % 2 == 0 or getattr(self.bridge, 'ops_v2', False)):
                    request = getattr(self.bridge, 'request_telemetry', None)
                    if request:
                        request()
            except Exception as exc:
                self._fail_worker(f'四轮通信中断 · {exc}')
                break
            cycle += 1
            time.sleep(max(0.0, self.PERIOD - (time.monotonic() - t0)))
        if self._running and not self.bridge.alive:
            self._fail_worker('串口接收已中断')

    def _fail_worker(self, reason):
        # Publish before attempting FE. A broken connection can make the
        # physical stop unverifiable. Continue trying the other wheel IDs.
        self.worker_fault=reason
        self._running=False
        try:
            self.stop_all()
        except Exception as stop_error:
            self.log(f'急停发送失败 · {stop_error}，请立即核对现场并断电。')
        self.log(reason)

    def close(self):
        """Stop the loop even when stopping/normal cleanup raises."""
        error = None
        try:
            self.stop_all()
            time.sleep(0.1)
        except Exception as exc:  # noqa: BLE001 - thread shutdown must always run
            error = exc
        finally:
            self._running = False
            self._thread.join(timeout=0.5)
        if error is not None:
            raise error
