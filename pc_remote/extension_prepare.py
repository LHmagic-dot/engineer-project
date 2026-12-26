"""Explicit, tick-driven ID6 preparation. This module never sends motion packets.

Bridge entries are immutable ``(monotonic_received, line)`` tuples named
mechanism_status, mechanism_diagnostics (UT), mechanism_config (UC),
mechanism_info (UI), mechanism_mode (UM), and mechanism_rejection.
The UI owns this state machine; the serial reader only replaces cache tuples.
"""
from mechanism_client import parse_status


def fields(line, prefix):
    if not line.startswith(prefix + ','):
        return None
    try:
        pairs = [part.split('=', 1) for part in line[len(prefix)+1:].split(',')]
        result = dict(pairs)
        return result if len(result) == len(pairs) else None
    except (ValueError, TypeError):
        return None


def advanced(value, previous):
    return previous is None or 0 < ((value - previous) & 0xffffffff) < 0x80000000


def stopped_steppers(data):
    return (data is not None and int(data['sv'], 16) & 3 == 3
            and int(data['s0']) == int(data['s1']) == 0
            and int(data['stop'], 16) == 0)


def eligible_zero(data):
    return (stopped_steppers(data) and int(data['pv'], 16) & 2 == 2
            and int(data['ys']) == 9 and int(data['yv']) == 1
            and abs(int(data['yvel'])) < 50)


class ExtensionPreparation:
    POLL = .08
    TIMEOUT = 2.0
    MESSAGES = {
        'stop': 'ID6 准备：停止并读取模式锁',
        'recovery_settle': 'ID6 准备：等待停稳后恢复模式确认',
        'recovery_config': 'ID6 准备：读取上次模式写入结果',
        'idle': 'ID6 准备：等待机构停止',
        'zero': 'ID6 准备：确认回转已禁用和两步进电机停稳',
        'config': 'ID6 准备：核对 600 mA 电流和运行模式',
        'mode_ack': 'ID6 准备：等待开环模式应答',
        'readback': 'ID6 准备：读取并确认开环模式',
        'firmware': 'ID6 准备：读取并确认 X 固件',
        'enable': 'ID6 准备：等待使能完成',
    }

    def __init__(self, write):
        self.write = write
        self.phase = 'idle'
        self.active = False
        self.message = ''
        self.bridge = None

    def _entry(self, name, prefix, since=None):
        entry = getattr(self.bridge, name, None)
        if entry is None or entry[0] <= (self.requested if since is None else since):
            return None
        if not 0 <= self.now - entry[0] <= .3:
            return None
        return fields(entry[1], prefix)

    def _snapshot(self, name, prefix, key='at'):
        entry = getattr(self.bridge, name, None)
        data = fields(entry[1], prefix) if entry else None
        try:
            return int(data[key]) if data else None
        except (ValueError, KeyError):
            return None

    def _send(self, text):
        self.write(text)

    def _phase(self, phase, command='', poll='U?\r'):
        self.phase = phase
        self.message = self.MESSAGES[phase]
        self.requested = self.now
        self.last_poll = self.now
        # EN1 shares the 115200 baud line with a wheel proof every 50 ms.
        # A control command already returns U. Never queue a full UT behind
        # it, nor start the next phase while diagnostics are draining.
        if self.en1:
            if phase == 'stop':
                command, poll = 'US\rUM?\r', 'UM?\rU?\r'
            elif phase == 'zero':
                command = 'UQ0\r'
            elif phase not in ('idle', 'recovery_settle'):
                command = command.removesuffix('U?\r')
        self.poll = poll
        self.next_diagnostics = True
        if phase in ('config', 'readback', 'recovery_config'):
            self.config_before = self._snapshot('mechanism_config', 'UC')
        if phase == 'firmware':
            self.info_before = self._snapshot('mechanism_info', 'UI')
        if command:
            self._send(command)

    def start(self, bridge, now):
        if self.active:
            return False
        self.bridge = bridge
        self.en1 = bool(getattr(bridge, 'encoder_v1', False))
        self.now = self.started = now
        self.active = True
        self.mode_state = None
        self.retry_mode = False
        self.zero_before = None
        self.errors_before = getattr(bridge, 'errors', 0)
        try:
            if bridge is None or not bridge.alive:
                self._fail('ID6 准备失败：串口未连接')
                return False
            self._phase('stop', 'US\rUM?\rUT\rU?\r', 'UM?\rUT\rU?\r')
            return True
        except OSError as exc:
            self._fail(f'ID6 准备失败：{exc}')
            return False

    def cancel(self, reason='ID6 准备已取消', send=True):
        if not self.active:
            return
        self.active = False
        self.phase = 'cancelled'
        self.message = reason
        if send:
            try:
                self._send('US\r')
            except OSError:
                pass

    def _fail(self, reason):
        self.cancel(reason)
        self.phase = 'failed'

    def _fresh_device(self, value, previous):
        if previous is not None and value != previous and not advanced(value, previous):
            self._fail('ID6 准备已停止：主控已重启或反馈时钟回退，请重新连接后准备')
            return False
        return advanced(value, previous)

    def _zero(self, data):
        if data is None:
            return False
        # UQ0 intentionally clears yaw feedback while its disable precheck runs.
        # Only eligible feedback can establish a baseline or prove clock retreat.
        if not eligible_zero(data):
            self.zero_before = None
            return False
        times = tuple(int(data[k]) for k in ('st0', 'st1', 'pt1', 'yrx'))
        if self.zero_before is None:
            self.zero_before = times
            return False
        return all(self._fresh_device(v, p) for v, p in zip(times, self.zero_before))

    def _config(self):
        data = self._entry('mechanism_config', 'UC')
        if data is None or int(data['valid']) != 1:
            return None
        if int(data['axis']) != 2 or not self._fresh_device(int(data['at']), self.config_before):
            return None
        if int(data['open_ma']) != 600:
            self._fail('ID6 准备失败：开环电流必须为 600 mA')
            return None
        if int(data['mode']) not in (0, 1):
            self._fail('ID6 准备失败：电机运行模式无效')
            return None
        return data

    def _begin_zero(self):
        data = self._entry('mechanism_diagnostics', 'UT', self.started)
        self.zero_before = tuple(int(data[k]) for k in ('st0', 'st1', 'pt1', 'yrx')) if eligible_zero(data) else None
        self._phase('zero', 'UQ0\rUT\rU?\r', 'UT\rU?\r')

    def tick(self, bridge, now):
        if not self.active:
            return
        self.now = now
        if bridge is not self.bridge or bridge is None or not bridge.alive:
            self.cancel('ID6 准备已取消：串口连接改变', send=False)
            return
        try:
            if now - self.requested >= self.TIMEOUT:
                self._fail(self.message + '，等待超时')
                return
            rejected = getattr(bridge, 'mechanism_rejection', None)
            if rejected is not None and rejected[0] > self.started:
                self._fail('ID6 准备失败：主控拒绝命令，请检查停稳状态')
                return
            if getattr(bridge, 'errors', 0) != self.errors_before:
                self._fail('ID6 准备失败：串口命令或通信错误')
                return
            entry = getattr(bridge, 'mechanism_status', None)
            s = parse_status(entry[1]) if entry and entry[0] > self.started and 0 <= now-entry[0] <= .5 else None
            if s is not None:
                if not s['ok'] or s['fault'] or s['armed'] or s['va']:
                    self._fail('ID6 准备失败：机构故障、拒绝命令或仍有遥控会话')
                    return
                raw = fields(entry[1], 'U')
                if raw.get('xhost') != '1':
                    self._fail('ID6 准备失败：主控固件不支持 X 编码器跟踪，请更新固件')
                    return
            d = self._entry('mechanism_diagnostics', 'UT', self.started)
            if d is not None and (int(d['pf']) or int(d['cf'])):
                self._fail('ID6 准备失败：电机或 CAN2 故障')
                return
            if self.en1 and now-self.last_poll < .065:
                return
            phase = self.phase
            if phase == 'stop':
                mode = self._entry('mechanism_mode', 'UM')
                if mode is not None:
                    self.mode_state = int(mode['state'])
                if s is not None and self.mode_state in (0, 2, 3):
                    if self.mode_state in (2, 3):
                        self.retry_mode = self.mode_state == 3
                        self._phase('recovery_settle', poll='UT\rU?\r')
                    elif not s['busy']:
                        self._begin_zero()
            elif phase == 'recovery_settle':
                fresh = self._entry('mechanism_diagnostics', 'UT')
                if fresh is not None and int(fresh['stop'], 16) == 0:
                    self._phase('recovery_config', 'UC2\rUC?\rU?\r', 'UC?\rU?\r')
            elif phase == 'recovery_config':
                if self._config() is not None:
                    if self.retry_mode:
                        self._begin_zero()
                    else:
                        self._phase('idle', 'U?\r', 'U?\r')
            elif phase == 'idle':
                if s is not None and entry[0] > self.requested and not s['busy']:
                    self._begin_zero()
            elif phase == 'zero':
                fresh = self._entry('mechanism_diagnostics', 'UT')
                if self._zero(fresh) and s is not None and entry[0] > self.requested and (not s['busy'] or self.retry_mode):
                    self._phase('config', 'UC2\rUC?\rU?\r', 'UC?\rU?\r')
            elif phase in ('config', 'readback'):
                c = self._config()
                if c is not None:
                    if phase == 'readback' and int(c['mode']) != 0:
                        self._fail('ID6 准备失败：开环模式回读不一致')
                    elif int(c['mode']) == 1 or self.retry_mode:
                        if s is not None and entry[0] > self.requested and (not s['busy'] or self.retry_mode):
                            self.retry_mode = False
                            self._phase('mode_ack', 'UO2\rUM?\rU?\r', 'UM?\rU?\r')
                    else:
                        self._phase('firmware', 'UI1A2\rUI?\rU?\r', 'UI?\rU?\r')
            elif phase == 'mode_ack':
                mode = self._entry('mechanism_mode', 'UM')
                if mode is not None:
                    state = int(mode['state'])
                    if state == 2:
                        self._phase('readback', 'UC2\rUC?\rU?\r', 'UC?\rU?\r')
                    elif state not in (0, 1):
                        self._fail('ID6 准备失败：电机未确认开环模式命令')
            elif phase == 'firmware':
                info = self._entry('mechanism_info', 'UI')
                if info is not None and int(info['valid']) == 1 and int(info['axis']) == 2 and int(info['opcode']) == 26 and self._fresh_device(int(info['at']), self.info_before):
                    size = int(info['size'])
                    data = bytes.fromhex(info['hex'])
                    if size not in (2, 3) or len(data) < size or data[size-1] != 0x6b or data[size-2] & 2:
                        self._fail('ID6 准备失败：电机固件不是有效 X 固件')
                    elif s is not None and entry[0] > self.requested and not s['busy']:
                        self._phase('enable', 'UE2\rU?\r', 'U?\r')
            elif phase == 'enable':
                if s is not None and entry[0] > self.requested and s['ready'] & 4 and not s['busy']:
                    self.active = False
                    self.phase = 'done'
                    self.message = 'ID6 已准备完成：X 固件、开环 600 mA、主控编码器跟踪'
            if self.active and self.phase == phase and now-self.last_poll >= self.POLL:
                if self.en1 and phase in ('zero', 'recovery_settle'):
                    self._send('UT\r' if self.next_diagnostics else 'U?\r')
                    self.next_diagnostics = not self.next_diagnostics
                else:
                    self._send(self.poll)
                self.last_poll = now
        except (ValueError, KeyError, TypeError, IndexError):
            self._fail('ID6 准备失败：主控反馈格式无效')
        except OSError as exc:
            self._fail(f'ID6 准备失败：{exc}')
