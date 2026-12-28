"""Three-axis complete-vector lease. No keyboard, serial or Tk dependencies."""
from mechanism_client import parse_status,parse_ack


class ParallelClient:
    def __init__(self, write, before_start, effort=250, axis_efforts=None, allow_probe=False, keyboard_hold=False):
        self.keyboard_hold=keyboard_hold
        self.on_link_timeout = None
        if type(effort) is not int or not 1 <= effort <= 250:
            raise ValueError('parallel effort must be an integer from 1 to 250')
        self.allow_probe=allow_probe
        self.write = write
        self.before_start = before_start
        self.effort = effort
        if axis_efforts is not None:
            if (not isinstance(axis_efforts,(tuple,list)) or len(axis_efforts)!=3 or
                    any(type(v) is not int or not 1<=v<=(5000 if a==0 else 250) for a,v in enumerate(axis_efforts))):
                raise ValueError('axis efforts require yaw 1..5000 and steppers 1..250')
            axis_efforts=tuple(axis_efforts)
        self.axis_efforts=axis_efforts
        self.status = None
        self.status_at = -1000.0
        self.phase = 'idle'
        self.values = [0, 0, 0]
        self.keys = set()
        self.blocked = True
        self.token = 0
        self.sequence = 0
        self.in_flight = False
        self.last_tick = None
        self.last_send = -1000.0
        self.compact_active = False
        self.linked = False
        self.release_sent = 0
        self.zero_sequence = None
        self.last_vector = (0, 0, 0)
        self._close_if_idle = False

    def busy(self):
        return self.phase != 'idle'

    def cancel(self, send=True):
        had_session = self.busy()
        self.phase = 'idle'
        self.values = [0, 0, 0]
        self.keys = set()
        self.blocked = True
        self.in_flight = False
        self.compact_active = False
        self.linked = False
        self.release_sent = 0
        self.zero_sequence = None
        self._close_if_idle = False
        self.last_tick = None
        if send and had_session:
            self.write('US\r')

    def safe_values(self, s):
        # While active, vm also includes an axis waiting for its zero-speed
        # proof before a queued restart. Firmware owns that per-axis gate.
        available = s['ready'] | (s['vm'] if self.phase == 'active' else 0)
        return all(not value or (abs(value)<=(s.get('ymax',1000) if axis==0 else 250) and available & (1 << axis) and
                   not s['neg' if value < 0 else 'pos'] & (1 << axis))
                   for axis, value in enumerate(self.values))

    def permits_write(self, s):
        # Called under the serial lock with the latest status. Pure state
        # check only. Never cancel or send recursively from here.
        if self.token != s['token'] or not self.safe_values(s):
            return False
        if self.phase == 'arming':
            return not s['va'] and not s['busy'] and s['ready'] & 7 == 7
        return self.phase == 'active' and s['va'] and s['vd']

    def _receipt_expired(self, now):
        if not self.in_flight or now - self.last_send < .12:
            return False
        # A chassis can still have good EN1 feedback after an arm link
        # failure. Notify its owner before clearing the session, including
        # when a late reply is processed before the normal input tick.
        try:
            if self.linked and self.on_link_timeout is not None:
                self.on_link_timeout(self.token, self.sequence)
        finally:
            self.cancel()  # independent or already closed session
        return True

    def receive(self, line, now, *, sample_before_close=False):
        ack=parse_ack(line)
        if ack is not None:
            if self.phase=='active' and self.compact_active:
                if self._receipt_expired(now):
                    return
                if self.last_tick is not None and now-self.last_tick>=.12:
                    self.cancel();return
                if now >= self.last_send and ack==('V',self.token,self.sequence):
                    self.in_flight=False
            return
        s = parse_status(line)
        if s is None:
            return
        self.status = s
        self.status_at = now
        if not self.busy():
            # A delayed UB acknowledgement must never revive cancelled intent.
            if s['va']:
                self.write('US\r')
            return
        self._close_if_idle = False
        # receive() runs before tick() in the UI. Check deadlines here too:
        # an ACK arriving after expiry must not clear the expired timer.
        if self._receipt_expired(now):
            return
        if (self.last_tick is not None and now - self.last_tick >= .12
                or self.phase == 'arming' and now - self.arm_at >= .3):
            self.cancel()
            return
        if not s['ok'] or s['fault'] or (s['yprobe'] and not self.allow_probe) or s['vec'] != 7 or s['armed'] or not self.safe_values(s):
            self.cancel()
            return
        if self.phase == 'arming':
            if s['va'] and bool(s['vd']) != self.linked:
                self.cancel()
                return
            if now >= self.arm_at and s['va'] and s['token'] != self.token:
                self.token = s['token']
                self.sequence = 0
                self.phase = 'active'
                self.in_flight = False
            return
        if s['token'] != self.token or not s['va'] or bool(s['vd']) != self.linked:
            self.cancel()
        elif (self.linked and self.zero_sequence is not None and not self.keys
              and not s['vm'] and not s['busy']
              and (s['vs']-self.zero_sequence) % 65536
                  <= (self.sequence-self.zero_sequence) % 65536 < 32768
              and (s['vs'] != self.sequence or now >= self.last_send)):
            # An EN1 keyboard poll reads status BEFORE the keys. Let this same
            # poll consume a new edge before closing a proved-idle session.
            # Never queue a key, add a grace period or infer an ACK for a
            # later outstanding vector from an earlier zero proof.
            if (sample_before_close and self.keyboard_hold and s['ready'] & 7 == 7
                    and not self.blocked and not any(self.last_vector)):
                self._close_if_idle = True
                if self.in_flight and s["vs"] == self.sequence:
                    self.in_flight = False
            else:
                self.cancel()
        elif self.in_flight and now >= self.last_send and s['vs'] == self.sequence:
            self.in_flight = False

    def sample(self, keys, shift, now, eligible=True, mouse=False):
        if not eligible:
            self.cancel()
            return
        keys = set(keys)
        if not keys <= {0, 1, 2}:
            self.cancel()
            return
        if self.blocked:
            if not keys:
                self.blocked = False
                self.keys = set()
            return
        new_keys = keys - self.keys
        self.keys = keys
        for axis in range(3):
            if axis not in keys:
                self.values[axis] = 0
            elif axis in new_keys:
                effort=self.effort if self.axis_efforts is None else self.axis_efforts[axis]
                if axis==0:effort=min(effort,self.status.get('ymax',1000) if self.status else 1000)
                self.values[axis] = -effort if shift else effort
        if self.phase == 'arming' and not keys:
            self.cancel()
            return
        if not self.busy() and new_keys:
            s = self.status
            if (s is None or now - self.status_at >= .5 or not s['ok'] or s['fault']
                    or s['busy'] or s['armed'] or s['va'] or (s['yprobe'] and not self.allow_probe) or s['vec'] != 7
                    or s['ready'] & 7 != 7 or not self.safe_values(s)):
                self.cancel(send=False)
                return
            # Legacy preparation can stop the panel. Restore intent only after it returns.
            values = self.values[:]
            mode = self.before_start()
            self.linked = mode == 'drive' and bool(s['mix'])
            if mode == 'drive' and not self.linked:
                self.cancel(send=False)
                return
            self.values = values
            self.keys = keys
            self.blocked = False
            self.token = s['token']
            self.sequence = 0
            self.in_flight = False
            self.phase = 'arming'
            self.arm_at = now
            self.last_tick = now
            self.last_send = -1000.0
            self.last_vector = (0, 0, 0)
            self.compact_active=bool(s.get('uack',0))
            linked_start='UBH\r' if self.keyboard_hold and not mouse and s.get('jh') else 'UBD\r'
            self.write(linked_start if self.linked else 'UBC\r' if self.compact_active else 'UB\r')

    def tick(self, now, *, prompt_edges=False):
        if not self.busy():
            return
        s = self.status
        if self._receipt_expired(now):
            return
        if (s is None or now - self.status_at >= .5 or s['fault'] or (s['yprobe'] and not self.allow_probe)
                or self.last_tick is not None and now - self.last_tick >= .12):
            self.cancel()
            return
        if self._close_if_idle:
            self._close_if_idle = False
            if not self.keys or not any(self.values):
                # A normal, acknowledged stop already sampled the keyboard
                # neutral. Do not demand a second empty poll. The next edge
                # still requires a fresh, idle va=0 reply to the US below.
                clean = not self.keys and not self.in_flight and s["vs"] == self.sequence
                self.cancel()
                if clean:
                    self.blocked = False
                return
        self.last_tick = now
        if self.phase == 'arming':
            if now - self.arm_at >= .3:
                self.cancel()
            return
        if not self.safe_values(s):
            self.cancel()
            return
        # A changed EN1 key chord is not a periodic keepalive. Once the last
        # vector is acknowledged, publish only the currently held axes. The
        # firmware still owns ramping and the stop proof before a reversal.
        release = sum(1 << i for i,(old,new) in enumerate(zip(self.last_vector,self.values))
                      if old and old*new <= 0)
        # Only a negotiated UBH release may pass the in-flight vector. It can
        # never carry a direction, arm, extend time, or authorize another UV.
        mask = release & ~self.release_sent
        if (self.in_flight and mask and prompt_edges and self.linked and self.keyboard_hold
                and s.get('sr') and s.get('jh') and self.compact_active):
            self.write(f'USM{self.token:08X}{self.sequence:04X}{mask:X}{mask^15:X}\r')
            self.release_sent |= mask
        changed = prompt_edges and self.linked and (self.release_sent or tuple(self.values) != self.last_vector)
        if not self.in_flight and (changed or release or now - self.last_send >= .04):
            self.sequence = (self.sequence + 1) & 0xffff
            if any(self.values):
                self.zero_sequence = None
            elif self.zero_sequence is None:
                self.zero_sequence = self.sequence
            payload = ''.join(f'{"-" if value < 0 else "+"}{abs(value):04X}' for value in self.values)
            self.write(f'UV{self.token:08X}{self.sequence:04X}{payload}\r')
            self.release_sent = 0
            self.last_vector = tuple(self.values)
            self.last_send = now
            self.in_flight = True
