"""Manual-only command lease. No serial access, no autonomous action sequences."""
def parse_status(line):
    if not line.startswith('U,'):
        return None
    try:
        pairs=[part.split('=',1) for part in line[2:].split(',')]
        if len({p[0] for p in pairs}) != len(pairs):
            return None
        raw=dict(pairs)
        keys=('ok','ready','armed','fault','axis','token','seq','neg','pos','busy')
        result={k:int(raw[k],16 if k in ('ready','token','seq','neg','pos') else 10) for k in keys}
        result['hold']=int(raw.get('hold','0'),16)
        result['xhost']=int(raw.get('xhost','0'),10)
        result['yprobe']=int(raw.get('yprobe','0'),10)
        result['ymax']=int(raw.get('ymax','1000'),10)
        result['uack']=int(raw.get('uack','0'),10)
        for name in ('vp','sr'):
            if name in raw:
                if raw[name] not in ('0','1'):return None
                result[name]=int(raw[name])
        for name,maximum in (('js',11),('zw',7)):
            if name in raw:
                result[name]=int(raw[name])
                if not 0<=result[name]<=maximum:return None
        # In a linked session a full status can also prove receipt of a
        # vector. Missing vs must never become a valid sequence at wrap.
        if raw.get('vd','0') not in ('0','1'):return None
        if raw.get('vd') == '1':
            for key,width in (('token',8),('vs',4)):
                word=raw.get(key,'')
                if len(word)!=width or any(c not in '0123456789ABCDEF' for c in word):return None
        for name in ('mix','vd'):
            result[name]=int(raw.get(name,'0'),10)
            if result[name] not in (0,1):return None
        result['jh']=int(raw.get('jh','0'))
        if result['jh'] not in (0,1,2) or (result['jh'] and not result['mix']):return None
        if result['mix'] and result['uack']!=1:return None
        if result['vd'] and (not result['mix'] or raw.get('va')!='1'):return None
        if result['uack'] not in (0,1):return None
        if result['ymax'] not in (1000,5000):return None
        if not 0<=result['yprobe']<=300:return None
        if result['xhost'] not in (0,1):return None
        if not 0<=result['hold']<=7:return None
        for key in ('vec','vs','vm'):
            result[key]=int(raw.get(key,'0'),16)
        result['va']=int(raw.get('va','0'),10)
        if not 0<=result['vec']<=7 or not 0<=result['vm']<=7 or not 0<=result['vs']<=65535 or result['va'] not in (0,1):
            return None
        if any(result[k] not in (0,1) for k in ('ok','armed','fault','busy')):
            return None
        if any(not 0<=result[k]<=63 for k in ('ready','neg','pos')):
            return None
        if result['axis'] not in (*range(6),255) or not 0<=result['token']<=0xffffffff or not 0<=result['seq']<=65535:
            return None
        return result
    except (ValueError,KeyError,TypeError,IndexError):
        return None

def parse_ack(line):
    parts=line.split(',')
    if len(parts)!=4 or parts[0]!='UK' or parts[1] not in ('H','J','V'):return None
    if len(parts[2])!=8 or len(parts[3])!=4 or any(c not in '0123456789ABCDEF' for c in parts[2]+parts[3]):return None
    return parts[1],int(parts[2],16),int(parts[3],16)

class ManualClient:
    def __init__(self,write,allow_probe=False):
        self.write=write
        self.allow_probe=allow_probe
        self.status=None
        self.status_at=-1000.0
        self.intent=None
        self.phase='idle'
        self.last_tick=None
        self.last_send=-1000.0
        self.token=0
        self.sequence=0
        self.in_flight=False
        self.continuous=False
        self.compact_active=False
    def receive(self,line,now):
        ack=parse_ack(line)
        if ack is not None:
            if self.phase=='jogging' and self.compact_active:
                if (self.last_tick is not None and now-self.last_tick>=.12 or self.in_flight and now-self.last_send>=.12):
                    self.release();return
                if ack==(('H' if self.continuous else 'J'),self.token,self.sequence):self.in_flight=False
            return
        status=parse_status(line)
        if status is None:
            return
        if (self.phase=='jogging' and
                (self.last_tick is not None and now-self.last_tick>=.12 or self.in_flight and now-self.last_send>=.12)
                or self.phase=='arming' and now-self.arm_at>=.3):
            self.status=status;self.status_at=now;self.release();return
        self.status=status
        self.status_at=now
        if self.intent is not None and self.intent[0]==0 and abs(self.intent[1])>status['ymax']:
            self.release();return
        if status['yprobe'] and not self.allow_probe:
            self.release();return
        if (self.intent is not None and self.continuous and not status['hold']&(1<<self.intent[0])) or (self.phase=='jogging' and status['token']!=self.token):
            self.release()
        if not status['ok'] or status['fault']:
            self.release()
        elif self.intent is not None and self.phase=='arming' and status['armed'] and status['token']!=self.token:
            self.token=status['token']
            self.sequence=0
            self.phase='jogging'
            self.last_tick=now
            self.in_flight=False
        elif self.phase=='jogging' and not status['armed']:
            self.release()
        elif self.intent is None and status['armed']:
            self.write('US\r')
        if self.phase=='jogging' and status['token']==self.token and status['seq']==self.sequence:
            self.in_flight=False
    def press(self,axis,direction,now,effort=250):
        if self.intent is not None or axis not in range(6) or direction not in (-1,1):
            return False
        if not isinstance(effort,int) or not 1<=effort<=(self.status.get('ymax',1000) if axis==0 and self.status else 1000):
            return False
        s=self.status
        if s is None or now-self.status_at>=.5 or s['yprobe'] and not self.allow_probe or s['fault'] or s['busy'] or s['va'] or not s['ready']&(1<<axis):
            return False
        if s['neg' if direction<0 else 'pos']&(1<<axis):
            return False
        self.write('US\r')
        self.token=s['token']
        self.continuous=bool(s['hold']&(1<<axis))
        self.intent=(axis,direction*effort)
        self.phase='settling'
        self.started_at=now
        self.last_tick=now
        return True
    def release(self):
        had_intent=self.intent is not None
        self.intent=None
        self.phase='idle'
        self.compact_active=False
        self.in_flight=False
        if had_intent:
            self.write('US\r')
    def reset(self):
        self.release()
        self.write('US\rUR\rU?\r')
    def tick(self,now):
        if self.intent is None:
            return
        if self.status is None or now-self.status_at>=.5 or self.status['fault']:
            self.release();return
        if self.phase=='jogging' and self.last_tick is not None and now-self.last_tick>=.12:
            self.release();return
        if self.in_flight and now-self.last_send>=.12:
            self.release();return
        self.last_tick=now
        if not self.continuous and now-self.started_at>=2.0:
            self.release();return
        if self.phase=='settling' and now-self.started_at>=.4:
            self.compact_active=bool(self.status.get('uack',0))
            self.phase='arming';self.arm_at=now;self.write('UAC\r' if self.compact_active else 'UA\r')
        elif self.phase=='arming' and now-self.arm_at>=.3:
            self.release()
        elif self.phase=='jogging' and not self.in_flight and now-self.last_send>=.04:
            self.sequence=(self.sequence+1)&0xffff
            axis,value=self.intent
            self.write(f'U{"H" if self.continuous else "J"}{self.token:08X}{self.sequence:04X}{axis:X}{"-" if value<0 else "+"}{abs(value):04X}\r')
            self.last_send=now
            self.in_flight=True
