"""Offline JSONL -> raw-sample CSV; no serial import, connection or motor control."""
import argparse
import csv
import json
import math
from pathlib import Path

from sensor_log import FORMAT, LinkedDiagnostics
from sensor_view import TelemetryStore

WHEELS = {2:'LF',3:'RF',1:'LR',4:'RR'}


def _can_line(line):
    if not line.startswith('T') or len(line) < 10:
        raise ValueError('Invalid CAN line')
    address = int(line[1:9],16)
    dlc = int(line[9],16)
    if address > 0x1fffffff or dlc > 8 or len(line) != 10+2*dlc:
        raise ValueError('Invalid CAN length/address')
    data = bytes.fromhex(line[10:])
    return address, data


def export_session(session, output):
    session, output = Path(session), Path(output)
    source = session/'events.jsonl' if session.is_dir() else session
    with source.open(encoding='utf-8') as stream:
        first = json.loads(next(stream))
    metadata = first.get('payload',{})
    if first.get('kind') != 'session_start' or metadata.get('format') != FORMAT:
        raise ValueError('Not a versioned remote recording')
    output.mkdir(parents=True, exist_ok=False)
    summary = {'format':'stm32-remote-export-v1','data_origin':metadata.get('data_origin'),
        'source':str(source.resolve()),'imu_rows':0,'wheel_rows':0,'marker_rows':0,
        'command_rows':0,'invalid_can_frames':0,'invalid_imu_lines':0,'damaged_json_lines':0,
        'clean_session_end':False,'recording_dropped':None,'wheel_endpoints':{},
        'capture_complete':False,'sequence_errors':0,'serial_overflow_events':0,
        'position_accuracy_validated':False,
        'warning':'Arrival timestamps are not sensor sampling timestamps. No calibrated pose is calculated.'}
    base = metadata['host_start_monotonic_ns']
    diagnostics = LinkedDiagnostics(metadata.get('profile'))
    streams=[]
    imu_arrival_last=None
    arrival_intervals=[]
    sample_last=None
    sample_repeats=0
    def writer(name, fields):
        f=(output/name).open('x',encoding='utf-8',newline='');streams.append(f)
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();return w
    common=['event_seq','host_monotonic_ns','host_elapsed_s']
    try:
        imu=writer('imu.csv',common+['mcu_upload_ms','mcu_sample_ms','mcu_age_ms','valid',
            'ax_g','ay_g','az_g','gx_rad_s','gy_rad_s','gz_rad_s','qw','qx','qy','qz',
            'sensor_roll_deg','sensor_pitch_deg','sensor_yaw_deg','mtf_enabled'])
        wheels=writer('wheels.csv',common+['wheel','motor_id','response','encoder_counts','motor_rpm','status_h','status_m','raw_hex'])
        markers=writer('markers.csv',common+['case','phase','reference_distance_mm','reference_yaw_deg','note','reference_origin'])
        commands=writer('commands.csv',common+['kind','payload_json'])
        check = TelemetryStore()
        expected_sequence=0
        with source.open(encoding='utf-8') as stream:
            for text in stream:
                try:
                    e=json.loads(text);kind=e['kind'];payload=e['payload']
                    row=dict(zip(common,[e['seq'],e['host_monotonic_ns'],f"{(e['host_monotonic_ns']-base)/1e9:.9f}"]))
                except (ValueError,KeyError,TypeError):
                    summary['damaged_json_lines']+=1;continue
                if e['seq']!=expected_sequence:summary['sequence_errors']+=1
                expected_sequence=e['seq']+1
                diagnostics.observe(kind, payload)
                if kind=='session_end':
                    summary['clean_session_end']=True;summary['recording_dropped']=payload.get('dropped')
                elif kind=='rx_overflow':summary['serial_overflow_events']+=1
                elif kind=='marker':
                    markers.writerow({**row,**{k:payload.get(k) for k in markers.fieldnames if k not in common}})
                    summary['marker_rows']+=1
                elif kind in ('tx_write','tx_error','tx_blocked','mechanism_fault',
                              'control_state','lifecycle','operator_action','axis_receipt','wheel_recheck','reversal_timing'):
                    commands.writerow({**row,'kind':kind,'payload_json':json.dumps(payload,ensure_ascii=False)})
                    summary['command_rows']+=1
                elif kind=='rx_line':
                    line=payload.get('line','').strip()
                    if line.startswith('L2 '):
                        if not check.accept(line,0):
                            summary['invalid_imu_lines']+=1;continue
                        p=check.snapshot()['sensors']
                        if imu_arrival_last is not None:
                            interval=(e['host_monotonic_ns']-imu_arrival_last)/1e6
                            if interval>=0:arrival_intervals.append(interval)
                        imu_arrival_last=e['host_monotonic_ns']
                        if sample_last==p['it']:sample_repeats+=1
                        sample_last=p['it']
                        age=(p['t']-p['it'])&0xffffffff
                        norm=sum((p[k]/1e6)**2 for k in ('qw','qx','qy','qz'))
                        valid=p['iv']==1 and age<=100 and .8<=norm<=1.2
                        fields={'mcu_upload_ms':p['t'],'mcu_sample_ms':p['it'],'mcu_age_ms':age,
                                'valid':int(valid),'mtf_enabled':p.get('fe',1)}
                        for raw,name in [('ax','ax_g'),('ay','ay_g'),('az','az_g'),
                                         ('gx','gx_rad_s'),('gy','gy_rad_s'),('gz','gz_rad_s'),
                                         ('qw','qw'),('qx','qx'),('qy','qy'),('qz','qz')]:
                            fields[name]=p[raw]/1e6 if valid else ''
                        angles=['','','']
                        if valid:
                            w,x,y,z=[p[k]/1e6/math.sqrt(norm) for k in ('qw','qx','qy','qz')]
                            angles=[math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))),
                                    math.degrees(math.asin(max(-1,min(1,2*(w*y-z*x))))),
                                    math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))]
                        fields.update(zip(('sensor_roll_deg','sensor_pitch_deg','sensor_yaw_deg'),angles))
                        imu.writerow({**row,**fields});summary['imu_rows']+=1
                    elif line.startswith('T'):
                        try:
                            address,d=_can_line(line)
                            mid=address>>8
                            if address&255 or mid not in WHEELS:
                                continue
                            count=rpm=status_h=status_m=''
                            if not d or d[-1]!=0x6b:
                                raise ValueError('Invalid fixed checksum')
                            if d[0]==0x36 and len(d)==7 and d[1] in (0,1):
                                count=int.from_bytes(d[2:6],'big')*(-1 if d[1] else 1)
                                endpoint=summary['wheel_endpoints'].setdefault(str(mid),{'wheel':WHEELS[mid],'first_counts':count,'last_counts':count,'position_samples':0})
                                endpoint['last_counts']=count;endpoint['position_samples']+=1
                            elif d[0]==0x35 and len(d)==5 and d[1] in (0,1):
                                rpm=int.from_bytes(d[2:4],'big')*(-1 if d[1] else 1)
                            elif d[0]==0x3c and len(d)==4:
                                status_h,status_m=d[1],d[2]
                            elif d[0] in (0x35,0x36,0x3c):
                                raise ValueError('Invalid feedback size/sign')
                            else:
                                continue
                            wheels.writerow({**row,'wheel':WHEELS[mid],'motor_id':mid,'response':f'{d[0]:02X}',
                                             'encoder_counts':count,'motor_rpm':rpm,'status_h':status_h,
                                             'status_m':status_m,'raw_hex':d.hex().upper()})
                            summary['wheel_rows']+=1
                        except (ValueError,IndexError):
                            summary['invalid_can_frames']+=1
        summary['linked'] = diagnostics.result()
        for endpoint in summary['wheel_endpoints'].values():
            endpoint['delta_counts']=endpoint['last_counts']-endpoint['first_counts']
        summary['capture_complete']=(summary['clean_session_end'] and summary['recording_dropped']==0
            and summary['sequence_errors']==0 and summary['damaged_json_lines']==0
            and summary['serial_overflow_events']==0)
        summary['repeated_mcu_sample_timestamps']=sample_repeats
        summary['imu_arrival_interval_ms']=(
            {'min':min(arrival_intervals),'mean':sum(arrival_intervals)/len(arrival_intervals),
             'max':max(arrival_intervals),'meaning':'PC upload arrival interval, NOT IMU internal update rate'}
            if arrival_intervals else None)
        with (output/'summary.json').open('x',encoding='utf-8') as stream:
            json.dump(summary,stream,ensure_ascii=False,indent=2)
        return summary
    finally:
        for stream in streams:stream.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    print(json.dumps(export_session(args.session,args.output),ensure_ascii=False,indent=2))

if __name__=='__main__':main()
