"""Summarize event logs or a live file. Opens no port and sends no commands."""
import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path

MOTOR_MM = .00358  # rough forward trial equivalent; diagnostic only
FIELDS = ('run','keys','phase','launch_still','mode','held_s','along','cross','ratio_pct',
          'peak','rms','yaw','peak_yaw','web_dx','web_dy','release_cross','brake_cross',
          'rpm_peak','trim_peak','id1','id2','id3','id4','pair_A','pair_B','counts_A_mm','counts_B_mm',
          'ticks','seq0','seq','tick0','tick','race_stop','distance_stop',
          'settled_along','settled_cross','settled_yaw','along_error','coast_sec')


def read_events(path):
    """Accept a current log with a partial tail. Never reinterpret a malformed complete row."""
    with open(path, 'rb') as f:
        for line in f:
            if not line.endswith(b'\n'):
                return
            if any(word in line for word in (b'"line_sample"',b'"line_end"',b'"operator_action"',
                     b'"session_start"',b'"session_end"',b'"mechanism_fault"',b'"tx_blocked"',
                     b'"tx_error"',b'"rx_overflow"',b'"control_state"',b'"race_stop"',b'"race_settled"')):
                yield json.loads(line)


def summarize(points, end):
    first, last = points[0], points[-1]
    a, b = first['payload'], last['payload']
    d = end.copy()
    released = next((e for e in points if e['payload']['line']['phase']=='制动'),None)
    release = (released or last)['payload']['line']
    d['held_s'] = ((released or last)['host_monotonic_ns']-first['host_monotonic_ns'])/1e9
    d['release_cross'] = release['cross']
    d['brake_cross'] = d['cross']-release['cross'] if released else None
    unique = {e['payload']['row'][1]:e['payload']['line'] for e in points}
    d['ticks'] = len(unique)
    d['rms'] = math.sqrt(sum(r['cross']**2 for r in unique.values()) / len(unique))
    d['ratio_pct'] = 100*abs(d['cross'])/d['along'] if d['along']>=5 else None
    d['trim_peak'] = max(abs(e['payload']['trim']) for e in points)
    d['rpm_peak'] = max((abs(m[2][2]) for e in points for m in e['payload']['motors'] if m[2] and type(m[2][2]) is int),default=None)
    ym = math.radians(d['raw']/1000.)
    dx,dy = ((end-start)*.01 for end,start in zip(d['end'],d['origin']))
    d['web_dx'],d['web_dy'] = dy,dx
    forward = math.cos(ym)*dx-math.sin(ym)*dy
    right = math.sin(ym)*dx+math.cos(ym)*dy
    d['pair_A'],d['pair_B']= forward+right, forward-right
    if all(m[1] for p in (a,b) for m in p['motors']):
        for x,y in zip(a['motors'],b['motors']):
            assert x[0]==y[0]
            d['id'+str(x[0])]=y[1][1]-x[1][1]
        d['counts_A_mm']=(d['id2']-d['id4'])*.5*MOTOR_MM
        d['counts_B_mm']=(d['id1']-d['id3'])*.5*MOTOR_MM
    return {k:round(d[k],3) if isinstance(d.get(k),float) else d.get(k) for k in FIELDS}


def analyze(path):
    counts = Counter()
    runs, events, samples, ends = {},[],[],{}
    latest = meta = final = None
    for e in read_events(path):
        k = e['kind']
        counts[k] += 1
        a = e['payload']
        if k=='line_sample':
            latest = a
            samples.append(e)
            if a['line']:
                runs.setdefault(a['line']['run'],[]).append(e)
        elif k=='line_end':
            ends[a['run']] = a
        elif k=='session_start':
            meta=a
        elif k=='session_end':
            final=a
        elif k!='control_state':
            events.append((k,a))
    # The race controller measures from its own first authorized pose.
    # Keep its post-stop result separate from the per-key display trace.
    results = {}
    for kind,payload in events:
        if kind not in ('race_stop','race_settled') or payload.get('run') not in runs:
            continue
        row=results.setdefault(payload['run'],{})
        if kind=='race_stop':
            row.clear()
            row['race_stop']=payload['reason']
        elif not row.get('race_stop'):
            row.update(distance_stop=payload['distance_stop'],settled_along=payload['along'],
                       settled_cross=payload['cross'],settled_yaw=payload['yaw'],
                       along_error=payload['along_error'],coast_sec=payload['coast_sec'])
    rows = []
    for i,points in runs.items():
        last=ends.get(i, dict(points[-1]['payload']['line'], phase='未结段'))
        rows.append(summarize(points,dict(last,**results.get(i,{}))))
    return rows,events,latest,meta,final,samples


def report(path, out=None, limit=12):
    rows,events,last,meta,final,samples=analyze(path)
    print(path.parent.name, len(samples),'fix records',len(rows),'runs',final or '无结束标记')
    if last:
        print('latest',last['armed'],last['actions'],'rpm',[m[2][2] if m[2] else None for m in last['motors']],
              'pose',last['row'][3:7],'source',last['row'][16:],'breaks',last['breaks'])
    for name,value in events[-4:]:
        print(name,str(value)[:160])
    keys='run keys phase mode held_s along cross peak yaw rpm_peak trim_peak pair_A pair_B counts_A_mm counts_B_mm'.split()
    if any(r.get('race_stop') or r.get('distance_stop') is not None for r in rows):
        keys.extend(('distance_stop','settled_along','settled_cross','settled_yaw','along_error','race_stop'))
    print(*keys)
    for r in rows[-limit:]:
        print(*(r.get(k) for k in keys))
    if out:
        with Path(out).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,FIELDS)
            w.writeheader()
            w.writerows(rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('log',type=Path)
    parser.add_argument('--out',type=Path)
    parser.add_argument('--limit',type=int,default=12)
    opt=parser.parse_args()
    report(opt.log,opt.out,opt.limit)
