"""Runs on Windows with Python 3, GCC. No device access."""
import binascii,struct,subprocess,sys,csv
from pathlib import Path
root=Path(__file__).resolve().parents[1]
def build(exe,*flags):
 subprocess.run(['gcc','-std=c11','-O2','-Wall','-Wextra','-Werror','-ICore/Inc',*flags,'Core/Src/ops.c','ops/replay.c','-o',str(exe)],cwd=root,check=True)
def frame(i,h,x=0,y=0,v=0,ax=0):
 p=struct.pack('<BBBH7i',2,1,30,i&65535,x,y,h,v,0,ax,0)
 return (b'\xaa\x55'+p+struct.pack('<HB',binascii.crc_hqx(p,65535),165)).hex()
def run(exe,rows):
 inp=''.join(f'{t&0xffffffff} {q} {p}\n' for t,q,p in rows)
 out=subprocess.run([str(exe)],input=inp,capture_output=True,check=True,text=True).stdout
 return [list(map(int,l.split())) for l in out.splitlines()]
def tests(exe):
 a=[(100*i,2,frame(i,round(.4*i))) for i in range(600)]
 v=run(exe,a)
 assert v[-1][0] and v[-1][2]==2 and abs(v[-1][7])<50 and v[-1][6]==240
 assert not run(exe,a+[(60160,2,'-')])[-1][1]
 assert not run(exe,a+[(60000,2,'!')])[-1][0]
 assert run(exe,a+[(60000,2,frame(601,240))])[-1][11]==1
 assert run(exe,a+[(60000,2,frame(599,240))])[-1][11]==1
 assert run(exe,a+[(60000,2,frame(600,240)[:-4]+'00ff')])[-1][12]==1
 for pkt in [frame(600,0,0,0,13000000),frame(600,0,ax=-2147483648),frame(600,0,60000),frame(600,80000)]:
  z=run(exe,a+[(60000,2,pkt)])[-1];assert z[13] and not z[1]
 b=[(0xfffff200+i*100,2,frame(i+65500,0)) for i in range(200)]
 assert run(exe,b)[-1][0] and run(exe,b)[-1][9]==1
 r=run(exe,[(100*i,1,frame(i,i*5)) for i in range(500)])
 assert not r[-1][0] and r[-1][7]==2495
 for step in [1,2,100,-100,3000]:
  r=run(exe,a+[(60000+i*100,0,frame(i+600,round(240+.4*i+step*i))) for i in range(100)])
  assert abs((r[-1][7]-v[-1][7]-step*99+180000)%360000-180000)<=2 and not r[-1][2]
 z=run(exe,[(i*100,0,frame(i,(179900+100*i+180000)%360000-180000)) for i in range(10)])
 assert z[-1][1] and z[-1][7]==-179200
 assert run(exe,[(0,2,'aa5502011eaa'+frame(8,2)),(120,2,frame(9,3))])[-1][10]==2
 assert not run(exe,a+[(60000+i*100,0,frame(i+600,240)) for i in range(610)])[-1][0]
 print('PASS stationary, stale, transport, gap, duplicate, CRC, saturation, jumps, wrap, slow/normal turns, expiry, resync')
 cold_tests(exe)
 jitter_tests(exe)

def jitter_tests(exe):
 def noisy(i,mode='good'):
  v=(19524 if (i//7)%2 else -19524) if i%7==1 else (3254 if i%2 else -3254)
  x=i%3
  rest=3
  if mode=='rpm':rest=2
  if mode=='rolling':x=i//2
  if mode=='move':rest=0
  if mode=='fast':v=41000 if i%7==1 else v
  if mode=='bias':v=18000 if i%7==1 else 10000
  if mode=='pulses':v=18000 if i%7==1 else 0
  if mode=='dense':v=20000 if i%2 else -20000
  if mode=='burst':v=20000 if i%20<3 else 0
  if mode=='missing' and i%36==0:rest=2
  if mode=='speed' and i%36==0:rest=0
  h=round(.23*i) if mode!='turn' else 4*i
  return i*100,rest,frame(i,h,x,0,v)
 a=[noisy(i) for i in range(230)]
 v=run(exe,a)
 assert not any(z[0] for z in v[:40])
 assert v[45][0] and v[45][2]==2 and 1700<=v[45][8]<=2800, 'noise recovery'
 assert all(z[2]==0 for i,z in enumerate(v) if i%7==1)
 assert max(abs(z[7]-v[45][7]) for z in v[45:])<=6
 for mode in ('rpm','rolling','move','fast','bias','pulses','dense','burst','missing','speed','turn'):
  w=run(exe,[noisy(i,mode) for i in range(115)])
  assert not any(z[0] for z in w),mode
 for evt in [(23000,0,frame(230,55)),(23000,2,frame(230,55)),(23000,3,frame(230,55,90)),
             (23000,3,frame(230,55,0,0,40001)),(23000,3,'!'),(23000,3,frame(231,54))]:
  w=run(exe,a+[evt]+[noisy(i) for i in range(231,260)])
  assert not any(z[2] for z in w[230:]),(evt,[(i,z[2]) for i,z in enumerate(w[230:]) if z[2]])
 print('PASS 4s encoder-vetted rest, sign-changing noise, instantaneous veto and evidence reset')

def cold_tests(exe):
 # Rest=3 requires both fresh speed AND stationary encoder positions on all wheels.
 def stream(rate,rest=3,n=370):
  return [(100*i,rest,frame(i,(179800+round(i*rate/10)+180000)%360000-180000)) for i in range(n)]
 for sign in (-1,1):
  a=stream(62*sign);v=run(exe,a)
  assert not any(z[0] for z in v[:150]),'early high-bias release'
  assert v[155][0] and v[155][2]==2 and v[-1][2]==2 and abs(v[-1][8]-sign*62000)<1000, 'cold bias not recovered'
  assert abs(v[-1][7]-v[155][7])<=8
  for q in (0,1,2):
   assert not any(z[0] for z in run(exe,stream(62*sign,q)))
  for q in (0,1,2):
   # Loss of independent position proof disallows refreshing a large estimate.
   z=run(exe,a[:200]+[(ms,q,p) for ms,_,p in a[200:]])
   assert z[-1][2]==0 and z[-1][8]==z[199][8]
  rot=[(i*100,0,frame(i,179800+round(6.2*i*sign)+2*(i-199))) for i in range(200,300)]
  z=run(exe,a[:200]+rot)
  assert abs((z[-1][7]-z[199][7]-200+180000)%360000-180000)<=5 and not z[-1][2]
  assert not run(exe,a[:200]+[(ms,0,p) for ms,_,p in stream(sign*62,n=830)[200:]])[-1][0]
 for r in (100,-100):
  assert not any(z[0] for z in run(exe,stream(r)))
 for how in ('proof','xy','speed','slope','jitter','seq','crc'):
  rows=stream(62,n=260)
  for i,(ms,q,p) in enumerate(rows):
   if how=='slope':p=frame(i,6*i+2*abs(i%60-30))
   if how=='jitter':p=frame(i,6*i+(22 if i%2 else 0))
   if i==123:
    if how=='proof':q=2
    if how=='xy':p=frame(i,179800+round(i*6.2),x=11)
    if how=='speed':p=frame(i,179800+round(i*6.2),v=16000)
    if how=='seq':p=frame(i+1,179800+round(i*6.2))
    if how=='crc':p=p[:-4]+'00ff'
   rows[i]=(ms,q,p)
  assert not any(z[0] for z in run(exe,rows)),how
 print('PASS cold start: two signs, rest evidence, drift ceiling, instability, motion, expiry, gap and CRC')

def rawset(folder):
 data=(folder/'PB11.bin').read_bytes()
 rows=list(csv.DictReader((folder/'OPS.csv').open(encoding='utf8')))
 return [(round(float(r['t_s'])*1000),1,data[i*38:i*38+38].hex()) for i,r in enumerate(rows)]
def score(exe,rows):
 r=run(exe,rows)
 assert len(r)==len(rows) and r[-1][10]==len(rows) and not sum(r[-1][11:])
 assert r[-1][0] and r[-1][9]==1
 return [r[-1][6]-r[0][6],r[-1][7]-r[0][7],max(abs(j[7]-r[0][7]) for j in r),sum(i[0] for i in r)]
if __name__=='__main__':
 import tempfile
 with tempfile.TemporaryDirectory() as tmp:
  exe=Path(tmp)/'replay.exe';build(exe);tests(exe)
  for p in sys.argv[1:]:print(p,score(exe,rawset(Path(p))))

