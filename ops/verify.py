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

