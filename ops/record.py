"""Read-only OPS telemetry from the integrated firmware. Requires exclusive port access."""
import serial,csv,sys,time,datetime,pathlib
fields='time,ms,at,seq,x100,y100,raw_mdeg,yaw_mdeg,bias_udps,vx1000,vy1000,ax1000,ay1000,live,ready,learning,epoch,frames,gaps,crc,reject,timeout,io'.split(',')
def take(port,duration,path):
 with serial.Serial(port,115200,timeout=.09,write_timeout=.15) as c,open(path,'x',newline='') as f:
  w=csv.writer(f);w.writerow(fields);now=time.monotonic();n=0;last=-1;err=0
  while time.monotonic()-now<duration:
   c.write(b'P?\r');s=c.read_until(b'\r',260)
   if s.startswith(b'OP1,') and s.endswith(b'\r'):
    a=list(map(int,s.strip().split(b',')[1:]))
    if len(a)!=len(fields)-1:raise ValueError(a)
    if last!=a[1]:
     w.writerow([datetime.datetime.now().isoformat(timespec='milliseconds')]+a);last=a[1];n+=1
     if n%50==1:print(n,a,flush=True);f.flush()
   else:err+=1
   if err>=10:raise IOError('No reliable OP1 telemetry')
   time.sleep(.029)
  print('total',n,'read errors',err)
if __name__=='__main__':take(sys.argv[1],float(sys.argv[2]),sys.argv[3])
