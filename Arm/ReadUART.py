# JetAuto Nano. Default read only. One explicitly requested bounded jog.
import sys,struct
args=sys.argv[1:]
def duration(delta):
 speed=globals().get('jog_speed',100)
 if speed not in (50,70,100,150,200):raise ValueError('Bad speed')
 return max(200,(1000*abs(delta)+speed-1)//speed)
def plan(pos,limits):
 if len(args)!=10 or args[0]!='jog':raise ValueError('Invalid request')
 sid,delta,deadline,*expected=map(int,args[1:])
 if sid not in ids or not delta:raise ValueError('Invalid jog')
 if any(abs(a-b)>3 for a,b in zip(expected,pos)):raise ValueError('Pose changed')
 k=ids.index(sid)
 goal=expected[k]+delta
 lo,hi=limits[k]
 if not (0<=lo<hi<=1000 and lo<=pos[k]<=hi and lo<=expected[k]<=hi and lo<=goal<=hi):
  raise ValueError('Outside servo limits')
 if not 0<=deadline-time.time()<=12:raise ValueError('Expired')
 # Lobot MOVE_TIME_WRITE: one unicast, little-endian position and duration.
 body=struct.pack('<BBBHH',sid,7,1,goal,duration(delta))
 return bytes([85,85])+body+bytes([255-(sum(body)&255)]),k,goal
import serial,subprocess,time,fcntl,signal,statistics
if subprocess.run(['systemctl','is-active','--quiet','jetauto-arm.service']).returncode==0:
 raise SystemExit('Arm busy: jetauto-arm.service is active; use ROS 2 mode or stop the service first')
lock=open('/run/jetauto-position.lock','a')
try:
 fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
except BlockingIOError:
 raise SystemExit('Arm busy: jetauto-arm.service owns the servo port lock')
signal.signal(signal.SIGHUP,signal.SIG_IGN)
ids=[1,2,3,4,5,7]

port='/dev/ttyTHS1'
def svc(action):
 subprocess.run(['systemctl',action,'nvgetty'],check=True)
def service_active(name):
 p=subprocess.run(['systemctl','is-active',name],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
 return p.returncode==0 and p.stdout.strip()==b'active'
getty_was_active=service_active('nvgetty')
if getty_was_active:
 assert b'ttyTHS1' not in subprocess.check_output(['who'])
import Jetson.GPIO as g
g.setmode(g.BCM)
if not all(g.gpio_function(pin)==-1 for pin in (17,27)):
 raise SystemExit('Arm busy: GPIO 17/27 are already configured by arm_node')
try:
 if getty_was_active:svc('stop')
 if subprocess.call(['fuser',port])!=1:raise RuntimeError('port busy: stop jetauto-arm.service before direct fallback')
 with serial.Serial(port,115200,timeout=.009,exclusive=True) as s:
  g.setup(17,g.OUT,initial=0)
  g.setup(27,g.OUT,initial=1)
  tx=open('/sys/class/gpio/gpio14/value','wb',0)
  rx=open('/sys/class/gpio/gpio50/value','wb',0)
  def read_pose(cmd=28,channels=ids,samples_required=2,max_attempts=0):
   samples={i:[] for i in channels}
   attempts=max_attempts or len(channels)*72
   for len_attempt in range(attempts):
    i=channels[len_attempt%len(channels)]
    if len(samples[i])>=samples_required:continue
    delay=(.00049,.00052,.00055)[(len_attempt//len(channels))%3]
    a=bytes([85,85,i,3,cmd,255-((i+3+cmd)&255)])
    rx.write(b'0');tx.write(b'1')
    time.sleep(.002)
    s.reset_input_buffer()
    s.write(a)
    until=time.perf_counter()+delay
    while time.perf_counter()<until:pass
    tx.write(b'0');rx.write(b'1')
    b=s.read(10 if cmd==21 else 8)
    if len(b)==(10 if cmd==21 else 8) and b[:5]==bytes([85,85,i,len(b)-3,cmd]) and sum(b[2:])%256==255:
     if cmd==21:
      low,high=struct.unpack('<HH',b[5:9])
      if 0<=low<high<=1000:samples[i].append((low,high))
      continue
     value=int.from_bytes(b[5:-1],'little')
     if value<=1000:samples[i].append(value)
   if cmd==21:
    if any(len(v)!=2 or v[0]!=v[1] for v in samples.values()):
     raise SystemExit('Invalid or missing servo limits; retry')
    return [samples[i][0] for i in channels]
   if any(len(v)<samples_required for v in samples.values()):
    raise SystemExit('No reliable feedback; read again before any new command')
   if samples_required>=2 and any(max(v)-min(v)>5 for v in samples.values()):
    raise SystemExit('No reliable feedback; read again before any new command')
   if samples_required==1:return [samples[i][0] for i in channels]
   return [round(statistics.mean(samples[i])) for i in channels]
  limits=read_pose(21)
  if 'soft' in globals():
   if len(soft)!=6:raise ValueError('Bad calibration')
   limits=[(max(lo,mn),min(hi,mx)) for (lo,hi),(mn,mx) in zip(limits,soft)]
   if any(lo>=hi for lo,hi in limits):raise ValueError('Empty soft range')
  for sid,bounds in zip(ids,limits):print('LIMIT',sid,*bounds)
  pos=read_pose()
  if args and args[0]=='pad':
   import select
   axis=int(args[1])
   print('INITIAL',*pos,flush=True)
   def put(packet):
    rx.write(b'0');tx.write(b'1')
    time.sleep(.002)
    if s.write(packet)!=len(packet):raise SystemExit('Short write')
    s.flush()
    time.sleep(.003)
    tx.write(b'0');rx.write(b'1')
   try:
    joystick(axis,pos,limits,lambda:read_pose(28,[axis])[0],put,sys.stdin,
            lambda *v:print(*v,flush=True),lambda timeout:select.select([sys.stdin],[],[],timeout)[0],
            time.monotonic,time.sleep,int(args[2]),int(args[3]),jog_speed)
   except SystemExit as exc:
    if str(exc).startswith('Tracking error'):
     print(str(exc),flush=True)
     time.sleep(.18)
     try:print('STOP_POS',axis,read_pose(28,[axis])[0],flush=True)
     except SystemExit:pass
     raise SystemExit(1)
    raise
   time.sleep(.14)
   pos=read_pose()
  elif args and args[0] in ('preview','execute'):
   cfg=json.loads(base64.b64decode(args[1]))
   if args[0]=='preview':
    try:
     cfg['start']=pos
     cfg['frames']=trajectory(cfg,pos,limits)
     print('PLAN',base64.b64encode(json.dumps(cfg).encode()).decode())
     print('ms  /  ID 1  2  3  4  5  7')
     for row in cfg['frames']:print('TARGET',*row)
    except ValueError as err:print('LOCK',err)
   else:
    def send(data):
     rx.write(b'0');tx.write(b'1')
     time.sleep(.002)
     if s.write(data)!=len(data):raise SystemExit('Short write')
     s.flush()
     time.sleep(.008)
     tx.write(b'0');rx.write(b'1')
    pos=sequence(cfg,pos,limits,send,read_pose,lambda:read_pose(28,ids,1,24))
  elif args:
   packet,k,goal=plan(pos,limits)
   print('BEFORE',*pos,flush=True)
   rx.write(b'0');tx.write(b'1')
   time.sleep(.002)
   plan(pos,limits)
   s.write(packet)
   s.flush()
   time.sleep(.004)
   tx.write(b'0');rx.write(b'1')
   print('SENT ID',ids[k],'target',goal,flush=True)
   time.sleep(.2+duration(int(args[2]))/1000.)
   pos=read_pose()
   print('ERROR_PULSES',pos[k]-goal,flush=True)
finally:
 try:g.cleanup()
 finally:
  if getty_was_active:
   svc('reset-failed')
   svc('start')
print('UART  /  ttyTHS1  /  115200')
print('ID        1   2   3   4   5   7')
print('READBACK',*[str(v) for v in pos])













