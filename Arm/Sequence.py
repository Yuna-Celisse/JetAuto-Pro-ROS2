# Inserted into ReadUART.py by the desktop client. All vectors use 1,2,3,4,5,7.
import base64,json,select,time
def distance(a,b):
 return max(abs(x-y) for x,y in zip(a,b))
def trajectory(cfg,start,limits):
 name=cfg['name']
 speed=cfg['speed']
 points=cfg['points']
 factory=cfg['factory']
 if type(speed)!=int or speed not in (50,70,100,150,200):raise ValueError('Invalid speed')
 def point(key):
  v=points[key]
  if len(v)!=6 or any(type(x)!=int for x in v):raise ValueError(key)
  return list(v)
 def pose(key,grip):
  v=point(key)
  v[0]=point(grip)[0]
  return v
 def check(v):
  if any(not lo<=x<=hi for x,(lo,hi) in zip(v,limits)):raise ValueError('Outside servo limits')
 if name=='factory_ready':
  if len(factory)!=1 or factory[0]!=[1000,500,215,15,700,875,500]:
   raise ValueError('Factory pose mismatch')
  end=factory[0][1:]
  check(start);check(end)
  gap=distance(start,end)
  if gap<=3:raise ValueError('Already at factory reference')
  return [[max(300,(gap*1000+speed-1)//speed)]+end]
 if name=='pick':
  if len(factory)!=6:raise ValueError('Bad frame count')
  check(start)
  factory_goals=[]
  for row in factory:
   if type(row) not in (list,tuple) or len(row)!=7 or any(type(x)!=int for x in row):
    raise ValueError('Bad factory pick')
   goal=list(row[1:]);check(goal);factory_goals.append((row[0],goal))
  open_value=factory_goals[1][1][0]
  hold_value=factory_goals[3][1][0]
  low_pose=factory_goals[3][1][1:]
  holding_range=sorted((open_value,hold_value))
  if (distance(start[1:],low_pose)<=30 and holding_range[0]+4<start[0]<holding_range[1]-2):
   lift_goal=list(factory_goals[5][1]);lift_goal[0]=start[0];check(lift_goal)
   gap=distance(start,lift_goal)
   ms=max(200,(1000*gap+speed-1)//speed)
   if type(ms)!=int or not 200<=ms<=30000:raise ValueError('Bad duration')
   return [[ms]+lift_goal]
  frames=[]
  prev=start
  for original_ms,goal in factory_goals:
   gap=distance(prev,goal)
   ms=max(200,(1000*gap+speed-1)//speed) if gap else original_ms
   if type(ms)!=int or not 200<=ms<=30000:raise ValueError('Bad duration')
   frames.append([ms]+goal)
   prev=goal
  return frames
 if name=='pick_init':
  stages=[('ready',None)]
 elif name in ('place_left','place_center','place_right'):
  side=name.split('_')[1]
  stages=[(side+'High','hold'),(side+'Low','hold'),(side+'Low','open'),(side+'High','open')]
 else:raise ValueError('Bad preset')
 if len(factory)!=len(stages):raise ValueError('Bad frame count')
 required=set(k for pair in stages for k in pair if k)
 if name.startswith('place_'):required.add('pickHigh')
 missing=sorted(required-set(points))
 if missing:raise ValueError('Missing: '+','.join(missing))
 if name.startswith('place_') and abs(point('open')[0]-point('hold')[0])<4:raise ValueError('Check open/hold')
 if name.startswith('place_') and distance(start,pose('pickHigh','hold'))>12:raise ValueError('Start at pickHigh with grip held')
 check(start)
 frames=[]
 prev=start
 for row,(key,grip) in zip(factory,stages):
  goal=pose(key,grip) if grip else point(key)
  check(goal)
  # Preserve dwell only for repeated poses.
  gap=distance(prev,goal)
  ms=max(200,(1000*gap+speed-1)//speed) if gap else row[0]
  if type(ms)!=int or not 200<=ms<=30000:raise ValueError('Bad duration')
  frames.append([ms]+goal)
  prev=goal
 return frames
def endpoint_errors(goal,pos,limits,tolerance=3,ignore_servo_ids=()):
 if len(pos)!=6:raise SystemExit('Incomplete feedback')
 if type(tolerance)!=int or not 0<=tolerance<=50:raise ValueError('Bad tolerance')
 ignored=set(ignore_servo_ids)
 errors=[]
 for sid,b,c,(lo,hi) in zip(ids,goal,pos,limits):
  if not lo<=c<=hi:errors.append('%d:limit'%sid)
  elif abs(c-b)>tolerance and sid not in ignored:errors.append('%d:endpoint'%sid)
 return errors

def sequence(cfg,pos,limits,send,read,read_live=None):
 expected=cfg['start']
 if len(expected)!=6 or distance(expected,pos)>3:raise ValueError('Start changed')
 frames=trajectory(cfg,expected,limits)
 if frames!=cfg['frames']:raise ValueError('Preview mismatch')
 if not 0<=cfg['expires']-time.time()<=15:raise ValueError('Expired')
 tolerance=cfg.get('tolerance',3)
 if type(tolerance)!=int or not 0<=tolerance<=50:raise ValueError('Bad tolerance')
 allow_contact=bool(cfg.get('allow_gripper_contact',cfg.get('name')=='pick'))
 gripper_in_contact=False
 for n,row in enumerate(frames):
  if select.select([sys.stdin],[],[],0)[0]:raise SystemExit('Cancelled')
  ms=row[0]
  goal=row[1:]
  before=pos[:]
  command_goal=list(goal)
  if gripper_in_contact and ids[0]==1:
   command_goal[0]=pos[0]
  factory=cfg['name']=='factory_ready'
  buf=bytearray()
  for sid,x,y in zip(ids,pos,command_goal):
   if x==y or (abs(x-y)<=2 and not factory):continue
   body=struct.pack('<BBBHH',sid,7,1,y,ms)
   buf.extend(bytes([85,85])+body+bytes([255-(sum(body)&255)]))
  print('BEFORE',*before,flush=True)
  if buf:send(bytes(buf))
  print('FRAME',n+1,'TARGET',*goal,flush=True)
  deadline=time.monotonic()+ms/1000+.25
  next_live=time.monotonic()+.1
  while True:
   now=time.monotonic()
   remaining=deadline-now
   if remaining<=0:break
   if select.select([sys.stdin],[],[],0)[0]:raise SystemExit('Cancelled after dispatch')
   if read_live is not None and now>=next_live and remaining>0.08:
    try:
     live=read_live()
     print('LIVE',*live,flush=True)
    except (Exception,SystemExit):
     pass
    next_live=time.monotonic()+.1
   time.sleep(min(.02,remaining))
  pos=read()
  print('ACTUAL',*pos,flush=True)
  ignore=()
  if allow_contact and ids[0]==1:
   closing_command=goal[0]>before[0]+4
   if (not gripper_in_contact and closing_command
       and goal[0]-pos[0]>=2 and pos[0]-before[0]>=4):
    gripper_in_contact=True
   if gripper_in_contact or goal[0]==before[0]:
    ignore=(1,)
  errors=endpoint_errors(goal,pos,limits,tolerance,ignore)
  if errors and not any(e.endswith(':limit') for e in errors):
   if select.select([sys.stdin],[],[],.35)[0]:raise SystemExit('Cancelled')
   pos=read()
   print('RECHECK',*pos,flush=True)
   errors=endpoint_errors(goal,pos,limits,tolerance,ignore)
  print('ERROR_BY_ID',*[x-y for x,y in zip(pos,goal)],flush=True)
  if errors:
   print('STOP_AXES',*errors,flush=True)
   print('READBACK',*pos,flush=True)
   print('NOT_REACHED',n+1,*goal,flush=True)
   raise SystemExit(2)
 return pos





