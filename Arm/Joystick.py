# One timed request per step: no queued movement or clock synchronisation.
def joystick(sid,pos,limits,read_axis,write_frame,stream,emit,wait,clock,sleep,stride=3,once=0,speed=100):
 if speed not in (50,70,100,150,200):raise ValueError("Invalid speed")
 if not 1<=stride<=1000 or once not in (0,1):raise ValueError('Invalid step')
 k=ids.index(sid)
 low,high=limits[k]
 x=pos[k]
 if not low<=x<=high:raise ValueError('Outside limits')
 previous=0
 goal=x
 last=clock()
 n=0
 while clock()-last<60:
  n+=1
  issued=clock()
  emit('PAD',n,x,low,high)
  if not wait(2):return
  line=stream.readline()
  if not line:return
  seq,d=map(int,line.split())
  if seq!=n or d not in (-1,0,1):raise ValueError('Invalid pad reply')
  if once and previous and d:raise SystemExit('Release key first')
  if d and clock()-issued>.32:raise SystemExit('Stale key; check network')
  if d or previous:
   x=read_axis()
   if not low<=x<=high or abs(x-goal)>10:
    raise SystemExit('Tracking error id=%d target=%d actual=%d'%(sid,goal,x))
  if d:
   if clock()-issued>.32:raise SystemExit('Key expired')
   last=clock()
   if previous!=d:goal=x
   target=goal+stride*d
   if not low<=target<=high:target=goal
   if target!=goal:
    ms=max(115,(1000*stride+speed-1)//speed)
    body=struct.pack('<BBBHH',sid,7,1,target,ms)
    write_frame(bytes([85,85])+body+bytes([255-(sum(body)&255)]))
    goal=target
    # Never buffer movement requests while the servo is travelling.
    sleep(ms/1000+.03)
    x=read_axis()
    if not low<=x<=high or abs(x-goal)>10:
     raise SystemExit('Tracking error id=%d target=%d actual=%d'%(sid,goal,x))
  previous=d
  sleep(max(0,.105-(clock()-issued)))



