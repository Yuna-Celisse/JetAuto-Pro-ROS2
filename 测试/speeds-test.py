import sys,struct,io,json,time
exec(open('Arm/Sequence.py').read())
exec(open('Arm/Joystick.py').read())
exec(open('Arm/ReadUART.py').read().split('def plan')[0])
ids=[1,2,3,4,5,7]
limits=[(0,700)]+[(0,1000)]*5
lib=json.load(open('Arm/factory-map.json'))
def pose(x):return [x]+[400]*5
points=dict(ready=pose(200),open=pose(500),hold=pose(200),pickHigh=pose(200),pickLow=pose(200))
for side in ['left','center','right']:
 for z in ['High','Low']:points[side+z]=pose(200)
for jog_speed in [50,70,100,150,200]:
 ms=(300000+jog_speed-1)//jog_speed
 assert duration(-300)==ms
 for once in (0,1):
  sent=[]
  joystick(1,pose(200),limits,lambda:500 if sent else 200,sent.append,io.StringIO('1 1\n'),lambda *a:None,lambda t:True,lambda:0,lambda t:None,300,once,jog_speed)
  assert len(sent)==1 and int.from_bytes(sent[0][7:9],'little')==ms
 for name in lib:
  rows=trajectory(dict(speed=jog_speed,points=points,name=name,factory=lib[name]),pose(500 if name=='pick_init' else 200),limits)
  if name=='pick':
   previous=pose(200)
   assert len(rows)==len(lib[name])==6
   for frame, original in zip(rows,lib[name]):
    goal=original[1:]
    gap=max(abs(a-b) for a,b in zip(previous,goal))
    expected=max(200,(1000*gap+jog_speed-1)//jog_speed) if gap else original[0]
    assert frame==[expected]+goal
    previous=goal
  else:
   assert rows[0 if name=='pick_init' else 2][0]==ms
 print('PASS',jog_speed,ms)
