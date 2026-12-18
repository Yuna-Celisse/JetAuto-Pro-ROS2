import sys,sqlite3,pathlib,time,select,hashlib,fcntl
root=pathlib.Path('/home/ubuntu/share/arm_pc/ActionGroups')
names=['pick_init','pick','place_left','place_center','place_right']
def read(name):
    assert name in names
    path=root/(name+'.d6a')
    with sqlite3.connect(path.as_uri()+'?mode=ro',uri=True) as db:
        rows=db.execute('select * from ActionGroup order by 1').fetchall()
        cols=[r[1].lower() for r in db.execute('pragma table_info(ActionGroup)')]
    if not rows or cols[1]!='time' or cols[2:] not in [['servo'+str(i) for i in [1,2,3,4,5,j]] for j in (6,10)]:
        raise ValueError('Unexpected action schema '+str(cols))
    if len(cols)!=8 or any(any(type(n)!=int for n in r) or not 20<=r[1]<=10000 or any(not 0<=p<=1000 for p in r[2:]) for r in rows):
        raise ValueError('Expected six servos, 0..1000 pulses and 20..10000 ms')
    return rows
ids=[1,2,3,4,5,10]
name,mode,slow=sys.argv[1:]
slow=int(slow)
if slow not in (1,2,3): raise ValueError()
rows=read(name) if name in names else []
token=hashlib.sha256(repr((name,rows,slow)).encode()).hexdigest()
print("JetAuto   |   ROS 2 Humble   |   "+name)
print("   ms    ID1  ID2  ID3  ID4  ID5 ID10")
for row in rows: print('%5d  '%(row[1]*slow)+''.join('%5d'%v for v in row[2:]))
if mode=='library': sys.exit(0)
if mode=='preview': print('TOKEN='+token)
elif mode!=token: sys.exit('Preview again')
import rclpy
from ros_robot_controller_msgs.msg import ServosPosition,ServoPosition,GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState
if not pathlib.Path('/dev/rrc').exists(): sys.exit('NO_RRC')
lock=open('/tmp/jetauto_arm_panel.lock','a')
fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
rclpy.init(args=[])
node=rclpy.create_node('course_arm_panel')
base='/ros_robot_controller/bus_servo/'
client=node.create_client(GetBusServoState,base+'get_state')
if not client.wait_for_service(timeout_sec=3.): sys.exit('NO_DRIVER')
def pose():
    req=GetBusServoState.Request(cmd=[GetBusServoCmd(id=i,get_position=1) for i in ids])
    future=client.call_async(req)
    rclpy.spin_until_future_complete(node,future,timeout_sec=4.)
    res=future.result()
    if not res or not res.success or len(res.state)!=6 or any(len(s.position)!=1 or s.position[0]>1000 for s in res.state): sys.exit('NO_FEEDBACK')
    return [s.position[0] for s in res.state]
pos=pose()
print('NOW    '+''.join('%5d'%v for v in pos),flush=True)
if mode=='library': sys.exit(0)
if mode=='preview': sys.exit(0)
if not rows:
    _,sid,delta=name.split('_')
    sid,delta=int(sid),int(delta)
    if delta not in (-5,5,-10,10): sys.exit('Invalid step')
    target=pos[ids.index(sid)]+delta
    if not 0<=target<=1000: sys.exit('Limit')
    sequence=[(.6,[(sid,target)])]
else:
    sequence=[(max(.4,r[1]*slow/1000),list(zip(ids,r[2:]))) for r in rows]
    if max(abs(a-b) for a,b in zip(pos,rows[0][2:]))>100: sys.exit('START_TOO_FAR')
topic=base+'set_position'
if node.count_publishers(topic): sys.exit('Another servo publisher active')
pub=node.create_publisher(ServosPosition,topic,1)
time.sleep(.8)
for duration,pairs in sequence:
    if select.select([sys.stdin],[],[],0)[0]: sys.exit('Cancelled')
    if pub.get_subscription_count()!=1 or node.count_publishers(topic)!=1: sys.exit('Check driver/publishers')
    msg=ServosPosition(duration=duration,position=[ServoPosition(id=i,position=p) for i,p in pairs])
    pub.publish(msg)
    print('Sent',pairs,flush=True)
    if select.select([sys.stdin],[],[],duration)[0]: sys.exit('Cancelled')
print('END',pose())

