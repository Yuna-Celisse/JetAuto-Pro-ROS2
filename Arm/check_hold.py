"""Run the real driver hold loop with a deterministic clock, socket and mock UART."""
import ast
from pathlib import Path
import sys
from types import SimpleNamespace as NS

root = Path(__file__).resolve().parents[1]/'ros2_ws/src/jetauto_arm'
sys.path.insert(0,str(root))
from jetauto_arm.uart_driver import MockArm, stop_packet, ArmDriverError
assert stop_packet(4)==bytes.fromhex('55 55 04 03 0c ec')
# No ROS 2 installation required on Windows.
module = ast.parse((root/'jetauto_arm/arm_node.py').read_text('utf8'))
methods = [n for n in ast.walk(module) if isinstance(n,ast.FunctionDef) and n.name in ("_drive_joint","_stop_verified","_drive_level","_hold_joint")]
exec(compile(ast.Module(body=methods,type_ignores=[]),'arm_node.py','exec'))


def simulate(events, speed=150, initial=500, fault=None, stuck=False, sid=3, bad=(), unstable=0):
    global time, select
    clock = [0.]
    time = NS(monotonic=lambda:clock[0],sleep=lambda t:clock.__setitem__(0,clock[0]+t))
    def poll(r,w,x,timeout):
        clock[0]+=timeout
        return ([1] if events and events[0][0]<=clock[0] else [],[],[])
    select = NS(select=poll)
    def receive(size):
        stamp,key = events.pop(0)
        return key if key in (b'',b'STOP') else key+b' '+str(stamp+.22).encode()
    driver = MockArm()
    index = driver.ids.index(sid)
    driver.positions[index] = initial
    def move(target, duration):
        driver.sent.append((duration,target))
    reads = 0
    def measured():
        nonlocal reads
        reads += 1
        if reads in bad:
            raise ArmDriverError('bad sample')
        if not stuck and driver.sent and driver.sent[-1][0]:
            value = driver.sent[-1][1][sid]
            driver.positions[index] += 1 if value > driver.positions[index] else -1
        return driver.read_positions()
    def verify(axis):
        nonlocal unstable
        if unstable:
            unstable -= 1
            return unstable*5
        return driver.positions[index]
    driver.read_joint = verify
    driver.send_targets = move
    driver.read_positions_live = measured
    node = NS(get_logger=lambda:NS(info=lambda msg:None,warning=lambda msg:None),driver=driver,ids=driver.ids,_key_shutdown=NS(is_set=lambda:False),
              _update_cache=lambda p:None,_publish_positions=lambda p:None)
    node._stop_verified = lambda axis: _stop_verified(node,axis)
    try:
        _drive_joint(node,NS(recv=receive),sid,speed)
        assert fault is None
    except (ValueError,RuntimeError) as exc:
        assert fault and fault in str(exc)
    return [(ms,targets[sid]) for ms,targets in driver.sent]


for sid in MockArm().ids:
    high = 700 if sid == 1 else 1000
    stop = (0,None)
    press = [(i*.06,b'D') for i in range(69)] + [(4.14,b'STOP')]
    assert simulate(press,100,136,sid=sid)==[((high-136)*10,high),stop]
    turn = [(0,b'A'),(.07,b'D'),(.19,b'STOP')]
    assert simulate(turn,200,sid=sid)==[(2500,0),stop,((high-499)*5,high),stop]
    assert simulate([(0,b'D')],200,sid=sid,fault='expired')==[((high-500)*5,high),stop]
    assert simulate([(0,b'D'),(.08,b'')],1,sid=sid)==[(30000,530),stop]
    assert simulate([(0,b'D')],200,high,sid=sid)==[]
    assert simulate([(0,b'A')],200,0,sid=sid)==[]
    assert simulate([(0,b'D'),(0,b'STOP')],sid=sid)==[]
    assert simulate([(0,b'A'),(.08,b'STOP')],1000,sid=sid)==[(500,0),stop]
    assert simulate([(i*.06,b'A') for i in range(25)],sid=sid,stuck=True,
                    fault='未持续移动')==[(3334,0),stop]
    print('ID',sid,'hold, turn, release, timeout, disconnect, limits and stall OK')

events = [(0,b'D'),(.06,b'D'),(.12,b'D'),(.18,b'STOP')]
assert simulate(events.copy(),200,bad=(2,))==[(2500,1000),stop]
assert simulate(events.copy(),200,bad=(2,3),fault='回读失败')==[(2500,1000),stop]
assert simulate(events.copy(),200,bad=(1,2),fault='回读失败')==[]
assert simulate(events.copy(),200,unstable=3)==[(2500,1000),stop,stop]
assert simulate(events.copy(),200,unstable=9,fault='未确认停止')==[(2500,1000),stop,stop,stop]
print('Transient read, sustained failure, STOP retry and unconfirmed stop OK')


def level(case):
    global select,time
    clock = [0.]
    time = NS(monotonic=lambda:clock[0],sleep=lambda delay:clock.__setitem__(0,clock[0]+delay))
    events = [(i*.06,b'H') for i in range(30)]
    if case=='expired':
        events = events[:1]
    elif case in ('release','early','disconnect'):
        events = [(0,b'H'),(0 if case=='early' else .12,b'' if case=='disconnect' else b'STOP')]
    def poll(r,w,x,timeout):
        clock[0]+=timeout
        return ([1] if events and events[0][0]<=clock[0] else [],[],[])
    select = NS(select=poll)
    def receive(size):
        stamp,key = events.pop(0)
        return key+b' '+str(stamp+.22).encode() if key==b'H' else key
    initial = [468,296,267,384,502,500]
    targets = {2:425,3:250,4:450}
    driver = MockArm(initial=initial)
    def send(goal,ms):
        driver.sent.append((ms,goal))
        driver.start = clock[0]
    driver.send_targets = send
    def read():
        if driver.sent and len(driver.sent)==1:
            t = min(1,(clock[0]-driver.start)/.86)
            if case=='bad' or (case=='retry' and not getattr(driver,'retried',False)):
                driver.retried = True
                raise ArmDriverError('bad sample')
            for s,x in targets.items():
                u = (-1 if case=='reverse' else 0 if case=='jam' else 1) if s==4 else 1
                driver.positions[s-1] = initial[s-1]+round((x-initial[s-1])*t*u)
            if case=='residual' and t>=.85:
                driver.positions[1:4] = [421,251,441]
        return driver.read_positions()
    driver.read_positions_live = read
    node = NS(ids=driver.ids,driver=driver,_key_shutdown=NS(is_set=lambda:False),
              _update_cache=lambda p:None,_publish_positions=lambda p:None,
              get_logger=lambda:NS(info=lambda msg:None,warning=lambda msg:None))
    node._stop_verified = lambda s,done:_stop_verified(node,s,done)
    failure = {'expired':'过期','reverse':'ID 4 偏离','jam':'ID 4 联动停滞','bad':'bad sample'}.get(case)
    try:
        result = _drive_level(node,NS(recv=receive),targets,150,.22)
        assert not failure,case
        assert bool(result)==(case in ('normal','retry','residual'))
        if case=='residual':
            assert result==b'LEVEL 468 421 251 441 502 500'
    except (ValueError,ArmDriverError) as exc:
        assert failure and failure in str(exc),(case,exc)
    assert driver.sent==([] if case=='early' else [(860,targets)]+[(0,{s:None}) for s in targets]),driver.sent

for case in ('normal','early','release','disconnect','expired','reverse','jam','bad','retry','residual'):
    level(case)
print('Level one batch, group STOP, reverse, stall, feedback and lease OK')

# Exercise the exact socket request format and actual UART dispatch with no ROS.
import math
from contextlib import nullcontext
from console import cartesian as ik


def check_group(key, tilted=False):
    global time,select
    clock = [0.]
    time = NS(monotonic=lambda:clock[0],sleep=lambda dt:clock.__setitem__(0,clock[0]+dt))
    packets = [(key+' .22').encode()]
    def poll(r,w,x,timeout):
        clock[0] += timeout
        return (r if packets else [],[],[])
    select = NS(select=poll)
    start = [468,487,186,402,500,499] if tilted else [468,420,251,442,502,499]
    driver = MockArm(initial=start)
    node = NS(ids=driver.ids,driver=driver,_key_shutdown=NS(is_set=lambda:False),
              _update_cache=lambda p:None,_publish_positions=lambda p:None,
              _driver_lock=nullcontext(),_begin_operation=lambda:True,_end_operation=lambda:None,
              get_logger=lambda:NS(info=lambda msg:None,warning=lambda msg:None))
    node._stop_verified = lambda s,done:_stop_verified(node,s,done)
    node._drive_level = lambda *args:_drive_level(node,*args)
    cal = ik.scales()
    goal = ik.hold_target(start,key,5,150,cal)
    packet = ' '.join(map(str,['START',key,150,.22,*goal[1:4],*start[1:4]]))
    result = _hold_joint(node,NS(recv=lambda n:packets.pop(0)),packet.encode())
    assert result.startswith(b'LEVEL ')
    gap = max(abs(x-y) for x,y in zip(start,goal))
    assert driver.sent==[((1000*gap+149)//150,dict(zip((2,3,4),goal[1:4])))]+[(0,{s:None}) for s in (2,3,4)]


for key in ('W','S','Up','Down'):
    check_group(key)
    check_group(key,True)

print('W/S/Up/Down: tilted moves OK')

def continuous(key, mode):
    global time,select
    clock = [0.]
    time = NS(monotonic=lambda:clock[0],sleep=lambda dt:clock.__setitem__(0,clock[0]+dt))
    start = [468,425,250,450,500,499]
    cal = ik.scales()
    if key in ('Trim','H'):
        start = [468,46,348,605,500,499]
        path = [ik.wrist_level(start,cal,[(0,1000)]*6)]
    else:
        path = ik.hold_path(start,key,5,150,cal,lambda:True)
    wrist = key in ('Trim','H')
    assert len(path)==1 if wrist else len(path)>1
    driver = MockArm(initial=start)
    events = [(i*.06,(key+' '+str(i*.06+.22)).encode()) for i in range(500)]
    if mode=='timeout':
        events = events[:1]
    def poll(r,w,x,timeout):
        clock[0]+=timeout
        return (r if events and events[0][0]<=clock[0] else [],[],[])
    select = NS(select=poll)
    def send(targets,ms):
        driver.origin = driver.positions.copy()
        driver.start = clock[0]
        driver.sent.append((ms,targets))
    def read():
        if driver.sent and driver.sent[-1][0]:
            ms,targets = driver.sent[-1]
            f = min(1.,(clock[0]-driver.start)*1000/ms)
            for s,target in targets.items():
                x = driver.origin[s-1]
                driver.positions[s-1]=round(x+f*(target-x))
            if mode=='release' and f>=.86:
                events.insert(0,(clock[0],b'STOP'))
        return driver.read_positions()
    driver.send_targets = send
    driver.read_positions_live = read
    node = NS(ids=driver.ids,driver=driver,_key_shutdown=NS(is_set=lambda:False),
              _update_cache=lambda p:None,_publish_positions=lambda p:None,
              _driver_lock=nullcontext(),_begin_operation=lambda:True,_end_operation=lambda:None,
              get_logger=lambda:NS(info=lambda msg:None,warning=lambda msg:None))
    node._stop_verified = lambda s,done:_stop_verified(node,s,done)
    node._drive_level = lambda *args:_drive_level(node,*args)
    payload = [path[0][1],*start[1:4]] if wrist else [*path[0][1:4],*start[1:4],*(x for q in path[1:] for x in q[1:4])]
    packet = ' '.join(map(str,['START',key,100 if key=='Trim' else 150,.22,*payload])).encode()
    try:
        result = _hold_joint(node,NS(recv=lambda n:events.pop(0)[1]),packet)
        assert mode!='timeout'
        assert result.startswith(b'LEVEL ') if mode=='limit' else result==b'MOVED'
    except ValueError as exc:
        assert mode=='timeout' and '心跳' in str(exc),exc
    expected = path if mode=='limit' else path[:1]
    if wrist:
        assert driver.sent[0][1]=={2:172}
        assert driver.sent[1:]==[(0,{2:None})]
        if mode=='limit':
            assert ik.level_ok(ik.pitch_error(driver.positions,cal))
        print(key,mode,'only ID 2 moved and stopped')
        return
    assert [q for ms,q in driver.sent[:-3]]==[dict(zip((2,3,4),p[1:4])) for p in expected],driver.sent
    assert driver.sent[-3:]==[(0,{s:None}) for s in (2,3,4)]
    print(key,mode,len(expected),'legs, one group STOP')


for key in ('W','S','Up','Down','Trim','H'):
    for mode in ('limit','release','timeout'):
        continuous(key,mode)
assert simulate([(i*.06,b'D') for i in range(38)]+[(2.28,b'STOP')],1,sid=5)==[(30000,530),(30000,560),(0,None)]
