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
methods = [n for n in ast.walk(module) if isinstance(n,ast.FunctionDef) and n.name in ("_drive_joint","_stop_verified")]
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
