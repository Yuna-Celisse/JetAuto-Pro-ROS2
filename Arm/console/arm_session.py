"""One ROS client per Qt session. Never retry a motion on transport failure."""
import os
import select
import socket
import sys
import time
from jetauto_arm import ros_client as ros


from console import cartesian as ik
from console import motion
from console.key_lease import KeyLease


class JointLink:
    """One ordered request at a time. Never replay a START on link failure."""
    channel = None

    def close(self):
        if self.channel is not None:
            self.channel.close()
            self.channel = None

    def run(self, reader, lease, sid, speed):
        try:
            if self.channel and select.select([self.channel], [], [], 0)[0]:
                self.close()
            if self.channel is None:
                self.channel = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                self.channel.settimeout(1.)
                self.channel.connect(b'\0jetauto.arm.hold.v2')
            channel = self.channel
            channel.sendall(f'START {sid} {speed} {lease.expires}'.encode())
            previous = None
            lease_error = None
            while ros.rclpy.ok():
                try:
                    if not lease.poll(reader):
                        channel.sendall(b'STOP')
                        break
                except ValueError as exc:
                    lease_error = exc
                    channel.sendall(b'STOP')
                    break
                intent = (lease.key, lease.expires)
                if intent != previous:
                    channel.sendall(f'{lease.key} {lease.expires}'.encode())
                    previous = intent
                if select.select([channel], [], [], .004)[0]:
                    break
            else:
                channel.sendall(b'STOP')
            reply = channel.recv(1024)
            if not reply:
                raise ConnectionError('驱动连接断开')
        except OSError as exc:
            self.close()
            raise RuntimeError(f'ID {sid} 通信中断，未确认停止：{exc}') from exc
        except Exception:
            self.close()
            raise
        if reply != b'OK':
            raise ValueError(reply.decode(errors='replace'))
        if lease_error:
            raise lease_error
        return 0


def hold(client, move, speed, args):
    from jetauto_arm_interfaces.srv import MoveArm
    key, sid, distance = args
    sid, distance = int(sid), int(distance)
    if sid not in (0,*motion.IDS) or not 2<=distance<=10:
        raise ValueError('Invalid control parameters')
    if not move.service_is_ready():
        raise ValueError('Keyboard service unavailable')
    print('KEY_CHANNEL local',flush=True)
    reader = sys.stdin.buffer.raw
    if not sid:
        state = client.call_state()
    lease = KeyLease(key,sid)
    # A delayed press cannot start motion without a fresh response.
    deadline = time.monotonic()+.22
    while not lease.expires:
        if not lease.poll(reader) or time.monotonic()>=deadline:
            return 0
        time.sleep(.002)
    if sid:
        return client.joint_link.run(reader, lease, sid, speed)
    generation = seq = 0
    while ros.rclpy.ok() and lease.poll(reader):
        ids, current, limits = ros.state_arrays(state)
        if not state.online or tuple(ids)!=motion.IDS or len(limits)!=6:
            raise ValueError('Invalid feedback')
        motion.check(current)
        now = time.monotonic()
        if generation != lease.generation:
            generation = lease.generation
            anchor = ik.xyz(current,ik.scales())
            last = now-.05
            budget = 0.
            print('DIRECTION',lease.key,*current,flush=True)
        budget = min(100.,budget+speed*min(.15,now-last))
        last = now
        if budget < 1:
            time.sleep(.01)
            continue
        target = ik.step(current,lease.key,distance,1000,anchor)['frames'][0][1:]
        span = max(abs(a-b) for a,b in zip(current,target))
        ratio = min(1.,int(budget)/max(1,span))
        goal = [x+round((y-x)*ratio) for x,y in zip(current,target)]
        motion.check(goal)
        gap = max(abs(x-y) for x,y in zip(current,goal))
        if not gap or gap>100 or any(not lo<=x<=hi for x,(lo,hi) in zip(goal,limits)):
            raise ValueError('Keyboard step outside limits')
        changed = [i for i in range(6) if goal[i]!=current[i]]
        req = MoveArm.Request()
        req.servo_ids = [ids[i] for i in changed]
        req.positions = [goal[i] for i in changed]
        req.duration_ms = max(100,min(200,(1000*gap+speed-1)//speed))
        req.tolerance = 3
        if not lease.poll(reader):
            break
        if generation!=lease.generation:
            continue
        budget = max(0.,budget-gap)
        future = move.call_async(req)
        ros.rclpy.spin_until_future_complete(client,future,timeout_sec=3.)
        if not future.done() or future.result() is None:
            raise RuntimeError('MoveArm timeout')
        result = future.result()
        if not result.accepted:
            raise ValueError(result.message)
        state = result.state
        seq += 1
        print('KEY_TIMING',seq,round((time.monotonic()-now)*1000),flush=True)
    return 0


def main():
    ros.rclpy.init(args=[])
    from jetauto_arm_interfaces.srv import MoveArm
    client = ros.ArmClient()
    client.joint_link = JointLink()
    keyboard = client.create_client(MoveArm, 'keyboard_step')
    try:
        if not client.wait_services() or not client.wait_action_server():
            print('ROS_UNAVAILABLE', flush=True)
            return
        print('@READY', flush=True)
        while ros.rclpy.ok():
            if not select.select([sys.stdin], [], [], .02)[0]:
                ros.rclpy.spin_once(client, timeout_sec=0)
                continue
            line = sys.stdin.buffer.raw.readline().decode()
            if not line:
                break
            if line.startswith(('PONG ', 'KEY ', 'STOP')):
                continue
            speed, mode, *args = line.split()
            if not 1<=int(speed)<=1000:
                raise ValueError('Invalid speed')
            os.environ['JETAUTO_SPEED'] = speed
            if mode == 'hold':
                try:
                    code = hold(client,keyboard,int(speed),args)
                except (OSError, ValueError, RuntimeError) as exc:
                    print('REJECT',exc,flush=True)
                    code = 1
            elif mode == 'state':
                code = ros.mode_state(client)
            elif mode == 'preview':
                code = ros.mode_preview(client, args[0])
            elif mode == 'jog':
                code = ros.mode_jog(client, args)
            elif mode == 'execute':
                code = ros.mode_execute(client, args[0], interactive=True)
            else:
                raise ValueError('Invalid mode')
            print('@DONE', int(code or 0), flush=True)
    except Exception as exc:
        print('ERROR', exc, flush=True)
    finally:
        client.joint_link.close()
        client.destroy_node()
        ros.rclpy.shutdown()


if __name__ == '__main__':
    main()
