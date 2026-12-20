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

    def run(self, reader, lease, sid, speed, targets=(), invert=False):
        try:
            if self.channel and select.select([self.channel], [], [], 0)[0]:
                self.close()
            if self.channel is None:
                self.channel = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                self.channel.settimeout(1.)
                self.channel.connect(b'\0jetauto.arm.hold.v2')
            channel = self.channel
            suffix = ''.join(f' {x}' for x in targets)
            channel.sendall(f'START {sid} {speed} {lease.expires}{suffix}'.encode())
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
                wire_key = {'A':'D','D':'A'}[lease.key] if invert else lease.key
                intent = (wire_key, lease.expires)
                if intent != previous:
                    channel.sendall(f'{wire_key} {lease.expires}'.encode())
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
        if targets and reply.startswith(b'LEVEL '):
            pose = motion.check(list(map(int,reply.split()[1:])))
            error = ik.pitch_error(pose,ik.scales())
            print('ACTUAL',*pose,flush=True)
            print(f'停止后水平偏差 {error:.2f}°',flush=True)
            if sid in ('H','Trim'):
                if not ik.level_ok(error):
                    raise ValueError(f'补偿未达标，回读偏差 {error:.2f}°，已停止')
                print(f'补偿达标，回读偏差 {error:.2f}°',flush=True)
            else:
                print('MOTION_DONE',flush=True)
        elif reply == b'MOVED' and sid not in ('H','Trim'):
            print('MOTION_DONE',flush=True)
        elif reply not in (b'OK',b'MOVED'):
            raise ValueError(reply.decode(errors='replace'))
        if lease_error:
            raise lease_error
        return 0


def hold(client, speed, args):
    key, sid, distance = args
    sid, distance = int(sid), int(distance)
    if sid not in (0,*motion.IDS) or not 2<=distance<=10:
        raise ValueError('Invalid control parameters')
    print('KEY_CHANNEL local',flush=True)
    reader = sys.stdin.buffer.raw
    lease = KeyLease(key,sid)
    deadline = time.monotonic()+.22
    while not lease.expires:
        if not lease.poll(reader) or time.monotonic()>=deadline:
            return 0
        time.sleep(.002)
    if sid:
        return client.joint_link.run(reader, lease, sid, speed)
    cal = ik.scales()
    if key == 'H':
        until = time.monotonic()+.6
        while time.monotonic()<until:
            if not lease.poll(reader):
                return 0
            time.sleep(.01)
    state = client.call_state()
    ids, current, limits = ros.state_arrays(state)
    if not state.online or tuple(ids)!=motion.IDS or len(limits)!=6:
        raise ValueError('Invalid feedback')
    motion.check(current)
    pitch = ik.pitch_error(current,cal)
    if key in ('A','D'):
        # Positive world yaw is negative URDF yaw (axis -Z).
        if not lease.poll(reader):
            return 0
        print('底座单关节 ID 5',key,flush=True)
        return client.joint_link.run(reader,lease,5,speed,invert=cal[5][1]<0)
    if key in ('H','Trim'):
        if key=='Trim' and ik.level_ok(pitch):
            print(f'停止后偏差 {pitch:.2f}°，无需补偿',flush=True)
            return 0
        goal = ik.wrist_level(current,cal,limits)
        if key=='Trim':
            speed = min(speed,100)
        payload = [goal[1],*current[1:4]]
        print(f'仅调腕部 ID 2 · {current[1]} → {goal[1]}，偏差 {pitch:.2f}° → {ik.pitch_error(goal,cal):.2f}°（模型）',flush=True)
    else:
        path = ik.hold_path(current,key,distance,speed,cal,lambda:lease.poll(reader))
        if not path:
            return 0
        goal = path[-1]
        payload = [*path[0][1:4],*current[1:4],*(v for p in path[1:] for v in p[1:4])]
        print('连续行程',key,len(path),'段，按住直至边界',flush=True)
        print(key,'联动 ID 2/3/4 · 起点',*current[1:4],'目标',*goal[1:4],flush=True)
    if any(not lo<=x<=hi for x,(lo,hi) in zip(goal,limits)):
        raise ValueError('目标超出驱动限位')
    if not lease.poll(reader):
        return 0
    return client.joint_link.run(reader,lease,key,speed,payload)


def main():
    ros.rclpy.init(args=[])
    client = ros.ArmClient()
    client.joint_link = JointLink()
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
                    code = hold(client,int(speed),args)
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
