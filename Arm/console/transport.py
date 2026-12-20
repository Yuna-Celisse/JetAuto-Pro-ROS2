from PySide6.QtCore import Qt, QProcess, QTimer
from PySide6.QtNetwork import QTcpSocket, QTcpServer, QHostAddress
from PySide6.QtGui import QPixmap

from ipaddress import IPv4Address

DEFAULT_IP = '192.168.1.122'
# Keep the robot's trusted known_hosts identity across DHCP changes.
SSH = '-T -o BatchMode=yes -o ProxyCommand=none -o ProxyJump=none -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -o HostKeyAlias=192.168.1.120 -o StrictHostKeyChecking=yes'.split()


def robot_ip(value):
    address = IPv4Address(value.strip())
    if address.is_unspecified or address.is_multicast or address.is_reserved or address.is_loopback:
        raise ValueError('Invalid robot address')
    return str(address)


ROS = "docker exec -i jetauto bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && exec "


def launch(parent, command, output, done, options=()):
    p = QProcess(parent)
    p.setProcessChannelMode(QProcess.MergedChannels)

    def drain():
        while p.canReadLine():
            output(bytes(p.readLine()).decode(errors='replace').strip())

    def finish(code):
        drain()
        tail = bytes(p.readAll()).decode(errors='replace')
        if tail:
            output(tail)
        done(code)
        p.deleteLater()

    def error(kind):
        if kind == QProcess.FailedToStart:
            output(p.errorString())
            finish(-1)

    p.readyReadStandardOutput.connect(drain)
    p.finished.connect(finish)
    p.errorOccurred.connect(error)
    target = ['-o', 'HostName=' + robot_ip(parent.robot_ip)]
    p.start('ssh.exe', SSH + target + list(options) + ['jetson'] + ([ROS + command + "'"] if command else []))
    return p


class Camera(QTcpSocket):
    def __init__(self, label, render=None):
        super().__init__(label)
        self.render = render
        self.label = label
        self.readyRead.connect(self.receive)
        self.disconnected.connect(lambda: label.setText('等待视频'))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.connect_local)

    def connect_local(self):
        if self.state() == QTcpSocket.SocketState.UnconnectedState:
            self.buffer = bytearray()
            self.connectToHost('127.0.0.1', self.port)

    def receive(self):
        buf = self.buffer
        buf.extend(bytes(self.readAll()))
        jpeg = None
        while len(buf) >= 4:
            n = int.from_bytes(buf[:4], 'big')
            if not 0 < n <= 4000000:
                self.abort()
                return
            if len(buf) < n+4:
                break
            jpeg = bytes(buf[4:n+4])
            del buf[:n+4]
        # Only process the newest complete frame after a network burst.
        if jpeg is None:
            return
        if self.render:
            pix = self.render(jpeg)
        else:
            pix = QPixmap()
            pix.loadFromData(jpeg, 'JPEG')
        if not pix.isNull():
            self.label.setPixmap(pix.scaled(self.label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def stop(self):
        self.timer.stop()
        self.abort()
        self.label.setText('预览已关闭')


def tunnel(parent, cameras, output, done):
    opts = ['-N', '-o', 'ExitOnForwardFailure=yes']
    probes = []
    for i, cam in enumerate(cameras):
        probe = QTcpServer()
        probes.append(probe)
        if not probe.listen(QHostAddress.LocalHost):
            raise OSError(probe.errorString())
        cam.port = probe.serverPort()
        opts.extend(['-L', f'127.0.0.1:{cam.port}:127.0.0.1:{8775+i}'])
    for probe in probes:
        probe.close()
    for cam in cameras:
        cam.timer.start(1000)
    return launch(parent, '', output, done, opts)


class PoseStream:
    """One long-lived read-only session, independent of movement requests."""
    def __init__(self, parent, receive, status, task=None):
        import base64
        from pathlib import Path
        code = base64.b64encode(Path(__file__).with_name('pose_listener.py').read_bytes()).decode()
        self.command = f'python3 -u -c "$(echo {code} | base64 -d)"'
        self.parent = parent
        self.receive = receive
        self.status = status
        self.task = task
        self.process = None
        self.retry = QTimer(parent)
        self.retry.setSingleShot(True)
        self.retry.timeout.connect(self.connect)
        self.watch = QTimer(parent)
        self.watch.setSingleShot(True)
        self.watch.timeout.connect(self.timeout)
        self.closed = False
        self.error = ''
        self.retry.start(0)

    def connect(self):
        if self.closed or self.process:
            return
        self.status('正在连接姿态流…')
        self.watch.start(18000)
        self.process = launch(self.parent, self.command, self.line, self.done)

    def line(self, line):
        if self.closed:
            return
        fields = line.split()
        if len(fields)==7 and fields[0]=='POSE' and all(
                x.isdecimal() and len(x)<=4 and int(x)<=1000 for x in fields[1:]):
            self.watch.start(5500)
            self.error = ''
            self.receive(list(map(int,fields[1:])))
        elif self.task and line in ("TASK 0","TASK 1"):
            self.task(line == "TASK 1")
        elif self.task and len(fields)>=3 and fields[0]=='TASK' and fields[1] in ('0','1'):
            self.task(fields[1]=='1',fields[2],' '.join(fields[3:]))
        elif line:
            self.error = line[-180:]

    def timeout(self):
        if self.process:
            self.process.kill()

    def done(self, code):
        self.process = None
        self.watch.stop()
        if not self.closed:
            self.status('姿态流中断 · 自动重连中')
            self.retry.start(3000)

    def close(self):
        self.closed = True
        self.watch.stop()
        self.retry.stop()
        if self.process:
            self.process.closeWriteChannel()


class ArmSession:
    """Single-flight request channel, separate from the read-only pose stream."""
    def __init__(self, parent, changed):
        import base64
        from pathlib import Path
        import io, zipfile
        root = Path(__file__).resolve().parent.parent
        bundle = io.BytesIO()
        with zipfile.ZipFile(bundle, 'w', zipfile.ZIP_DEFLATED) as z:
            for name in ('console/__init__.py','console/arm_session.py','console/motion.py',
                         'console/cartesian.py','console/key_lease.py','calibration.json','factory-map.json'):
                z.write(root/name,name)
        # Ship the same kinematics and calibration used by the Qt renderer.
        script = """import tempfile,zipfile,base64,io,sys
with tempfile.TemporaryDirectory() as d:
    zipfile.ZipFile(io.BytesIO(base64.b64decode(sys.argv[1]))).extractall(d)
    sys.path.insert(0,d)
    from console.arm_session import main
    main()
"""
        code = base64.b64encode(script.encode()).decode()
        data = base64.b64encode(bundle.getvalue()).decode()
        self.command = f'python3 -u -c "$(echo {code} | base64 -d)" {data}'
        self.parent = parent
        self.changed = changed
        self.closed = self.ready = False
        self.process = self.active = None
        self.retry = QTimer(parent)
        self.retry.setSingleShot(True)
        self.retry.timeout.connect(self.connect)
        self.retry.start(0)

    def connect(self):
        if not self.closed:
            self.process = launch(self.parent,self.command,self.line,self.done)

    def request(self, speed, cmd, receive, finish):
        if not self.ready or self.active:
            raise RuntimeError('机械臂通道未就绪')
        self.active = receive,finish
        payload = f'{speed} {cmd}\n'.encode()
        if self.process.write(payload) != len(payload):
            self.process.kill()

    def line(self, line):
        if line == '@READY':
            self.ready = True
            self.changed('机械臂控制通道已就绪')
        elif self.active:
            receive,finish = self.active
            if line in ('@DONE 0','@DONE 1'):
                self.active = None
                finish(int(line[-1]))
            else:
                receive(line)
        elif line:
            self.changed(line)

    def done(self, code):
        self.process = None
        self.ready = False
        if self.active:
            _,finish = self.active
            self.active = None
            finish(-1)
        if not self.closed:
            self.changed('控制通道断开，正在重连，不重发动作')
            self.retry.start(3000)

    def closeWriteChannel(self):
        self.ready = False
        if self.process:
            self.process.closeWriteChannel()

    def close(self):
        self.closed = True
        self.retry.stop()
        self.closeWriteChannel()
