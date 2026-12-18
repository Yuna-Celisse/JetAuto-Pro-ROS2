from PySide6.QtCore import Qt, QProcess, QTimer
from PySide6.QtNetwork import QTcpSocket, QTcpServer, QHostAddress
from PySide6.QtGui import QPixmap

SSH = '-T -o BatchMode=yes -o ProxyCommand=none -o ProxyJump=none -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -o HostName=192.168.1.122 -o HostKeyAlias=192.168.1.120 -o StrictHostKeyChecking=yes'.split()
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
    p.start('ssh.exe', SSH + list(options) + ['jetson'] + ([ROS + command + "'"] if command else []))
    return p


class Camera(QTcpSocket):
    def __init__(self, label):
        super().__init__(label)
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
        while len(buf) >= 4:
            n = int.from_bytes(buf[:4], 'big')
            if not 0 < n <= 4000000:
                self.abort()
                return
            if len(buf) < n+4:
                return
            pix = QPixmap()
            if pix.loadFromData(bytes(buf[4:n+4]), 'JPEG'):
                self.label.setPixmap(pix.scaled(self.label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
            del buf[:n+4]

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

