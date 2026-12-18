import sys
import time
from PySide6.QtWidgets import (
    QApplication, QProgressBar, QSizePolicy, QWidget, QLabel, QPushButton, QComboBox, QSpinBox,
    QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox, QPlainTextEdit,
    QTableWidget, QTableWidgetItem, QHeaderView, QMessageBox)
from PySide6.QtCore import Qt, QTimer, QEvent
from . import motion as m
from .arm_view import ArmView
from . import transport as net


def button(layout, text, fn):
    b = QPushButton(text)
    layout.addWidget(b)
    b.clicked.connect(lambda: fn())
    return b


def combo(layout, items):
    c = QComboBox()
    c.addItems(items.split())
    layout.addWidget(c)
    return c


def group(layout, title):
    box = QGroupBox(title)
    layout.addWidget(box)
    layout = QVBoxLayout(box)
    layout.setSpacing(6)
    return layout


class Console(QWidget):
    arm = chassis = video = pending = None
    velocity = ''

    def __init__(self):
        super().__init__()
        self.setWindowTitle('JetAuto Pro  ·  ROS 2 控制台')
        root = QVBoxLayout(self)
        root.setContentsMargins(16,12,16,10)
        root.setSpacing(10)
        top = QHBoxLayout()
        root.addLayout(top)
        top.addWidget(QLabel('<b style="font-size:21px">JET<span style="color:#42dbbf">AUTO</span>  Pro</b>　　 ROS 2 Humble   ·   192.168.1.122'), 1)
        self.status = QLabel('等待机械臂回读')
        self.status.setObjectName('status')
        top.addWidget(self.status)
        self.cam = button(top, '开启双路预览', self.camera)
        button(top, '底盘停车', self.stop).setObjectName('stop')
        body = QHBoxLayout()
        root.addLayout(body)
        body.setSpacing(12)
        self.controls = QWidget()
        body.addWidget(self.controls)
        self.controls.setMinimumWidth(236)
        self.controls.setMaximumWidth(280)
        panel = QVBoxLayout(self.controls)
        panel.setContentsMargins(0,0,0,0)
        left = group(panel, '机械臂控制')
        left.addWidget(QLabel('动作预设'))
        self.action = combo(left, '原厂准备位 夹取 左侧投放 中间投放 右侧投放 示教准备位 实机单步')
        self.speed = combo(left, '150 200 100 70 50')
        left.insertWidget(2, QLabel('速度  ·  脉冲 / 秒'))
        self.axis = combo(left, '1・夹爪开合 2・腕部俯仰 3・肘部俯仰 4・肩部俯仰 5・底座旋转 7・夹爪旋转')
        self.step = QSpinBox()
        self.step.setRange(-1000,1000)
        self.step.setValue(5)
        self.step.setSuffix(' 脉冲')
        left.addWidget(self.step)
        button(left, '读取实机姿态', lambda: self.request('state'))
        button(left, '连接并预览', lambda: self.request('preview')).setObjectName('primary')
        self.run = button(left, '请先连接并预览', lambda: self.request('execute'))
        self.run.setObjectName('execute')
        left = group(panel, '示教与视觉')
        left.addWidget(QLabel('示教点位'))
        self.point = combo(left, '准备位 张开 夹持 取物高 取物低 左高 左低 中高 中低 右高 右低')
        button(left, '采集实测点位', lambda: self.request('capture'))
        button(left, '智能视觉夹取…', self.grasp)
        center = QVBoxLayout()
        body.addLayout(center, 1)
        streams = QHBoxLayout()
        center.addLayout(streams, 7)
        scene = group(streams,'机械臂   /   3D')
        self.scene = scene.parentWidget()
        self.model = ArmView()
        scene.addWidget(self.model,1)
        self.source = QLabel('示意姿态 · 等待回读')
        scene.addWidget(self.source)
        scene.addWidget(QLabel('拖动旋转   滚轮缩放   双击复位'))
        feeds = QVBoxLayout()
        streams.addLayout(feeds)
        streams.setStretch(0,3)
        streams.setStretch(1,2)
        self.cameras = []
        self.views = []
        for i,name in enumerate(('深度相机','夹爪相机')):
            view = group(feeds, name)
            self.views.append(view.parentWidget())
            label = QLabel('视频未开启')
            label.setAlignment(Qt.AlignCenter)
            label.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Ignored)
            label.setMinimumHeight(42)
            label.setObjectName('video')
            view.addWidget(label,1)
            self.cameras.append(net.Camera(label))
            button(view,'放大画面',lambda i=i: self.zoom(i))
        table = group(center, '轨迹核对   ·   目标脉冲')
        center.setStretch(1,3)
        self.trajectory = table.parentWidget()
        self.actual = QLabel('等待六轴回读')
        self.empty = QLabel('选择动作并点击「连接并预览」，在此核对起点与每帧目标')
        self.empty.setAlignment(Qt.AlignCenter)
        table.addWidget(self.empty,1)
        self.actual.hide()
        self.rows = QTableWidget(0,7)
        self.rows.setHorizontalHeaderLabels(['时长 ms']+[f'ID {i}' for i in m.IDS])
        self.rows.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.rows.setEditTriggers(QTableWidget.NoEditTriggers)
        self.rows.setMinimumWidth(395)
        self.rows.setMinimumHeight(85)
        self.rows.setAlternatingRowColors(True)
        table.addWidget(self.rows)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        self.log.setMinimumHeight(50); self.log.setMaximumHeight(100)
        self.log.hide()
        self.last = QLabel('暂无运行记录')
        self.last.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        history = QHBoxLayout()
        center.addLayout(history)
        history.addWidget(self.last,1)
        self.toggle = button(history,'展开日志',self.toggle_log)
        center.addWidget(self.log)
        cancel = QHBoxLayout()
        center.addLayout(cancel)
        button(cancel, '取消后续帧', self.cancel)
        button(cancel, '停止智能夹取', lambda: self.service('stop'))
        right = QVBoxLayout()
        body.addLayout(right)
        feedback = group(right,'六轴反馈   ·   脉冲')
        self.gauges = []
        limits = {a['id']:a for a in m.read('calibration.json')}
        for sid,name in zip(m.IDS,'夹爪开合 腕部俯仰 肘部俯仰 肩部俯仰 底座旋转 夹爪旋转'.split()):
            row = QHBoxLayout()
            feedback.addLayout(row)
            row.addWidget(QLabel(f'{sid}   {name}'))
            gauge = QProgressBar()
            gauge.setRange(limits[sid]['min'],limits[sid]['max'])
            gauge.setTextVisible(False)
            gauge.setFixedHeight(6)
            gauge.setMinimumWidth(75)
            row.addWidget(gauge,1)
            value = QLabel('—')
            value.setObjectName('value')
            value.setFixedWidth(44)
            value.setAlignment(Qt.AlignRight)
            row.addWidget(value)
            self.gauges.append((gauge,value))
        feedback.addWidget(self.actual)
        self.actual.show()
        base = group(right, '底盘控制   ·   按住移动')
        base.parentWidget().setFixedWidth(288)
        self.link = button(base, '连接底盘', self.connect_base)
        self.telemetry = QLabel('编码器  ·  电池')
        self.telemetry.setWordWrap(True)
        base.addWidget(self.telemetry)
        base.addWidget(QLabel('平移速度   ·   m/s'))
        self.rate = combo(base, '0.05 0.10 0.15')
        self.pad = QWidget()
        base.addWidget(self.pad)
        grid = QGridLayout(self.pad)
        grid.setContentsMargins(0,0,0,0)
        for i,(name,v) in enumerate(zip('左旋 前进 右旋 左移 后退 右移'.split(),
                [(0,0,3),(1,0,0),(0,0,-3),(0,1,0),(-1,0,0),(0,-1,0)])):
            b = QPushButton(name)
            grid.addWidget(b,*[(0,0),(0,1),(0,2),(1,0),(2,1),(1,2)][i])
            b.pressed.connect(lambda v=v: self.drive(v))
            b.released.connect(self.stop)
        brake = QPushButton('停车')
        brake.setObjectName('stop')
        brake.clicked.connect(self.stop)
        grid.addWidget(brake,1,1)
        for i,sign in enumerate((1,-1)):
            b = QPushButton(f'{500*sign:+} 计数')
            grid.addWidget(b,2,i*2)
            b.clicked.connect(lambda _,s=sign: self.count(s))
        self.pad.setEnabled(False)
        root.addWidget(QLabel('限位不检测碰撞。原厂零位需核实，已下发帧无法撤回。请保持现场可断电，禁止同时运行其他控制程序。'))
        for c in (self.action,self.axis,self.speed):
            c.currentIndexChanged.connect(self.reset)
        self.step.valueChanged.connect(self.reset)
        self.reset()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)

    def zoom(self,index):
        other = self.views[1-index]
        other.setVisible(other.isHidden())
        self.scene.setVisible(not other.isHidden())
        self.trajectory.setVisible(not other.isHidden())
        if self.pending:
            self.run.setEnabled(not other.isHidden())
            self.run.setText('请先恢复双画面' if other.isHidden() else '执行一次')
        self.views[index].findChild(QPushButton).setText('恢复双画面' if other.isHidden() else '放大画面')

    def toggle_log(self):
        self.log.setVisible(self.log.isHidden())
        self.toggle.setText('展开日志' if self.log.isHidden() else '收起日志')

    def reset(self):
        if self.pending:
            self.status.setText('请重新预览')
        self.pending = None
        self.run.setText("请先连接并预览")
        self.run.setEnabled(False)
        self.rows.setRowCount(0)
        self.rows.hide()
        self.empty.show()
        for w in (self.axis,self.step):
            w.setEnabled(self.action.currentIndex()==6)

    def tick(self):
        if self.pending and time.monotonic()-self.stamp >= 60:
            self.reset()
            self.status.setText('预览已过期')
        if self.pending:
            self.status.setText(f'点击执行将直接下发   ·   {60-int(time.monotonic()-self.stamp)} s')
        if self.velocity:
            self.send(self.velocity)

    def line(self, s):
        if s.startswith(('LIVE ','READBACK ','BEFORE ','ACTUAL ','RECHECK ')):
            values = s.split()[1:]
            if len(values)==6 and all(x.isdecimal() for x in values):
                self.model.feedback(list(map(int,values)))
                self.source.setText('最近回读 '+time.strftime('%H:%M:%S')+' · 示意')
                for (bar,label),x in zip(self.gauges,values):
                    bar.setValue(max(bar.minimum(),min(int(x),bar.maximum())))
                    label.setText(x)
                self.actual.setText('最近回读   '+time.strftime('%H:%M:%S'))
        if not s.startswith(('PLAN ','LIVE ')):
            self.log.appendPlainText(s)
            if s.strip():
                self.last.setText(s.strip().splitlines()[-1][:100])
                self.last.setToolTip(s)

    def request(self, mode):
        idx = self.action.currentIndex()
        speed = int(self.speed.currentText())
        jog = (m.IDS[self.axis.currentIndex()],self.step.value()) if idx==6 else None
        try:
            cmd = 'state'
            if mode == 'preview' and not jog:
                cmd = m.preview(m.ACTIONS[idx],speed)
            if mode == 'execute':
                plan = self.pending
                if not plan or self.trajectory.isHidden():
                    return
                cmd = m.execute(plan,self.stamp)
        except Exception as e:
            self.reset()
            self.line(str(e))
            return
        self.reset()
        self.controls.setEnabled(False)
        self.status.setText('请求中  ·  '+mode)
        lines = []

        def receive(s):
            lines.append(s)
            self.line(s)

        def finish(code):
            self.arm = None
            self.controls.setEnabled(True)
            self.status.setText('请求结束，请核对日志')
            if code or any(s.startswith(('LOCK ','ERROR','REJECT')) for s in lines):
                self.status.setText('请求失败或被拒绝')
                return
            try:
                if mode == 'preview':
                    self.show_plan(m.plan(lines,jog))
                elif mode == 'capture':
                    pose = list(map(int,next(s for s in lines if s.startswith('READBACK ')).split()[1:]))
                    if self.confirm(f'保存为 {self.point.currentText()} 并覆盖同名点？\n{pose}'):
                        m.save(self.point.currentIndex(),pose)
                        self.line('示教点已保存')
            except Exception as e:
                self.reset()
                self.line(f'数据校验失败 {e!r}')

        self.arm = net.launch(self,f'env JETAUTO_SPEED={speed} python3 -u -m jetauto_arm.ros_client {cmd}',receive,finish)

    def show_plan(self, data):
        for i,view in enumerate(self.views):
            if view.isHidden():
                self.zoom(1-i)
                break
        rows = [['起点',*data['start']],*data['frames']]
        self.empty.hide()
        self.rows.show()
        self.rows.setRowCount(len(rows))
        for i,row in enumerate(rows):
            for j,value in enumerate(row):
                item = QTableWidgetItem('单步' if i and not j and 'jog' in data else str(value))
                item.setTextAlignment(Qt.AlignCenter)
                self.rows.setItem(i,j,item)
        self.pending = data
        self.stamp = time.monotonic()
        self.run.setText('执行一次')
        self.run.setEnabled(True)
        self.status.setText('预览有效 60 秒')

    def cancel(self):
        if self.arm:
            self.arm.closeWriteChannel()
            self.line('已关闭指令输入，等待远端确认取消')

    def confirm(self,msg):
        return QMessageBox.question(self,'现场确认',msg,QMessageBox.Yes|QMessageBox.No,QMessageBox.No)==QMessageBox.Yes

    def grasp(self):
        if self.confirm('确认已清场，可直接启动视觉夹取？'):
            self.service('grasp')

    def service(self,name):
        self.reset()
        if name=='grasp':
            self.controls.setEnabled(False)
        def finish(code):
            if name=='grasp':
                self.controls.setEnabled(True)
            self.line(f'{name} 服务退出码 {code}，请核对服务响应')
        net.launch(self,'ros2 service call /sort/'+name+' std_srvs/srv/Trigger {}',self.line,finish)

    def connect_base(self):
        self.link.setEnabled(False)
        def receive(s):
            if s=='READY':
                self.pad.setEnabled(True)
            elif s.startswith('STATE '):
                values = s.split()[1:]
                self.telemetry.setText(' '.join(values[:-1])+'  /  '+values[-1]+' mV')
            else:
                self.line(s)
        def finish(code):
            self.chassis = None
            self.velocity = ''
            self.pad.setEnabled(False)
            self.link.setEnabled(True)
            self.telemetry.setText('已断开')
        self.chassis = net.launch(self,'python3 -u -m jetauto_chassis_i2c.chassis_client teleop',receive,finish)

    def send(self,s):
        if self.chassis and self.pad.isEnabled():
            self.chassis.write((s+'\n').encode())

    def drive(self,v):
        self.velocity = ' '.join(f'{x*float(self.rate.currentText()):.3f}' for x in v)
        self.send(self.velocity)

    def count(self,sign):
        self.stop()
        if self.confirm(f'确认底盘移动 {sign*500} 计数？'):
            self.send(f'drive {sign*500}')

    def stop(self):
        self.velocity = ''
        self.send('stop')

    def changeEvent(self,event):
        if event.type()==QEvent.ActivationChange and not self.isActiveWindow() and hasattr(self,'pad'):
            self.stop()
        super().changeEvent(event)

    def camera(self):
        if self.video:
            self.video.kill()
            return
        def finish(code):
            for cam in self.cameras:
                cam.stop()
            self.video = None
            self.cam.setText('开启双路预览')
        self.cam.setText('关闭双路预览')
        try:
            self.video = net.tunnel(self,self.cameras,self.line,finish)
        except OSError as e:
            self.line(str(e))
            finish(-1)

    def closeEvent(self,event):
        self.stop()
        if self.arm or not self.controls.isEnabled():
            self.cancel()
            self.line('请等待请求结束后关闭')
            event.ignore()
            return
        if self.chassis:
            self.chassis.waitForBytesWritten(300)
        for p in self.findChildren(net.QProcess):
            p.closeWriteChannel()
            if not p.waitForFinished(400):
                p.kill()
                p.waitForFinished(500)
        event.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    app.setStyleSheet((m.ROOT/'console'/'dashboard.qss').read_text(encoding='utf-8-sig'))
    window = Console()
    window.resize(min(1440,app.primaryScreen().availableGeometry().width()-20),min(860,app.primaryScreen().availableGeometry().height()-48))
    window.show()
    sys.exit(app.exec())
