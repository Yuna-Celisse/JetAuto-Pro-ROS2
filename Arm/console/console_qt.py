import sys
import time
from PySide6.QtWidgets import (
    QApplication, QProgressBar, QSizePolicy, QWidget, QLabel, QPushButton, QComboBox, QSpinBox, QDoubleSpinBox,
    QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox, QPlainTextEdit,
    QTableWidget, QTableWidgetItem, QHeaderView, QMessageBox, QInputDialog)
from PySide6.QtCore import Qt, QTimer, QEvent, QSettings
from . import cartesian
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
    base_key = None
    base_moves = {'W': (1,0,0), 'S': (-1,0,0), 'A': (0,1,0), 'D': (0,-1,0)}

    def __init__(self, *, monitor=True):
        super().__init__()
        self.setWindowTitle('JetAuto Pro  ·  ROS 2 控制台')
        root = QVBoxLayout(self)
        root.setContentsMargins(16,12,16,10)
        root.setSpacing(10)
        top = QHBoxLayout()
        root.addLayout(top)
        top.addWidget(QLabel('<b style="font-size:21px">JET<span style="color:#42dbbf">AUTO</span>  Pro</b>　　 ROS 2 Humble'), 1)
        self.settings = QSettings('JetAuto', 'Console')
        try:
            self.robot_ip = net.robot_ip(self.settings.value('robot/ip', net.DEFAULT_IP, type=str))
        except ValueError:
            self.robot_ip = net.DEFAULT_IP
        self.ip_button = button(top, '修改 IP · '+self.robot_ip, self.edit_ip)
        self.status = QLabel('等待机械臂回读')
        self.status.setObjectName('status')
        top.addWidget(self.status)
        self.emergency = button(top, '紧急停止', self.emergency_stop)
        self.emergency.setObjectName('stop')
        self.emergency.setToolTip('软件停止：底盘停车、取消后续帧、停止分拣。已下发帧无法撤回，不能代替硬件急停。')
        body = QHBoxLayout()
        root.addLayout(body)
        body.setSpacing(12)
        sidebar = QWidget()
        body.addWidget(sidebar)
        sidebar.setFixedWidth(250)
        panel = QVBoxLayout(sidebar)
        panel.setContentsMargins(0,0,0,0)
        arm_panel = group(panel, '运动控制')
        self.mode = combo(arm_panel, '机械臂・预设动作 机械臂・空间移动 机械臂・单关节移动 底盘控制')
        self.controls = QWidget()
        arm_panel.addWidget(self.controls)
        left = QVBoxLayout(self.controls)
        left.setContentsMargins(0,0,0,0)
        self.preset_label = QLabel('动作预设')
        left.addWidget(self.preset_label)
        self.action = combo(left, '原厂准备位 夹取 左侧投放 中间投放 右侧投放 示教准备位')
        self.speed = QSpinBox()
        self.speed.setRange(1,1000)
        self.speed.setValue(150)
        self.speed.setKeyboardTracking(False)
        left.addWidget(self.speed)
        left.insertWidget(2, QLabel('速度（脉冲/s）'))
        self.axis = combo(left, '1・夹爪开合 2・腕部俯仰 3・肘部俯仰 4・肩部俯仰 5・底座旋转 7・夹爪旋转')
        self.distance = QSpinBox()
        self.distance.setRange(2,10)
        self.distance.setValue(5)
        self.distance.setSuffix(' mm / 试算步长')
        self.distance.setToolTip('仅用于规划，一次按键可能移动多个步长，松键发送 STOP')
        left.addWidget(self.distance)
        self.keys = QLabel()
        self.keys.setWordWrap(True)
        left.addWidget(self.keys)
        self.holding = False
        self.ending = False
        self.held = None
        self.keys.setStyleSheet('color:#ffbd69')
        button(left, '读取实机姿态', lambda: self.request('state'))
        self.preview = button(left, '预览', self.preview_or_stop)
        self.preview.setObjectName('primary')
        self.run = button(left, '执行一次', lambda: self.request('execute'))
        self.run.setObjectName('execute')
        self.smart = button(arm_panel, '智能夹取', self.grasp)
        self.task_active = self.starting = self.stopping = self.stop_requested = False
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
            render = None
            if i == 1:
                from .gripper_preview import GripperPreview
                render = GripperPreview(lambda: self.latest if self.online() else None)
            self.cameras.append(net.Camera(label, render))
            button(view,'放大画面',lambda i=i: self.zoom(i))
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        self.log.setPlaceholderText('暂无运行记录')
        self.log.setMinimumHeight(70)
        self.log.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Expanding)
        self.history = group(panel, '运行日志')
        self.history.addWidget(self.log)
        panel.setStretch(1,1)
        right = QVBoxLayout()
        body.addLayout(right)
        feedback = group(right,'六轴反馈')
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
        self.actual = QLabel('等待六轴回读')
        try:
            self.angle_cal = cartesian.scales()
        except ValueError:
            self.angle_cal = None
        feedback.addWidget(self.actual)
        self.actual.show()
        table = group(right, '轨迹核对')
        table.parentWidget().setFixedWidth(288)
        right.setStretch(0,1)
        right.setStretch(1,1)
        self.empty = QLabel('选择动作并点击「预览」，在此核对起点与每帧目标')
        self.empty.setWordWrap(True)
        self.empty.setAlignment(Qt.AlignCenter)
        table.addWidget(self.empty,1)
        self.rows = QTableWidget(7,0)
        self.rows.setVerticalHeaderLabels(['时长 ms']+[f'ID {i}' for i in m.IDS])
        self.rows.verticalHeader().setMinimumSectionSize(22)
        self.rows.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.rows.horizontalHeader().setMinimumSectionSize(56)
        self.rows.horizontalHeader().setDefaultSectionSize(60)
        self.rows.setEditTriggers(QTableWidget.NoEditTriggers)
        self.rows.setMinimumWidth(0)
        self.rows.setMinimumHeight(85)
        self.rows.setAlternatingRowColors(True)
        table.addWidget(self.rows)
        self.base_page = QWidget()
        arm_panel.addWidget(self.base_page)
        base = QVBoxLayout(self.base_page)
        base.setContentsMargins(0,0,0,0)
        self.link = button(base, '连接底盘', self.connect_base)
        self.telemetry = QLabel('编码器  ·  电池')
        self.telemetry.setWordWrap(True)
        base.addWidget(self.telemetry)
        base.addWidget(QLabel('W/S 前后 · A/D 左右平移\n松键或 Esc 停车\n平移速度   ·   m/s'))
        self.rate = QDoubleSpinBox()
        self.rate.setDecimals(2)
        self.rate.setRange(0.01, 0.50)
        self.rate.setSingleStep(0.01)
        self.rate.setValue(0.05)
        self.rate.setToolTip('输入 0.01–0.50 m/s，按回车后可用 WASD')
        self.rate.editingFinished.connect(self.setFocus)
        base.addWidget(self.rate)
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
        for c in (self.action,self.axis):
            c.currentIndexChanged.connect(self.reset)
        self.animation = QTimer(self)
        self.animation.timeout.connect(self.render_frame)
        self.latest = None
        self.last_stream_pose = 0
        self.distance.valueChanged.connect(self.reset)
        self.distance.editingFinished.connect(self.setFocus)
        self.speed.valueChanged.connect(self.reset)
        self.speed.editingFinished.connect(self.setFocus)
        self.axis.activated.connect(lambda _: self.setFocus())
        self.mode.currentIndexChanged.connect(self.switch_mode)
        self.closing = False
        self.switch_mode()
        QApplication.instance().installEventFilter(self)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.camera_retry = QTimer(self)
        self.camera_retry.setSingleShot(True)
        self.camera_retry.timeout.connect(self.camera)
        self.monitor = monitor
        self.start_connections()
        self.timer.start(100)

    def start_connections(self):
        monitor = self.monitor
        if monitor:
            self.camera_retry.start(0)
        self.session = net.ArmSession(self,self.session_changed) if monitor else None
        self.stream = net.PoseStream(self, self.stream_pose, self.connection_status, self.task_status) if monitor else None

    def edit_ip(self):
        if self.arm or self.velocity or self.task_active or self.starting or self.stopping or not self.controls.isEnabled():
            QMessageBox.information(self, '修改 IP', '请先停车，等待机械臂和分拣任务结束。')
            return
        value, ok = QInputDialog.getText(self, '修改小车 IP',
            '输入小车当前的 IPv4 地址。确认后保存并重新连接。', text=self.robot_ip)
        if not ok:
            return
        try:
            address = net.robot_ip(value)
        except ValueError:
            QMessageBox.warning(self, '地址无效', '请输入有效的小车 IPv4 地址，例如 '+net.DEFAULT_IP)
            return
        if self.task_active or self.closing:
            return
        self.settings.setValue('robot/ip', address)
        self.settings.sync()
        if self.settings.status()!=QSettings.NoError:
            QMessageBox.warning(self, '保存失败', '无法保存地址，已保留当前连接。')
            return
        reconnect_base = self.chassis is not None
        self.stop()
        self.close_connections()
        self.robot_ip = address
        self.ip_button.setText('修改 IP · '+address)
        self.last_stream_pose = 0
        self.latest = None
        self.closing = False
        self.reset()
        self.actual.setText('等待新回读')
        self.connection_status('正在重新连接…')
        self.status.setText('正在连接 '+address)
        self.start_connections()
        self.refresh_actions()
        if reconnect_base:
            self.connect_base()
        self.setFocus()

    def switch_mode(self):
        self.stop()
        self.disarm()
        mode = self.mode.currentIndex()
        self.base_page.setVisible(mode==3)
        self.controls.setVisible(mode!=3)
        self.smart.setVisible(mode!=3 or self.task_active)
        for widget in (self.action,self.preset_label):
            widget.setVisible(mode==0)
        self.axis.setVisible(mode==2)
        self.distance.setVisible(mode==1)
        self.keys.setVisible(mode in (1,2))
        self.run.setVisible(mode==0)
        self.preview.setVisible(mode==0)
        self.empty.setText('实机键控 · 请查看六轴反馈' if mode in (1,2) else
                           '切换至机械臂模式查看轨迹' if mode==3 else
                           '点击「预览」核对起点与每帧目标')
        self.keys.setText('W/S 伸缩　↑/↓ 升降（按住至边界）\nA/D 5号底座逆时针/顺时针（俯视）\n松键后超 ±5° 自动调腕　H 调平\n仅动 2 号腕，夹爪会摆动　Esc 停止'
                          if mode==1 else '数字键选 ID · 松键停止\n按住 A 减少 / D 增加脉冲')
        self.reset()
        self.setFocus()

    def disarm(self, normal_release=False):
        if not normal_release:
            self.trim_allowed = False
        if self.held and self.holding and not self.ending:
            self.ending = True
            if self.session and self.session.ready:
                self.session.process.write(b'STOP\n')
        self.held = None

    def eventFilter(self, obj, event):
        kind = event.type()
        if self.base_key and kind in (QEvent.ApplicationDeactivate, QEvent.WindowDeactivate,
                                      QEvent.MouseButtonPress):
            self.stop()
        if self.holding and kind in (QEvent.ApplicationDeactivate,QEvent.WindowDeactivate,
                                  QEvent.MouseButtonPress):
            self.disarm()
        if kind not in (QEvent.KeyPress,QEvent.KeyRelease) or self.closing:
            return False
        key = {Qt.Key_Up:'Up',Qt.Key_Down:'Down',Qt.Key_W:'W',Qt.Key_A:'A',
               Qt.Key_S:'S',Qt.Key_D:'D',Qt.Key_H:'H'}.get(event.key(),event.text())
        if kind==QEvent.KeyRelease:
            if key==self.base_key:
                if not event.isAutoRepeat():
                    self.stop()
                return True
            if key and key==self.held and not event.isAutoRepeat():
                self.disarm(normal_release=True)
                return True
            return False
        mode = self.mode.currentIndex()
        if mode not in (1,2,3) or not self.isActiveWindow():
            return False
        if event.key()==Qt.Key_Escape:
            if mode==3:
                self.stop()
                return True
            self.disarm()
            return True
        if QApplication.activeModalWidget() or QApplication.activePopupWidget():
            return False
        if event.modifiers()!=Qt.NoModifier or isinstance(self.focusWidget(),(QSpinBox,QDoubleSpinBox,QComboBox,QPlainTextEdit,QTableWidget)):
            return False
        if mode==3:
            if key not in self.base_moves:
                return False
            if (not event.isAutoRepeat() and self.chassis and self.pad.isEnabled()
                    and not self.task_active and (self.base_key or not self.velocity)):
                self.base_key = key
                self.drive(self.base_moves[key])
            return True
        if mode==2 and key in ('1','2','3','4','5','7'):
            if self.controls.isEnabled():
                self.axis.setCurrentIndex(m.IDS.index(int(key)))
            return True
        if key not in (cartesian.DIRECTIONS if mode==1 else ('A','D')):
            return False
        if not event.isAutoRepeat():
            self.begin_hold(key)
        return True

    def begin_hold(self,key):
        # A change of direction replaces the current velocity intent. Never
        # retain a queue of key events or a target from the previous direction.
        if self.holding and (key=='H' or self.held=='H'):
            if key!=self.held:
                self.disarm()
            return
        if self.task_active or self.starting or self.stopping or self.scene.isHidden():
            return
        if self.held == key or (not self.holding and (self.arm or not self.controls.isEnabled())):
            return
        if not self.session or not self.online():
            self.status.setText('请等待实时连接')
            return
        if self.holding and self.mode.currentIndex()==1 and not self.ending:
            # Stop the old group before planning from the new measured pose.
            self.disarm()
        self.held = key
        speed = self.speed.value()
        if key=='Trim':
            self.line('停稳后检查水平偏差 · Esc 取消')
        else:
            self.line(f"按键 {key} · {self.mode.currentText()} · {speed} 脉冲/s")
        if self.holding:
            if not self.ending:
                self.session.process.write(f'KEY {key}\n'.encode())
            self.status.setText('实机键控 · '+key)
            return
        self.holding = True
        self.ending = False
        self.trim_allowed = self.mode.currentIndex()==1 and key in ('W','S','A','D','Up','Down')
        self.request('hold')

    def still_held(self):
        if (not self.held or not self.isActiveWindow() or not self.online() or self.closing
                or QApplication.activeModalWidget() or QApplication.activePopupWidget()):
            return False
        if self.held=='Trim':
            return True
        if sys.platform == 'win32':
            from ctypes import windll
            vk = {'Up':0x26,'Down':0x28}.get(self.held,ord(self.held[0]))
            return bool(windll.user32.GetAsyncKeyState(vk) & 0x8000)
        return True

    def connection_status(self, text):
        self.disarm()
        self.last_stream_pose = 0
        self.refresh_actions()
        self.actual.setText('离线 · 等待新回读')
        if self.animation.isActive():
            return
        self.source.setText(text)
        self.source.setToolTip(self.stream.error if self.stream else '')
        self.source.setStyleSheet("color:#ffc166")

    def stream_pose(self, pose):
        self.last_stream_pose = time.monotonic()
        self.update_pose(pose)
        self.refresh_actions()

    def update_pose(self, pose):
        if len(pose)!=6 or not all(0 <= x <= 1000 for x in pose):
            return
        self.latest = pose
        self.feedback_time = time.strftime('%H:%M:%S')
        if not self.animation.isActive():
            self.display_actual()
        for (bar,label),x in zip(self.gauges,pose):
            bar.setValue(max(bar.minimum(),min(x,bar.maximum())))
            label.setText(str(x))
        pitch = ('水平偏差 %.2f°' % cartesian.pitch_error(pose,self.angle_cal)
                 if self.angle_cal else '角度标定不完整')
        self.actual.setText(self.feedback_time+'  ·  '+pitch)

    def session_changed(self, text):
        if not self.session.ready:
            self.disarm()
        self.line(text)
        self.status.setText(text[:32])
        self.refresh_actions()

    def online(self):
        return bool(self.last_stream_pose and time.monotonic()-self.last_stream_pose < 2.5
                    and (self.session is None or self.session.ready))

    def display_actual(self):
        if self.latest is None:
            return
        live = self.online()
        self.source.setStyleSheet('color:#53e4c0' if live else 'color:#ffc166')
        self.source.setText(('实时回读 · ' if live else '离线 · 最后回读 ')+self.feedback_time)
        self.source.setToolTip('六轴实测脉冲，未标定角度仅供参考')
        self.model.feedback(self.latest)

    def refresh_actions(self):
        ready = bool(self.pending and not self.scene.isHidden()
                     and time.monotonic()-self.stamp < 60)
        self.run.setEnabled(ready and self.online() and not self.animation.isActive())
        reason = ('等待实时连接' if not self.online() else
                  '请先预览' if not self.pending else
                  '请先恢复双画面' if self.scene.isHidden() else
                  '动画播放中' if self.animation.isActive() else '直接下发一次动作')
        self.run.setToolTip(reason)

    def preview_or_stop(self):
        if self.animation.isActive():
            self.stop_animation()
        else:
            self.request('preview')

    def start_animation(self):
        if self.pending and not self.scene.isHidden():
            self.model.anim.stop()
            self.animation_start = time.monotonic()
            self.animation.start(16)
            self.preview.setText('停止预览')
            self.source.setStyleSheet('color:#ffc166')
            self.source.setToolTip('本地模拟，不下发指令。右侧保持实测反馈。')
            self.refresh_actions()
            self.render_frame()

    def render_frame(self):
        elapsed = (time.monotonic()-self.animation_start)*1000
        start = self.pending['start']
        frames = self.pending['frames']
        for i, (ms,*goal) in enumerate(frames,1):
            if 'jog' in self.pending:
                ms = max(200,1000*abs(self.pending['jog'][1])/self.speed.value())
            if elapsed < ms:
                self.model.pose = [a+(b-a)*elapsed/ms for a,b in zip(start,goal)]
                self.model.update()
                if self.rows.currentColumn()!=i:
                    self.rows.selectColumn(i)
                    self.rows.scrollToItem(self.rows.item(0,i))
                self.source.setText(f'模拟动画 · 第 {i}/{len(frames)} 帧')
                return
            elapsed -= ms
            start = goal
        self.stop_animation()

    def stop_animation(self):
        if self.animation.isActive():
            self.animation.stop()
            self.preview.setText('预览')
            self.rows.clearSelection()
            self.rows.setCurrentCell(-1,-1)
            self.display_actual()
            self.refresh_actions()

    def zoom(self,index):
        self.stop_animation()
        other = self.views[1-index]
        other.setVisible(other.isHidden())
        self.scene.setVisible(not other.isHidden())
        self.refresh_actions()
        self.views[index].findChild(QPushButton).setText('恢复双画面' if other.isHidden() else '放大画面')

    def reset(self):
        if self.pending:
            self.status.setText('请重新预览')
        self.pending = None
        self.stop_animation()
        self.run.setEnabled(False)
        self.rows.setColumnCount(0)
        self.rows.hide()
        self.empty.show()

    def tick(self):
        if self.last_stream_pose and time.monotonic()-self.last_stream_pose >= 2.5:
            self.connection_status('回读超时 · 保留上次姿态')
            self.actual.setText('数据已过期 · 等待新回读')
        if self.pending and time.monotonic()-self.stamp >= 60:
            self.reset()
            self.status.setText('预览已过期')
        if self.pending:
            hint = ('未连接 · 禁止执行' if not self.online() else
                    '动画模拟中' if self.animation.isActive() else '预览有效')
            self.status.setText(f'{hint}   ·   {60-int(time.monotonic()-self.stamp)} s')
        if self.velocity:
            self.send(self.velocity)

    def line(self, s):
        if s.startswith(('LIVE ','READBACK ','BEFORE ','ACTUAL ','RECHECK ')):
            values = s.split()[1:]
            if len(values)==6 and all(x.isdecimal() for x in values):
                # Only use command feedback as a fallback. A second SSH
                # channel can deliver an older sample after a newer one.
                if s.startswith('READBACK ') or not self.stream or time.monotonic()-self.last_stream_pose > 1.5:
                    self.update_pose(list(map(int,values)))
        if not s.startswith(('PLAN ','LIVE ')):
            self.log.appendPlainText(s)

    def request(self, mode):
        if self.arm or (self.session and not self.session.ready):
            self.status.setText('控制通道忙或尚未就绪')
            return
        idx = self.action.currentIndex()
        speed = self.speed.value()
        if mode in ("preview","execute") and self.mode.currentIndex()!=0:
            return
        try:
            cmd = 'hold' if mode=='hold' else 'state'
            if mode=='hold':
                sid = m.IDS[self.axis.currentIndex()] if self.mode.currentIndex()==2 else 0
                cmd = f'hold {self.held} {sid} {self.distance.value()}'
            if mode == 'preview':
                cmd = m.preview(m.ACTIONS[idx],speed)
            if mode == 'execute':
                plan = self.pending
                self.refresh_actions()
                if not plan or not self.run.isEnabled():
                    return
                cmd = m.execute(plan,self.stamp)
        except Exception as e:
            self.reset()
            self.line(str(e))
            return
        self.reset()
        self.mode.setEnabled(False)
        self.smart.setEnabled(False)
        self.controls.setEnabled(False)
        self.status.setText('实机键控 · '+self.held if mode=='hold' else '请求中  ·  '+mode)
        lines = []
        started = time.monotonic()

        def receive(s):
            if mode=='hold':
                if s.startswith('KEY_CHANNEL '):
                    self.line('键控 · Jetson 本地循环')
                    return
                if s=='MOTION_DONE':
                    lines.append(s)
                    return
                if s.startswith('@PING '):
                    if not self.ending and self.still_held():
                        self.session.process.write(('PONG '+s.split()[1]+'\n').encode())
                    elif not self.ending:
                        self.disarm(normal_release=self.isActiveWindow() and self.online()
                                    and not QApplication.activeModalWidget() and not QApplication.activePopupWidget())
                    return
            lines.append(s)
            if s.startswith('FRAME '):
                self.line(f'收到帧反馈 +{(time.monotonic()-started)*1000:.0f} ms')
            if not s.startswith(('LIMIT ','UART ','ID ','GRIPPER_CONTACT ','TOLERANCE ')):
                self.line(s)

        def finish(code):
            # A new press can fall between STOP and its acknowledgement.
            restart = self.held if (mode=='hold' and not code and self.ending
                                    and self.still_held()) else None
            trim = (mode=='hold' and self.trim_allowed and 'MOTION_DONE' in lines
                    and self.online() and self.isActiveWindow() and not self.closing
                    and not QApplication.activeModalWidget() and not QApplication.activePopupWidget())
            self.holding = self.ending = False
            self.disarm()
            self.arm = None
            self.sync_task()
            elapsed = (time.monotonic()-started)*1000
            self.line(f'{mode} 往返总耗时 {elapsed:.0f} ms')
            self.status.setText(f'请求结束 · {elapsed:.0f} ms')
            if code or any(s.startswith(('LOCK ','ERROR','REJECT')) for s in lines):
                self.disarm()
                reason = next((s[7:] for s in reversed(lines) if s.startswith('REJECT ')), '')
                self.status.setText(reason[:32] or '请求失败或被拒绝')
                errors = next((s for s in reversed(lines) if s.startswith('ERROR_BY_ID ')),None)
                if errors and any(s.startswith('STOP_AXES') for s in lines):
                    diffs = errors.split()[1:]
                    for sid,delta in zip(m.IDS,diffs):
                        if any(f'{sid}:endpoint' in s for s in lines):
                            msg = f'ID {sid} 终点偏差 {delta} 脉冲，已停止'
                            self.status.setText(msg)
                            self.line(msg)
                return
            if restart:
                self.begin_hold(restart)
                return
            if lines and lines[-1].startswith(('补偿达标','停止后偏差')):
                self.status.setText(lines[-1])
            if trim:
                self.begin_hold('Trim')
                return
            try:
                if mode == 'preview':
                    self.show_plan(m.plan(lines))
            except Exception as e:
                self.reset()
                self.line(f'数据校验失败 {e!r}')

        if self.session:
            self.arm = self.session
            self.session.request(speed,cmd,receive,finish)
            return
        self.arm = net.launch(self,f'env JETAUTO_SPEED={speed} python3 -u -m jetauto_arm.ros_client {cmd}',receive,finish)

    def show_plan(self, data, animate=True):
        for i,view in enumerate(self.views):
            if view.isHidden():
                self.zoom(1-i)
                break
        rows = [['—',*data['start']],*data['frames']]
        self.empty.hide()
        self.rows.show()
        self.rows.setColumnCount(len(rows))
        self.rows.setHorizontalHeaderLabels(['起点']+[f'帧 {i}' for i in range(1,len(rows))])
        self.rows.horizontalHeader().setSectionResizeMode(
            QHeaderView.Stretch if len(rows)<=2 else QHeaderView.Interactive)
        for i,row in enumerate(rows):
            for j,value in enumerate(row):
                item = QTableWidgetItem('单步' if i and not j and 'jog' in data else str(value))
                item.setTextAlignment(Qt.AlignCenter)
                self.rows.setItem(j,i,item)
        self.pending = data
        self.stamp = time.monotonic()
        if animate:
            self.start_animation()
        self.refresh_actions()
        self.status.setText('预览有效 60 秒')

    def cancel(self):
        self.disarm()
        if self.arm:
            self.arm.closeWriteChannel()
            self.line('已关闭指令输入，等待远端确认取消')

    def confirm(self,msg):
        return QMessageBox.question(self,'现场确认',msg,QMessageBox.Yes|QMessageBox.No,QMessageBox.No)==QMessageBox.Yes

    def emergency_stop(self):
        self.disarm()
        self.stop()
        self.cancel()
        self.reset()
        self.status.setText('已请求软件停止 · 请核实实机')
        self.line('请求底盘停车、取消后续帧及停止分拣。已发帧无法撤回。')
        self.service('stop')

    def sync_task(self):
        busy = self.starting or self.task_active or self.stopping
        self.mode.setEnabled(not busy and self.arm is None)
        self.base_page.setEnabled(not busy)
        self.smart.setVisible(busy or self.mode.currentIndex()!=3)
        if busy:
            self.disarm()
            if self.velocity:
                self.stop()
        self.controls.setEnabled(not busy and self.arm is None)
        self.smart.setText('正在停止…' if self.stopping else
                           '停止智能夹取' if busy else '智能夹取')
        self.smart.setEnabled(not self.stopping and (busy or self.arm is None))

    def task_status(self, active, state='', message=''):
        detail = (state, message)
        if detail != getattr(self, '_last_task_detail', None):
            self._last_task_detail = detail
            if state == 'FAULT':
                self.line('夹取中止 · '+message)
                reason = ('动作响应超时，请核对姿态' if 'timeout' in message
                          else message.removeprefix('grasp exception: ')[:36])
                self.status.setText('夹取中止 · '+reason)
            elif active:
                self.status.setText('夹取进行中 · '+state)
            elif state == 'DONE':
                self.status.setText('任务完成')
                self.line(message)
        if active != self.task_active:
            self.task_active = active
            if active:
                self.reset()
            self.sync_task()

    def grasp(self):
        if self.starting or self.task_active:
            self.service('stop')
        elif self.confirm('确认已清场，可直接启动视觉夹取？'):
            self.service('grasp')

    def service(self,name):
        self.reset()
        if name == 'grasp':
            self.starting = True
            self.stop_requested = False
        else:
            self.stop_requested = True
            if self.stopping:
                return
            self.stopping = True
        overlap = self.starting and name == "stop"
        self.sync_task()
        replies = []
        def receive(line):
            replies.append(line)
            self.line(line)

        def finish(code):
            ok = code == 0 and any('success=True' in line for line in replies)
            if name == 'grasp':
                self.starting = False
                if ok:
                    self.task_active = True
                if self.stop_requested and not self.stopping:
                    self.service('stop')
            else:
                self.stopping = False
                if overlap and not self.starting:
                    # The first stop could have reached ROS before the start.
                    self.service('stop')
                    return
                if ok:
                    self.task_active = False
            self.sync_task()
            self.line(f'{name} 服务已响应' if ok else f'{name} 未确认成功，请核实现场')

        net.launch(self,'timeout 15s ros2 service call /sort/'+name+' std_srvs/srv/Trigger {}',receive,finish)

    def connect_base(self):
        # Keep focus out of the speed editor when disabling the button.
        if self.focusWidget() is self.link:
            self.setFocus()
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
            self.base_key = None
            self.velocity = ''
            self.pad.setEnabled(False)
            self.link.setEnabled(True)
            self.telemetry.setText('已断开')
        self.chassis = net.launch(self,'python3 -u -m jetauto_chassis_i2c.chassis_client teleop',receive,finish)

    def send(self,s):
        if self.chassis and (s=="stop" or self.pad.isEnabled()):
            self.chassis.write((s+'\n').encode())

    def drive(self,v):
        speed = self.rate.value()
        x, y, yaw = v
        angular = max(-0.75, min(0.75, yaw * speed))
        self.velocity = f'{x*speed:.3f} {y*speed:.3f} {angular:.3f}'
        self.send(self.velocity)

    def count(self,sign):
        self.stop()
        if self.confirm(f'确认底盘移动 {sign*500} 计数？'):
            self.send(f'drive {sign*500}')

    def stop(self):
        self.base_key = None
        self.velocity = ''
        self.send('stop')

    def changeEvent(self,event):
        if event.type()==QEvent.ActivationChange and not self.isActiveWindow() and hasattr(self,'pad'):
            self.disarm()
            self.stop()
        super().changeEvent(event)

    def camera(self):
        if self.video or self.closing:
            return
        def finish(code):
            for cam in self.cameras:
                cam.stop()
            self.video = None
            if not self.closing:
                for cam in self.cameras:
                    cam.label.setText('视频断开 · 正在重连')
                self.camera_retry.start(3000)
        for cam in self.cameras:
            cam.label.setText('正在连接视频…')
        try:
            self.video = net.tunnel(self,self.cameras,self.line,finish)
        except OSError as e:
            self.line(str(e))
            finish(-1)

    def closeEvent(self,event):
        self.disarm()
        self.stop()
        if self.arm or not self.controls.isEnabled():
            self.cancel()
            self.line('请等待请求结束后关闭')
            event.ignore()
            return
        QApplication.instance().removeEventFilter(self)
        self.close_connections()
        event.accept()

    def close_connections(self):
        self.closing = True
        self.camera_retry.stop()
        if self.session:
            self.session.close()
        if self.stream:
            self.stream.close()
        if self.chassis:
            self.chassis.waitForBytesWritten(300)
        for p in self.findChildren(net.QProcess):
            p.closeWriteChannel()
            if not p.waitForFinished(400):
                p.kill()
                p.waitForFinished(500)


def main():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    app.setStyleSheet((m.ROOT/'console'/'dashboard.qss').read_text(encoding='utf-8-sig'))
    window = Console()
    window.resize(min(1440,app.primaryScreen().availableGeometry().width()-20),min(860,app.primaryScreen().availableGeometry().height()-48))
    window.show()
    sys.exit(app.exec())
