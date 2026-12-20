import time
from console import motion as m
from console import console_qt as ui

app = ui.QApplication([])
w = ui.Console(monitor=False)
w.setAttribute(ui.Qt.WA_DontShowOnScreen)
w.show()
app.processEvents()
assert w.model.isValid()
import cv2
import numpy as np
assert w.cameras[0].render is None
preview = w.cameras[1].render
blank = np.zeros((240,320,3), np.uint8)
assert preview.overlay(blank)[1] is None
for channel, color in enumerate(('blue','green','red')):
    frame = blank.copy()
    frame[60:120,40:100,channel] = 255
    jpeg = cv2.imencode('.jpg',frame)[1]
    _, target = preview.overlay(cv2.imdecode(jpeg,cv2.IMREAD_COLOR))
    assert target.color == color and abs(target.u-70)<2 and abs(target.v-90)<2
    pix = preview(jpeg.tobytes()).toImage()
    assert pix.pixelColor(160,120).name()=='#ffff00'
    assert pix.pixelColor(70,90).name()=='#ff0000'
print('Gripper JPEG overlay OK')
w.line("READBACK 500 500 500 500 500 500")
initial = w.model.grabFramebuffer()
assert not initial.isNull()
for i in range(6):
    sample = [500]*6
    sample[i] = 360
    w.line("LIVE "+" ".join(map(str,sample)))
    w.model.start -= .12
    w.model.interpolate()
    assert w.model.pose == sample
    assert w.model.grabFramebuffer() != initial, i
print('GL six joints OK')
from tempfile import TemporaryDirectory
from unittest.mock import patch
with TemporaryDirectory() as folder:
    path = folder+'/robot.ini'
    w.settings = ui.QSettings(path, ui.QSettings.IniFormat)
    old = w.robot_ip
    with patch.object(ui.QInputDialog,'getText',return_value=('999.1.1.1',True)), patch.object(ui.QMessageBox,'warning') as warning:
        w.edit_ip()
        assert warning.called and w.robot_ip==old
    with patch.object(ui.QInputDialog,'getText',return_value=(' 192.168.1.133 ',True)):
        w.edit_ip()
    assert ui.QSettings(path,ui.QSettings.IniFormat).value('robot/ip')==w.robot_ip=='192.168.1.133'
    with patch.object(ui.net.QProcess,'start') as start:
        ui.net.launch(w,'true',print,print)
        args = start.call_args.args[1]
        assert 'HostName=192.168.1.133' in args and 'StrictHostKeyChecking=yes' in args
    w.robot_ip = old
print('IP validation, persistence and SSH target OK')
calls = []
pose = [500]*6
data = dict(start=pose,frames=[[500,500,215,15,700,500,500]])
def fake(parent, cmd, receive, finish, *args):
    calls.append(cmd)
    receive('PLAN '+m.encode(data))
    receive('READBACK 500 500 500 500 500 500')
    ui.QTimer.singleShot(0, lambda: finish(0))

ui.net.launch = fake
w.preview.click()
app.processEvents()
assert w.rows.columnCount()==2 and w.rows.item(2,1).text()=="215" and w.animation.isActive() and not w.run.isEnabled()
w.animation_start -= .25
w.render_frame()
assert 215 < w.model.pose[1] < 500
w.stream_pose(pose)
assert not w.run.isEnabled() and w.model.pose != pose
w.animation_start -= 1
w.render_frame()
assert not w.animation.isActive() and w.run.isEnabled()
w.preview.click()
app.processEvents()
assert w.animation.isActive() and w.preview.text() == '停止预览'
w.preview.click()
assert not w.animation.isActive() and w.preview.text() == '预览'
w.connection_status('offline')
assert not w.run.isEnabled()
w.request('execute')
assert len(calls)==2
w.stream_pose(pose)
w.last_stream_pose -= 3
w.tick()
assert not w.run.isEnabled()
w.stream_pose(pose)
def unexpected_dialog(msg):
    raise AssertionError(msg)
w.confirm = unexpected_dialog
w.zoom(0)
assert not w.run.isEnabled()
w.zoom(0)
assert w.run.isEnabled()
w.speed.setValue(237)
assert not w.run.isEnabled() and not w.pending
w.mode.setCurrentIndex(2)
assert not hasattr(w,'step') and w.axis.isVisible()
w.mode.setCurrentIndex(0)
w.preview.click()
app.processEvents()
w.stop_animation()
w.stamp = time.monotonic()-61
before = len(calls)
w.run.click()
assert not w.run.isEnabled() and len(calls)==before
w.mode.setCurrentIndex(0)
w.action.setCurrentIndex(5)
w.preview.click()
app.processEvents()
w.stop_animation()
w.run.click()
app.processEvents()
assert ' execute ' in calls[-1] and not w.run.isEnabled()
try:
    m.plan(['READBACK 700 500 500 500 500 500'], (1,5))
    raise AssertionError()
except ValueError:
    pass
w.drive((1,0,0))
w.stop()
assert not w.velocity
assert w.log.isVisible()
w.mode.setCurrentIndex(1)
w.stream_pose([508,210,14,696,905,497])
assert w.preview.isHidden() and w.run.isHidden()
w.mode.setCurrentIndex(3)
assert w.pad.isVisible() and not w.controls.isVisible()
w.mode.setCurrentIndex(0)
assert w.log.parentWidget() == w.history.parentWidget()
requests = []
def mock_service(parent, cmd, receive, finish):
    requests.append((cmd,receive,finish))
def respond(index):
    _, receive, finish = requests[index]
    receive('Trigger_Response(success=True)')
    finish(0)
ui.net.launch = mock_service
w.confirm = lambda msg: True
w.smart.click()
assert w.smart.isEnabled() and not w.controls.isEnabled()
respond(0)
assert '/sort/grasp' in requests[0][0] and w.task_active
w.smart.click()
respond(1)
assert '/sort/stop' in requests[1][0] and w.controls.isEnabled()
w.smart.click()
events = []
class FakeArm:
    def closeWriteChannel(self):
        events.append('cancel')
w.arm = FakeArm()
w.send = events.append
w.emergency.click()
assert events == ['stop','cancel'] and '/sort/stop' in requests[3][0]
w.arm = None
respond(2)
respond(3)
assert '/sort/stop' in requests[4][0]
respond(4)
assert not w.task_active and w.controls.isEnabled()
print('Combined controls OK')

# Exercise the persistent command channel with synthetic ROS output only.
session = ui.net.ArmSession(w, w.session_changed)
session.retry.stop()
w.session = session
class MockPipe:
    def write(self, data):
        calls.append(data)
        return len(data)
    def closeWriteChannel(self):
        pass
session.process = MockPipe()
session.line('@READY')
w.mode.setCurrentIndex(1)
w.stream_pose([535,201,406,602,514,671])
from PySide6.QtGui import QKeyEvent
from PySide6.QtCore import Qt, QEvent
w.isActiveWindow = lambda: True
w.still_held = lambda: bool(w.held and w.online())
def press(key):
    w.eventFilter(w,QKeyEvent(QEvent.KeyPress,key,Qt.NoModifier))
def release(key):
    w.eventFilter(w,QKeyEvent(QEvent.KeyRelease,key,Qt.NoModifier))
press(Qt.Key_W)
assert calls[-1]==b'237 hold W 0 5\n'
session.line('@PING 123')
assert calls[-1]==b'PONG 123\n'
n=len(calls)
press(Qt.Key_W)
session.line('KEY_TIMING 1 67')
session.line('KEY_TIMING 2 63')
assert len(calls)==n
press(Qt.Key_A)
release(Qt.Key_W)
assert calls[-1]==b'STOP\n'
session.line('@DONE 0')
assert calls[-1]==b'237 hold A 0 5\n'
release(Qt.Key_A)
assert calls[-1]==b'STOP\n'
session.line('@DONE 0')
press(Qt.Key_W)
release(Qt.Key_W)
session.line('MOTION_DONE')
session.line('@DONE 0')
assert calls[-1]==b'237 hold Trim 0 5\n'
press(Qt.Key_Escape)
assert calls[-1]==b'STOP\n'
session.line('@DONE 0')
for cancel in (Qt.Key_Escape, None):
    press(Qt.Key_W)
    if cancel:
        press(cancel)
    else:
        release(Qt.Key_W)
        w.eventFilter(w,QEvent(QEvent.WindowDeactivate))
    session.line('MOTION_DONE')
    session.line('@DONE 0')
    assert calls[-1]==b'STOP\n' and not w.holding
press(Qt.Key_H)
assert calls[-1]==b'237 hold H 0 5\n'
release(Qt.Key_H)
assert calls[-1]==b'STOP\n'
session.line('@DONE 0')
w.mode.setCurrentIndex(2)
w.speed.setValue(1001)
assert w.speed.value()==1000
press(Qt.Key_D)
assert calls[-1]==b'1000 hold D 1 5\n'
release(Qt.Key_D)
press(Qt.Key_A)
session.line('@DONE 0')
assert calls[-1]==b'1000 hold A 1 5\n'
w.eventFilter(w,QEvent(QEvent.WindowDeactivate))
assert calls[-1]==b'STOP\n'
session.line('@DONE 0')
w.request('state')
n = len(calls)
session.done(1)
assert w.arm is None and not w.online() and len(calls)==n
print('Session and endpoint handling OK')
w.mode.setCurrentIndex(3)
press(Qt.Key_W)
assert not w.velocity
from unittest.mock import Mock
del w.send
w.link.setFocus()
with patch.object(ui.net, 'launch', return_value=Mock()) as launch_base:
    w.link.click()
    receive_base = launch_base.call_args.args[2]
    press(Qt.Key_W)
    w.chassis.write.assert_not_called()
    receive_base('READY')
    print('Focus after READY:', type(w.focusWidget()).__name__)
assert w.rate.value()==0.05
press(Qt.Key_W)
w.chassis.write.assert_called_with(b'0.050 0.000 0.000\n')
press(Qt.Key_A)
release(Qt.Key_W)
assert w.velocity=='0.000 0.050 0.000'
release(Qt.Key_A)
w.chassis.write.assert_called_with(b'stop\n')
w.rate.setFocus()
press(Qt.Key_W)
assert not w.velocity
from PySide6.QtTest import QTest
w.rate.selectAll()
QTest.keyClicks(w.rate,'0.12')
QTest.keyClick(w.rate,Qt.Key_Return)
press(Qt.Key_D)
assert w.velocity=='0.000 -0.120 0.000'
release(Qt.Key_D)
w.rate.setValue(0.50)
press(Qt.Key_W)
w.chassis.write.assert_called_with(b'0.500 0.000 0.000\n')
release(Qt.Key_W)
w.drive((0,0,3))
assert w.velocity=='0.000 0.000 0.750'
w.stop()
w.rate.setValue(0.05)
press(Qt.Key_S)
assert w.velocity=='-0.050 0.000 0.000'
press(Qt.Key_Escape)
assert not w.velocity
press(Qt.Key_D)
assert w.velocity=='0.000 -0.050 0.000'
w.eventFilter(w,QEvent(QEvent.WindowDeactivate))
assert not w.velocity
w.chassis = None
del w.isActiveWindow
w.close()
print('Qt offline OK')
from PySide6.QtNetwork import QHostAddress
assert QHostAddress.LocalHost is not None
cam = w.cameras[0]
cam.port = 0
cam.connect_local()
cam.stop()
assert ui.net.QProcess.MergedChannels is not None
assert ui.net.QProcess.FailedToStart is not None
w.drive((1,0,0))
w.changeEvent(ui.QEvent(ui.QEvent.ActivationChange))
assert not w.velocity
print('Camera and focus OK')


from check_cartesian import check_segments
check_segments()
