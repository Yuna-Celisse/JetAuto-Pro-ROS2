import time
from console import motion as m
from console import console_qt as ui

app = ui.QApplication([])
w = ui.Console(monitor=False)
w.setAttribute(ui.Qt.WA_DontShowOnScreen)
w.show()
app.processEvents()
assert w.model.isValid()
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
assert calls[-1]==b'KEY A\n'
release(Qt.Key_A)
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


# The same key press must retain the initial height despite feedback drift.
from console import cartesian as ik
cal = ik.scales()
initial_pose = [535,21,428,234,523,671]
anchor = ik.xyz(initial_pose,cal)
for key in 'WSAD':
    current = initial_pose.copy()
    for index in range(15):
        if index == 3:
            current[3] += 3
            assert abs(ik.xyz(current,cal)[2]-anchor[2]) > 1
        target = ik.step(current,key,5,150,anchor)['frames'][0][1:]
        point = ik.xyz(target,cal)
        assert abs(point[2]-anchor[2]) <= .5
        assert sum((x-y)*d for x,y,d in zip(point,ik.xyz(current,cal),ik.DIRECTIONS[key]))>0
        current = target
print('XY height lock and drift correction OK')


# Reproduce logged vertical offsets with the observed six-axis posture.
for key, drift in [('W',7.0), ('S',6.6)]:
    p = [535,204,372,516,512,670]
    origin = ik.xyz(p,cal)
    anchor = (*origin[:2],origin[2]+drift)
    for _ in range(2):
        p = ik.step(p,key,5,200,anchor)['frames'][0][1:]
        point = ik.xyz(p,cal)
        assert abs(point[2]-anchor[2]) < drift
        assert (point[0]-origin[0])*ik.DIRECTIONS[key][0]>0
        drift = abs(point[2]-anchor[2])
    assert drift <= .5
    for offset in (-20,-11,11,20):
        goal = ik.step(p,key,5,200,(*point[:2],point[2]+offset))['frames'][0][1:]
        corrected = ik.xyz(goal,cal)
        assert 0 < (corrected[2]-point[2]) * (1 if offset>0 else -1) <= 4.5
        assert max(abs(a-b) for a,b in zip(goal,p))<=24
print('W/S recovery OK')
