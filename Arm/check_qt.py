import time
from console import motion as m
from console import console_qt as ui

app = ui.QApplication([])
w = ui.Console()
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
data = dict(start=pose,frames=[[500,500,215,15,700,875,500]])
def fake(parent, cmd, receive, finish, *args):
    calls.append(cmd)
    receive('PLAN '+m.encode(data))
    receive('READBACK 500 500 500 500 500 500')
    ui.QTimer.singleShot(0, lambda: finish(0))

ui.net.launch = fake
w.request('preview')
app.processEvents()
assert w.rows.rowCount()==2 and w.run.isEnabled()
def unexpected_dialog(msg):
    raise AssertionError(msg)
w.confirm = unexpected_dialog
w.zoom(0)
assert not w.run.isEnabled()
w.zoom(0)
assert w.run.isEnabled()
w.speed.setCurrentIndex(1)
assert not w.run.isEnabled() and not w.pending
w.action.setCurrentIndex(6)
w.request('preview')
app.processEvents()
w.run.click()
app.processEvents()
assert ' jog 1 5 ' in calls[-1] and not w.pending
w.request('preview')
app.processEvents()
w.stamp = time.monotonic()-61
before = len(calls)
w.run.click()
assert not w.run.isEnabled() and len(calls)==before
w.action.setCurrentIndex(5)
w.request('preview')
app.processEvents()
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
