"""Qt OpenGL view of measured servo positions. Geometry follows View.cs."""
import struct
import time
from PySide6.QtCore import QTimer, Qt
from PySide6.QtGui import QSurfaceFormat
from PySide6.QtOpenGL import QOpenGLFunctions_2_1
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from . import motion

# STL stem, local Z translation (m), servo ID, material
LINKS = [
    ('link1', .156176, 5, '19c4ba'),
    ('servo_link1', 0, None, '475666'),
    ('link2', .033865, 4, 'e4eef4'),
    ('link3', .129416, 3, '28bdb8'),
    ('link4', .129445, 2, 'e1edf5'),
    ('servo_link2', .054483, None, '43576d'),
    ('link5', 0, 7, 'ffb247'),
]


class ArmView(QOpenGLWidget):
    def __init__(self):
        super().__init__()
        fmt = QSurfaceFormat()
        fmt.setVersion(2,1)
        fmt.setDepthBufferSize(24)
        self.setFormat(fmt)
        self.setMinimumSize(150,120)
        self.cal = {r['id']:r for r in motion.read('calibration.json')}
        self.pose = [500]*6
        self.measured = False
        self.home()
        self.anim = QTimer(self)
        self.anim.timeout.connect(self.interpolate)

    def home(self):
        self.yaw, self.pitch, self.scale = 45, 18, 1
        self.update()

    def mousePressEvent(self,event):
        self.last = event.position()

    def mouseMoveEvent(self,event):
        if event.buttons() & Qt.LeftButton:
            delta = event.position()-self.last
            self.last = event.position()
            self.yaw += delta.x()*.55
            self.pitch = min(89,max(-85,self.pitch+delta.y()*.5))
            self.update()

    def mouseDoubleClickEvent(self,event):
        self.home()

    def wheelEvent(self,event):
        self.scale = min(5,max(.45,self.scale*1.12**(event.angleDelta().y()/120)))
        self.update()

    def feedback(self,pose):
        if not self.measured:
            self.pose = pose
            self.measured = True
        self.origin = self.pose
        self.target = pose
        self.start = time.monotonic()
        self.anim.start(16)
        self.update()

    def interpolate(self):
        t = min(1,(time.monotonic()-self.start)/.09)
        self.pose = [a+(b-a)*t for a,b in zip(self.origin,self.target)]
        if t == 1:
            self.anim.stop()
        self.update()

    def measure(self,sid):
        p = self.pose[motion.IDS.index(sid)]
        r = self.cal[sid]
        if None not in (r['a'],r['b'],r['va'],r['vb']) and r['a'] != r['b']:
            return r['va']+(p-r['a'])*(r['vb']-r['va'])/(r['b']-r['a'])
        return 56*(1-p/700) if sid==1 else (500-p)*.24

    def color(self,rgb):
        self.gl.glColor3f(*(x/255 for x in bytes.fromhex(rgb)))

    def initializeGL(self):
        g = self.gl = QOpenGLFunctions_2_1()
        g.initializeOpenGLFunctions()
        g.glClearColor(.035,.066,.105,1)
        for cap in (0x0B71,0x4000,0x0B57,0x0BA1): # depth, light 0, color material, normalize
            g.glEnable(cap)
        self.base = g.glGenLists(len(LINKS))
        for i,(name,_,_,_) in enumerate(LINKS):
            raw = (motion.ROOT/'meshes'/(name+'.STL')).read_bytes()
            g.glNewList(self.base+i,0x1300)
            g.glBegin(4)
            for tri in struct.iter_unpack('<12f2x',raw[84:]):
                g.glNormal3f(*tri[:3])
                for k in (3,6,9):
                    g.glVertex3f(*tri[k:k+3])
            g.glEnd()
            g.glEndList()

    def box(self,x,z,w,d,h,color):
        g = self.gl
        self.color(color)
        g.glBegin(7)
        for axis in range(3):
            for sign in (-1,1):
                normal = [0,0,0]
                normal[axis] = sign
                g.glNormal3f(*normal)
                for a,b in ((-1,-1),(-1,1),(1,1),(1,-1)):
                    v = normal.copy()
                    v[(axis+1)%3],v[(axis+2)%3] = a,b
                    g.glVertex3f(x+w*v[0]/2,d*v[1]/2,z+h*v[2]/2)
        g.glEnd()

    def paintGL(self):
        g = self.gl
        g.glClear(0x4100)
        g.glMatrixMode(0x1701)
        g.glLoadIdentity()
        aspect = self.width()/max(1,self.height())
        h = max(.37,.48/aspect)/self.scale
        g.glOrtho(-h*aspect,h*aspect,-h,h,-3,3)
        g.glMatrixMode(0x1700)
        g.glLoadIdentity()
        g.glRotatef(self.pitch-90,1,0,0)
        g.glRotatef(self.yaw,0,0,1)
        g.glTranslatef(0,0,-.29)
        g.glDisable(0x0B50)
        g.glBegin(1)
        for i in range(-12,13):
            self.color('254156' if i%4 else '326077')
            for a,b in ((i*.05,-.6),(i*.05,.6),(-.6,i*.05),(.6,i*.05)):
                g.glVertex3f(a,b,0)
        g.glEnd()
        g.glEnable(0x0B50)
        self.box(0,.078,.112,.112,.156,'526983')
        self.box(0,.15,.128,.128,.008,'20c8bb')
        for i,(_,dz,sid,color) in enumerate(LINKS):
            g.glTranslatef(0,0,dz)
            if sid:
                g.glRotatef(self.measure(sid),*( (0,0,-1) if sid in (5,7) else (0,1,0) ))
            self.color(color)
            g.glCallList(self.base+i)
        g.glTranslatef(0,0,.005439)
        g.glRotatef(90,0,0,1)
        self.box(0,.018,.039,.035,.036,'58718a')
        self.box(0,.037,.080,.032,.011,'eda442')
        half = .0065+max(0,min(56,self.measure(1)))/2000
        for sign in (-1,1):
            x = sign*half
            self.box(x,.045,.014,.029,.010,'cbd7e1')
            self.box(x,.062,.009,.023,.035,'fab84f')
            self.box(x-sign*.005,.069,.003,.022,.021,'22313e')

