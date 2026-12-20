"""Local Cartesian steps in the JetAuto base frame, dimensions in mm."""
import math
from . import motion as m

# Track the jaw midline at the grasp depth in task.yaml (66 mm).
L1, L2, TOOL = 129.416446, 129.444631, 54.483334 + 5.4388 + 66
DIRECTIONS = ('W','S','A','D','Up','Down','H')
LEVEL_TOLERANCE_DEG = 5.0


def level_ok(error):
    return abs(error) <= LEVEL_TOLERANCE_DEG + 1e-9


def scales():
    result = {}
    for r in m.read('calibration.json'):
        if r['id'] not in (2,3,4,5):
            continue
        a,b,u,v = (r[k] for k in ('a','b','va','vb'))
        if all(x is None for x in (a,b,u,v)):
            zero, slope = 120, -.24
        elif None in (a,b,u,v) or a==b or u==v:
            raise ValueError('角度标定不完整')
        else:
            slope = (v-u)/(b-a)
            zero = u-a*slope
        result[r['id']] = math.radians(zero), math.radians(slope), r['min'], r['max']
    return result


def angles(pose, cal):
    return [cal[i][0]+cal[i][1]*pose[i-1] for i in (4,3,2,5)]


def xyz(pose, cal):
    a,b,c,yaw = angles(pose,cal)
    links = [(L1,a),(L2,a+b),(TOOL,a+b+c)]
    radius = sum(length*math.sin(t) for length,t in links)
    return (25.132807+radius*math.cos(yaw), -radius*math.sin(yaw),
            190.04102+sum(length*math.cos(t) for length,t in links))


def pitch_error(pose, cal):
    # Elevation relative to the base plane. Zero means radially outward.
    return math.degrees(math.remainder(sum(angles(pose,cal)[:3])-math.pi/2, math.tau))


def radial_height(pose, cal):
    a,b,c,_ = angles(pose,cal)
    return (L1*math.sin(a)+L2*math.sin(a+b)+TOOL*math.sin(a+b+c),
            L1*math.cos(a)+L2*math.cos(a+b)+TOOL*math.cos(a+b+c))


def pulse(cal, sid, angle):
    zero,gain,_,_ = cal[sid]
    return round((angle-zero)/gain)


def wrist_level(pose, cal, limits):
    """Cancel measured pitch using ID 2 alone. Never substitute a different joint."""
    _,gain,lo,hi = cal[2]
    lo,hi = max(lo,limits[1][0]),min(hi,limits[1][1])
    goal = list(pose)
    delta = round(-math.radians(pitch_error(pose,cal))/gain)
    goal[1] = min(hi,max(lo,pose[1]+delta))
    if lo>hi or not level_ok(pitch_error(goal,cal)):
        raise ValueError('2 号腕部限位内无法调至 ±5°，保持停止')
    return m.check(goal)


def level_step(pose, key, mm, anchor, cal):
    error_deg = pitch_error(pose,cal)
    if key in ('A','D'):
        # URDF yaw axis is -Z. Positive world yaw is CCW from above.
        _,gain,low,high = cal[5]
        sign = (1 if key=='A' else -1) * (-1 if gain>0 else 1)
        goal = list(pose)
        goal[4] = max(low,min(high,goal[4]+sign*24))
        if goal[4]==pose[4]:
            raise ValueError('5 号底座已到旋转限位')
        return goal

    axis = 0 if key in ('W','S') else 1
    sign = 1 if key in ('W','Up') else -1
    origin = radial_height(pose,cal)
    cross = 1-axis
    target = list(origin)
    target[cross] += max(-4,min(4,anchor[cross]-origin[cross]))
    # Preserve the current pitch while moving. Trim only after STOP.

    pitch = math.pi/2+math.radians(error_deg)
    for distance in range(mm,0,-1):
        target[axis] = origin[axis]+sign*distance
        if target[0]<10:
            continue
        r,h = target[0]-TOOL*math.sin(pitch),target[1]-TOOL*math.cos(pitch)
        cosine = (r*r+h*h-L1*L1-L2*L2)/(2*L1*L2)
        if abs(cosine)>1:
            continue
        best = None
        for elbow in (math.acos(cosine),-math.acos(cosine)):
            shoulder = math.atan2(r,h)-math.atan2(L2*math.sin(elbow),L1+L2*math.cos(elbow))
            # Quantize shoulder and elbow first, then compensate at the wrist.
            for i in (-1,0,1):
                for j in (-1,0,1):
                    q = list(pose)
                    q[3] = pulse(cal,4,shoulder)+i
                    q[2] = pulse(cal,3,elbow)+j
                    a,b,_,_ = angles(q,cal)
                    q[1] = pulse(cal,2,pitch-a-b)
                    if any(abs(q[s-1]-pose[s-1])>24 or not cal[s][2]<=q[s-1]<=cal[s][3]
                           for s in (2,3,4)):
                        continue
                    point = radial_height(q,cal)
                    error = math.dist(point,target)
                    drift = abs(point[cross]-target[cross])
                    if error>min(1.,distance*.4) or drift>.5:
                        continue
                    cost = error+drift+.005*sum(abs(x-y) for x,y in zip(q,pose))
                    if best is None or cost<best[0]:
                        best = cost,q
        if best:
            return best[1]
    raise ValueError('已到可达边界，请反向移动')


def hold_target(start, key, spacing, speed, cal, anchor=None):
    """Find the longest usable joint interpolation along the original line."""
    if key not in ('W','S','Up','Down'):
        raise ValueError('无效伸缩或升降方向')
    origin = radial_height(start,cal)
    if anchor is None:
        anchor = origin
    axis = int(key in ('Up','Down'))
    sign = 1 if key in ('W','Up') else -1
    goal = start
    for _ in range(200):
        try:
            candidate = level_step(goal,key,spacing,anchor,cal)
        except ValueError:
            if goal is start:
                raise
            break
        span = max(abs(x-y) for x,y in zip(start,candidate))
        if not span or span>30*speed:
            break
        # The bus interpolates in joint space. Check that path, not the
        # intermediate IK solutions (which are never sent to the servos).
        previous = origin[axis]
        for i in range(1,span+1):
            q = [x+(y-x)*i/span for x,y in zip(start,candidate)]
            point = radial_height(q,cal)
            if (abs(point[1-axis]-anchor[1-axis])>2 or
                    (point[axis]-previous)*sign<=0):
                break
            previous = point[axis]
        else:
            goal = candidate
            continue
        break
    if goal is start:
        raise ValueError('当前姿态没有可用直线行程，请检查速度和限位')
    return m.check(goal)


def hold_path(start, key, spacing, speed, cal, poll):
    """Plan consecutive long interpolations without resetting the reference line."""
    anchor = radial_height(start,cal)
    path = []
    while poll():
        try:
            goal = hold_target(start,key,spacing,speed,cal,anchor)
        except ValueError:
            if not path:
                raise
            break
        path.append(goal)
        start = goal
    else:
        return []
    return path
