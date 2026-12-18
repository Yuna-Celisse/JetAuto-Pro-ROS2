"""Local Cartesian steps in the JetAuto base frame, dimensions in mm."""
import math
from . import motion as m

# Track the jaw midline at the grasp depth in task.yaml (66 mm).
L1, L2, TOOL = 129.416446, 129.444631, 54.483334 + 5.4388 + 66
DIRECTIONS = {'W':(1,0,0),'S':(-1,0,0),'A':(0,1,0),'D':(0,-1,0),
              'Up':(0,0,1),'Down':(0,0,-1)}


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


def step(pose, key, mm, speed, anchor=None):
    cal = scales()
    start = m.check(list(pose))
    a,b,c,yaw = angles(start,cal)
    origin = xyz(start,cal)
    # Only advance along the selected axis. Never integrate sensor drift
    # into the two coordinates fixed at the start of the key press.
    fixed = anchor if anchor is not None else origin
    direction = DIRECTIONS[key]
    cross = [0 if d else ref-x for x,d,ref in zip(origin,direction,fixed)]
    deviation = max(map(abs,cross))
    # Keep the original line. Reduce travel while correcting lateral drift;
    # cap each correction to prevent a noisy moving sample causing a jump.
    advance = mm * max(.4, 1-max(0,deviation-2)/9)
    correction = min(1., 4/max(.001,deviation))
    target = tuple(x+advance*d+correction*err
                   for x,d,err in zip(origin,direction,cross))
    x,y,z = target[0]-25.132807,target[1],target[2]-190.04102
    radius = math.hypot(x,y)
    if radius < 10:
        raise ValueError('目标太靠近底座转轴')
    if x*math.cos(yaw)-y*math.sin(yaw)<0:
        radius = -radius
    base = math.atan2(-y/radius,x/radius)
    best = None
    # Prefer unchanged tool pitch. Allow up to 3 degrees near joint limits.
    for offset in range(-12,13):
        pitch = a+b+c+math.radians(offset*.25)
        r = radius-TOOL*math.sin(pitch)
        h = z-TOOL*math.cos(pitch)
        cosine = (r*r+h*h-L1*L1-L2*L2)/(2*L1*L2)
        if abs(cosine)>1:
            continue
        for elbow in (math.acos(cosine),-math.acos(cosine)):
            shoulder = math.atan2(r,h)-math.atan2(L2*math.sin(elbow),L1+L2*math.cos(elbow))
            goal = start.copy()
            for sid,t,old in zip((4,3,2,5),(shoulder,elbow,pitch-shoulder-elbow,base),(a,b,c,yaw)):
                _,gain,low,high = cal[sid]
                delta = round(math.remainder(t-old,math.tau)/gain)
                goal[sid-1] += delta
                if abs(delta)>min(24,speed*.2) or not low<=goal[sid-1]<=high:
                    break
            else:
                # Search adjacent integer wrist pulses to reduce rounding
                # error normal to the line, prioritizing height on XY moves.
                for wrist in (goal[1]-1,goal[1],goal[1]+1):
                    if not cal[2][2]<=wrist<=cal[2][3] or abs(wrist-start[1])>min(24,speed*.2):
                        continue
                    q = goal.copy()
                    q[1] = wrist
                    point = xyz(q,cal)
                    error = math.dist(point,target)
                    dz = abs(point[2]-target[2]) if not direction[2] else 0.
                    if error>min(1.5,mm*.45) or dz>.5:
                        continue
                    travel = sum(abs(u-v) for u,v in zip(start,q))
                    cost = error + 3*dz + .04*abs(offset) + .006*travel
                    if best is None or cost < best[0]:
                        best = cost,q
    if best is None:
        raise ValueError('空间单步不可达或接近限位，请减小步长或调整关节')
    goal = m.check(best[1])
    gap = max(abs(u-v) for u,v in zip(start,goal))
    ms = max(200,math.ceil(1000*gap/speed))
    # Existing ROS one-point planner verifies this transient ready target.
    # No teaching file is written.
    return dict(name='pick_init',start=start,points={'ready':goal},speed=speed,
                factory=m.read('factory-map.json')['pick_init'],frames=[[ms,*goal]],
                tolerance=3,allow_gripper_contact=False)
