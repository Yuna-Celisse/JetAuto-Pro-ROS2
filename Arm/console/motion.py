import base64
import json
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
IDS = (1, 2, 3, 4, 5, 7)
ACTIONS = ('factory_ready', 'pick', 'place_left', 'place_center', 'place_right', 'pick_init')
POINTS = 'ready open hold pickHigh pickLow leftHigh leftLow centerHigh centerLow rightHigh rightLow'.split()


def read(name):
    return json.loads((ROOT / name).read_text(encoding='utf-8-sig'))


def encode(obj):
    return base64.b64encode(json.dumps(obj, separators=(',', ':')).encode()).decode()


def preview(name, speed):
    # Ready faces the chassis front independently of the pick sequence.
    return 'preview ' + encode(dict(name=name, speed=speed, points=read('points.json'),
        factory=read('factory-map.json')[name], tolerance=30 if name == 'pick' else 3,
        allow_gripper_contact=name == 'pick'))


def check(pose):
    if len(pose) != 6 or any(type(x) != int or not 0 <= x <= 1000 for x in pose):
        raise ValueError('六轴数据异常')
    for axis in read('calibration.json'):
        if not axis['min'] <= pose[IDS.index(axis['id'])] <= axis['max']:
            raise ValueError(f"ID {axis['id']} 超出本地限位")
    return pose


def plan(lines, jog=None):
    start = check(list(map(int, next(s for s in lines if s.startswith('READBACK ')).split()[1:])))
    if jog:
        sid, delta = jog
        goal = start.copy()
        goal[IDS.index(sid)] += delta
        if not delta:
            raise ValueError('步长不能为零')
        return dict(start=start, jog=jog, frames=[[0, *check(goal)]])
    data = json.loads(base64.b64decode(next(s[5:] for s in lines if s.startswith('PLAN '))))
    if data['start'] != start or not data['frames']:
        raise ValueError('预览与回读不一致')
    for row in data['frames']:
        check(row[1:])
    return data


def execute(data, stamp):
    if time.monotonic() - stamp >= 60:
        raise ValueError('预览已过期')
    now = int(time.time())
    if 'jog' in data:
        return 'jog ' + ' '.join(map(str, (*data['jog'], now+10, *data['start'])))
    return 'execute ' + encode(dict(data, expires=now+13))


def save(index, pose):
    points = read('points.json')
    if index:
        other = points.get(POINTS[index+1 if index%2 else index-1])
        axes = [0] if index < 3 else [1,2,3]
        if other and all(abs(other[i]-pose[i]) <= 3 for i in axes):
            raise ValueError('配对点位过于接近')
    points[POINTS[index]] = check(pose)
    path = ROOT / 'points.json'
    path.with_suffix('.bak').write_bytes(path.read_bytes())
    tmp = path.with_suffix('.new')
    tmp.write_text(json.dumps(points), encoding='utf8')
    tmp.replace(path)
