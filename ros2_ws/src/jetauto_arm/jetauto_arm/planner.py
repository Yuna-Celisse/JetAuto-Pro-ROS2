"""Pure trajectory planning shared by the ROS 2 node, client and host fallback."""

import math

SERVO_IDS = (1, 2, 3, 4, 5, 7)
VALID_SPEEDS = range(1, 1001)
FACTORY_PICK_TOLERANCE = 30
GRIPPER_CONTACT_MIN_TRAVEL = 4
GRIPPER_CONTACT_MIN_SHORTFALL = 2


def distance(left, right):
    return max(abs(a - b) for a, b in zip(left, right))


def move_duration(delta, speed_pps, minimum_ms=200):
    if speed_pps <= 0:
        raise ValueError('Speed must be positive')
    return max(int(minimum_ms), (1000 * abs(int(delta)) + speed_pps - 1) // speed_pps)


def gripper_contact_detected(target, before, after):
    """Detect an object after gripper moves inward and stalls before target."""
    return (
        target - before > GRIPPER_CONTACT_MIN_TRAVEL
        and target - after >= GRIPPER_CONTACT_MIN_SHORTFALL
        and after - before >= GRIPPER_CONTACT_MIN_TRAVEL
    )


def trajectory(cfg, start, limits):
    """Return [duration_ms, six raw pulse goals] rows.

    cfg preserves the fields used by the existing 3D host:
    name, speed, points and factory.
    """
    name = cfg['name']
    speed = cfg['speed']
    points = cfg['points']
    factory = cfg['factory']
    if type(speed) is not int or speed not in VALID_SPEEDS:
        raise ValueError('Invalid speed')

    def point(key):
        values = points[key]
        if len(values) != 6 or any(type(value) != int for value in values):
            raise ValueError(key)
        return list(values)

    def pose(key, grip):
        values = point(key)
        values[0] = point(grip)[0]
        return values

    def check(values):
        if any(not low <= value <= high
               for value, (low, high) in zip(values, limits)):
            raise ValueError('Outside servo limits')

    if name == 'factory_ready':
        if len(factory) != 1 or factory[0] != [1000, 500, 215, 15, 700, 500, 500]:
            raise ValueError('Factory pose mismatch')
        end = factory[0][1:]
        check(start)
        check(end)
        gap = distance(start, end)
        if gap <= 3:
            raise ValueError('Already at factory reference')
        duration = max(300, (gap * 1000 + speed - 1) // speed)
        if duration > 30000:
            raise ValueError('Frame exceeds 30 s; increase speed')
        return [[duration] + end]

    if name == 'pick':
        if len(factory) != 6:
            raise ValueError('Bad frame count')
        check(start)
        factory_goals = []
        for row in factory:
            if (not isinstance(row, (list, tuple)) or len(row) != 7
                    or any(type(value) != int for value in row)):
                raise ValueError('Bad factory pick')
            goal = list(row[1:])
            check(goal)
            factory_goals.append((row[0], goal))

        open_value = factory_goals[1][1][0]
        hold_value = factory_goals[3][1][0]
        low_pose = factory_goals[3][1][1:]
        holding_range = sorted((open_value, hold_value))
        if (distance(start[1:], low_pose) <= FACTORY_PICK_TOLERANCE
                and holding_range[0] + GRIPPER_CONTACT_MIN_TRAVEL < start[0]
                < holding_range[1] - GRIPPER_CONTACT_MIN_SHORTFALL):
            lift_goal = list(factory_goals[5][1])
            lift_goal[0] = start[0]
            check(lift_goal)
            gap = distance(start, lift_goal)
            duration = max(200, (gap * 1000 + speed - 1) // speed)
            if not 200 <= duration <= 30000:
                raise ValueError('Bad duration')
            return [[duration] + lift_goal]

        frames = []
        previous = start
        for original_ms, goal in factory_goals:
            gap = distance(previous, goal)
            duration = (
                max(200, (gap * 1000 + speed - 1) // speed)
                if gap else original_ms
            )
            if not 200 <= duration <= 30000:
                raise ValueError('Bad duration')
            frames.append([duration] + goal)
            previous = goal
        return frames

    if name == 'pick_init':
        stages = [('ready', None)]
    elif name in ('place_left', 'place_center', 'place_right'):
        side = name.split('_')[1]
        stages = [
            (side + 'High', 'hold'), (side + 'Low', 'hold'),
            (side + 'Low', 'open'), (side + 'High', 'open'),
        ]
    else:
        raise ValueError('Bad preset')
    if len(factory) != len(stages):
        raise ValueError('Bad frame count')
    required = set(key for pair in stages for key in pair if key)
    if name.startswith('place_'):
        required.add('pickHigh')
    missing = sorted(required - set(points))
    if missing:
        raise ValueError('Missing: ' + ','.join(missing))
    if name.startswith('place_') and abs(point('open')[0] - point('hold')[0]) < 4:
        raise ValueError('Check open/hold')
    if name.startswith('place_') and distance(start, pose('pickHigh', 'hold')) > 12:
        raise ValueError('Start at pickHigh with grip held')

    check(start)
    frames = []
    previous = start
    for row, (key, grip) in zip(factory, stages):
        goal = pose(key, grip) if grip else point(key)
        check(goal)
        gap = distance(previous, goal)
        duration = (
            max(200, (gap * 1000 + speed - 1) // speed)
            if gap else row[0]
        )
        if not 200 <= duration <= 30000:
            raise ValueError('Bad duration')
        frames.append([duration] + goal)
        previous = goal
    return frames


def endpoint_errors(
        goal, positions, limits, tolerance=3, ignore_servo_ids=()):
    if len(positions) != 6:
        raise ValueError('Incomplete feedback')
    if not 0 <= int(tolerance) <= 50:
        raise ValueError('tolerance must be 0..50')
    tolerance = int(tolerance)
    ignored = set(ignore_servo_ids)
    errors = []
    for servo_id, target, actual, (low, high) in zip(
            SERVO_IDS, goal, positions, limits):
        if not low <= actual <= high:
            errors.append((servo_id, 'limit'))
        elif abs(actual - target) > tolerance and servo_id not in ignored:
            errors.append((servo_id, 'endpoint'))
    return errors


def format_errors(errors):
    return ' '.join('%d:%s' % item for item in errors)
