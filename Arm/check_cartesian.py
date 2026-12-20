"""Offline horizontal control checks. No ROS, Qt or serial connection."""

from console import cartesian as ik


def check_segments():
    cal = ik.scales()
    logged = [468,10,398,152,502,498]
    ready = [468,425,250,450,502,498]
    assert abs(ik.pitch_error(ready,cal))<.01
    for sign in (-1,1):
        assert ik.level_ok(sign*5) and not ik.level_ok(sign*5.001)
    for pose in ([468,421,251,438,502,499],[468,421,251,440,502,499],
                 [468,384,250,450,502,499],[468,466,250,450,502,499]):
        anchor = ik.radial_height(pose,cal)
        for key in ('W','S','Up','Down','A','D'):
            goal = ik.level_step(pose,key,5,anchor,cal)
            assert ik.level_ok(ik.pitch_error(goal,cal))==ik.level_ok(ik.pitch_error(pose,cal))
            assert abs(ik.pitch_error(goal,cal)-ik.pitch_error(pose,cal))<.01
    limits = [(0,1000)]*6
    for start in (logged,[468,46,348,605,500,499],[468,645,158,221,508,499],
                  [468,385,211,580,500,499],[468,345,0,759,170,499]):
        goal = ik.wrist_level(start,cal,limits)
        assert goal[:1]+goal[2:]==start[:1]+start[2:]
        assert abs(ik.pitch_error(goal,cal))<.01
    assert not ik.level_ok(ik.pitch_error([468,345,0,759,170,499],cal))
    try:
        ik.wrist_level([468,500,0,0,500,499],cal,limits)
    except ValueError as exc:
        assert '限位' in str(exc)
    else:
        raise AssertionError('unreachable correction accepted')
    for key in ('W','S','Up','Down','A','D'):
        tilted = [468,487,186,402,500,499]
        assert not ik.level_ok(ik.pitch_error(tilted,cal))
        ik.level_step(tilted,key,5,ik.radial_height(tilted,cal),cal)
        for yaw in (255,502,740):
            pose = ready.copy()
            pose[4] = yaw
            anchor = ik.radial_height(pose,cal)
            for _ in range(6):
                target = ik.level_step(pose,key,5,anchor,cal)
                assert abs(ik.pitch_error(target,cal))<.01
                assert target[0]==pose[0] and target[5]==pose[5]
                if key in ('A','D'):
                    assert target[:4]==pose[:4]
                    assert (target[4]-pose[4])*(1 if key=='A' else -1)>0
                else:
                    assert target[4]==pose[4]
                    axis = int(key in ('Up','Down'))
                    point = ik.radial_height(target,cal)
                    assert abs(point[1-axis]-anchor[1-axis])<=.5
                    assert (point[axis]-ik.radial_height(pose,cal)[axis])*(1 if key in ('W','Up') else -1)>0
                pose = target
    for key in ('W','S','Up','Down'):
        for spacing in (2,5,10):
            pose = [468,420,251,442,502,499]
            goal = ik.hold_target(pose,key,spacing,150,cal)
            assert goal[0]==pose[0] and goal[4:]==pose[4:]
            axis = int(key in ('Up','Down'))
            sign = 1 if key in ('W','Up') else -1
            origin = ik.radial_height(pose,cal)
            assert (ik.radial_height(goal,cal)[axis]-origin[axis])*sign>15
            for step in range(101):
                q = [x+(y-x)*step/100 for x,y in zip(pose,goal)]
                assert abs(ik.radial_height(q,cal)[1-axis]-origin[1-axis])<2.01
                assert ik.level_ok(ik.pitch_error(q,cal))
    for key,limit in [('A',1000),('D',0)]:
        pose = ready.copy()
        pose[4] = limit
        try:
            ik.level_step(pose,key,5,None,cal)
        except ValueError as e:
            assert '限位' in str(e)
        else:
            raise AssertionError('yaw limit missed')
    print('Horizontal extension, lift, base yaw, single-target path and limits OK')


if __name__=='__main__':
    check_segments()
