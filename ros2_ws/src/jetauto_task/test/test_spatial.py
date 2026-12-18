import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from jetauto_task.spatial import (  # noqa: E402
    ArmKinematics, CameraCalibration, solve_grasp_pose, triangulate_views,
)


ROOT = Path(__file__).resolve().parents[1]
CALIBRATION_PATH = ROOT / 'config' / 'camera-calibration.json'
LIMITS = [
    (0, 700), (0, 1000), (0, 1000),
    (0, 1000), (0, 1000), (0, 1000),
]
# Intersection of the calibrated reference image ray with the target plane.
REFERENCE_TARGET = (0.0113294464, 0.2356823068, 0.0634817874)


@pytest.fixture(scope='module')
def calibration():
    return CameraCalibration.load(CALIBRATION_PATH)


@pytest.fixture(scope='module')
def reference():
    with CALIBRATION_PATH.open(encoding='utf-8') as stream:
        return json.load(stream)['reference_grasp']


def test_forward_kinematics_matches_reference_grasp_view(
        calibration, reference):
    kinematics = ArmKinematics()
    target = REFERENCE_TARGET
    projected = kinematics.project(
        reference['pose'], target, calibration)
    assert projected is not None
    u, v, depth = projected
    assert u == pytest.approx(reference['image_uv'][0], abs=0.2)
    assert v == pytest.approx(reference['image_uv'][1], abs=0.2)
    assert depth > 0

    tcp = kinematics.tool_center(reference['pose'])
    assert tcp[0] == pytest.approx(0.0231, abs=0.001)
    assert tcp[1] == pytest.approx(0.2399, abs=0.001)
    assert tcp[2] == pytest.approx(0.0865, abs=0.001)


def test_multiview_triangulation_recovers_base_frame_target(calibration):
    kinematics = ArmKinematics()
    target = REFERENCE_TARGET
    poses = [
        [214, 211, 15, 646, 870, 499],
        [214, 211, 15, 646, 900, 499],
        [214, 242, 15, 646, 870, 499],
        [214, 211, 15, 676, 870, 499],
    ]
    observations = []
    for pose in poses:
        u, v, depth = kinematics.project(pose, target, calibration)
        assert depth > 0
        observations.append((pose, u, v))

    estimate = triangulate_views(
        kinematics, calibration, observations)

    assert estimate is not None
    assert estimate.usable()
    for actual, expected in zip(estimate.point, target):
        assert actual == pytest.approx(expected, abs=0.001)
    assert estimate.rms_px < 0.01


def test_grasp_pose_solver_reproduces_reference_grasp(
        calibration, reference):
    kinematics = ArmKinematics()
    target = REFERENCE_TARGET
    result = solve_grasp_pose(
        kinematics,
        target,
        reference['pose'],
        LIMITS,
        reference['grasp_point_gripper'],
    )
    assert result.valid
    assert result.local_error_mm < 1.0
    assert list(result.pose) == reference['pose']


def test_grasp_pose_solver_follows_shifted_target(
        calibration, reference):
    kinematics = ArmKinematics()
    target = REFERENCE_TARGET
    angle = math.radians(12.0)
    moved = (
        target[0] * math.cos(angle) - target[1] * math.sin(angle),
        target[0] * math.sin(angle) + target[1] * math.cos(angle),
        target[2],
    )
    result = solve_grasp_pose(
        kinematics,
        moved,
        reference['pose'],
        LIMITS,
        reference['grasp_point_gripper'],
    )
    assert result.valid
    assert abs(result.pose[4] - reference['pose'][4]) >= 10


def test_front_grasp_entry_and_projection(calibration, reference):
    import yaml
    cfg = yaml.safe_load((ROOT/'config/task.yaml').read_text())['task_node']['ros__parameters']
    factory = json.loads((ROOT/'config/factory-map.json').read_text())
    front = factory['grasp_front']
    assert len(front) == 6
    for row, original in zip(front, factory['pick']):
        assert row == original[:5] + [500] + original[6:]
    high = front[0][1:]
    measured = [520, 218, 14, 696, 502, 499]
    error = lambda pose: max(abs(x-y) for x,y in zip(high[1:], pose[1:]))
    assert error(measured) == 46
    assert error(factory['pick'][0][1:]) > 80
    assert cfg['grasp_approach_pose'][4] == cfg['grasp_reference_pose'][4] == 502
    projected = ArmKinematics().project(
        cfg['grasp_reference_pose'], cfg['grasp_reference_target'], calibration)
    assert projected[:2] == pytest.approx(reference['image_uv'], abs=.2)
