import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from jetauto_task.policy import (  # noqa: E402
    AlignmentConfig, GuidanceConfig, guidance_error, is_aligned,
    jacobian_step, velocity, visual_jacobian,
)


def test_centered_target_has_zero_velocity():
    cfg = AlignmentConfig()
    assert is_aligned(320, 240, 12000, 480, cfg)
    assert velocity(320, 240, 12000, 480, cfg) == (0.0, 0.0, 0.0)


def test_target_right_and_small_drives_forward_and_right():
    cfg = AlignmentConfig()
    vx, vy, wz = velocity(400, 240, 7000, 480, cfg)
    assert vy < 0  # Image right is robot -Y for this camera orientation.
    assert vx > 0  # Too small means too far, so approach forward (+X).
    assert abs(vx) <= cfg.max_linear_x
    assert abs(vy) <= cfg.max_linear_y
    assert wz == 0.0
    assert not is_aligned(400, 240, 7000, 480, cfg)


def test_velocity_is_clamped():
    cfg = AlignmentConfig(gain_u=10, gain_area=100, max_linear_x=.04, max_linear_y=.05)
    vx, vy, _ = velocity(10000, 240, 1, 480, cfg)
    assert abs(vx) <= .04
    assert abs(vy) <= .05


def test_half_resolution_search_profile_is_aligned_at_half_scale():
    cfg = AlignmentConfig(
        grasp_u=160, grasp_v=120, grasp_area=3000,
        tolerance_u=9, tolerance_v=9, gain_u=.0011)
    assert is_aligned(160, 120, 3000, 240, cfg)
    assert velocity(160, 120, 3000, 240, cfg) == (0.0, 0.0, 0.0)


def test_gripper_camera_green_block_profile_is_aligned():
    cfg = AlignmentConfig(
        grasp_u=160.0, grasp_v=120.0, grasp_area=2620.0,
        tolerance_u=18.0, tolerance_v=18.0, tolerance_area=.20)
    assert is_aligned(149.7, 111.4, 2624.5, 240, cfg)


def test_visual_jacobian_step_recovers_image_error():
    jacobian = visual_jacobian(12, 0, 10, 0, -15, 10)
    a, b, c, d = jacobian
    expected_id5, expected_id2 = 5, -4
    du = -(a * expected_id5 + b * expected_id2)
    dv = -(c * expected_id5 + d * expected_id2)
    cfg = GuidanceConfig(tolerance_u=2, tolerance_v=2, max_step=12)

    delta5, delta2, valid = jacobian_step(du, dv, jacobian, cfg)

    assert valid
    assert abs(delta5 - expected_id5) <= 1
    assert abs(delta2 - expected_id2) <= 1
    assert abs(du + a * delta5 + b * delta2) <= 1.5
    assert abs(dv + c * delta5 + d * delta2) <= 1.5


def test_guidance_error_and_singular_jacobian():
    cfg = GuidanceConfig(center_u=160, center_v=120, tolerance_u=5, tolerance_v=5)
    assert guidance_error(147, 93, cfg) == (-13.0, -27.0)
    delta5, delta2, valid = jacobian_step(10, 10, (1.0, 2.0, 2.0, 4.0), cfg)
    assert (delta5, delta2, valid) == (0, 0, False)
