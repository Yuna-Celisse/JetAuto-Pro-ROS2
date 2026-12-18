"""Pure visual-alignment policy, independent of rclpy."""

from dataclasses import dataclass


@dataclass(frozen=True)
class AlignmentConfig:
    grasp_u: float = 320.0
    grasp_v: float = 240.0
    grasp_area: float = 12000.0
    tolerance_u: float = 18.0
    tolerance_v: float = 18.0
    tolerance_area: float = 0.12
    max_linear_x: float = 0.03
    max_linear_y: float = 0.03
    max_angular_z: float = 0.0
    gain_u: float = 0.00055
    gain_area: float = 0.08
    gain_v: float = 0.03
    lateral_sign: float = -1.0
    forward_sign: float = -1.0


@dataclass(frozen=True)
class GuidanceConfig:
    center_u: float = 160.0
    center_v: float = 120.0
    tolerance_u: float = 5.0
    tolerance_v: float = 5.0
    max_step: int = 12
    min_jacobian_determinant: float = 0.02


def clamp(value, low, high):
    return max(low, min(high, value))


def errors(u, v, area, frame_height, config):
    return (
        float(u) - config.grasp_u,
        float(v) - config.grasp_v,
        (float(area) - config.grasp_area) / max(1.0, config.grasp_area),
        float(frame_height) if frame_height > 0 else 480.0,
    )


def is_aligned(u, v, area, frame_height, config):
    du, dv, da, _ = errors(u, v, area, frame_height, config)
    return (
        abs(du) <= config.tolerance_u
        and abs(dv) <= config.tolerance_v
        and abs(da) <= config.tolerance_area
    )


def guidance_error(u, v, config):
    return float(u) - config.center_u, float(v) - config.center_v


def visual_jacobian(du5, dv5, delta5, du2, dv2, delta2):
    if delta5 == 0 or delta2 == 0:
        raise ValueError('probe delta must be non-zero')
    return (
        float(du5) / float(delta5),
        float(du2) / float(delta2),
        float(dv5) / float(delta5),
        float(dv2) / float(delta2),
    )


def jacobian_step(du, dv, jacobian, config):
    """Return (delta_id5, delta_id2, valid) to reduce image error."""
    if abs(du) <= config.tolerance_u:
        du = 0.0
    if abs(dv) <= config.tolerance_v:
        dv = 0.0
    if du == 0.0 and dv == 0.0:
        return 0, 0, True
    a, b, c, d = jacobian
    determinant = a * d - b * c
    if abs(determinant) < config.min_jacobian_determinant:
        return 0, 0, False
    delta5 = (-d * du + b * dv) / determinant
    delta2 = (c * du - a * dv) / determinant
    delta5 = int(round(clamp(delta5, -config.max_step, config.max_step)))
    delta2 = int(round(clamp(delta2, -config.max_step, config.max_step)))
    return delta5, delta2, True


def velocity(u, v, area, frame_height, config):
    """Return (linear_x, linear_y, angular_z) in m/s and rad/s."""
    du, dv, da, height = errors(u, v, area, frame_height, config)
    lateral = clamp(
        config.lateral_sign * config.gain_u * du,
        -abs(config.max_linear_y), abs(config.max_linear_y),
    )
    forward_error = config.gain_area * da + config.gain_v * (dv / height)
    forward = clamp(
        config.forward_sign * forward_error,
        -abs(config.max_linear_x), abs(config.max_linear_x),
    )
    if abs(du) <= config.tolerance_u * 0.5:
        lateral = 0.0
    if abs(da) <= config.tolerance_area * 0.5 and abs(dv) <= config.tolerance_v * 0.5:
        forward = 0.0
    return forward, lateral, 0.0
