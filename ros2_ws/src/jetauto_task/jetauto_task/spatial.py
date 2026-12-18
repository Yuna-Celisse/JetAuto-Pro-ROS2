"""Robot-centred multi-view localization and grasp-pose solving.

The arm kinematics below mirror the current JetAuto Pro URDF in ``Arm/``.
Servo positions are passed in hardware order ``ID 1, 2, 3, 4, 5, 7``.
The camera mount is calibrated from observations at several known arm poses,
so the output is expressed in the robot base frame rather than in a single
image plane.
"""

from dataclasses import dataclass
import json
import math


def _identity4():
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _matmul(a, b):
    return [
        [
            sum(a[row][k] * b[k][col] for k in range(len(b)))
            for col in range(len(b[0]))
        ]
        for row in range(len(a))
    ]


def _translation(x, y, z):
    return [
        [1.0, 0.0, 0.0, float(x)],
        [0.0, 1.0, 0.0, float(y)],
        [0.0, 0.0, 1.0, float(z)],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _axis_rotation(axis, angle):
    x, y, z = (float(value) for value in axis)
    norm = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    c1 = 1.0 - c
    rotation = [
        [c + x * x * c1, x * y * c1 - z * s, x * z * c1 + y * s],
        [y * x * c1 + z * s, c + y * y * c1, y * z * c1 - x * s],
        [z * x * c1 - y * s, z * y * c1 + x * s, c + z * z * c1],
    ]
    result = _identity4()
    for row in range(3):
        for col in range(3):
            result[row][col] = rotation[row][col]
    return result


def _rotate_z(vector, angle):
    c, s = math.cos(angle), math.sin(angle)
    x, y, z = vector
    return (c * x - s * y, s * x + c * y, z)


def _transform_point(matrix, point):
    return tuple(
        sum(matrix[row][col] * point[col] for col in range(3))
        + matrix[row][3]
        for row in range(3)
    )


def _transform_direction(matrix, direction):
    return tuple(
        sum(matrix[row][col] * direction[col] for col in range(3))
        for row in range(3)
    )


def _transpose_rotation(matrix):
    return [[matrix[col][row] for col in range(3)] for row in range(3)]


def _dot(left, right):
    return sum(a * b for a, b in zip(left, right))


def _norm(vector):
    return math.sqrt(_dot(vector, vector))


def _solve_linear(matrix, vector):
    """Solve a small dense linear system with partial pivoting."""
    size = len(vector)
    augmented = [
        [float(value) for value in matrix[row]] + [float(vector[row])]
        for row in range(size)
    ]
    for col in range(size):
        pivot = max(range(col, size), key=lambda row: abs(augmented[row][col]))
        if abs(augmented[pivot][col]) < 1e-12:
            return None
        augmented[col], augmented[pivot] = augmented[pivot], augmented[col]
        scale = augmented[col][col]
        for index in range(col, size + 1):
            augmented[col][index] /= scale
        for row in range(size):
            if row == col:
                continue
            factor = augmented[row][col]
            for index in range(col, size + 1):
                augmented[row][index] -= factor * augmented[col][index]
    return [augmented[row][size] for row in range(size)]


@dataclass(frozen=True)
class CameraCalibration:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    rotation: tuple
    translation: tuple

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as stream:
            data = json.load(stream)
        intrinsics = data['intrinsics']
        return cls(
            fx=float(intrinsics['fx']),
            fy=float(intrinsics['fy']),
            cx=float(intrinsics['cx']),
            cy=float(intrinsics['cy']),
            width=int(intrinsics['width']),
            height=int(intrinsics['height']),
            rotation=tuple(
                tuple(float(value) for value in row)
                for row in data['rotation_link_from_camera']
            ),
            translation=tuple(
                float(value) for value in data['translation_link']
            ),
        )


@dataclass(frozen=True)
class SpatialEstimate:
    point: tuple
    rms_px: float
    max_ray_angle_rad: float
    views: int

    def usable(self, max_rms_px=4.0, min_ray_angle_deg=0.8):
        return (
            self.views >= 2
            and self.rms_px <= max_rms_px
            and self.max_ray_angle_rad >= math.radians(min_ray_angle_deg)
        )


@dataclass(frozen=True)
class GraspPoseResult:
    pose: tuple
    local_error_mm: float
    tilt_deg: float
    iterations: int
    valid: bool


class ArmKinematics:
    """Forward kinematics for the current JetAuto Pro arm."""

    DEGREES_PER_PULSE = 0.24
    HALF_TURN_PULSE = 500.0
    SERVO_OFFSET = 0.0544833339503674
    GRIPPER_OFFSET = 0.0054388
    TIP_OFFSET = 0.080

    # (translation, local axis, hardware position index)
    JOINTS = (
        ((0.0251328065010765, 0.0, 0.156176218742268),
         (0.0, 0.0, -1.0), 4),
        ((0.0, 0.0, 0.0338648012164686),
         (0.0, 1.0, 0.0), 3),
        ((0.0, 0.0, 0.129416446394797),
         (0.0, 1.0, 0.0), 2),
        ((0.0, 0.0, 0.129444631186569),
         (0.0, 1.0, 0.0), 1),
    )

    def link4_pose(self, raw_pose):
        if len(raw_pose) != 6:
            raise ValueError('arm pose must contain six servo positions')
        transform = _identity4()
        for translation, axis, index in self.JOINTS:
            transform = _matmul(
                transform, _translation(*translation))
            angle = math.radians(
                (self.HALF_TURN_PULSE - float(raw_pose[index]))
                * self.DEGREES_PER_PULSE)
            transform = _matmul(
                transform, _axis_rotation(axis, angle))
        return transform

    def link5_joint_pose(self, raw_pose):
        """Frame at the ID 7 joint output, before the fixed gripper offset."""
        pose = self.link4_pose(raw_pose)
        pose = _matmul(
            pose, _translation(0.0, 0.0, self.SERVO_OFFSET))
        roll = math.radians(
            (self.HALF_TURN_PULSE - float(raw_pose[5]))
            * self.DEGREES_PER_PULSE)
        pose = _matmul(pose, _axis_rotation((0.0, 0.0, -1.0), roll))
        return pose

    def gripper_pose(self, raw_pose):
        """Gripper-link frame, including the fixed 5.4388 mm offset."""
        return _matmul(
            self.link5_joint_pose(raw_pose),
            _translation(0.0, 0.0, self.GRIPPER_OFFSET))

    def tool_center(self, raw_pose, offset_along_z=None):
        offset = (
            self.TIP_OFFSET * 0.5
            if offset_along_z is None else float(offset_along_z))
        gripper = self.gripper_pose(raw_pose)
        return _transform_point(gripper, (0.0, 0.0, offset))

    def tool_z(self, raw_pose):
        gripper = self.gripper_pose(raw_pose)
        return tuple(gripper[row][2] for row in range(3))

    def point_in_gripper(self, raw_pose, point_base):
        gripper = self.gripper_pose(raw_pose)
        rotation = _transpose_rotation(gripper)
        relative = tuple(
            float(point_base[index]) - gripper[index][3]
            for index in range(3))
        return tuple(
            sum(rotation[row][col] * relative[col] for col in range(3))
            for row in range(3)
        )

    def camera_pose(self, raw_pose, calibration):
        # The hand-eye calibration's translation is relative to the ID 7
        # joint output frame (URDF link5), not the earlier link4 frame.
        link5 = self.link5_joint_pose(raw_pose)
        mount = _identity4()
        for row in range(3):
            for col in range(3):
                mount[row][col] = calibration.rotation[row][col]
            mount[row][3] = calibration.translation[row]
        return _matmul(link5, mount)

    def ray(self, raw_pose, u, v, calibration):
        camera = self.camera_pose(raw_pose, calibration)
        direction_camera = (
            (float(u) - calibration.cx) / calibration.fx,
            (float(v) - calibration.cy) / calibration.fy,
            1.0,
        )
        direction = _transform_direction(camera, direction_camera)
        length = _norm(direction)
        direction = tuple(value / length for value in direction)
        origin = tuple(camera[row][3] for row in range(3))
        return origin, direction

    def project(self, raw_pose, point, calibration):
        camera = self.camera_pose(raw_pose, calibration)
        rotation = _transpose_rotation(camera)
        relative = tuple(
            float(point[index]) - camera[index][3] for index in range(3))
        camera_point = tuple(
            sum(rotation[row][col] * relative[col] for col in range(3))
            for row in range(3)
        )
        depth = camera_point[2]
        if depth <= 1e-6:
            return None
        u = calibration.cx + calibration.fx * camera_point[0] / depth
        v = calibration.cy + calibration.fy * camera_point[1] / depth
        return u, v, depth


def triangulate_views(kinematics, calibration, observations):
    """Triangulate one stationary target from known arm poses and pixels."""
    rays = []
    for pose, u, v in observations:
        origin, direction = kinematics.ray(pose, u, v, calibration)
        rays.append((
            tuple(int(value) for value in pose),
            origin, direction, float(u), float(v),
        ))
    if len(rays) < 2:
        return None

    matrix = [[0.0] * 3 for _ in range(3)]
    vector = [0.0] * 3
    for _, origin, direction, _, _ in rays:
        for row in range(3):
            for col in range(3):
                projector = (1.0 if row == col else 0.0) \
                    - direction[row] * direction[col]
                matrix[row][col] += projector
                vector[row] += projector * origin[col]
    point = _solve_linear(matrix, vector)
    if point is None:
        return None

    squared_error = 0.0
    valid_projections = 0
    for pose, _, _, source_u, source_v in rays:
        projected = kinematics.project(pose, point, calibration)
        if projected is None:
            continue
        u, v, _ = projected
        squared_error += (
            (u - source_u) ** 2 + (v - source_v) ** 2)
        valid_projections += 1
    if valid_projections == 0:
        return None

    max_angle = 0.0
    directions = [item[2] for item in rays]
    for first in range(len(directions)):
        for second in range(first + 1, len(directions)):
            cosine = max(-1.0, min(
                1.0, _dot(directions[first], directions[second])))
            max_angle = max(max_angle, math.acos(cosine))
    return SpatialEstimate(
        point=tuple(point),
        rms_px=math.sqrt(squared_error / valid_projections),
        max_ray_angle_rad=max_angle,
        views=valid_projections,
    )


def projected_tool_z_reference(kinematics, reference_pose, candidate_pose):
    reference_z = kinematics.tool_z(reference_pose)
    delta = math.radians(
        (float(candidate_pose[4]) - float(reference_pose[4]))
        * ArmKinematics.DEGREES_PER_PULSE)
    return _rotate_z(reference_z, delta)


def _clamp(value, low, high):
    return max(low, min(high, value))


def solve_grasp_pose(
        kinematics, target_base, reference_pose, limits, grasp_point_link5,
        regularization_weight=0.03, max_iterations=40):
    """Find a nearby arm pose that places the target at a chosen point in
    the gripper frame while keeping the wrist orientation of the reference
    grasp pose.

    ``grasp_point_link5`` describes where the detected target centroid should
    sit in the gripper body frame. It is calibrated from the reference camera
    image that places the object between the jaws.
    """
    reference = tuple(float(value) for value in reference_pose)
    fixed_open = reference[0]
    fixed_roll = reference[5]
    reference_vars = [reference[1], reference[2], reference[3], reference[4]]
    desired_local = [float(value) for value in grasp_point_link5]
    bounds = [
        (float(limits[index][0]), float(limits[index][1]))
        for index in (1, 2, 3, 4)
    ]

    def make_pose(variables, rounded=False):
        convert = (lambda value: int(round(value))) if rounded else float
        return (
            convert(fixed_open),
            convert(variables[0]),
            convert(variables[1]),
            convert(variables[2]),
            convert(variables[3]),
            convert(fixed_roll),
        )

    def residuals(variables):
        pose = make_pose(variables)
        gripper = kinematics.gripper_pose(pose)
        rotation = _transpose_rotation(gripper)
        relative = tuple(
            float(target_base[index]) - gripper[index][3]
            for index in range(3))
        local = tuple(
            sum(rotation[row][col] * relative[col] for col in range(3))
            for row in range(3)
        )
        local_error = [
            (local[index] - desired_local[index]) * 1000.0
            for index in range(3)
        ]
        tool_z = kinematics.tool_z(pose)
        expected_z = projected_tool_z_reference(
            kinematics, reference, pose)
        orientation_error = [
            (tool_z[index] - expected_z[index]) * 100.0
            for index in range(3)
        ]
        regularization = [
            (variables[index] - reference_vars[index])
            * regularization_weight
            for index in range(4)
        ]
        return local_error + orientation_error + regularization

    def cost_of(residual):
        return sum(value * value for value in residual)

    variables = reference_vars[:]
    residual = residuals(variables)
    cost = cost_of(residual)
    damping = 1e-3
    iterations = 0
    for iteration in range(1, max_iterations + 1):
        iterations = iteration
        jacobian = []
        for index in range(4):
            plus = variables[:]
            minus = variables[:]
            plus[index] += 0.5
            minus[index] -= 0.5
            r_plus = residuals(plus)
            r_minus = residuals(minus)
            jacobian.append([
                (r_plus[row] - r_minus[row]) for row in range(len(residual))
            ])
        # jacobian[col][row] -> normal equations.
        normal = [[0.0] * 4 for _ in range(4)]
        gradient = [0.0] * 4
        for row_index in range(4):
            for col_index in range(4):
                normal[row_index][col_index] = sum(
                    jacobian[row_index][k] * jacobian[col_index][k]
                    for k in range(len(residual))
                )
                if row_index == col_index:
                    normal[row_index][col_index] += damping
            gradient[row_index] = -sum(
                jacobian[row_index][k] * residual[k]
                for k in range(len(residual))
            )
        step = _solve_linear(normal, gradient)
        if step is None:
            break
        norm = math.sqrt(sum(value * value for value in step))
        if norm > 40.0:
            factor = 40.0 / norm
            step = [value * factor for value in step]
        candidate = [
            _clamp(
                variables[index] + step[index],
                bounds[index][0], bounds[index][1])
            for index in range(4)
        ]
        candidate_residual = residuals(candidate)
        candidate_cost = cost_of(candidate_residual)
        if candidate_cost < cost:
            moved = max(
                abs(candidate[index] - variables[index])
                for index in range(4))
            variables = candidate
            residual = candidate_residual
            cost = candidate_cost
            damping = max(1e-7, damping * 0.35)
            if moved < 0.05:
                break
        else:
            damping = min(1e5, damping * 8.0)
            if damping >= 1e5:
                break

    pose = make_pose(variables, rounded=True)
    gripper = kinematics.gripper_pose(pose)
    rotation = _transpose_rotation(gripper)
    relative = tuple(
        float(target_base[index]) - gripper[index][3] for index in range(3))
    local = tuple(
        sum(rotation[row][col] * relative[col] for col in range(3))
        for row in range(3)
    )
    local_error = math.sqrt(sum(
        (local[index] - desired_local[index]) ** 2 for index in range(3)
    )) * 1000.0
    tool_z = kinematics.tool_z(pose)
    expected_z = projected_tool_z_reference(
        kinematics, reference, pose)
    cosine = max(-1.0, min(1.0, _dot(tool_z, expected_z)))
    tilt_deg = math.degrees(math.acos(cosine))
    return GraspPoseResult(
        pose=pose,
        local_error_mm=local_error,
        tilt_deg=tilt_deg,
        iterations=iterations,
        valid=local_error <= 8.0 and tilt_deg <= 8.0,
    )
