"""Autonomous recognition-to-pick state machine.

The node never publishes movement unless motion is explicitly enabled.
Alignment is additionally blocked when no chassis cmd_vel subscriber exists.
"""

from concurrent.futures import Future, TimeoutError as DispatchTimeout
from queue import Empty, SimpleQueue
import json
import os
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool, Trigger
import cv2
import numpy as np

from jetauto_arm.planner import (
    FACTORY_PICK_TOLERANCE, distance, move_duration, trajectory,
)
from jetauto_arm_interfaces.action import ExecuteTrajectory
from jetauto_arm_interfaces.msg import ArmFrame
from jetauto_arm_interfaces.srv import GetArmState
from jetauto_task_interfaces.msg import TaskStatus, VisionTarget

from .policy import (
    AlignmentConfig, GuidanceConfig, clamp, errors, guidance_error,
    is_aligned, jacobian_step, velocity, visual_jacobian,
)
from .spatial import (
    ArmKinematics, CameraCalibration, solve_grasp_pose,
    triangulate_views,
)


class TaskNode(Node):
    def __init__(self):
        super().__init__('task_node')
        defaults = {
            'target_topic': '/vision/target',
            'grasp_target_topic': '/vision/gripper/target',
            'cmd_vel_topic': '/controller/cmd_vel',
            'require_chassis_subscriber': True,
            'enable_motion': False,
            'arm_backend': 'ros',  # disabled | mock | ros
            'enabled_colors': ['red', 'green', 'blue'],
            'grasp_colors': ['green'],
            'grasp_u': 160.0,
            'grasp_v': 120.0,
            'grasp_area': 3000.0,
            'tolerance_u': 9.0,
            'tolerance_v': 9.0,
            'tolerance_area': 0.12,
            'gripper_grasp_u': 140.0,
            'gripper_grasp_v': 158.0,
            'gripper_approach_u': 150.0,
            'gripper_approach_v': 112.0,
            'gripper_grasp_area': 9740.0,
            'gripper_tolerance_u': 18.0,
            'gripper_tolerance_v': 18.0,
            'gripper_tolerance_area': 0.50,
            'grasp_detect_timeout': 12.0,
            'grasp_guidance_tolerance_px': 5.0,
            'grasp_coarse_tolerance_px': 12.0,
            'grasp_guidance_probe_pulses': 12,
            'grasp_guidance_max_step': 12,
            'grasp_low_probe_pulses': 8,
            'grasp_low_max_step': 6,
            'grasp_guidance_max_iterations': 6,
            'grasp_guidance_speed': 80.0,
            'grasp_guidance_min_duration_ms': 220,
            'grasp_guidance_arm_tolerance': 10,
            'grasp_descent_steps': 4,
            'grasp_lift_steps': 3,
            'grasp_sample_timeout': 1.0,
            'grasp_settle_time': 0.12,
            'camera_calibration_file': '',
            'grasp_spatial_enabled': True,
            'grasp_spatial_min_views': 4,
            'grasp_spatial_max_rms_px': 5.0,
            'grasp_spatial_min_ray_angle_deg': 0.8,
            'grasp_spatial_tolerance_mm': 8.0,
            'grasp_spatial_iterations': 2,
            'grasp_spatial_clearance_m': 0.02,
            'grasp_spatial_deadband_m': 0.012,
            'grasp_approach_pose': [200, 208, 295, 264, 502, 499],
            'grasp_reference_pose': [200, 254, 284, 229, 502, 499],
            'grasp_reference_target': [0.2608151133, 0.0138033601, 0.0634817874],
            'grasp_point_gripper': [0.0056826457, 0.0118523587, 0.0626267426],
            'grasp_min_contact_pulse': 355,
            'grasp_held_min_area': 8000.0,
            'grasp_reference_image_u': 151.44108401084011,
            'grasp_reference_image_v': 166.77120144534777,
            'grasp_view_tolerance_px': 12.0,
            'grasp_view_probe_pulses': 10,
            'grasp_view_max_iterations': 4,
            'grasp_log_file': '/tmp/jetauto_grasp_latest.log',
            'max_linear_x': 0.03,
            'max_linear_y': 0.03,
            'max_angular_z': 0.0,
            'gain_u': 0.00110,
            'gain_area': 0.08,
            'gain_v': 0.03,
            'lateral_sign': -1.0,
            'forward_sign': -1.0,
            'target_timeout': 0.25,
            'feedback_timeout': 1.0,
            'align_timeout': 12.0,
            'stable_required': 5,
            'settle_time': 0.5,
            'settle_frames': 3,
            'control_period': 0.05,
            'gripper_enable_service': '/vision/gripper/set_enabled',
            'gripper_camera_start_timeout': 8.0,
            'arm_speed': 200,
            'points_file': '',
            'factory_file': '',
            'bin_map': ['red:place_left', 'green:place_center', 'blue:place_right'],
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.config = AlignmentConfig(
            grasp_u=float(self.get_parameter('grasp_u').value),
            grasp_v=float(self.get_parameter('grasp_v').value),
            grasp_area=float(self.get_parameter('grasp_area').value),
            tolerance_u=float(self.get_parameter('tolerance_u').value),
            tolerance_v=float(self.get_parameter('tolerance_v').value),
            tolerance_area=float(self.get_parameter('tolerance_area').value),
            max_linear_x=float(self.get_parameter('max_linear_x').value),
            max_linear_y=float(self.get_parameter('max_linear_y').value),
            max_angular_z=float(self.get_parameter('max_angular_z').value),
            gain_u=float(self.get_parameter('gain_u').value),
            gain_area=float(self.get_parameter('gain_area').value),
            gain_v=float(self.get_parameter('gain_v').value),
            lateral_sign=float(self.get_parameter('lateral_sign').value),
            forward_sign=float(self.get_parameter('forward_sign').value),
        )
        self.grasp_config = AlignmentConfig(
            grasp_u=float(self.get_parameter('gripper_grasp_u').value),
            grasp_v=float(self.get_parameter('gripper_grasp_v').value),
            grasp_area=float(self.get_parameter('gripper_grasp_area').value),
            tolerance_u=float(
                self.get_parameter('gripper_tolerance_u').value),
            tolerance_v=float(
                self.get_parameter('gripper_tolerance_v').value),
            tolerance_area=float(
                self.get_parameter('gripper_tolerance_area').value),
        )
        self.approach_u = float(
            self.get_parameter('gripper_approach_u').value)
        self.approach_v = float(
            self.get_parameter('gripper_approach_v').value)
        guidance_u = float(
            self.get_parameter('grasp_guidance_tolerance_px').value)
        guidance_v = float(
            self.get_parameter('grasp_guidance_tolerance_px').value)
        coarse = float(
            self.get_parameter('grasp_coarse_tolerance_px').value)
        max_step = int(self.get_parameter('grasp_guidance_max_step').value)
        self.guide = GuidanceConfig(
            center_u=float(self.get_parameter('gripper_grasp_u').value),
            center_v=float(self.get_parameter('gripper_grasp_v').value),
            tolerance_u=guidance_u,
            tolerance_v=guidance_v,
            max_step=max_step,
        )
        self.guide_coarse = GuidanceConfig(
            center_u=self.guide.center_u,
            center_v=self.guide.center_v,
            tolerance_u=coarse,
            tolerance_v=coarse,
            max_step=max_step,
        )
        low_max_step = int(
            self.get_parameter('grasp_low_max_step').value)
        self.guide_low = GuidanceConfig(
            center_u=self.guide.center_u,
            center_v=self.guide.center_v,
            tolerance_u=guidance_u,
            tolerance_v=guidance_v,
            max_step=low_max_step,
        )
        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.arm_backend = str(self.get_parameter('arm_backend').value)
        self.require_subscriber = bool(
            self.get_parameter('require_chassis_subscriber').value)
        self.enabled_colors = set(
            str(value) for value in self.get_parameter('enabled_colors').value)
        self.grasp_colors = set(
            str(value) for value in self.get_parameter('grasp_colors').value)
        self.bin_map = {}
        for item in self.get_parameter('bin_map').value:
            color, preset = str(item).split(':', 1)
            self.bin_map[color] = preset

        self.lock = threading.RLock()
        self.active = False
        self.state = 'IDLE'
        self.message = 'ready; send /sort/start'
        self.color = ''
        self.latest_target = None
        self.latest_target_time = 0.0
        self.latest_grasp_target = None
        self.latest_grasp_target_time = 0.0
        self.latest_grasp_image = None
        self.latest_grasp_image_time = 0.0
        self.last_counted_stamp = None
        self.aligned_streak = 0
        self.settle_streak = 0
        self.align_started = 0.0
        self.settle_deadline = 0.0
        self.arm_frame = 0
        self.arm_total = 0
        self.stop_event = threading.Event()
        self.worker = None
        self.action_handle = None
        self.current_result = None
        self.current_done = threading.Event()
        self.guidance_log_lock = threading.Lock()

        self.status_publisher = self.create_publisher(TaskStatus, '/sort/status', 10)
        self.cmd_publisher = self.create_publisher(
            Twist, str(self.get_parameter('cmd_vel_topic').value), 5)
        self.create_subscription(
            VisionTarget, str(self.get_parameter('target_topic').value),
            self._target_callback, 5)
        self.create_subscription(
            VisionTarget, str(self.get_parameter('grasp_target_topic').value),
            self._grasp_target_callback, 5)
        self.create_subscription(
            Image, '/vision/gripper/image_raw',
            self._grasp_image_callback, 2)
        self.create_service(Trigger, '/sort/start', self._start_callback)
        self.create_service(Trigger, '/sort/stop', self._stop_callback)
        self.create_service(Trigger, '/sort/grasp', self._grasp_callback)
        self.arm_client = ActionClient(
            self, ExecuteTrajectory, '/arm/execute_trajectory')
        # Both guard and ActionClient use the default mutually exclusive
        # group. A response cannot run before its request is registered.
        self._arm_requests = SimpleQueue()
        self._arm_guard = self.create_guard_condition(self._dispatch_arm)
        self.state_client = self.create_client(GetArmState, '/arm/get_state')
        self.gripper_camera_client = self.create_client(
            SetBool, str(self.get_parameter('gripper_enable_service').value))
        self.gripper_camera_future = None
        self.points = self._load_json('points_file', 'points.json')
        self.factory = self._load_json('factory_file', 'factory-map.json')
        self.kinematics = ArmKinematics()
        self.camera_calibration = None
        self._load_camera_calibration()
        self.timer = self.create_timer(
            max(.02, float(self.get_parameter('control_period').value)),
            self._tick)
        self._publish_status()

    def _load_json(self, parameter, filename):
        configured = str(self.get_parameter(parameter).value)
        if not configured:
            try:
                configured = os.path.join(
                    get_package_share_directory('jetauto_task'), 'config', filename)
            except Exception:
                configured = os.path.join(
                    os.path.dirname(os.path.dirname(__file__)), 'config', filename)
        with open(configured, 'r', encoding='utf-8') as stream:
            return json.load(stream)

    def _load_camera_calibration(self):
        if not bool(self.get_parameter('grasp_spatial_enabled').value):
            return
        configured = str(
            self.get_parameter('camera_calibration_file').value).strip()
        if not configured:
            try:
                configured = os.path.join(
                    get_package_share_directory('jetauto_task'),
                    'config', 'camera-calibration.json')
            except Exception:
                configured = os.path.join(
                    os.path.dirname(os.path.dirname(__file__)),
                    'config', 'camera-calibration.json')
        try:
            calibration = CameraCalibration.load(configured)
            reference = [
                int(value) for value in self.get_parameter(
                    'grasp_reference_pose').value
            ]
            grasp_point = [
                float(value) for value in self.get_parameter(
                    'grasp_point_gripper').value
            ]
            if len(reference) != 6 or len(grasp_point) != 3:
                raise ValueError('reference pose/point has wrong length')
            self.camera_calibration = calibration
            self.grasp_reference_pose = reference
            self.grasp_point_gripper = grasp_point
            self.get_logger().info(
                'Spatial calibration loaded: %s (%dx%d)' % (
                    configured, calibration.width, calibration.height))
        except Exception as exc:
            self.camera_calibration = None
            self.get_logger().warning(
                'Spatial calibration unavailable; using pixel fallback: %s' %
                exc)

    def _zero(self):
        self.cmd_publisher.publish(Twist())

    def _chassis_ready(self):
        if not self.require_subscriber:
            return True
        topic = str(self.get_parameter('cmd_vel_topic').value)
        return self.count_subscribers(topic) > 0

    def _set_gripper_camera(self, enabled):
        service_name = str(
            self.get_parameter('gripper_enable_service').value).strip()
        if not service_name:
            return False
        if not self.gripper_camera_client.service_is_ready():
            if not enabled:
                return False
            deadline = time.monotonic() + max(0.0, float(
                self.get_parameter('gripper_camera_start_timeout').value))
            while (not self.gripper_camera_client.service_is_ready()
                   and time.monotonic() < deadline):
                time.sleep(.05)
            if not self.gripper_camera_client.service_is_ready():
                self.get_logger().warning(
                    'Gripper camera enable service not ready: %s' %
                    service_name)
                return False
        request = SetBool.Request()
        request.data = bool(enabled)
        self.gripper_camera_future = (
            self.gripper_camera_client.call_async(request))
        return True

    def _set_state(self, state, message=''):
        with self.lock:
            self.state = state
            self.message = message
        self._publish_status()

    def _publish_status(self):
        status = TaskStatus()
        status.stamp = self.get_clock().now().to_msg()
        status.active = bool(self.active)
        status.state = self.state
        status.color = self.color
        status.message = self.message
        status.stable_frames = int(self.aligned_streak)
        status.arm_frame = int(self.arm_frame)
        status.arm_total_frames = int(self.arm_total)
        target = self.latest_target
        height = target.frame_height if target is not None and target.valid else 240
        if target is not None and target.valid:
            du, dv, da, _ = errors(
                target.u, target.v, target.area, height, self.config)
            status.error_u, status.error_v, status.area_error = du, dv, da
        self.status_publisher.publish(status)

    def _start_callback(self, request, response):
        del request
        with self.lock:
            if self.worker is not None and self.worker.is_alive():
                response.success = False
                response.message = 'sort cycle already running'
                return response
            self.active = True
            self.stop_event.clear()
            self.color = ''
            self.latest_target = None
            self.latest_target_time = 0.0
            self.latest_grasp_target = None
            self.latest_grasp_target_time = 0.0
            self.aligned_streak = 0
            self.settle_streak = 0
            self.last_counted_stamp = None
            self.arm_frame = self.arm_total = 0
            self.state = 'SEARCHING'
            self.message = ('motion enabled' if self.enable_motion
                            else 'observation only; motion disabled')
        self._zero()
        self._set_gripper_camera(False)
        self._publish_status()
        response.success = True
        response.message = self.message
        return response

    def _stop_callback(self, request, response):
        del request
        self.active = False
        self.stop_event.set()
        self._zero()
        self._set_gripper_camera(False)
        with self.lock:
            self.state = 'IDLE'
            self.message = 'stopped by operator'
        self._publish_status()
        response.success = True
        response.message = 'stopped'
        return response

    def _grasp_callback(self, request, response):
        del request
        with self.lock:
            if self.worker is not None and self.worker.is_alive():
                response.success = False
                response.message = 'task already running'
                return response
            if self.arm_backend not in ('ros', 'mock'):
                response.success = False
                response.message = 'arm_backend must be ros or mock'
                return response
            self.active = True
            self.stop_event.clear()
            self.color = ''
            self.latest_grasp_target = None
            self.latest_grasp_target_time = 0.0
            self.aligned_streak = 0
            self.arm_frame = 0
            self.arm_total = 0
            self.state = 'VERIFYING'
            self.message = 'waiting for stable target in gripper camera'
            self.worker = threading.Thread(
                target=self._grasp_cycle, daemon=True)
            worker = self.worker
        self._zero()
        worker.start()
        self._publish_status()
        response.success = True
        response.message = 'grasp cycle started'
        return response

    def _target_callback(self, target):
        with self.lock:
            self.latest_target = target
            self.latest_target_time = time.monotonic()

    def _grasp_target_callback(self, target):
        with self.lock:
            self.latest_grasp_target = target
            self.latest_grasp_target_time = time.monotonic()

    def _grasp_image_callback(self, message):
        with self.lock:
            self.latest_grasp_image = message
            self.latest_grasp_image_time = time.monotonic()

    def _fresh_target(self, now):
        target = self.latest_target
        timeout = float(self.get_parameter('target_timeout').value)
        if (target is None or not target.valid
                or now - self.latest_target_time > timeout):
            return None
        if target.color not in self.enabled_colors:
            return None
        return target

    def _fresh_grasp_target(self, now):
        target = self.latest_grasp_target
        timeout = float(self.get_parameter('target_timeout').value)
        if (target is None or not target.valid
                or now - self.latest_grasp_target_time > timeout):
            return None
        if target.color not in self.grasp_colors:
            return None
        return target

    def _count_aligned(self, target, aligned, now):
        stamp = int(target.stamp.sec) * 1000000000 + int(target.stamp.nanosec)
        if not aligned:
            self.aligned_streak = 0
            self.last_counted_stamp = stamp
            return
        if stamp != self.last_counted_stamp:
            self.last_counted_stamp = stamp
            self.aligned_streak += 1

    def _tick(self):
        now = time.monotonic()
        if not self.active:
            self._publish_status()
            return
        target = self._fresh_target(now)
        if self.worker is not None and self.worker.is_alive():
            self._publish_status()
            return

        if not self.enable_motion:
            if target is None:
                self._set_state('SEARCHING', 'no target; observation only')
            else:
                self.color = target.color
                aligned = is_aligned(
                    target.u, target.v, target.area,
                    target.frame_height, self.config)
                self._count_aligned(target, aligned, now)
                self._set_state(
                    'OBSERVING',
                    'target %s; motion disabled' % target.color)
            return

        if self.state in ('SEARCHING', 'OBSERVING'):
            if target is None:
                self._set_state('SEARCHING', 'waiting for target')
                return
            if not self._chassis_ready():
                self._zero()
                self._set_state(
                    'FAULT',
                    'chassis controller unavailable: no /controller/cmd_vel subscriber')
                self.active = False
                return
            self.color = target.color
            self.align_started = now
            self.aligned_streak = 0
            self.last_counted_stamp = None
            self._set_state('ALIGNING', 'visually aligning %s' % target.color)
            return

        if self.state == 'ALIGNING':
            if not self._chassis_ready():
                self._zero()
                self.active = False
                self._set_state(
                    'FAULT',
                    'chassis controller unavailable: no /controller/cmd_vel subscriber')
                return
            if target is None:
                self._zero()
                self.aligned_streak = 0
                self.last_counted_stamp = None
                self._set_state('SEARCHING', 'target lost; stopped')
                return
            if now - self.align_started > float(
                    self.get_parameter('align_timeout').value):
                self._zero()
                self._set_state('FAULT', 'visual alignment timeout')
                self.active = False
                return
            aligned = is_aligned(
                target.u, target.v, target.area,
                target.frame_height, self.config)
            self._count_aligned(target, aligned, now)
            if aligned:
                self._zero()
                if self.aligned_streak >= int(
                        self.get_parameter('stable_required').value):
                    self.settle_deadline = now + float(
                        self.get_parameter('settle_time').value)
                    self.settle_streak = 0
                    self._set_gripper_camera(True)
                    self._set_state('SETTLING', 'stop and verify position')
            else:
                vx, vy, wz = velocity(
                    target.u, target.v, target.area,
                    target.frame_height, self.config)
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
                self.cmd_publisher.publish(msg)
            return

        if self.state == 'SETTLING':
            self._zero()
            if not self._chassis_ready():
                self.active = False
                self._set_state(
                    'FAULT',
                    'chassis controller unavailable: no /controller/cmd_vel subscriber')
                return
            if target is None:
                self.aligned_streak = self.settle_streak = 0
                self.last_counted_stamp = None
                self._set_gripper_camera(False)
                self._set_state('SEARCHING', 'target lost while settling')
                return
            aligned = is_aligned(
                target.u, target.v, target.area,
                target.frame_height, self.config)
            stamp = int(target.stamp.sec) * 1000000000 + int(target.stamp.nanosec)
            if not aligned:
                self.aligned_streak = self.settle_streak = 0
                self.last_counted_stamp = stamp
                self._set_gripper_camera(False)
                self._set_state('ALIGNING', 'disturbed; realigning')
                self.align_started = now
                return
            if stamp != self.last_counted_stamp:
                self.last_counted_stamp = stamp
                self.settle_streak += 1
            if (now >= self.settle_deadline
                    and self.settle_streak >= int(
                        self.get_parameter('settle_frames').value)):
                self._launch_arm_cycle(target.color)
            return

        if self.state == 'FAULT':
            self._zero()
        self._publish_status()

    def _launch_arm_cycle(self, color):
        self.color = color
        self.worker = threading.Thread(
            target=self._arm_cycle, args=(color,), daemon=True)
        self.worker.start()

    def _reset_guidance_log(self, message):
        line = '[%s] GRASP_GUIDE %s' % (
            time.strftime('%H:%M:%S'), message)
        self.get_logger().info(line)
        path = str(self.get_parameter('grasp_log_file').value).strip()
        if not path:
            return
        try:
            with self.guidance_log_lock:
                with open(path, 'w', encoding='utf-8') as stream:
                    stream.write(line + '\n')
        except OSError:
            pass

    def _guidance_log(self, message):
        line = '[%s] GRASP_GUIDE %s' % (
            time.strftime('%H:%M:%S'), message)
        self.get_logger().info(line)
        path = str(self.get_parameter('grasp_log_file').value).strip()
        if not path:
            return
        try:
            with self.guidance_log_lock:
                with open(path, 'a', encoding='utf-8') as stream:
                    stream.write(line + '\n')
        except OSError:
            pass

    def _fail_grasp(self, message):
        self._guidance_log('FAULT ' + message)
        with self.lock:
            self.active = False
            self.state = 'FAULT'
            self.message = message
        self._publish_status()

    def _grasp_cycle(self):
        try:
            self._grasp_cycle_body()
        except Exception as exc:
            if not self.stop_event.is_set():
                self._fail_grasp('grasp exception: %s' % exc)
        finally:
            self._set_gripper_camera(False)

    def _wait_grasp_sample(
            self, after_time=0.0, timeout=None, min_stable=1):
        if timeout is None:
            timeout = float(
                self.get_parameter('grasp_sample_timeout').value)
        deadline = time.monotonic() + max(0.0, float(timeout))
        while time.monotonic() < deadline:
            if self.stop_event.is_set():
                return None
            with self.lock:
                target = self.latest_grasp_target
                received = self.latest_grasp_target_time
            if (target is not None and received >= after_time
                    and target.valid
                    and target.color in self.grasp_colors
                    and target.stable_frames >= min_stable):
                return target
            time.sleep(.02)
        return None

    def _settle_grasp_camera(self):
        delay = max(0.0, float(
            self.get_parameter('grasp_settle_time').value))
        if delay > 0.0:
            time.sleep(delay)
        return time.monotonic()

    @staticmethod
    def _append_spatial_view(observations, pose, target):
        if observations is None or target is None or not target.valid:
            return
        pose_tuple = tuple(int(value) for value in pose)
        for old_pose, old_u, old_v in reversed(observations[-4:]):
            if (max(abs(old_pose[index] - pose_tuple[index])
                    for index in range(6)) <= 1
                    and abs(old_u - float(target.u)) <= 1.5
                    and abs(old_v - float(target.v)) <= 1.5):
                return
        observations.append((pose_tuple, float(target.u), float(target.v)))

    def _spatial_estimate(self, observations):
        if self.camera_calibration is None or not observations:
            return None
        return triangulate_views(
            self.kinematics, self.camera_calibration, observations)

    def _log_spatial_estimate(self, phase, estimate):
        if estimate is None:
            self._guidance_log(
                'spatial phase=%s unavailable' % phase)
            return
        self._guidance_log(
            'spatial phase=%s xyz=(%.4f,%.4f,%.4f) rms=%.2fpx '
            'ray_angle=%.2fdeg views=%d' % (
                phase, estimate.point[0], estimate.point[1],
                estimate.point[2], estimate.rms_px,
                estimate.max_ray_angle_rad * 180.0 / 3.141592653589793,
                estimate.views))

    def _execute_pose(
            self, target, duration_ms, tolerance=10,
            allow_gripper_contact=False):
        if self.stop_event.is_set():
            raise RuntimeError('stopped')
        if not 1 <= int(duration_ms) <= 30000:
            raise RuntimeError('invalid guidance duration %s' % duration_ms)
        last_message = 'arm guidance action failed'
        for attempt in range(1, 4):
            result, error = self._execute_frames(
                [[int(duration_ms)] + [int(value) for value in target]],
                tolerance,
                allow_gripper_contact=allow_gripper_contact)
            if error:
                raise RuntimeError(error)
            if result is not None and result.success:
                return [int(value) for value in result.final_positions]
            if result is not None and result.message:
                last_message = result.message
            transient = (
                'No reliable feedback' in last_message
                or 'read again' in last_message)
            if not transient or attempt >= 3:
                break
            self._guidance_log(
                'arm transient read failure attempt=%d; rechecking: %s' % (
                    attempt, last_message))
            time.sleep(0.2)
            state = self._get_arm_state()
            if state is not None:
                actual = [int(value) for value in state.positions]
                if max(
                        abs(actual[index] - int(target[index]))
                        for index in range(6)) <= max(30, int(tolerance)):
                    self._guidance_log(
                        'arm already at target after read recheck: %s' %
                        actual)
                    return actual
        raise RuntimeError(last_message)

    def _move_pose_precise(
            self, current, goal, limits, speed=100,
            minimum_ms=500, attempts=3, allow_gripper_contact=True):
        """Move to a joint goal with integral compensation for servo lag.

        The action server accepts a frame once the readback is inside the
        factory tolerance.  That is necessary for reliable motion, but at
        close range a 20-pulse residual is several centimetres.  Re-issuing
        the compensated target makes the final visual measurement meaningful
        without tightening the hardware action to an unreachable deadband.
        """
        target = [
            int(clamp(goal[index], limits[index][0], limits[index][1]))
            for index in range(6)
        ]
        command = target[:]
        for _ in range(max(1, attempts)):
            duration = move_duration(
                max(1, distance(current, command)),
                max(40, int(speed)), minimum_ms)
            current = self._execute_pose(
                command, duration, FACTORY_PICK_TOLERANCE,
                allow_gripper_contact)
            lag = [
                target[index] - current[index] for index in range(1, 6)
            ]
            if max(abs(value) for value in lag) <= 3:
                break
            for offset, index in enumerate(range(1, 6)):
                command[index] = int(clamp(
                    command[index] + lag[offset],
                    limits[index][0], limits[index][1]))
        return current

    def _guidance_move_delta(
            self, current, limits, delta5, delta2, phase):
        target = list(current)
        target[4] = int(clamp(
            current[4] + int(delta5),
            limits[4][0], limits[4][1]))
        target[1] = int(clamp(
            current[1] + int(delta2),
            limits[1][0], limits[1][1]))
        if target == current:
            return current, (0, 0), time.monotonic()
        max_delta = max(
            abs(target[4] - current[4]),
            abs(target[1] - current[1]))
        speed = max(1.0, float(
            self.get_parameter('grasp_guidance_speed').value))
        minimum = int(
            self.get_parameter('grasp_guidance_min_duration_ms').value)
        duration_ms = move_duration(max_delta, speed, minimum)
        arm_tolerance = int(
            self.get_parameter('grasp_guidance_arm_tolerance').value)
        updated = self._execute_pose(
            target, duration_ms, arm_tolerance, False)
        # Timestamp the sample window *after* the arm action has completed and
        # the image has settled. Sampling from the motion start can consume an
        # in-motion frame and make a correct correction look invalid.
        started = self._settle_grasp_camera()
        moved5 = updated[4] - current[4]
        moved2 = updated[1] - current[1]
        self._guidance_log(
            '%s id5 %+d->%+d id2 %+d->%+d pose=%s' % (
                phase, int(delta5), moved5, int(delta2), moved2, updated))
        return updated, (moved5, moved2), started

    def _estimate_jacobian(
            self, current, limits, target, phase, probe_pulses=None,
            views=None):
        if probe_pulses is None:
            probe = int(
                self.get_parameter('grasp_guidance_probe_pulses').value)
        else:
            probe = int(probe_pulses)
        if probe <= 0:
            raise RuntimeError('grasp guidance probe must be positive')
        sample_timeout = float(
            self.get_parameter('grasp_sample_timeout').value)

        def usable_probe(index):
            if current[index] + probe <= limits[index][1]:
                return probe
            if current[index] - probe >= limits[index][0]:
                return -probe
            raise RuntimeError(
                '%s cannot probe %s within safe limits' % (
                    phase, 'ID5' if index == 4 else 'ID2'))

        probe5 = usable_probe(4)
        probe2 = usable_probe(1)
        before = current[:]
        self._append_spatial_view(views, before, target)
        posed, moved, started = self._guidance_move_delta(
            current, limits, probe5, 0, phase + '-probe5')
        target1 = self._wait_grasp_sample(
            started, sample_timeout, min_stable=2)
        if target1 is None or abs(moved[0]) < 3:
            try:
                self._execute_pose(before, 300, 10, False)
            except Exception:
                pass
            raise RuntimeError(
                '%s ID5 probe unusable: moved=%d target=%s' % (
                    phase, moved[0], target1 is not None))
        self._append_spatial_view(views, posed, target1)
        before2 = posed[:]
        posed2, moved2, started2 = self._guidance_move_delta(
            posed, limits, 0, probe2, phase + '-probe2')
        target2 = self._wait_grasp_sample(
            started2, sample_timeout, min_stable=2)
        if target2 is None or abs(moved2[1]) < 3:
            try:
                duration = move_duration(
                    distance(before, before2), float(
                        self.get_parameter('grasp_guidance_speed').value),
                    300)
                self._execute_pose(before, duration, 10, False)
            except Exception:
                pass
            raise RuntimeError(
                '%s ID2 probe unusable: moved=%d target=%s' % (
                    phase, moved2[1], target2 is not None))
        self._append_spatial_view(views, posed2, target2)
        jacobian = visual_jacobian(
            target1.u - target.u, target1.v - target.v, moved[0],
            target2.u - target1.u, target2.v - target1.v, moved2[1])
        determinant = (
            jacobian[0] * jacobian[3]
            - jacobian[1] * jacobian[2])
        self._guidance_log(
            '%s jacobian a=%.3f b=%.3f c=%.3f d=%.3f det=%.3f' % (
                phase, jacobian[0], jacobian[1],
                jacobian[2], jacobian[3], determinant))
        return posed2, target2, jacobian

    def _restore_guidance_pose(self, pose, current=None):
        speed = max(1.0, float(
            self.get_parameter('grasp_guidance_speed').value))
        if current is None:
            state = self._get_arm_state()
            current = (
                [int(value) for value in state.positions]
                if state is not None else pose)
        duration = move_duration(distance(current, pose), speed, 300)
        return self._execute_pose(
            pose, duration,
            int(self.get_parameter('grasp_guidance_arm_tolerance').value),
            False)

    def _center_visual_target(
            self, current, limits, target, jacobian, config,
            max_iterations, phase, require_converged=True, desired=None,
            views=None):
        if desired is None:
            desired_u = config.center_u
            desired_v = config.center_v
        else:
            desired_u, desired_v = desired
        sample_timeout = float(
            self.get_parameter('grasp_sample_timeout').value)
        for iteration in range(1, max_iterations + 1):
            if self.stop_event.is_set():
                raise RuntimeError('stopped')
            self._append_spatial_view(views, current, target)
            du = target.u - desired_u
            dv = target.v - desired_v
            self._guidance_log(
                '%s iter=%d target=(%.1f,%.1f) area=%.1f '
                'du=%+.1f dv=%+.1f pose=%s' % (
                    phase, iteration, target.u, target.v,
                    target.area, du, dv, current))
            if (abs(du) <= config.tolerance_u
                    and abs(dv) <= config.tolerance_v):
                self._guidance_log(
                    '%s converged du=%+.1f dv=%+.1f pose=%s' % (
                        phase, du, dv, current))
                return current, target, du, dv, True
            delta5, delta2, valid = jacobian_step(
                du, dv, jacobian, config)
            if not valid or (delta5 == 0 and delta2 == 0):
                message = (
                    '%s cannot compute correction du=%+.1f dv=%+.1f' % (
                        phase, du, dv))
                if require_converged:
                    raise RuntimeError(message)
                self._guidance_log(message)
                return current, target, du, dv, False
            before_pose = current[:]
            current, _, started = self._guidance_move_delta(
                current, limits, delta5, delta2,
                '%s-iter%d' % (phase, iteration))
            next_target = self._wait_grasp_sample(
                started, sample_timeout, min_stable=2)
            if phase == 'high-coarse' and next_target is not None:
                jump = ((next_target.u-target.u)**2 + (next_target.v-target.v)**2)**.5
                if jump > 45:
                    raise RuntimeError(
                        'high target jumped %.1f px; refusing to follow a different object' % jump)
            if next_target is None:
                self._guidance_log(
                    '%s target lost after correction %d; restoring pose %s' % (
                        phase, iteration, before_pose))
                current = self._restore_guidance_pose(before_pose, current)
                restored_after = self._settle_grasp_camera()
                restored_target = self._wait_grasp_sample(
                    restored_after, sample_timeout, min_stable=1)
                if restored_target is None:
                    raise RuntimeError(
                        '%s target lost after correction %d and restore' % (
                            phase, iteration))
                half_config = GuidanceConfig(
                    center_u=config.center_u,
                    center_v=config.center_v,
                    tolerance_u=config.tolerance_u,
                    tolerance_v=config.tolerance_v,
                    max_step=max(1, config.max_step // 2),
                    min_jacobian_determinant=config.min_jacobian_determinant,
                )
                retry5, retry2, retry_valid = jacobian_step(
                    du, dv, jacobian, half_config)
                self._guidance_log(
                    '%s retry half-step id5=%+d id2=%+d valid=%s' % (
                        phase, retry5, retry2, retry_valid))
                if not retry_valid or (retry5 == 0 and retry2 == 0):
                    raise RuntimeError(
                        '%s target lost and half-step is unusable' % phase)
                current, _, retry_started = self._guidance_move_delta(
                    current, limits, retry5, retry2,
                    '%s-retry%d' % (phase, iteration))
                retry_target = self._wait_grasp_sample(
                    retry_started, sample_timeout, min_stable=2)
                if retry_target is None:
                    self._guidance_log(
                        '%s half-step lost target; restoring pose' % phase)
                    current = self._restore_guidance_pose(before_pose, current)
                    raise RuntimeError(
                        '%s target lost after correction and half-step retry' %
                        phase)
                target = retry_target
                self._append_spatial_view(views, current, target)
                continue
            target = next_target
            self._append_spatial_view(views, current, target)
        du = target.u - desired_u
        dv = target.v - desired_v
        converged = (
            abs(du) <= config.tolerance_u
            and abs(dv) <= config.tolerance_v)
        if require_converged and not converged:
            raise RuntimeError(
                '%s did not converge: du=%+.1f dv=%+.1f' % (
                    phase, du, dv))
        return current, target, du, dv, converged

    def _spatial_low_align(
            self, current, limits, target, observations, arm_speed):
        """Move the gripper to the calibrated object point in the arm frame.

        The reference point in the gripper frame comes from the factory low
        view in which the jaws straddle the middle of the block. Pixel
        centering alone leaves the wrist/elbow free, so this step keeps the
        gripper geometry while translating the jaws onto the localized target.
        """
        if (self.camera_calibration is None
                or self.grasp_reference_pose is None
                or self.grasp_point_gripper is None):
            return None
        min_views = int(
            self.get_parameter('grasp_spatial_min_views').value)
        max_rms = float(
            self.get_parameter('grasp_spatial_max_rms_px').value)
        min_angle = float(
            self.get_parameter('grasp_spatial_min_ray_angle_deg').value)
        tolerance_mm = float(
            self.get_parameter('grasp_spatial_tolerance_mm').value)
        max_iterations = max(1, int(
            self.get_parameter('grasp_spatial_iterations').value))
        sample_timeout = float(
            self.get_parameter('grasp_sample_timeout').value)

        clearance = max(0.0, float(
            self.get_parameter('grasp_spatial_clearance_m').value))
        grasp_z_offset = 0.0
        offsets = [clearance] + [grasp_z_offset] * max_iterations
        estimate = self._spatial_estimate(observations)
        if (estimate is None or estimate.views < min_views
                or not estimate.usable(max_rms, min_angle)):
            self._log_spatial_estimate('low-reject-0', estimate)
            return None
        reference_target = [
            float(value) for value in self.get_parameter(
                'grasp_reference_target').value
        ]
        reference_delta = sum(
            (estimate.point[index] - reference_target[index]) ** 2
            for index in range(3)) ** 0.5
        deadband = max(0.0, float(
            self.get_parameter('grasp_spatial_deadband_m').value))
        self._guidance_log(
            'spatial reference_check delta=%.1fmm deadband=%.1fmm' % (
                reference_delta * 1000.0, deadband * 1000.0))
        if reference_delta <= deadband:
            goal = list(self.grasp_reference_pose)
            goal[0] = int(self.grasp_reference_pose[0])
            duration = move_duration(
                distance(current, goal), min(arm_speed, 120), 500)
            current = self._execute_pose(
                goal, duration, FACTORY_PICK_TOLERANCE, True)
            lag = {
                index: goal[index] - current[index]
                for index in (1, 2, 3, 4)
            }
            if max(abs(value) for value in lag.values()) > 2:
                command = list(goal)
                for index, value in lag.items():
                    command[index] = int(clamp(
                        goal[index] + value,
                        limits[index][0], limits[index][1]))
                current = self._execute_pose(
                    command, 500, FACTORY_PICK_TOLERANCE, True)
                self._guidance_log(
                    'spatial-reference tracking compensation=%s pose=%s' % (
                        lag, current))
            after_move = self._settle_grasp_camera()
            next_target = self._wait_grasp_sample(
                after_move, sample_timeout, min_stable=1)
            self._guidance_log(
                'spatial-reference pose=%s target=%s' % (
                    current,
                    'not_visible' if next_target is None else
                    '(%.1f,%.1f) area=%.0f' % (
                        next_target.u, next_target.v, next_target.area)))
            if next_target is None:
                raise RuntimeError(
                    'target not visible at calibrated reference grasp pose')
            return current, next_target, estimate

        error_mm = float('inf')
        compensation = {index: 0 for index in (1, 2, 3, 4)}
        aligned_roll = int(self.grasp_reference_pose[5])
        for attempt, z_offset in enumerate(offsets, start=1):
            self._log_spatial_estimate(
                'low-ik-%d' % attempt, estimate)
            solve_target = (
                estimate.point[0],
                estimate.point[1],
                estimate.point[2] + z_offset,
            )
            solved = solve_grasp_pose(
                self.kinematics,
                solve_target,
                self.grasp_reference_pose,
                limits,
                self.grasp_point_gripper,
                regularization_weight=0.04)
            self._guidance_log(
                'spatial-ik iter=%d z_offset=%.0fmm valid=%s pose=%s '
                'local_error=%.2fmm tilt=%.2fdeg' % (
                    attempt, z_offset * 1000.0, solved.valid,
                    list(solved.pose),
                    solved.local_error_mm, solved.tilt_deg))
            if not solved.valid:
                raise RuntimeError(
                    'spatial grasp-pose solve rejected: '
                    'local error %.1f mm, tilt %.1f deg; target xyz=%s, '
                    'check block location against reference %s' % (
                        solved.local_error_mm, solved.tilt_deg,
                        tuple(round(x, 4) for x in estimate.point), reference_target))
            goal = list(solved.pose)
            goal[0] = int(self.grasp_reference_pose[0])
            goal[5] = aligned_roll
            move_speed = min(arm_speed, 120) if z_offset <= 0.0 else arm_speed
            command = list(goal)
            for index in (1, 2, 3, 4):
                command[index] = int(clamp(
                    goal[index] + compensation[index],
                    limits[index][0], limits[index][1]))
            duration = move_duration(
                distance(current, command), move_speed, 500)
            current = self._execute_pose(
                command, duration, FACTORY_PICK_TOLERANCE, True)
            tracking = {
                index: goal[index] - current[index]
                for index in (1, 2, 3, 4)
            }
            for index, value in tracking.items():
                compensation[index] = int(clamp(
                    compensation[index] + value, -12, 12))
            if any(abs(value) > 2 for value in tracking.values()):
                self._guidance_log(
                    'spatial tracking goal=%s command=%s actual=%s lag=%s' % (
                        goal, command, current, tracking))
            after_move = self._settle_grasp_camera()
            next_target = self._wait_grasp_sample(
                after_move, sample_timeout, min_stable=1)
            if next_target is not None:
                target = next_target
                self._append_spatial_view(
                    observations, current, target)
                refined = self._spatial_estimate(observations)
                # Close views can partially occlude the block and move its
                # colour centroid. Keep the multi-view estimate from farther
                # away unless the new view genuinely tightens the fit.
                if (refined is not None and refined.usable(max_rms, min_angle)
                        and refined.rms_px <= estimate.rms_px
                        and sum(
                            (refined.point[index] - estimate.point[index]) ** 2
                            for index in range(3)) ** 0.5 <= 0.025):
                    estimate = refined
            verify_pose = list(current)
            verify_pose[5] = int(self.grasp_reference_pose[5])
            local = self.kinematics.point_in_gripper(
                verify_pose, solve_target)
            error_mm = 1000.0 * sum(
                (local[index] - self.grasp_point_gripper[index]) ** 2
                for index in range(3)
            ) ** 0.5
            self._guidance_log(
                'spatial-verify iter=%d pose=%s target=%s '
                'local_error=%.2fmm next_visible=%s' % (
                    attempt, current,
                    'not_visible' if next_target is None else
                    '(%.1f,%.1f) area=%.0f' % (
                        next_target.u, next_target.v, next_target.area),
                    error_mm, next_target is not None))
            if z_offset > 0.0 and attempt == 1 and next_target is None:
                raise RuntimeError(
                    'target not visible at high-clearance pose; '
                    'aborting to avoid blind descent')
            if z_offset > 0.0 and attempt == 1 and next_target is not None:
                # High-clearance image-based closed-loop centering: refine
                # target horizontal (x, y) using camera pixel error at +45mm
                # so the cube sits strictly between the jaws before descent.
                ref_u, ref_v = 160.0, 186.0
                for servo_iter in range(1, 4):
                    du = float(next_target.u) - ref_u
                    dv = float(next_target.v) - ref_v
                    self._guidance_log(
                        'high-servo iter=%d target=(%.1f,%.1f) du=%+.1f dv=%+.1f' % (
                            servo_iter, next_target.u, next_target.v, du, dv))
                    if abs(du) <= 6.0 and abs(dv) <= 8.0:
                        break
                    # Move along the arm's radial direction (x/r, y/r) and
                    # lateral direction (-y/r, x/r) in the robot base frame.
                    import math
                    px, py, pz = estimate.point
                    r = max(1e-6, math.hypot(px, py))
                    rx, ry = px / r, py / r
                    shift_fwd = clamp(-dv * 0.00035, -0.012, 0.012)
                    shift_lat = clamp(-du * 0.00045, -0.012, 0.012)
                    dx = shift_fwd * rx + shift_lat * (-ry)
                    dy = shift_fwd * ry + shift_lat * rx
                    new_pt = (px + dx, py + dy, pz)
                    servo_solve = solve_grasp_pose(
                        self.kinematics,
                        (new_pt[0], new_pt[1], new_pt[2] + z_offset),
                        self.grasp_reference_pose,
                        limits,
                        self.grasp_point_gripper,
                        regularization_weight=0.04)
                    if not servo_solve.valid:
                        break
                    estimate = type(estimate)(
                        point=new_pt,
                        rms_px=estimate.rms_px,
                        max_ray_angle_rad=estimate.max_ray_angle_rad,
                        views=estimate.views,
                    )
                    s_goal = list(servo_solve.pose)
                    s_goal[0] = int(self.grasp_reference_pose[0])
                    s_goal[5] = aligned_roll
                    current = self._move_pose_precise(
                        current, s_goal, limits,
                        speed=min(arm_speed, 100), minimum_ms=450, attempts=2)
                    s_after = self._settle_grasp_camera()
                    s_tgt = self._wait_grasp_sample(
                        s_after, sample_timeout, min_stable=1)
                    if s_tgt is None:
                        break
                    next_target = s_tgt
                    target = s_tgt
                final_du = float(next_target.u) - ref_u
                final_dv = float(next_target.v) - ref_v
                if abs(final_du) > 10.0 or abs(final_dv) > 12.0:
                    raise RuntimeError(
                        'high-servo did not centre cube before descent '
                        '(du=%+.1f dv=%+.1f); aborting to avoid pressing cube' % (
                            final_du, final_dv))
                current = self._align_gripper_roll(current, limits)
                aligned_roll = int(current[5])
            if z_offset <= 0.0 and error_mm <= tolerance_mm:
                return current, (next_target or target), estimate
            if z_offset <= 0.0 and next_target is None and attempt == len(offsets):
                # High-clearance view already confirmed the target and the jaws
                # may occlude the camera at the final grasp height.
                return current, target, estimate
        # Spatial corrections still leave the target outside the calibrated
        # jaw region: do not close blindly.
        raise RuntimeError(
            'spatial grasp alignment did not reach jaw centre '
            '(%.1f mm remaining)' % error_mm)

    def _verify_reference_view(
            self, current, limits, target, observations):
        """Check the cube-to-jaws image relation against the approved view.

        The gripper fingers occupy fixed positions in the wrist camera.  The
        calibrated reference view therefore gives a direct visual criterion:
        a correctly centred cube appears at the recorded pixel centre, between
        the fixed fingers.  If the spatial solve is a few pixels off, use the
        measured local visual Jacobian for a short closed-loop correction.
        """
        reference_u = float(
            self.get_parameter('grasp_reference_image_u').value)
        reference_v = float(
            self.get_parameter('grasp_reference_image_v').value)
        tolerance = float(
            self.get_parameter('grasp_view_tolerance_px').value)
        du = target.u - reference_u
        dv = target.v - reference_v
        self._guidance_log(
            'visual-relation target=(%.1f,%.1f) reference=(%.1f,%.1f) '
            'du=%+.1f dv=%+.1f tolerance=%.1fpx' % (
                target.u, target.v, reference_u, reference_v,
                du, dv, tolerance))
        if abs(du) > tolerance or abs(dv) > tolerance:
            self._guidance_log(
                'visual-relation correcting using measured ID5/ID4 Jacobian')
            probe = max(4, int(
                self.get_parameter('grasp_view_probe_pulses').value))
            sample_timeout = float(
                self.get_parameter('grasp_sample_timeout').value)
            arm_speed = int(self.get_parameter('arm_speed').value)
            columns = {}
            # Measure the actual image-plane effect of base yaw and shoulder
            # pitch at the low pose. ID 5 moves the image horizontally, while
            # ID 4 moves it vertically and changes the retreat distance.
            for joint in (4, 3):
                start_pose = current[:]
                start_target = target
                measured = None
                for direction in (1, -1):
                    delta = direction * probe
                    candidate = start_pose[:]
                    candidate[joint] = int(clamp(
                        candidate[joint] + delta,
                        limits[joint][0], limits[joint][1]))
                    if candidate[joint] == start_pose[joint]:
                        continue
                    after_pose = self._move_pose_precise(
                        current, candidate, limits,
                        speed=min(arm_speed, 100), minimum_ms=500,
                        attempts=2)
                    settled = self._settle_grasp_camera()
                    after_target = self._wait_grasp_sample(
                        settled, sample_timeout, min_stable=1)
                    moved = after_pose[joint] - current[joint]
                    if after_target is not None and abs(moved) >= 3:
                        measured = (
                            moved, after_target, after_pose)
                        break
                    current = self._move_pose_precise(
                        after_pose, start_pose, limits,
                        speed=min(arm_speed, 100), minimum_ms=500,
                        attempts=2)
                    restored_after = self._settle_grasp_camera()
                    restored = self._wait_grasp_sample(
                        restored_after, sample_timeout, min_stable=1)
                    if restored is None:
                        raise RuntimeError(
                            'target lost while probing visual relation')
                    target = restored
                    start_pose = current[:]
                    start_target = target
                if measured is None:
                    raise RuntimeError(
                        'cannot measure ID%d visual response' % (
                            5 if joint == 4 else 4))
                moved, after_target, after_pose = measured
                columns[joint] = (
                    (after_target.u - start_target.u) / moved,
                    (after_target.v - start_target.v) / moved,
                )
                current = self._move_pose_precise(
                    after_pose, start_pose, limits,
                    speed=min(arm_speed, 100), minimum_ms=500,
                    attempts=2)
                restored_after = self._settle_grasp_camera()
                restored = self._wait_grasp_sample(
                    restored_after, sample_timeout, min_stable=1)
                if restored is None:
                    raise RuntimeError(
                        'target lost after visual probe restore')
                target = restored
            a, c = columns[4]
            b, d = columns[3]
            determinant = a * d - b * c
            self._guidance_log(
                'visual-relation jacobian ID5=(%.2f,%.2f) '
                'ID4=(%.2f,%.2f) det=%.3f' % (a, c, b, d, determinant))
            if abs(determinant) < 0.05:
                raise RuntimeError(
                    'visual relation Jacobian is singular '
                    '(det=%.3f)' % determinant)
            max_iterations = max(1, int(
                self.get_parameter('grasp_view_max_iterations').value))
            for iteration in range(1, max_iterations + 1):
                du = target.u - reference_u
                dv = target.v - reference_v
                if abs(du) <= tolerance and abs(dv) <= tolerance:
                    break
                delta5 = int(round(clamp(
                    (-d * du + b * dv) / determinant, -12, 12)))
                delta4 = int(round(clamp(
                    (c * du - a * dv) / determinant, -12, 12)))
                if delta5 == 0 and delta4 == 0:
                    break
                before_pose = current[:]
                goal = list(current)
                goal[4] = int(clamp(
                    current[4] + delta5, limits[4][0], limits[4][1]))
                goal[3] = int(clamp(
                    current[3] + delta4, limits[3][0], limits[3][1]))
                current = self._move_pose_precise(
                    current, goal, limits,
                    speed=min(arm_speed, 80), minimum_ms=500, attempts=2)
                settled = self._settle_grasp_camera()
                next_target = self._wait_grasp_sample(
                    settled, sample_timeout, min_stable=1)
                self._guidance_log(
                    'visual-relation iter=%d cmd=(%+d,%+d) pose=%s '
                    'target=%s' % (
                        iteration, delta5, delta4, current,
                        'not_visible' if next_target is None else
                        '(%.1f,%.1f)' % (
                            next_target.u, next_target.v)))
                if next_target is None:
                    self._move_pose_precise(
                        current, before_pose, limits,
                        speed=min(arm_speed, 80), minimum_ms=500, attempts=2)
                    self._settle_grasp_camera()
                    raise RuntimeError(
                        'target lost during visual relation correction')
                target = next_target
        du = target.u - reference_u
        dv = target.v - reference_v
        self._guidance_log(
            'visual-relation verified pose=%s u=%.1f v=%.1f '
            'du=%+.1f dv=%+.1f width=%.0f area=%.0f' % (
                current, target.u, target.v, du, dv,
                target.width, target.area))
        if abs(du) > tolerance or abs(dv) > tolerance:
            raise RuntimeError(
                'cube is not centred between the jaws in the camera view '
                '(du=%+.1f dv=%+.1f)' % (du, dv))
        return current, target

    def _measure_cube_angle_deg(self, after_time=0.0, timeout=1.0):
        """Return cube orientation in [-45, +45] deg relative to image axes."""
        deadline = time.monotonic() + max(0.2, float(timeout))
        msg = None
        while time.monotonic() < deadline:
            if self.stop_event.is_set():
                return None
            with self.lock:
                if (self.latest_grasp_image is not None
                        and self.latest_grasp_image_time >= after_time):
                    msg = self.latest_grasp_image
                    break
            time.sleep(0.03)
        if msg is None:
            return None
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, -1)
            if msg.encoding == 'rgb8':
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            hsv = cv2.cvtColor(arr, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(
                hsv, np.array((36, 65, 40), np.uint8),
                np.array((88, 255, 255), np.uint8))
            mask |= cv2.inRange(
                hsv, np.array((36, 100, 8), np.uint8),
                np.array((88, 255, 45), np.uint8))
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                return None
            contour = max(contours, key=cv2.contourArea)
            if cv2.contourArea(contour) < 200.0:
                return None
            _, _, angle = cv2.minAreaRect(contour)
            normalized = float(angle) % 90.0
            if normalized > 45.0:
                normalized -= 90.0
            return normalized
        except Exception:
            return None

    def _align_gripper_roll(self, current, limits):
        """Rotate ID7 wrist roll so the jaws are parallel to the cube faces."""
        angle0 = self._measure_cube_angle_deg(0.0, timeout=0.6)
        if angle0 is None:
            self._guidance_log('roll-align skipped: no cube angle')
            return current
        self._guidance_log(
            'roll-align initial angle=%+.1fdeg id7=%d' % (angle0, current[5]))
        if abs(angle0) <= 6.0:
            return current
        delta = int(round(angle0 / 0.24))
        low5 = max(limits[5][0], 250)
        high5 = min(limits[5][1], 750)
        goal = list(current)
        goal[5] = int(clamp(current[5] + delta, low5, high5))
        if goal[5] == current[5]:
            return current
        current = self._execute_pose(goal, 500, FACTORY_PICK_TOLERANCE, True)
        self._settle_grasp_camera()
        self._guidance_log(
            'roll-align done id7=%d (angle=%+.1fdeg)' % (current[5], angle0))
        return current

    def _grasp_cycle_body(self):
        self._reset_guidance_log('service requested')
        self._set_gripper_camera(True)
        wait_timeout = float(
            self.get_parameter('grasp_detect_timeout').value)
        stable_required = int(
            self.get_parameter('stable_required').value)

        if self.arm_backend == 'mock':
            target = self._wait_grasp_sample(
                time.monotonic(), wait_timeout, stable_required)
            if self.stop_event.is_set():
                return
            if target is None:
                self._fail_grasp('no stable green target in gripper camera')
                return
            self.color = target.color
            self._guidance_log(
                'acquire color=%s target=(%.1f,%.1f) area=%.1f '
                'confidence=%.3f stable=%d' % (
                    target.color, target.u, target.v, target.area,
                    target.confidence, target.stable_frames))
            self._set_state(
                'VERIFYING',
                'green target acquired at (%.1f, %.1f), starting guidance' % (
                    target.u, target.v))
            for state, delay in (('GRASPING', .15), ('LIFTING', .15)):
                if self.stop_event.is_set():
                    return
                self._set_state(state, 'mock guided grasp %s' % target.color)
                time.sleep(delay)
            self._guidance_log('mock phase=done')
            with self.lock:
                self.active = False
                self.state = 'DONE'
                self.message = '%s grasped and lifted (mock)' % target.color
            self._publish_status()
            return

        state = self._get_arm_state()
        if state is None:
            self._fail_grasp('cannot read arm state before grasp')
            return
        current = [int(value) for value in state.positions]
        limits = list(zip(state.lower_limits, state.upper_limits))
        try:
            factory_pick = self.factory['grasp_front']
            if len(factory_pick) < 6:
                raise ValueError('factory pick needs 6 frames')
            high_open = [int(value) for value in factory_pick[0][1:]]
            low_open = [int(value) for value in factory_pick[1][1:]]
            high_hold = [int(value) for value in factory_pick[5][1:]]
            hold_value = int(clamp(
                max(int(factory_pick[3][1]), int(factory_pick[5][1]), 700),
                limits[0][0], limits[0][1]))
        except (KeyError, TypeError, ValueError) as exc:
            self._fail_grasp('invalid factory pick configuration: %s' % exc)
            return

        if self.stop_event.is_set():
            return
        high_pose_error = max(
            abs(current[index] - high_open[index])
            for index in (1, 2, 3, 4, 5))
        low_pose_error = max(
            abs(current[index] - low_open[index])
            for index in (1, 2, 3, 4, 5))
        gripper_open = (
            limits[0][0] <= current[0] <= low_open[0] + 60)
        arm_speed = int(self.get_parameter('arm_speed').value)
        if high_pose_error <= 80:
            self._set_state(
                'VERIFYING',
                'opening gripper and aligning to pre-grasp high pose')
            duration = move_duration(
                distance(current, high_open), arm_speed, 250)
            current = self._execute_pose(
                high_open, duration, FACTORY_PICK_TOLERANCE, True)
            self._settle_grasp_camera()
            self._guidance_log(
                'phase=ready pose=%s duration_ms=%d' % (current, duration))
        elif low_pose_error <= 80 and gripper_open:
            # A previous guided descent may have stopped low while leaving the
            # gripper open. Raise through the reverse of the same joint path
            # before requesting a new target; never start a new grasp from a
            # low pose without an explicit visual re-acquisition.
            self._set_state(
                'VERIFYING',
                'raising open gripper from low recovery pose')
            duration = move_duration(
                distance(current, high_open), arm_speed, 500)
            current = self._execute_pose(
                high_open, duration, FACTORY_PICK_TOLERANCE, True)
            self._settle_grasp_camera()
            self._guidance_log(
                'phase=recover_from_low pose=%s duration_ms=%d' % (
                    current, duration))
        else:
            self._fail_grasp(
                'arm is not at a recoverable high/low pose '
                '(high error %d, low error %d, gripper %d)' % (
                    high_pose_error, low_pose_error, current[0]))
            return

        target = self._wait_grasp_sample(
            time.monotonic(), timeout=wait_timeout,
            min_stable=stable_required)
        if self.stop_event.is_set():
            return
        if target is None:
            self._fail_grasp(
                'no stable green target in gripper camera after reaching high pose')
            return
        self.color = target.color
        self._guidance_log(
            'acquire color=%s target=(%.1f,%.1f) area=%.1f '
            'confidence=%.3f stable=%d' % (
                target.color, target.u, target.v, target.area,
                target.confidence, target.stable_frames))
        self._set_state(
            'VERIFYING',
            'green target acquired at (%.1f, %.1f), starting guidance' % (
                target.u, target.v))

        spatial_views = []
        self._set_state(
            'VERIFYING', 'coarse visual guidance at high pose')
        current, target, jacobian = self._estimate_jacobian(
            current, limits, target, 'high', views=spatial_views)
        current, target, du, dv, coarse_ok = self._center_visual_target(
            current, limits, target, jacobian, self.guide_coarse,
            max_iterations=8, phase='high-coarse',
            require_converged=False,
            desired=(self.approach_u, self.approach_v),
            views=spatial_views)
        self._guidance_log(
            'high coarse_ok=%s du=%+.1f dv=%+.1f pose=%s' % (
                coarse_ok, du, dv, current))
        if not coarse_ok:
            raise RuntimeError(
                'high-pose guidance did not reach approach window: '
                'du=%+.1f dv=%+.1f' % (du, dv))
        self._log_spatial_estimate(
            'high', self._spatial_estimate(spatial_views))

        # Carry the target's azimuth correction into the descent. Do not
        # carry the wrist-pitch probe offset: changing ID 2 mainly pitches the
        # camera and would move the wrist away from the calibrated grasp
        # geometry without moving the jaws onto the object.
        offset5 = current[4] - high_open[4]
        if self.camera_calibration is not None:
            approach_pose = [
                int(value) for value in self.get_parameter(
                    'grasp_approach_pose').value
            ]
            if len(approach_pose) != 6:
                raise RuntimeError('grasp approach pose needs six servos')
        else:
            approach_pose = list(low_open)
        low_goal = list(approach_pose)
        low_goal[4] = int(clamp(
            approach_pose[4] + offset5, limits[4][0], limits[4][1]))

        descent_steps = max(
            1, int(self.get_parameter('grasp_descent_steps').value))
        for step in range(1, descent_steps + 1):
            if self.stop_event.is_set():
                raise RuntimeError('stopped')
            remaining = descent_steps - step + 1
            step_goal = [
                int(round(
                    current[index]
                    + (low_goal[index] - current[index]) / float(remaining)))
                for index in range(6)
            ]
            step_goal[0] = low_goal[0]
            for index, (low, high) in enumerate(limits):
                step_goal[index] = int(clamp(step_goal[index], low, high))
            duration = move_duration(
                distance(current, step_goal), arm_speed, 250)
            current = self._execute_pose(
                step_goal, duration, FACTORY_PICK_TOLERANCE, True)
            started = self._settle_grasp_camera()
            self._guidance_log(
                'phase=descent step=%d/%d pose=%s duration_ms=%d' % (
                    step, descent_steps, current, duration))
            step_target = self._wait_grasp_sample(
                started, timeout=self.get_parameter(
                    'grasp_sample_timeout').value, min_stable=1)
            if step_target is None:
                est = self._spatial_estimate(spatial_views)
                if (est is not None
                        and est.views >= int(self.get_parameter('grasp_spatial_min_views').value)
                        and est.usable(
                            float(self.get_parameter('grasp_spatial_max_rms_px').value),
                            float(self.get_parameter('grasp_spatial_min_ray_angle_deg').value))):
                    self._guidance_log(
                        'descent step=%d/%d target left frame; using existing spatial estimate' % (
                            step, descent_steps))
                    break
                raise RuntimeError(
                    'green target lost during descent step %d/%d' % (
                        step, descent_steps))
            self._append_spatial_view(
                spatial_views, current, step_target)
            fraction = step / float(descent_steps)
            desired_u = (
                self.approach_u
                + (self.guide.center_u - self.approach_u) * fraction)
            desired_v = (
                self.approach_v
                + (self.guide.center_v - self.approach_v) * fraction)
            du = step_target.u - desired_u
            dv = step_target.v - desired_v
            self._guidance_log(
                'descent-verify step=%d/%d desired=(%.1f,%.1f) '
                'u=%.1f v=%.1f area=%.1f du=%+.1f dv=%+.1f' % (
                    step, descent_steps, desired_u, desired_v,
                    step_target.u, step_target.v,
                    step_target.area, du, dv))
            # The final descent pose changes the camera scale enough that the
            # high-pose Jacobian is no longer valid. Keep the target visible
            # there, then measure a fresh damped Jacobian at the low pose.
            if (self.camera_calibration is None
                    and step < descent_steps
                    and (abs(du) > self.guide_coarse.tolerance_u
                         or abs(dv) > self.guide_coarse.tolerance_v)):
                current, step_target, du, dv, _ = (
                    self._center_visual_target(
                        current, limits, step_target, jacobian,
                        self.guide_coarse, max_iterations=2,
                        phase='descent%d-correct' % step,
                        require_converged=False,
                        desired=(desired_u, desired_v),
                        views=spatial_views))
            target = step_target
            if step in (3, descent_steps):
                self._log_spatial_estimate(
                    'descent%d' % step,
                    self._spatial_estimate(spatial_views))
            self._set_state(
                'GRASPING',
                'guided descent %d/%d, du=%+.1f dv=%+.1f' % (
                    step, descent_steps, du, dv))

        latest_low = self._wait_grasp_sample(
            time.monotonic(), timeout=self.get_parameter(
                'grasp_sample_timeout').value, min_stable=2)
        if latest_low is not None:
            target = latest_low
            self._append_spatial_view(spatial_views, current, target)
        elif self._spatial_estimate(spatial_views) is None:
            raise RuntimeError('green target lost at low pre-grasp pose')
        self._set_state(
            'GRASPING', 'fine visual guidance at low pose')
        spatial_result = self._spatial_low_align(
            current, limits, target, spatial_views, arm_speed)
        if spatial_result is not None:
            current, target, estimate = spatial_result
            self._guidance_log(
                'phase=low-spatial pose=%s tcp_local_error=%.2fmm' % (
                    current, 1000.0 * sum(
                        (
                            self.kinematics.point_in_gripper(
                                current, estimate.point)[index]
                            - self.grasp_point_gripper[index]
                        ) ** 2
                        for index in range(3)
                    ) ** 0.5))
        else:
            # Fallback for an uncalibrated camera. Prefer the factory low
            # view reference rather than the old held-object pixel centre.
            current, target, jacobian = self._estimate_jacobian(
                current, limits, target, 'low',
                probe_pulses=int(
                    self.get_parameter('grasp_low_probe_pulses').value),
                views=spatial_views)
            max_iterations = int(
                self.get_parameter('grasp_guidance_max_iterations').value)
            current, target, du, dv, _ = self._center_visual_target(
                current, limits, target, jacobian, self.guide_low,
                max_iterations=max_iterations, phase='low-fine',
                require_converged=True,
                desired=(self.guide.center_u, self.guide.center_v),
                views=spatial_views)
            self._guidance_log(
                'phase=low-aligned u=%.1f v=%.1f du=%+.1f dv=%+.1f pose=%s' %
                (target.u, target.v, du, dv, current))
            current, target = self._verify_reference_view(
                current, limits, target, spatial_views)

        open_actual = current[0]
        if open_actual >= hold_value - 10:
            raise RuntimeError(
                'gripper not open before closure: %d >= %d' % (
                    open_actual, hold_value - 10))
        # Close directly to hold_value in one continuous motion. Using an
        # intermediate frame with allow_gripper_contact=True can latch
        # gripper_in_contact on normal servo lag at the midpoint and prevent
        # the final hold command from ever being sent.
        final_goal = list(current)
        final_goal[0] = hold_value
        final_duration = move_duration(
            max(1, hold_value - open_actual), arm_speed, 500)
        closing_frames = [
            [final_duration] + final_goal,
            [200] + final_goal,
        ]
        self._set_state(
            'GRASPING',
            'guided closure open %d -> hold %d' % (
                open_actual, hold_value))
        self._guidance_log(
            'phase=close_begin open=%d hold=%d pose=%s' % (
                open_actual, hold_value, current))
        result, error = self._execute_frames(
            closing_frames, FACTORY_PICK_TOLERANCE,
            allow_gripper_contact=True)
        if error:
            raise RuntimeError(error)
        if result is None or not result.success:
            raise RuntimeError(
                result.message if result is not None
                else 'guided closure failed')
        current = [int(value) for value in result.final_positions]
        self._guidance_log(
            'phase=close_complete target=%d actual=%d pose=%s' % (
                hold_value, current[0], current))
        contact_min = int(
            self.get_parameter('grasp_min_contact_pulse').value)
        if current[0] < contact_min:
            raise RuntimeError(
                'gripper reached its empty close stop (%d < %d); '
                'object was not securely between the jaws' % (
                    current[0], contact_min))
        after_close = self._settle_grasp_camera()
        final_visual = self._wait_grasp_sample(
            after_close, timeout=min(
                0.5, float(self.get_parameter(
                    'grasp_sample_timeout').value)),
            min_stable=1)
        if final_visual is not None:
            self._guidance_log(
                'phase=close_verify u=%.1f v=%.1f area=%.1f' % (
                    final_visual.u, final_visual.v, final_visual.area))
        else:
            self._guidance_log(
                'phase=close_verify target=not_visible')

        lift_goal = list(current)
        lift_goal[0] = int(clamp(
            current[0] + 40, limits[0][0], limits[0][1]))
        lift_goal[1] = current[1]
        lift_goal[2] = high_hold[2]
        lift_goal[3] = high_hold[3]
        lift_goal[4] = current[4]
        lift_goal[5] = current[5]
        lift_steps = max(
            1, int(self.get_parameter('grasp_lift_steps').value))
        for step in range(1, lift_steps + 1):
            if self.stop_event.is_set():
                raise RuntimeError('stopped')
            remaining = lift_steps - step + 1
            step_goal = list(current)
            for index in (2, 3, 5):
                step_goal[index] = int(round(
                    current[index]
                    + (lift_goal[index] - current[index]) / float(remaining)))
            duration = move_duration(
                distance(current, step_goal), arm_speed, 250)
            started = time.monotonic()
            current = self._execute_pose(
                step_goal, duration, FACTORY_PICK_TOLERANCE, True)
            started = self._settle_grasp_camera()
            self._guidance_log(
                'phase=lift step=%d/%d pose=%s duration_ms=%d' % (
                    step, lift_steps, current, duration))
            lift_target = self._wait_grasp_sample(
                started, timeout=min(
                    0.6, float(self.get_parameter(
                        'grasp_sample_timeout').value)),
                min_stable=1)
            if lift_target is not None:
                du, dv = guidance_error(
                    lift_target.u, lift_target.v, self.guide)
                self._guidance_log(
                    'phase=lift_verify step=%d/%d u=%.1f v=%.1f '
                    'area=%.1f du=%+.1f dv=%+.1f' % (
                        step, lift_steps, lift_target.u, lift_target.v,
                        lift_target.area, du, dv))
            else:
                self._guidance_log(
                    'phase=lift_verify step=%d/%d target=not_visible' % (
                        step, lift_steps))
                if step == lift_steps:
                    raise RuntimeError(
                        'object is not visible in the gripper after lift; '
                        'refusing to report a successful grasp')
            if step == lift_steps:
                held_min = float(
                    self.get_parameter('grasp_held_min_area').value)
                if lift_target is None or lift_target.area < held_min:
                    raise RuntimeError(
                        'object was not retained in the gripper after lift '
                        '(visible area %.0f < %.0f)' % (
                            0.0 if lift_target is None else lift_target.area,
                            held_min))
            self._set_state(
                'LIFTING', 'guided lift %d/%d' % (step, lift_steps))

        self._guidance_log('phase=done pose=%s' % current)
        with self.lock:
            self.active = False
            self.state = 'DONE'
            self.message = (
                '%s guided grasp complete; holding at high pose' %
                self.color)
        self._publish_status()

    def _action_goal(self, frames, tolerance=3, allow_gripper_contact=False):
        goal = ExecuteTrajectory.Goal()
        goal.tolerance = int(tolerance)
        goal.allow_gripper_contact = bool(allow_gripper_contact)
        for row in frames:
            frame = ArmFrame()
            frame.duration_ms = int(row[0])
            frame.positions = [int(value) for value in row[1:]]
            goal.frames.append(frame)
        return goal

    def _on_feedback(self, wrapped):
        feedback = wrapped.feedback
        with self.lock:
            self.arm_frame = int(feedback.current_frame)
            self.arm_total = int(feedback.total_frames)
        self._publish_status()

    def _dispatch_arm(self):
        while True:
            try:
                pending, send = self._arm_requests.get_nowait()
            except Empty:
                return
            if pending.set_running_or_notify_cancel():
                try:
                    pending.set_result(send())
                except Exception as exc:
                    pending.set_exception(exc)

    def _arm_request(self, send):
        # Called only by the task worker. Never spin a second executor.
        pending = Future()
        self._arm_requests.put((pending, send))
        self._arm_guard.trigger()
        try:
            return pending.result(timeout=2.)
        except DispatchTimeout:
            pending.cancel()
            raise RuntimeError('arm request dispatch timeout')

    def _execute_frames(
            self, frames, tolerance=3, allow_gripper_contact=False):
        if not self.arm_client.wait_for_server(timeout_sec=3.0):
            return None, 'arm action server unavailable'
        self.current_done.clear()
        goal = self._action_goal(frames, tolerance, allow_gripper_contact)

        def submit():
            if self.stop_event.is_set():
                return None
            return self.arm_client.send_goal_async(
                goal, feedback_callback=self._on_feedback)

        goal_future = self._arm_request(submit)
        if goal_future is None:
            return None, 'stopped before arm goal submission'
        deadline = time.monotonic() + 5.0
        while not goal_future.done() and time.monotonic() < deadline:
            time.sleep(.01)
        if not goal_future.done():
            def cancel_late(future):
                handle = future.result()
                if handle is not None and handle.accepted:
                    handle.cancel_goal_async()
            goal_future.add_done_callback(cancel_late)
            return None, 'arm goal submission timeout; execution unknown, not resent'
        handle = goal_future.result()
        if handle is None or not handle.accepted:
            return None, 'arm goal rejected'
        self.action_handle = handle
        try:
            result_future = self._arm_request(handle.get_result_async)
            deadline = time.monotonic() + sum(row[0] for row in frames)/1000 + 5 + len(frames)
            cancel_sent = False
            while not result_future.done():
                if self.stop_event.is_set() and not cancel_sent:
                    self._arm_request(handle.cancel_goal_async)
                    cancel_sent = True
                if time.monotonic() >= deadline:
                    if not cancel_sent:
                        self._arm_request(handle.cancel_goal_async)
                    return None, 'arm result timeout; cancellation requested, not resent'
                time.sleep(.02)
            return result_future.result().result, ''
        finally:
            self.action_handle = None

    def _get_arm_state(self):
        if not self.state_client.wait_for_service(timeout_sec=3.0):
            return None
        future = self.state_client.call_async(GetArmState.Request())
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            if self.stop_event.is_set():
                return None
            time.sleep(.02)
        if not future.done() or future.result() is None or not future.result().success:
            return None
        return future.result().state

    def _plan(self, preset, current, limits):
        cfg = {
            'name': preset,
            'speed': int(self.get_parameter('arm_speed').value),
            'points': self.points,
            'factory': self.factory[preset],
        }
        return trajectory(cfg, current, limits)

    def _arm_cycle(self, color):
        try:
            self._arm_cycle_body(color)
        finally:
            self._set_gripper_camera(False)

    def _arm_cycle_body(self, color):
        self.stop_event.clear()
        try:
            if self.arm_backend == 'mock':
                for state, delay in (
                    ('ARM_READY', .12), ('GRASPING', .15),
                    ('LIFTING', .12), ('TRANSFER', .12),
                    ('PLACING', .15), ('VERIFYING', .12),
                ):
                    if self.stop_event.is_set():
                        self._set_state('IDLE', 'cycle cancelled')
                        return
                    self._set_state(state, 'mock arm cycle: %s' % color)
                    time.sleep(delay)
                self.active = False
                self._set_state(
                    'DONE', '%s picked and placed (mock arm)' % color)
                return
            if self.arm_backend != 'ros':
                self.active = False
                self._set_state('FAULT', 'arm backend disabled')
                return
            state = self._get_arm_state()
            if state is None:
                self.active = False
                self._set_state('FAULT', 'cannot read arm state')
                return
            current = [int(value) for value in state.positions]
            limits = list(zip(state.lower_limits, state.upper_limits))
            place = self.bin_map.get(color)
            if place is None:
                self.active = False
                self._set_state('FAULT', 'no destination for color %s' % color)
                return
            sequence = [
                ('pick_init', 'ARM_READY'),
                ('pick', 'GRASPING'),
                ('pick', 'LIFTING'),  # Completed by the same multi-frame pick.
                (place, 'TRANSFER'),
                (place, 'PLACING'),
                ('pick_init', 'VERIFYING'),
            ]
            executed = []
            for preset, display_state in sequence:
                if self.stop_event.is_set():
                    self._set_state('IDLE', 'arm cycle cancelled')
                    return
                if display_state == 'LIFTING' and 'pick' in executed:
                    continue
                if display_state == 'PLACING' and place in executed:
                    continue
                self._set_state(display_state, 'executing %s' % preset)
                frames = self._plan(preset, current, limits)
                tolerance = (
                    FACTORY_PICK_TOLERANCE if preset == 'pick' else 3)
                result, error = self._execute_frames(
                    frames, tolerance, allow_gripper_contact=(preset == 'pick'))
                if self.stop_event.is_set():
                    self._set_state('IDLE', 'arm cycle cancelled')
                    return
                if error:
                    self.active = False
                    self._set_state('FAULT', error)
                    return
                if not result.success:
                    self.active = False
                    self._set_state(
                        'FAULT', result.message or 'arm action failed')
                    return
                current = [int(value) for value in result.final_positions]
                executed.append(preset)
            self.active = False
            self._set_state(
                'DONE', '%s picked and placed automatically' % color)
        except Exception as exc:
            self.active = False
            self._set_state('FAULT', 'task exception: %s' % exc)

    def destroy_node(self):
        self.stop_event.set()
        self._zero()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TaskNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
