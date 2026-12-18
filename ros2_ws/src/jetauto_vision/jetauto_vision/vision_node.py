"""Detect red/green/blue blocks and publish stable image-space targets."""

import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from jetauto_task_interfaces.msg import VisionTarget

from .detector import annotate, detect_target


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.declare_parameter('image_topic', '/vision/image_raw')
        self.declare_parameter('target_topic', '/vision/target')
        self.declare_parameter('debug_image_topic', '/vision/debug_image')
        self.declare_parameter('publish_debug_image', False)
        self.declare_parameter('debug_fps', 2.0)
        self.declare_parameter('min_area', 250.0)
        self.declare_parameter('max_area_fraction', 0.45)
        self.declare_parameter('min_fill', 0.30)
        self.declare_parameter('min_dimension', 10)
        self.declare_parameter('min_confidence', 0.70)
        self.declare_parameter('max_aspect', 3.0)
        self.declare_parameter('stable_distance_px', 35.0)
        self.declare_parameter('enabled_colors', ['red', 'green', 'blue'])
        self.declare_parameter('roi_x_min', 0)
        self.declare_parameter('roi_y_min', 0)
        self.declare_parameter('roi_x_max', 640)
        self.declare_parameter('roi_y_max', 480)
        self.declare_parameter('grasp_u', 320.0)
        self.declare_parameter('grasp_v', 240.0)
        self.declare_parameter('grasp_tolerance_px', 35.0)
        self.high_gripper_view = False
        if self.declare_parameter('filter_gripper_chassis', False).value:
            from jetauto_arm_interfaces.msg import ArmState
            from rclpy.qos import qos_profile_sensor_data
            self.high_gripper_view = True
            self.arm_sub = self.create_subscription(
                ArmState, '/arm/state', self._arm_pose, qos_profile_sensor_data)
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(
            VisionTarget, str(self.get_parameter('target_topic').value), 5)
        self.debug_publisher = self.create_publisher(
            Image, str(self.get_parameter('debug_image_topic').value), 1)
        self.subscription = self.create_subscription(
            Image, str(self.get_parameter('image_topic').value),
            self._image_callback, 2)
        self.last_color = ''
        self.last_u = 0.0
        self.last_v = 0.0
        self.stable = 0
        self.frame_count = 0
        self.last_debug_time = 0.0

    def _arm_pose(self, state):
        if not state.online:
            return
        pose = dict(zip(state.servo_ids, state.positions))
        if 3 not in pose or 4 not in pose:
            return
        high = pose[3] <= 110 and pose[4] >= 500
        if high != self.high_gripper_view:
            self.high_gripper_view = high
            self.last_color = ''
            self.stable = 0

    def _image_callback(self, message):
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error('Image conversion failed: %s' % exc)
            return
        height, width = image.shape[:2]
        roi = (
            int(self.get_parameter('roi_x_min').value),
            int(self.get_parameter('roi_y_min').value),
            min(width, int(self.get_parameter('roi_x_max').value)),
            min(height, int(self.get_parameter('roi_y_max').value)),
        )
        enabled = list(self.get_parameter('enabled_colors').value)
        detection = detect_target(
            image,
            min_area=float(self.get_parameter('min_area').value),
            max_area_fraction=float(
                self.get_parameter('max_area_fraction').value),
            min_fill=float(self.get_parameter('min_fill').value),
            min_dimension=int(self.get_parameter('min_dimension').value),
            enabled_colors=enabled,
            roi=roi, high_gripper_view=self.high_gripper_view,
            min_confidence=float(self.get_parameter('min_confidence').value),
            max_aspect=float(self.get_parameter('max_aspect').value),
        )
        if detection is None:
            self.last_color = ''
            self.stable = 0
        else:
            jump = (
                (detection.u - self.last_u) ** 2
                + (detection.v - self.last_v) ** 2
            ) ** 0.5
            if detection.color == self.last_color and jump <= float(
                    self.get_parameter('stable_distance_px').value):
                self.stable += 1
            else:
                self.stable = 1
            self.last_color = detection.color
            self.last_u, self.last_v = detection.u, detection.v

        target = VisionTarget()
        target.stamp = message.header.stamp
        target.valid = detection is not None
        target.frame_width = int(width)
        target.frame_height = int(height)
        target.color = detection.color if detection is not None else ''
        if detection is not None:
            target.u = detection.u
            target.v = detection.v
            target.width = detection.width
            target.height = detection.height
            target.area = detection.area
            target.confidence = detection.confidence
            target.stable_frames = int(self.stable)
        self.publisher.publish(target)

        self.frame_count += 1
        debug_fps = max(0.0, float(self.get_parameter('debug_fps').value))
        now = time.monotonic()
        if (self.get_parameter('publish_debug_image').value
                and debug_fps > 0
                and (self.last_debug_time == 0.0
                     or now - self.last_debug_time >= 1.0 / debug_fps)):
            self.last_debug_time = now
            output = annotate(
                image, detection,
                grasp_u=self.get_parameter('grasp_u').value,
                grasp_v=self.get_parameter('grasp_v').value,
                tolerance=self.get_parameter('grasp_tolerance_px').value,
            )
            debug = self.bridge.cv2_to_imgmsg(output, encoding='bgr8')
            debug.header = message.header
            self.debug_publisher.publish(debug)


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
