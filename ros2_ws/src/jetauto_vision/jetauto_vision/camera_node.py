"""Publish the Jetson V4L2 USB camera image on a ROS 2 topic."""

import array
import socket
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool


class CameraNode(Node):
    @staticmethod
    def _decode_fourcc(value):
        raw = int(value)
        if raw <= 0:
            return 'unknown'
        text = ''.join(
            chr((raw >> (8 * index)) & 0xff) for index in range(4))
        return text if all(32 <= ord(char) < 127 for char in text) else 'unknown'

    def __init__(self):
        super().__init__('camera_node')
        self.declare_parameter('video_device', '/dev/video0')
        self.declare_parameter('width', 320)
        self.declare_parameter('height', 240)
        self.declare_parameter('fps', 15.0)
        self.declare_parameter('pixel_format', 'YUYV')
        self.declare_parameter('capture_backend', 'opencv')
        self.declare_parameter('bridge_host', '127.0.0.1')
        self.declare_parameter('bridge_port', 8765)
        self.declare_parameter('start_enabled', True)
        self.declare_parameter('enable_service', '')
        self.declare_parameter('stats_period', 10.0)
        self.declare_parameter('topic', 'image_raw')
        self.declare_parameter('frame_id', 'depth_camera_color')
        self.video_device = str(self.get_parameter('video_device').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = max(1.0, float(self.get_parameter('fps').value))
        self.pixel_format = str(
            self.get_parameter('pixel_format').value).strip().upper()
        if len(self.pixel_format) != 4:
            raise ValueError('pixel_format must contain four characters')
        self.capture_backend = str(
            self.get_parameter('capture_backend').value).strip().lower()
        if self.capture_backend not in ('opencv', 'bridge'):
            raise ValueError('capture_backend must be opencv or bridge')
        self.bridge_host = str(self.get_parameter('bridge_host').value)
        self.bridge_port = int(self.get_parameter('bridge_port').value)
        self.enabled = bool(self.get_parameter('start_enabled').value)
        self.stats_period = max(
            0.0, float(self.get_parameter('stats_period').value))
        self.publisher = self.create_publisher(
            Image, str(self.get_parameter('topic').value), 2)
        self.capture = None
        self.bridge_socket = None
        self.last_retry = 0.0
        self.frame_count = 0
        self.stats_started = time.monotonic()
        service_name = str(self.get_parameter('enable_service').value).strip()
        if service_name:
            self.create_service(
                SetBool, service_name, self._set_enabled_callback)
        if self.enabled:
            self._open()
        else:
            self.get_logger().info(
                'Camera standby: %s; enable via %s' % (
                    self.video_device, service_name or 'start_enabled'))
        self.timer = self.create_timer(1.0 / self.fps, self._publish)

    def _set_enabled_callback(self, request, response):
        desired = bool(request.data)
        if desired == self.enabled:
            response.success = True
            response.message = 'already enabled' if desired else 'already standby'
            return response
        self.enabled = desired
        if not desired:
            self._close_capture()
            self.frame_count = 0
            self.stats_started = time.monotonic()
            response.success = True
            response.message = 'camera standby'
            self.get_logger().info('Camera standby: %s' % self.video_device)
            return response
        self._open()
        self.frame_count = 0
        self.stats_started = time.monotonic()
        ready = (
            self.bridge_socket is not None
            if self.capture_backend == 'bridge'
            else self.capture is not None)
        response.success = ready
        response.message = (
            'camera enabled' if response.success
            else 'cannot open %s' % self.video_device)
        return response

    def _open(self):
        self.last_retry = time.monotonic()
        if self.capture_backend == 'bridge':
            self._open_bridge()
            return
        capture = cv2.VideoCapture(self.video_device, cv2.CAP_V4L2)
        capture.set(
            cv2.CAP_PROP_FOURCC,
            cv2.VideoWriter_fourcc(*self.pixel_format))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        capture.set(cv2.CAP_PROP_FPS, self.fps)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not capture.isOpened():
            capture.release()
            self.capture = None
            self.get_logger().error('Cannot open camera %s' % self.video_device)
            return
        self.capture = capture
        actual_format = self._decode_fourcc(
            capture.get(cv2.CAP_PROP_FOURCC))
        if actual_format != self.pixel_format:
            self.get_logger().warning(
                'Requested pixel format %s, negotiated %s' % (
                    self.pixel_format, actual_format))
        self.get_logger().info(
            'Camera ready: %s %dx%d %.1f fps format=%s' % (
                self.video_device, self.width, self.height, self.fps,
                actual_format))

    def _open_bridge(self):
        self._close_capture()
        try:
            connection = socket.create_connection(
                (self.bridge_host, self.bridge_port), timeout=2.0)
            # First GStreamer pipeline construction can take several seconds.
            connection.settimeout(10.0)
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.bridge_socket = connection
            self.get_logger().info(
                'Camera bridge ready: %s %dx%d %.1f fps at %s:%d' % (
                    self.video_device, self.width, self.height, self.fps,
                    self.bridge_host, self.bridge_port))
        except OSError as exc:
            self.bridge_socket = None
            self.get_logger().warning(
                'Cannot connect camera bridge %s:%d: %s' % (
                    self.bridge_host, self.bridge_port, exc))

    def _close_capture(self):
        if self.capture is not None:
            self.capture.release()
            self.capture = None
        if self.bridge_socket is not None:
            try:
                self.bridge_socket.close()
            except OSError:
                pass
            self.bridge_socket = None

    def _read_bridge_frame(self):
        if self.bridge_socket is None:
            if time.monotonic() - self.last_retry >= 1.0:
                self._open_bridge()
            return None
        try:
            size = self.width * self.height * 3
            data = bytearray(size)
            view = memoryview(data)
            received = 0
            while received < size:
                chunk = self.bridge_socket.recv(size - received)
                if not chunk:
                    raise ConnectionError('camera bridge closed connection')
                view[received:received + len(chunk)] = chunk
                received += len(chunk)
            return array.array('B', data)
        except (OSError, ConnectionError) as exc:
            self.get_logger().warning(
                'Camera bridge read failed; reconnecting: %s' % exc)
            self._close_capture()
            self.last_retry = 0.0
            return None

    def _publish(self):
        if not self.enabled:
            return
        if self.capture_backend == 'bridge':
            payload = self._read_bridge_frame()
            if payload is None:
                return
        else:
            if self.capture is None:
                if time.monotonic() - self.last_retry >= 1.0:
                    self._open()
                return
            ok, frame = self.capture.read()
            if not ok or frame is None:
                self.get_logger().warning('Camera read failed; reconnecting')
                self.capture.release()
                self.capture = None
                return
            if frame.shape[1] != self.width or frame.shape[0] != self.height:
                frame = cv2.resize(frame, (self.width, self.height))
            payload = array.array('B', frame.tobytes())
        message = Image()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = str(self.get_parameter('frame_id').value)
        message.height, message.width = self.height, self.width
        message.encoding = 'bgr8'
        message.is_bigendian = 0
        message.step = message.width * 3
        message.data = payload
        self.publisher.publish(message)
        self.frame_count += 1
        now = time.monotonic()
        if (self.stats_period > 0
                and now - self.stats_started >= self.stats_period):
            elapsed = now - self.stats_started
            self.get_logger().info(
                'Camera stats: %s %.1f fps (%d frames / %.1f s)' % (
                    self.video_device, self.frame_count / elapsed,
                    self.frame_count, elapsed))
            self.frame_count = 0
            self.stats_started = now

    def destroy_node(self):
        self._close_capture()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
