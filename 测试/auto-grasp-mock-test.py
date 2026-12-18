"""Validate the gripper-camera grasp state machine against a mock task node."""

import os
import subprocess
import time


DOMAIN_ID = '88'
os.environ['ROS_DOMAIN_ID'] = DOMAIN_ID


def main():
    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    from jetauto_task_interfaces.msg import TaskStatus, VisionTarget

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    task = subprocess.Popen(
        [
            '/home/ubuntu/ros2_ws/install/jetauto_task/lib/jetauto_task/task_node',
            '--ros-args',
            '--params-file',
            '/home/ubuntu/ros2_ws/src/jetauto_task/config/task.yaml',
            '-p', 'enable_motion:=false',
            '-p', 'arm_backend:=mock',
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    node = None
    try:
        rclpy.init(args=[])
        node = Node('auto_grasp_mock_test')
        publisher = node.create_publisher(
            VisionTarget, '/vision/gripper/target', 10)
        status = {'value': None}
        node.create_subscription(
            TaskStatus, '/sort/status',
            lambda msg: status.__setitem__('value', msg), 10)
        client = node.create_client(Trigger, '/sort/grasp')
        deadline = time.monotonic() + 20.0
        while not client.service_is_ready() and time.monotonic() < deadline:
            if task.poll() is not None:
                output = task.stdout.read().decode('utf-8', 'replace')
                raise RuntimeError(
                    'task node exited %s: %s' % (task.returncode, output))
            rclpy.spin_once(node, timeout_sec=.05)
        if not client.service_is_ready():
            task.terminate()
            output = task.communicate(timeout=5.0)[0].decode(
                'utf-8', 'replace')
            raise RuntimeError(
                'grasp service unavailable: %s' % output)

        def publish_target():
            target = VisionTarget()
            now = node.get_clock().now().to_msg()
            target.stamp = now
            target.valid = True
            target.color = 'green'
            target.frame_width = 320
            target.frame_height = 240
            target.u = 149.7
            target.v = 111.4
            target.width = 51.0
            target.height = 60.0
            target.area = 2624.5
            target.confidence = 0.875
            target.stable_frames = 10
            publisher.publish(target)

        publish_target()
        future = client.call_async(Trigger.Request())
        while not future.done() and time.monotonic() < deadline:
            publish_target()
            rclpy.spin_once(node, timeout_sec=.05)
        if not future.done() or not future.result().success:
            raise RuntimeError('grasp service call failed')

        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            publish_target()
            rclpy.spin_once(node, timeout_sec=.05)
            current = status['value']
            if current is not None and current.state in ('DONE', 'FAULT'):
                print(
                    'mock_auto_grasp', current.state, current.color,
                    current.message)
                if current.state != 'DONE':
                    raise RuntimeError('grasp state fault: ' + current.message)
                return
        raise RuntimeError('grasp state timeout')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        task.terminate()
        try:
            task.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            task.kill()
            task.wait(timeout=5.0)


if __name__ == '__main__':
    main()
