"""Exercise live trajectory feedback against an isolated mock arm node."""

import contextlib
import io
import os
import subprocess
import time


DOMAIN_ID = '77'
os.environ['ROS_DOMAIN_ID'] = DOMAIN_ID

FACTORY_PICK = [
    [500, 200, 215, 15, 650, 875, 500],
    [1500, 200, 257, 292, 231, 875, 500],
    [200, 200, 257, 292, 231, 875, 500],
    [500, 500, 257, 292, 231, 875, 500],
    [200, 500, 257, 292, 231, 875, 500],
    [1500, 560, 215, 15, 650, 875, 500],
]


def main():
    import rclpy

    from jetauto_arm.planner import trajectory
    from jetauto_arm.ros_client import ArmClient, encode_plan, mode_execute

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    node = subprocess.Popen(
        [
            'python3', '-m', 'jetauto_arm.arm_node',
            '--ros-args', '-r', '__ns:=/arm',
            '-p', 'mock:=true', '-p', 'state_rate_hz:=0.0',
            '-p', 'live_feedback_hz:=20.0',
        ],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    client = None
    try:
        rclpy.init(args=[])
        client = ArmClient()
        if not client.wait_services(timeout=10.0):
            raise RuntimeError('mock arm services unavailable')
        if not client.wait_action_server(timeout=10.0):
            raise RuntimeError('mock arm action server unavailable')
        state = client.call_state()
        start = [int(value) for value in state.positions]
        limits = [
            (int(low), int(high))
            for low, high in zip(state.lower_limits, state.upper_limits)
        ]
        cfg = {
            'name': 'pick',
            'speed': 200,
            'points': {},
            'factory': FACTORY_PICK,
            'start': start,
            'frames': trajectory(
                {
                    'name': 'pick',
                    'speed': 200,
                    'points': {},
                    'factory': FACTORY_PICK,
                },
                start,
                limits,
            ),
            'expires': time.time() + 10.0,
            'tolerance': 30,
            'allow_gripper_contact': True,
        }
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = mode_execute(client, encode_plan(cfg), interactive=False)
        text = output.getvalue()
        live_lines = [
            line for line in text.splitlines() if line.startswith('LIVE ')
        ]
        if code != 0 or not live_lines or 'ACTUAL ' not in text:
            raise RuntimeError(
                'live feedback test failed: code=%s output=%s' % (code, text))
        print('mock_live_feedback_ok live_samples=%d' % len(live_lines))
    finally:
        if client is not None:
            client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        node.terminate()
        try:
            node.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            node.kill()
            node.wait(timeout=5.0)


if __name__ == '__main__':
    main()
