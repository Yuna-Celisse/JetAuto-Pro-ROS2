"""Read-only ROS listener sent to the existing JetAuto container over SSH."""
import select
import sys
import time

IDS = (1, 2, 3, 4, 5, 7)


def emit(ids, values):
    if len(ids) != 6 or len(values) != 6 or set(ids) != set(IDS):
        return
    pose = dict(zip(ids, values))
    if all(0 <= v <= 1000 for v in values):
        print('POSE', *(pose[i] for i in IDS), flush=True)


def state(msg):
    # UART errors may publish cached positions with a fresh timestamp.
    if msg.online and msg.status in ('online', 'trajectory complete'):
        emit(msg.servo_ids, msg.positions)


def feedback(msg):
    sample = msg.feedback
    if sample.phase in ('live', 'actual', 'recheck'):
        emit(IDS, sample.actual_positions)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from jetauto_arm_interfaces.msg import ArmState
    from jetauto_arm_interfaces.action import ExecuteTrajectory

    rclpy.init()
    node = rclpy.create_node('qt_pose_monitor_' + str(time.time_ns()))
    node.create_subscription(ArmState, '/arm/state', state, qos_profile_sensor_data)
    node.create_subscription(ExecuteTrajectory.Impl.FeedbackMessage,
                             '/arm/execute_trajectory/_action/feedback',
                             feedback, qos_profile_sensor_data)
    try:
        from jetauto_task_interfaces.msg import TaskStatus
    except ImportError:
        pass  # Arm-only installations still provide position feedback.
    else:
        node.create_subscription(TaskStatus, '/sort/status',
                                 lambda msg: print('TASK', int(msg.active), msg.state,
                                                   ' '.join(msg.message.split())[:300], flush=True),
                                 qos_profile_sensor_data)
    try:
        while rclpy.ok() and not select.select([sys.stdin], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=.25)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
