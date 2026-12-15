"""Test ROS message conversion and the manual publication workflow."""

from time import monotonic
from uuid import uuid4

import pytest

# Domain tests can run without ROS. Run this file in the Jazzy environment.
rclpy = pytest.importorskip('rclpy')
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402

from trajectory_generator.ros.trajectory_generator_node import (  # noqa: E402
    TrajectoryGeneratorNode,
    build_trajectory_message,
)


def test_message_contains_positions_and_relative_times():
    """Preserve waypoint order, positions and the two time fields."""
    trajectory = [(0.0, 0.0), (1.25, 0.005), (3.0, 0.0)]
    message = build_trajectory_message(trajectory, 'test_joint')

    assert message.joint_names == ['test_joint']
    assert message.header.stamp.sec == 0
    assert message.header.stamp.nanosec == 0
    assert len(message.points) == 3
    for point, position, duration in zip(
        message.points, [0.0, 0.005, 0.0],
        [(0, 0), (1, 250_000_000), (3, 0)],
    ):
        assert list(point.positions) == pytest.approx([position])
        assert not point.velocities
        assert not point.accelerations
        assert not point.effort
        assert (point.time_from_start.sec, point.time_from_start.nanosec) == duration


def test_rounding_carries_into_next_second():
    """Normalize nanoseconds when rounding crosses a second boundary."""
    message = build_trajectory_message([(0.0, 0.0), (0.9999999999, 0.005)],
                                       'test_joint')
    duration = message.points[-1].time_from_start
    assert (duration.sec, duration.nanosec) == (1, 0)


@pytest.mark.parametrize('bad_time', [0.0, 0.0000000001, -1.0, 2**31, float('inf')])
def test_invalid_ros_time(bad_time):
    """Reject non-increasing, unrepresentable or negative times."""
    with pytest.raises(ValueError):
        build_trajectory_message([(0.0, 0.0), (bad_time, 0.005)], 'test_joint')


def spin_until(executor, condition, timeout=10.0):
    """Wait for a DDS discovery or delivery condition with a bounded timeout."""
    deadline = monotonic() + timeout
    while not condition() and monotonic() < deadline:
        executor.spin_once(timeout_sec=0.1)
    assert condition(), 'ROS discovery or delivery timed out'


def test_manual_start_publishes_once():
    """Exercise the actual ROS service and topic using a test subscriber."""
    suffix = uuid4().hex
    command_topic = f'/cw3_test_command_{suffix}'
    namespace = f'/cw3_test_{suffix}'
    rclpy.init(args=[
        '--ros-args', '-p', 'joint_name:=test_joint',
        '-r', f'/motor_command:={command_topic}',
        '-r', f'__ns:={namespace}',
    ])
    executor = SingleThreadedExecutor()
    node = None
    observer = None
    try:
        node = TrajectoryGeneratorNode()
        observer = Node('observer')
        executor.add_node(node)
        executor.add_node(observer)
        client = observer.create_client(
            Trigger, f'{namespace}/trajectory_generator/start_experiment'
        )
        spin_until(executor, client.service_is_ready)

        def request_start():
            future = client.call_async(Trigger.Request())
            spin_until(executor, future.done)
            return future.result()

        assert not request_start().success  # No matched command subscriber.
        received = []
        subscription = observer.create_subscription(
            JointTrajectory, command_topic, received.append, 10
        )
        spin_until(executor, lambda: node.publisher.get_subscription_count() > 0)
        assert request_start().success
        spin_until(executor, lambda: len(received) == 1)

        assert received[0].joint_names == ['test_joint']
        assert [p.time_from_start.sec for p in received[0].points] == [0, 1, 4, 5]
        assert [p.positions[0] for p in received[0].points] == pytest.approx(
            [0.0, 0.005, 0.005, 0.0]
        )
        assert not request_start().success
        assert len(received) == 1
        observer.destroy_subscription(subscription)
    finally:
        executor.shutdown()
        if observer is not None:
            observer.destroy_node()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
