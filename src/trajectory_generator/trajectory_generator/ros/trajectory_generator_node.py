"""Publish a complete loading trajectory when an experiment is requested."""

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ..domain.config import TrajectoryGeneratorConfig
from ..domain.generator import TrajectoryGenerator


def build_trajectory_message(
    trajectory: list[tuple[float, float]], joint_name: str
) -> JointTrajectory:
    """Convert generated waypoints to a positions-only ROS message."""
    message = JointTrajectory()
    message.joint_names = [joint_name]
    # The zero header timestamp means start on receipt by the controller.
    previous_ns = -1
    for time_s, position in trajectory:
        if not 0 <= time_s < 2**31:
            raise ValueError('Waypoint time is outside the ROS Duration range')

        total_ns = round(time_s * 1_000_000_000)
        if not previous_ns < total_ns < 2**31 * 1_000_000_000:
            raise ValueError('Waypoint times must increase in nanoseconds')

        point = JointTrajectoryPoint()
        point.positions = [float(position)]
        sec, nanosec = divmod(total_ns, 1_000_000_000)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = nanosec
        message.points.append(point)
        previous_ns = total_ns

    return message


class TrajectoryGeneratorNode(Node):
    """Read scenario parameters and publish one trajectory per node run."""

    def __init__(self) -> None:
        """Initialize ROS interfaces and the immutable scenario configuration."""
        super().__init__('trajectory_generator')

        defaults = {
            'trajectory_type': 'direct',
            'rest_position': 0.0,
            'target_position': 0.005,
            'preload_position': 0.0,
            't_rise': 1.0,
            't_pre_hold': 0.0,
            't_transition': 0.0,
            't_hold': 3.0,
            't_fall': 1.0,
            'cycles': 1,
            'delay': 0.0,
        }
        values = {
            name: self.declare_parameter(
                name, default, ParameterDescriptor(read_only=True)
            ).value
            for name, default in defaults.items()
        }
        # ROS parameters cannot represent the optional float as None.
        if values['trajectory_type'] == 'direct':
            values['preload_position'] = None

        self.config = TrajectoryGeneratorConfig(**values)
        self.joint_name = self.declare_parameter(
            'joint_name', '', ParameterDescriptor(read_only=True)
        ).value
        if not self.joint_name.strip():
            raise ValueError('Set joint_name to the actual controlled joint name')

        self.generator = TrajectoryGenerator()
        self.publisher = self.create_publisher(
            JointTrajectory, '/motor_command', 10
        )
        self._sent = False
        self.service = self.create_service(
            Trigger, '~/start_experiment', self.start_experiment
        )
        self.get_logger().info('Ready; call ~/start_experiment to publish')

    def start_experiment(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Publish once after a manual request and subscriber discovery."""
        if self._sent:
            response.success = False
            response.message = 'Already published; restart for a new experiment'
            return response

        if self.publisher.get_subscription_count() == 0:
            response.success = False
            response.message = 'No matched subscribers on the command topic'
            return response

        try:
            trajectory = self.generator.generate_trajectory(self.config)
            self.send_trajectory(trajectory)
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
            return response

        self._sent = True
        response.success = True
        response.message = 'Trajectory published; execution is not confirmed'
        self.get_logger().info(response.message)
        return response

    def send_trajectory(self, trajectory: list[tuple[float, float]]) -> None:
        """Convert and publish the complete trajectory as one message."""
        message = build_trajectory_message(trajectory, self.joint_name)
        self.publisher.publish(message)


def main(args=None) -> None:
    """Run the node until shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = TrajectoryGeneratorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
