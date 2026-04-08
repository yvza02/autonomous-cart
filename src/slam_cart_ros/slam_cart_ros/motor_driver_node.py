import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from .driver.robot_serial import RobotSerial


class MotorDriverNode(Node):
    def __init__(self) -> None:
        super().__init__('motor_driver')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('max_forward', 200.0)
        self.declare_parameter('max_turn', 200.0)

        topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value or '/cmd_vel'
        port = self.get_parameter('port').get_parameter_value().string_value or '/dev/ttyUSB0'
        baud = int(self.get_parameter('baud').get_parameter_value().integer_value or 115200)

        self.max_forward = float(self.get_parameter('max_forward').get_parameter_value().double_value or 200.0)
        self.max_turn = float(self.get_parameter('max_turn').get_parameter_value().double_value or 200.0)

        self.robot = None
        try:
            self.robot = RobotSerial(port=port, baud=baud)
            self.get_logger().info(f'Connected to RobotSerial on {port} @ {baud}')
        except Exception as e:
            self.get_logger().error(f'Failed to open RobotSerial on {port}: {e}')

        self.subscription = self.create_subscription(
            Twist,
            topic,
            self.cmd_vel_callback,
            10,
        )
        self.get_logger().info(f'MotorDriverNode listening on {topic}')

    def cmd_vel_callback(self, msg: Twist) -> None:
        if self.robot is None:
            self.get_logger().warn('RobotSerial not available; ignoring cmd_vel')
            return

        linear = msg.linear.x
        angular = msg.angular.z

        f = max(min(linear, 1.0), -1.0) * self.max_forward
        t = max(min(angular, 1.0), -1.0) * self.max_turn

        self.robot.send(int(f), int(t))

    def shutdown(self) -> None:
        if self.robot is not None:
            try:
                self.robot.stop()
                self.robot.close()
            except Exception:
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotorDriverNode()
    try:
        rclpy.spin(node)
    finally:
        node.shutdown()
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
