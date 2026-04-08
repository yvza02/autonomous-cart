import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

from .driver import gyro_lib


class GyroNode(Node):
    def __init__(self) -> None:
        super().__init__('gyro')

        self.declare_parameter('enable', True)
        self.declare_parameter('topic', 'gyro_heading')
        self.declare_parameter('period', 0.05)

        self.enabled = bool(self.get_parameter('enable').get_parameter_value().bool_value)
        topic = self.get_parameter('topic').get_parameter_value().string_value or 'gyro_heading'
        period = float(self.get_parameter('period').get_parameter_value().double_value or 0.05)

        self.publisher_ = self.create_publisher(Float32, topic, 10)

        if self.enabled:
            try:
                gyro_lib.init()
                gyro_lib.calibrate()
                gyro_lib.reset()
                gyro_lib.start()
                self.get_logger().info('Gyro initialized and started')
            except Exception as e:
                self.get_logger().error(f'Failed to initialize gyro: {e}')
        else:
            self.get_logger().warn('Gyro disabled (parameter enable:=false)')

        self.timer = self.create_timer(period, self.timer_callback)

    def timer_callback(self) -> None:
        if not self.enabled:
            return
        try:
            angle = gyro_lib.get_angle()
        except Exception as e:
            self.get_logger().error(f'Gyro read error: {e}')
            return

        msg = Float32()
        msg.data = float(angle)
        self.publisher_.publish(msg)

    def shutdown(self) -> None:
        try:
            gyro_lib.stop()
        except Exception:
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GyroNode()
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
