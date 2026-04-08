import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from .driver.lidar_obstacle import YDLidarObstacle


class LidarObstacleNode(Node):
    def __init__(self) -> None:
        super().__init__('lidar_obstacle')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 128000)
        self.declare_parameter('topic', 'lidar_sectors')
        self.declare_parameter('period', 0.05)

        port = self.get_parameter('port').get_parameter_value().string_value or '/dev/ttyUSB0'
        baud = int(self.get_parameter('baud').get_parameter_value().integer_value or 128000)
        topic = self.get_parameter('topic').get_parameter_value().string_value or 'lidar_sectors'
        period = float(self.get_parameter('period').get_parameter_value().double_value or 0.05)

        self.publisher_ = self.create_publisher(Float32MultiArray, topic, 10)

        self.lidar = None
        try:
            lidar = YDLidarObstacle(port=port, baud=baud)
            lidar.start()
            self.lidar = lidar
            self.get_logger().info(f'YDLidarObstacle started on {port} @ {baud}')
        except Exception as e:
            self.get_logger().error(f'Failed to start LiDAR on {port}: {e}')
            self.lidar = None

        self.timer = self.create_timer(period, self.timer_callback)

    def timer_callback(self) -> None:
        if self.lidar is None:
            return

        try:
            res = self.lidar.poll()
        except Exception as e:
            self.get_logger().error(f'LiDAR poll error: {e}')
            return

        if res is None:
            return

        left = res.get('LEFT', float('inf'))
        front = res.get('FRONT', float('inf'))
        right = res.get('RIGHT', float('inf'))
        blocked = res.get('blocked', {})

        msg = Float32MultiArray()
        msg.data = [
            float(left if math.isfinite(left) else 0.0),
            float(front if math.isfinite(front) else 0.0),
            float(right if math.isfinite(right) else 0.0),
            1.0 if blocked.get('LEFT', False) else 0.0,
            1.0 if blocked.get('FRONT', False) else 0.0,
            1.0 if blocked.get('RIGHT', False) else 0.0,
        ]
        self.publisher_.publish(msg)

    def shutdown(self) -> None:
        if self.lidar is not None:
            try:
                self.lidar.stop()
            except Exception:
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarObstacleNode()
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
