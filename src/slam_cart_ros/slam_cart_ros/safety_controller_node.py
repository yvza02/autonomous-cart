import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Float32MultiArray


def _clamp(value: float, lo: float, hi: float) -> float:
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


class SafetyControllerNode(Node):
    def __init__(self) -> None:
        super().__init__('safety_controller')

        self.declare_parameter('apriltag_pose_topic', 'apriltag_pose')
        self.declare_parameter('lidar_sectors_topic', 'lidar_sectors')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('control_rate_hz', 20.0)

        self.declare_parameter('tag_timeout_s', 0.35)
        self.declare_parameter('desired_distance_m', 0.8)

        self.declare_parameter('max_linear_green_mps', 0.6)
        self.declare_parameter('max_linear_yellow_mps', 0.2)
        self.declare_parameter('max_angular_radps', 1.2)

        self.declare_parameter('k_linear', 0.8)
        self.declare_parameter('k_angular', 1.5)
        self.declare_parameter('invert_angular', False)

        self.declare_parameter('lidar_distance_unit', 'mm')
        self.declare_parameter('lidar_unknown_is_stop', True)
        self.declare_parameter('zone_stop_m', 0.5)
        self.declare_parameter('zone_slow_m', 1.5)
        self.declare_parameter('zone_slow_scale', 0.5)

        apriltag_pose_topic = self.get_parameter('apriltag_pose_topic').get_parameter_value().string_value or 'apriltag_pose'
        lidar_topic = self.get_parameter('lidar_sectors_topic').get_parameter_value().string_value or 'lidar_sectors'
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value or '/cmd_vel'

        self.tag_timeout_s = float(self.get_parameter('tag_timeout_s').get_parameter_value().double_value or 0.35)
        self.desired_distance_m = float(self.get_parameter('desired_distance_m').get_parameter_value().double_value or 0.8)

        self.max_linear_green = float(self.get_parameter('max_linear_green_mps').get_parameter_value().double_value or 0.6)
        self.max_linear_yellow = float(self.get_parameter('max_linear_yellow_mps').get_parameter_value().double_value or 0.2)
        self.max_angular = float(self.get_parameter('max_angular_radps').get_parameter_value().double_value or 1.2)

        self.k_linear = float(self.get_parameter('k_linear').get_parameter_value().double_value or 0.8)
        self.k_angular = float(self.get_parameter('k_angular').get_parameter_value().double_value or 1.5)
        self.invert_angular = bool(self.get_parameter('invert_angular').get_parameter_value().bool_value)

        self.lidar_unit = (self.get_parameter('lidar_distance_unit').get_parameter_value().string_value or 'mm').lower()
        self.lidar_unknown_is_stop = bool(self.get_parameter('lidar_unknown_is_stop').get_parameter_value().bool_value)
        self.zone_stop_m = float(self.get_parameter('zone_stop_m').get_parameter_value().double_value or 0.5)
        self.zone_slow_m = float(self.get_parameter('zone_slow_m').get_parameter_value().double_value or 1.5)
        self.zone_slow_scale = float(self.get_parameter('zone_slow_scale').get_parameter_value().double_value or 0.5)

        rate_hz = float(self.get_parameter('control_rate_hz').get_parameter_value().double_value or 20.0)
        period = 1.0 / max(rate_hz, 1.0)

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        self.last_tag_msg: PoseStamped | None = None
        self.last_tag_time = None

        self.last_lidar_msg: Float32MultiArray | None = None
        self.last_lidar_time = None

        self.create_subscription(PoseStamped, apriltag_pose_topic, self._on_tag_pose, 10)
        self.create_subscription(Float32MultiArray, lidar_topic, self._on_lidar, 10)

        self.timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f'SafetyController running: tag={apriltag_pose_topic}, lidar={lidar_topic}, cmd_vel={cmd_vel_topic}'
        )

    def _on_tag_pose(self, msg: PoseStamped) -> None:
        self.last_tag_msg = msg
        self.last_tag_time = self.get_clock().now()

    def _on_lidar(self, msg: Float32MultiArray) -> None:
        self.last_lidar_msg = msg
        self.last_lidar_time = self.get_clock().now()

    def _lidar_front_m(self) -> float | None:
        if self.last_lidar_msg is None:
            return None
        data = list(self.last_lidar_msg.data)
        if len(data) < 2:
            return None
        front = float(data[1])
        if front <= 0.0:
            return 0.0

        if self.lidar_unit == 'mm':
            return front / 1000.0
        if self.lidar_unit == 'm':
            return front
        return front

    def _zone(self, front_m: float | None) -> str:
        if front_m is None:
            return 'RED' if self.lidar_unknown_is_stop else 'GREEN'
        if front_m <= 0.0:
            return 'RED' if self.lidar_unknown_is_stop else 'GREEN'
        if front_m < self.zone_stop_m:
            return 'RED'
        if front_m < self.zone_slow_m:
            return 'YELLOW'
        return 'GREEN'

    def _tag_visible(self) -> bool:
        if self.last_tag_msg is None or self.last_tag_time is None:
            return False
        age = (self.get_clock().now() - self.last_tag_time).nanoseconds / 1e9
        return age <= self.tag_timeout_s

    def _compute_cmd_vel_from_tag(self, msg: PoseStamped) -> Twist:
        tx = float(msg.pose.position.x)
        tz = float(msg.pose.position.z)

        dist_err = tz - self.desired_distance_m
        linear = _clamp(self.k_linear * dist_err, 0.0, self.max_linear_green)

        ang_sign = 1.0 if self.invert_angular else -1.0
        angular = _clamp(ang_sign * self.k_angular * tx, -self.max_angular, self.max_angular)

        out = Twist()
        out.linear.x = float(linear)
        out.angular.z = float(angular)
        return out

    def _apply_zone(self, cmd: Twist, zone: str) -> Twist:
        if zone == 'RED':
            return Twist()

        if zone == 'YELLOW':
            out = Twist()
            out.linear.x = float(min(cmd.linear.x, self.max_linear_yellow))

            scale = self.zone_slow_scale
            if scale <= 0.0:
                scale = 0.0
            if scale > 1.0:
                scale = 1.0
            out.angular.z = float(_clamp(cmd.angular.z * scale, -self.max_angular, self.max_angular))
            return out

        return cmd

    def _on_timer(self) -> None:
        front_m = self._lidar_front_m()
        zone = self._zone(front_m)

        if self._tag_visible() and self.last_tag_msg is not None:
            cmd = self._compute_cmd_vel_from_tag(self.last_tag_msg)
        else:
            cmd = Twist()

        cmd = self._apply_zone(cmd, zone)
        self.cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyControllerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
