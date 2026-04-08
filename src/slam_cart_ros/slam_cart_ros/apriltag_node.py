import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from .driver import apriltag_lib


class AprilTagNode(Node):
    def __init__(self) -> None:
        super().__init__('apriltag_detector')

        self.declare_parameter('topic', 'apriltag_detections')
        self.declare_parameter('pose_topic', 'apriltag_pose')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('target_id', 0)
        self.declare_parameter('tag_size_m', 0.20)
        self.declare_parameter('fx', 510.0)
        self.declare_parameter('fy', 510.0)
        self.declare_parameter('cal_factor', 1.0)
        self.declare_parameter('period', 0.1)

        topic = self.get_parameter('topic').get_parameter_value().string_value or 'apriltag_detections'
        pose_topic = self.get_parameter('pose_topic').get_parameter_value().string_value or 'apriltag_pose'
        cam_index = int(self.get_parameter('camera_index').get_parameter_value().integer_value or 0)
        width = int(self.get_parameter('width').get_parameter_value().integer_value or 1280)
        height = int(self.get_parameter('height').get_parameter_value().integer_value or 720)
        self.target_id = int(self.get_parameter('target_id').get_parameter_value().integer_value or 0)
        self.tag_size_m = float(self.get_parameter('tag_size_m').get_parameter_value().double_value or 0.20)
        self.fx = float(self.get_parameter('fx').get_parameter_value().double_value or 510.0)
        self.fy = float(self.get_parameter('fy').get_parameter_value().double_value or 510.0)
        self.cal_factor = float(self.get_parameter('cal_factor').get_parameter_value().double_value or 1.0)
        period = float(self.get_parameter('period').get_parameter_value().double_value or 0.1)

        self.publisher_ = self.create_publisher(String, topic, 10)
        self.pose_pub_ = self.create_publisher(PoseStamped, pose_topic, 10)

        try:
            apriltag_lib.start_camera(cam_index, width, height)
            self.get_logger().info(f'Camera started on index {cam_index} ({width}x{height})')
        except Exception as e:
            self.get_logger().error(f'Failed to start camera index {cam_index}: {e}')

        self.timer = self.create_timer(period, self.timer_callback)

    @staticmethod
    def _rotm_to_quat(pose_R):
        # Convert 3x3 rotation matrix to quaternion (x, y, z, w)
        m00 = float(pose_R[0][0])
        m01 = float(pose_R[0][1])
        m02 = float(pose_R[0][2])
        m10 = float(pose_R[1][0])
        m11 = float(pose_R[1][1])
        m12 = float(pose_R[1][2])
        m20 = float(pose_R[2][0])
        m21 = float(pose_R[2][1])
        m22 = float(pose_R[2][2])

        tr = m00 + m11 + m22
        if tr > 0.0:
            S = (tr + 1.0) ** 0.5 * 2.0
            w = 0.25 * S
            x = (m21 - m12) / S
            y = (m02 - m20) / S
            z = (m10 - m01) / S
        elif m00 > m11 and m00 > m22:
            S = (1.0 + m00 - m11 - m22) ** 0.5 * 2.0
            w = (m21 - m12) / S
            x = 0.25 * S
            y = (m01 + m10) / S
            z = (m02 + m20) / S
        elif m11 > m22:
            S = (1.0 + m11 - m00 - m22) ** 0.5 * 2.0
            w = (m02 - m20) / S
            x = (m01 + m10) / S
            y = 0.25 * S
            z = (m12 + m21) / S
        else:
            S = (1.0 + m22 - m00 - m11) ** 0.5 * 2.0
            w = (m10 - m01) / S
            x = (m02 + m20) / S
            y = (m12 + m21) / S
            z = 0.25 * S

        return float(x), float(y), float(z), float(w)

    def timer_callback(self) -> None:
        info = None
        try:
            info = apriltag_lib.get_tag_info(
                self.target_id,
                tag_size_m=self.tag_size_m,
                fx=self.fx,
                fy=self.fy,
                cal_factor=self.cal_factor,
            )
        except Exception as e:
            self.get_logger().error(f'AprilTag error: {e}')
            return

        # Publish a PoseStamped whenever we have a pose for the target tag.
        try:
            pose = apriltag_lib.get_tag_pose(
                self.target_id,
                tag_size_m=self.tag_size_m,
                fx=self.fx,
                fy=self.fy,
                cal_factor=self.cal_factor,
            )
            if pose is not None:
                tx, ty, tz = pose['pose_t']
                qx, qy, qz, qw = self._rotm_to_quat(pose['pose_R'])

                pmsg = PoseStamped()
                pmsg.header.stamp = self.get_clock().now().to_msg()
                pmsg.header.frame_id = 'camera'
                pmsg.pose.position.x = float(tx)
                pmsg.pose.position.y = float(ty)
                pmsg.pose.position.z = float(tz)
                pmsg.pose.orientation.x = float(qx)
                pmsg.pose.orientation.y = float(qy)
                pmsg.pose.orientation.z = float(qz)
                pmsg.pose.orientation.w = float(qw)
                self.pose_pub_.publish(pmsg)
        except Exception as e:
            self.get_logger().error(f'AprilTag pose publish error: {e}')

        msg = String()
        if info is None:
            msg.data = 'not_found'
        else:
            msg.data = (
                f"id={info['id']} found={info['found']} "
                f"offset_px={info['offset_px']:.2f} distance_m={info['distance_m']:.3f} "
                f"cx={info['cx']:.1f} cy={info['cy']:.1f}"
            )
        self.publisher_.publish(msg)

    def shutdown(self) -> None:
        try:
            apriltag_lib.stop_camera()
        except Exception:
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AprilTagNode()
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
