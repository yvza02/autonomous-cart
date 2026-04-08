import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .driver.robot_serial import RobotSerial
from .driver import gyro_lib
from .driver import apriltag_lib
from .driver.lidar_obstacle import YDLidarObstacle


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__('mission_node')

        self.declare_parameter('use_state_machine', True)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('mode', 'A')
        self.declare_parameter('mode_topic', 'mission_mode_cmd')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('enable_gyro', True)
        self.declare_parameter('enable_lidar', True)
        self.declare_parameter('lidar_port', '/dev/ttyUSB1')
        self.declare_parameter('lidar_baud', 128000)

        self.declare_parameter('camera_index', 0)
        self.declare_parameter('camera_width', 1280)
        self.declare_parameter('camera_height', 720)

        self.declare_parameter('tag_size_m', 0.20)
        self.declare_parameter('fx', 510.0)
        self.declare_parameter('fy', 510.0)
        self.declare_parameter('cal_factor', 1.94)

        self.declare_parameter('control_rate_hz', 20.0)

        self.declare_parameter('search_right_limit_deg', 90.0)
        self.declare_parameter('search_left_limit_deg', 90.0)
        self.declare_parameter('search_turn_speed', 5)
        self.declare_parameter('search_max_sweeps', 5)
        self.declare_parameter('search_fallback_turn_speed', 10)

        self.declare_parameter('center_deadband_px', 6.0)
        self.declare_parameter('center_turn_speed', 5)

        self.declare_parameter('approach_stop_distance_m', 0.9)
        self.declare_parameter('final_stop_distance_m', 0.5)
        self.declare_parameter('distance_confirm_cycles', 2)

        self.declare_parameter('steer_offset_px', 80.0)
        self.declare_parameter('approach_forward_speed', 15)
        self.declare_parameter('approach_forward_speed_steer', 10)
        self.declare_parameter('approach_turn_value', 6)
        self.declare_parameter('final_forward_speed', 10)

        self.declare_parameter('lidar_front_trigger_mm', 500.0)
        self.declare_parameter('lidar_side_clear_mm', 1100.0)
        self.declare_parameter('lidar_front_close_cycles', 3)

        self.declare_parameter('avoid_turn_angle_deg', 45.0)
        self.declare_parameter('avoid_return_angle_deg', 20.0)
        self.declare_parameter('avoid_turn_speed', 10)
        self.declare_parameter('avoid_forward_speed', 10)
        self.declare_parameter('avoid_forward_time_s', 15.0)
        self.declare_parameter('avoid_realign_speed', 5)
        self.declare_parameter('avoid_realign_left_thr', -20.0)
        self.declare_parameter('avoid_realign_right_thr', 20.0)

        self.declare_parameter('rotate_end_deg', 180.0)
        self.declare_parameter('rotate_end_speed', 10)
        self.declare_parameter('rotate_end_timeout_s', 8.0)

        self.declare_parameter('delay_between_targets_s', 30)

        self.use_state_machine = bool(self.get_parameter('use_state_machine').get_parameter_value().bool_value)
        auto_start = bool(self.get_parameter('auto_start').get_parameter_value().bool_value)
        mode = self.get_parameter('mode').get_parameter_value().string_value or 'A'
        mode_topic = self.get_parameter('mode_topic').get_parameter_value().string_value or 'mission_mode_cmd'
        port = self.get_parameter('port').get_parameter_value().string_value or '/dev/ttyUSB1'
        baud = int(self.get_parameter('baud').get_parameter_value().integer_value or 115200)
        self.enable_gyro = bool(self.get_parameter('enable_gyro').get_parameter_value().bool_value)
        self.enable_lidar = bool(self.get_parameter('enable_lidar').get_parameter_value().bool_value)
        self.lidar_port = self.get_parameter('lidar_port').get_parameter_value().string_value or '/dev/ttyUSB0'
        self.lidar_baud = int(self.get_parameter('lidar_baud').get_parameter_value().integer_value or 128000)

        self.camera_index = int(self.get_parameter('camera_index').get_parameter_value().integer_value or 0)
        self.camera_width = int(self.get_parameter('camera_width').get_parameter_value().integer_value or 1280)
        self.camera_height = int(self.get_parameter('camera_height').get_parameter_value().integer_value or 720)

        self.tag_size_m = float(self.get_parameter('tag_size_m').get_parameter_value().double_value or 0.20)
        self.fx = float(self.get_parameter('fx').get_parameter_value().double_value or 510.0)
        self.fy = float(self.get_parameter('fy').get_parameter_value().double_value or 510.0)
        self.cal_factor = float(self.get_parameter('cal_factor').get_parameter_value().double_value or 1.94)

        self.search_right_limit_deg = float(self.get_parameter('search_right_limit_deg').get_parameter_value().double_value or 90.0)
        self.search_left_limit_deg = float(self.get_parameter('search_left_limit_deg').get_parameter_value().double_value or 90.0)
        self.search_turn_speed = int(self.get_parameter('search_turn_speed').get_parameter_value().integer_value or 5)
        self.search_max_sweeps = int(self.get_parameter('search_max_sweeps').get_parameter_value().integer_value or 5)
        self.search_fallback_turn_speed = int(self.get_parameter('search_fallback_turn_speed').get_parameter_value().integer_value or 10)

        self.center_deadband_px = float(self.get_parameter('center_deadband_px').get_parameter_value().double_value or 6.0)
        self.center_turn_speed = int(self.get_parameter('center_turn_speed').get_parameter_value().integer_value or 5)

        self.approach_stop_distance_m = float(self.get_parameter('approach_stop_distance_m').get_parameter_value().double_value or 0.9)
        self.final_stop_distance_m = float(self.get_parameter('final_stop_distance_m').get_parameter_value().double_value or 0.5)
        self.distance_confirm_cycles = int(self.get_parameter('distance_confirm_cycles').get_parameter_value().integer_value or 2)

        self.steer_offset_px = float(self.get_parameter('steer_offset_px').get_parameter_value().double_value or 80.0)
        self.approach_forward_speed = int(self.get_parameter('approach_forward_speed').get_parameter_value().integer_value or 15)
        self.approach_forward_speed_steer = int(self.get_parameter('approach_forward_speed_steer').get_parameter_value().integer_value or 10)
        self.approach_turn_value = int(self.get_parameter('approach_turn_value').get_parameter_value().integer_value or 6)
        self.final_forward_speed = int(self.get_parameter('final_forward_speed').get_parameter_value().integer_value or 10)

        self.lidar_front_trigger_mm = float(self.get_parameter('lidar_front_trigger_mm').get_parameter_value().double_value or 500.0)
        self.lidar_side_clear_mm = float(self.get_parameter('lidar_side_clear_mm').get_parameter_value().double_value or 1100.0)
        self.lidar_front_close_cycles = int(self.get_parameter('lidar_front_close_cycles').get_parameter_value().integer_value or 3)

        self.avoid_turn_angle_deg = float(self.get_parameter('avoid_turn_angle_deg').get_parameter_value().double_value or 45.0)
        self.avoid_return_angle_deg = float(self.get_parameter('avoid_return_angle_deg').get_parameter_value().double_value or 20.0)
        self.avoid_turn_speed = int(self.get_parameter('avoid_turn_speed').get_parameter_value().integer_value or 10)
        self.avoid_forward_speed = int(self.get_parameter('avoid_forward_speed').get_parameter_value().integer_value or 10)
        self.avoid_forward_time_s = float(self.get_parameter('avoid_forward_time_s').get_parameter_value().double_value or 15.0)
        self.avoid_realign_speed = int(self.get_parameter('avoid_realign_speed').get_parameter_value().integer_value or 5)
        self.avoid_realign_left_thr = float(self.get_parameter('avoid_realign_left_thr').get_parameter_value().double_value or -20.0)
        self.avoid_realign_right_thr = float(self.get_parameter('avoid_realign_right_thr').get_parameter_value().double_value or 20.0)

        self.rotate_end_deg = float(self.get_parameter('rotate_end_deg').get_parameter_value().double_value or 180.0)
        self.rotate_end_speed = int(self.get_parameter('rotate_end_speed').get_parameter_value().integer_value or 10)
        self.rotate_end_timeout_s = float(self.get_parameter('rotate_end_timeout_s').get_parameter_value().double_value or 8.0)

        self.delay_between_targets_s = int(self.get_parameter('delay_between_targets_s').get_parameter_value().integer_value or 30)

        rate_hz = float(self.get_parameter('control_rate_hz').get_parameter_value().double_value or 20.0)
        self.control_period_s = 1.0 / max(rate_hz, 1.0)

        self.mode = mode
        self._auto_start = auto_start
        if not self.enable_gyro:
            gyro_lib.set_enabled(False)
        self.robot = None
        self.lidar = None
        self._camera_started = False
        self._camera_retry_logged = False

        try:
            self.robot = RobotSerial(port=port, baud=baud)
            self.get_logger().info(f'Connected RobotSerial on {port} @ {baud}')
        except Exception as e:
            self.get_logger().error(f'Failed to open RobotSerial on {port}: {e}')

        self.running = False

        self._state = 'IDLE'
        self._state_since = self.get_clock().now()
        self._current_target_id = None
        self._seq = []
        self._seq_index = 0
        self._pending_delay_s = 0
        self._search_dir = 1
        self._search_sweeps = 0
        self._front_close_count = 0
        self._avoid_dir = None
        self._avoid_forward_until = None
        self._dist_confirm = 0
        self._rotate_deadline = None

        self.mode_sub = self.create_subscription(String, mode_topic, self._on_mode_cmd, 10)
        self.get_logger().info(f'Listening for mission mode on topic: {mode_topic}')

        if self._auto_start:
            self.get_logger().info(f'Auto-start enabled; starting mission mode {self.mode}')
            self._start_mission(self.mode)
        else:
            self.get_logger().info('Auto-start disabled; waiting for GUI/user mission command')

        self.timer = self.create_timer(self.control_period_s, self._on_timer)

    def _on_mode_cmd(self, msg: String) -> None:
        requested = (msg.data or '').strip()
        if not requested:
            return
        if self.running:
            self.get_logger().warn(f'Ignoring mission mode "{requested}"; mission already running')
            return
        if self.robot is None:
            self.get_logger().error('Cannot start mission: RobotSerial not available')
            return

        self.get_logger().info(f'Received mission command: {requested}; starting')
        self._start_mission(requested)

    def _sequence_for_mode(self, mode: str):
        if mode == 'A':
            return [1, 0], [self.delay_between_targets_s]
        if mode == 'A|B':
            return [1, 2, 0], [self.delay_between_targets_s, self.delay_between_targets_s]
        if mode == 'B':
            return [2, 0], [self.delay_between_targets_s]
        return [], []

    def _start_mission(self, mode: str) -> None:
        self.mode = mode
        seq, _delays = self._sequence_for_mode(mode)
        if not seq:
            self.get_logger().error(f'Unknown mission mode: {mode}')
            return

        self._seq = seq
        self._seq_index = 0
        self.running = True

        self._ensure_camera()
        self._ensure_lidar()
        self._ensure_gyro()

        self._start_target(self._seq[self._seq_index])

    def _ensure_camera(self) -> None:
        if self._camera_started:
            return
        try:
            apriltag_lib.start_camera(self.camera_index, self.camera_width, self.camera_height)
            self._camera_started = True
            self._camera_retry_logged = False
            self.get_logger().info(
                f'Camera started index={self.camera_index} ({self.camera_width}x{self.camera_height})'
            )
        except Exception as e:
            if not self._camera_retry_logged:
                self.get_logger().error(f'Camera start failed: {e}')
                self._camera_retry_logged = True

    def _ensure_lidar(self) -> None:
        if not self.enable_lidar:
            return
        if self.lidar is not None:
            return
        try:
            lidar = YDLidarObstacle(port=self.lidar_port, baud=self.lidar_baud)
            lidar.start()
            self.lidar = lidar
            self.get_logger().info(f'LiDAR started on {self.lidar_port} @ {self.lidar_baud}')
        except Exception as e:
            self.get_logger().error(f'LiDAR start failed on {self.lidar_port}: {e}')
            self.lidar = None

    def _ensure_gyro(self) -> None:
        if not gyro_lib.is_enabled():
            return
        try:
            gyro_lib.init()
            gyro_lib.reset()
            gyro_lib.start()
        except Exception as e:
            self.get_logger().error(f'Gyro init failed: {e}')

    def _start_target(self, target_id: int) -> None:
        self._current_target_id = int(target_id)
        self._search_dir = 1
        self._search_sweeps = 0
        self._front_close_count = 0
        self._avoid_dir = None
        self._avoid_forward_until = None
        self._dist_confirm = 0
        self._rotate_deadline = None

        if gyro_lib.is_enabled():
            try:
                gyro_lib.reset()
            except Exception:
                pass

        self._set_state('SEARCH')
        self.get_logger().info(f'Starting target mission to AprilTag ID {self._current_target_id}')

    def _set_state(self, state: str) -> None:
        self._state = state
        self._state_since = self.get_clock().now()

    def _elapsed_state_s(self) -> float:
        return (self.get_clock().now() - self._state_since).nanoseconds / 1e9

    def _lidar_distances(self):
        if self.lidar is None:
            return 9999.0, 9999.0, 9999.0
        try:
            res = self.lidar.poll()
        except Exception:
            return 9999.0, 9999.0, 9999.0
        if not res:
            return 9999.0, 9999.0, 9999.0

        left = float(res.get('LEFT', 9999.0))
        front = float(res.get('FRONT', 9999.0))
        right = float(res.get('RIGHT', 9999.0))
        if not (left > 0.0):
            left = 9999.0
        if not (front > 0.0):
            front = 9999.0
        if not (right > 0.0):
            right = 9999.0
        return left, front, right

    def _tag_found_simple(self) -> bool:
        if self._current_target_id is None:
            return False
        try:
            return bool(apriltag_lib.is_tag_found(self._current_target_id))
        except Exception:
            return False

    def _tag_offset_px(self):
        if self._current_target_id is None:
            return None
        try:
            ok, off = apriltag_lib.get_tag_offset(self._current_target_id)
            if not ok:
                return None
            return float(off)
        except Exception:
            return None

    def _tag_distance_m(self):
        if self._current_target_id is None:
            return None
        try:
            ok, dist = apriltag_lib.get_tag_pose_distance(
                self._current_target_id,
                tag_size_m=self.tag_size_m,
                fx=self.fx,
                fy=self.fy,
                cal_factor=self.cal_factor,
            )
            if not ok:
                return None
            return float(dist)
        except Exception:
            return None

    def _yaw_angle_deg(self) -> float | None:
        if not gyro_lib.is_enabled():
            return None
        try:
            return float(gyro_lib.get_angle())
        except Exception:
            return None

    def _stop_robot(self) -> None:
        if self.robot is None:
            return
        try:
            self.robot.stop()
        except Exception:
            pass

    def _on_timer(self) -> None:
        if not self.running:
            return
        if self.robot is None:
            self.get_logger().error('Mission aborted: RobotSerial not available')
            self.running = False
            return

        if not self._camera_started:
            # Hold position until vision is available.
            self._ensure_camera()
            self._stop_robot()
            return

        if not self.use_state_machine:
            self.get_logger().warn('use_state_machine:=false not supported in timer mode')
            self.running = False
            self._stop_robot()
            return

        if self._handle_wait():
            return

        left_mm, front_mm, right_mm = self._lidar_distances()

        # --- SEARCH ---
        if self._state == 'SEARCH':
            if self._tag_found_simple():
                self._stop_robot()
                self._set_state('CENTER')
                return

            ang = self._yaw_angle_deg()
            if ang is None:
                # Fallback: alternate turning to scan.
                if int(self._elapsed_state_s() * 2) % 2 == 0:
                    self.robot.right(self.search_turn_speed)
                else:
                    self.robot.left(self.search_turn_speed)
                return

            if self._search_dir == 1:
                if ang > -abs(self.search_right_limit_deg):
                    self.robot.right(self.search_turn_speed)
                else:
                    self._stop_robot()
                    self._search_dir = -1

            elif self._search_dir == -1:
                if ang < abs(self.search_left_limit_deg):
                    self.robot.left(self.search_turn_speed)
                else:
                    self._stop_robot()
                    self._search_sweeps += 1
                    if self._search_sweeps >= self.search_max_sweeps:
                        self._search_dir = 0
                        self.get_logger().warn('Cannot find AprilTag; continuing slow scan')
                    else:
                        self._search_dir = 1

            else:
                if ang > 0.0:
                    self.robot.right(self.search_fallback_turn_speed)
                else:
                    self._stop_robot()
            return

        # --- CENTER ---
        if self._state == 'CENTER':
            off = self._tag_offset_px()
            if off is None:
                self._stop_robot()
                self._set_state('SEARCH')
                return

            if off < -self.center_deadband_px:
                self.robot.left(self.center_turn_speed)
                return
            if off > self.center_deadband_px:
                self.robot.right(self.center_turn_speed)
                return

            self._stop_robot()
            self._dist_confirm = 0
            self._front_close_count = 0
            self._set_state('APPROACH')
            return

        # --- APPROACH ---
        if self._state == 'APPROACH':
            dist_m = self._tag_distance_m()
            off = self._tag_offset_px()

            if front_mm < self.lidar_front_trigger_mm:
                self._front_close_count += 1
            else:
                self._front_close_count = 0

            if self._front_close_count >= self.lidar_front_close_cycles:
                self._front_close_count = 0
                # Pick avoidance direction based on which side is clearer.
                if left_mm >= self.lidar_side_clear_mm:
                    self._avoid_dir = 'left'
                elif right_mm >= self.lidar_side_clear_mm:
                    self._avoid_dir = 'right'
                else:
                    self._avoid_dir = None

                if self._avoid_dir is not None and gyro_lib.is_enabled():
                    try:
                        gyro_lib.reset()
                    except Exception:
                        pass
                    self._set_state('AVOID_TURN')
                else:
                    self._stop_robot()
                return

            if off is None:
                self._stop_robot()
                return

            if dist_m is not None and dist_m <= self.approach_stop_distance_m:
                self._dist_confirm += 1
                if self._dist_confirm >= self.distance_confirm_cycles:
                    self._stop_robot()
                    self._set_state('FINAL_CENTER')
                    return
            else:
                self._dist_confirm = 0

            if off < -self.steer_offset_px:
                self.robot.send(self.approach_forward_speed_steer, -self.approach_turn_value)
            elif off > self.steer_offset_px:
                self.robot.send(self.approach_forward_speed_steer, self.approach_turn_value)
            else:
                if dist_m is not None and dist_m > self.approach_stop_distance_m:
                    self.robot.send(self.approach_forward_speed, 0)
                else:
                    self._stop_robot()
            return

        # --- AVOID_TURN ---
        if self._state == 'AVOID_TURN':
            ang = self._yaw_angle_deg()
            if ang is None or self._avoid_dir is None:
                self._stop_robot()
                self._set_state('APPROACH')
                return

            target = abs(self.avoid_turn_angle_deg)
            if self._avoid_dir == 'left':
                if ang < target:
                    self.robot.left(self.avoid_turn_speed)
                    return
            else:
                if ang > -target:
                    self.robot.right(self.avoid_turn_speed)
                    return

            self._stop_robot()
            now = self.get_clock().now()
            self._avoid_forward_until = now.nanoseconds / 1e9 + max(self.avoid_forward_time_s, 0.0)
            self._set_state('AVOID_FORWARD')
            return

        # --- AVOID_FORWARD ---
        if self._state == 'AVOID_FORWARD':
            now_s = self.get_clock().now().nanoseconds / 1e9
            if self._avoid_forward_until is None or now_s >= self._avoid_forward_until:
                self._stop_robot()
                self._set_state('AVOID_RETURN')
                return

            # Safety: if obstacle persists, stop instead of blind driving.
            if front_mm < self.lidar_front_trigger_mm:
                self._stop_robot()
                return

            self.robot.forward(self.avoid_forward_speed)
            return

        # --- AVOID_RETURN ---
        if self._state == 'AVOID_RETURN':
            ang = self._yaw_angle_deg()
            if ang is None or self._avoid_dir is None:
                self._stop_robot()
                self._set_state('APPROACH')
                return

            return_angle = abs(self.avoid_return_angle_deg)
            if self._avoid_dir == 'left':
                target = -return_angle
                if ang > target:
                    self.robot.right(self.avoid_turn_speed)
                    return
            else:
                target = return_angle
                if ang < target:
                    self.robot.left(self.avoid_turn_speed)
                    return

            self._stop_robot()
            self._set_state('AVOID_REALIGN')
            return

        # --- AVOID_REALIGN ---
        if self._state == 'AVOID_REALIGN':
            off = self._tag_offset_px()
            if off is None:
                self._stop_robot()
                self._set_state('SEARCH')
                return

            if off < self.avoid_realign_left_thr:
                self.robot.left(self.avoid_realign_speed)
                return
            if off > self.avoid_realign_right_thr:
                self.robot.right(self.avoid_realign_speed)
                return

            self._stop_robot()
            self._set_state('APPROACH')
            return

        # --- FINAL_CENTER ---
        if self._state == 'FINAL_CENTER':
            off = self._tag_offset_px()
            if off is None:
                self._stop_robot()
                self._set_state('SEARCH')
                return

            if off < -self.center_deadband_px:
                self.robot.left(self.center_turn_speed)
                return
            if off > self.center_deadband_px:
                self.robot.right(self.center_turn_speed)
                return

            self._stop_robot()
            self._dist_confirm = 0
            if gyro_lib.is_enabled():
                try:
                    gyro_lib.reset()
                except Exception:
                    pass
            self._rotate_deadline = self.get_clock().now().nanoseconds / 1e9 + max(self.rotate_end_timeout_s, 0.0)
            self._set_state('FINAL_APPROACH')
            return

        # --- FINAL_APPROACH ---
        if self._state == 'FINAL_APPROACH':
            dist_m = self._tag_distance_m()
            if dist_m is None:
                self._stop_robot()
                return

            if dist_m <= self.final_stop_distance_m:
                self._dist_confirm += 1
                if self._dist_confirm >= self.distance_confirm_cycles:
                    self._stop_robot()
                    if gyro_lib.is_enabled():
                        try:
                            gyro_lib.reset()
                        except Exception:
                            pass
                    self._rotate_deadline = self.get_clock().now().nanoseconds / 1e9 + max(self.rotate_end_timeout_s, 0.0)
                    self._set_state('ROTATE_END')
                    return
            else:
                self._dist_confirm = 0

            if front_mm < self.lidar_front_trigger_mm:
                self._stop_robot()
                return

            self.robot.forward(self.final_forward_speed)
            return

        # --- ROTATE_END ---
        if self._state == 'ROTATE_END':
            now_s = self.get_clock().now().nanoseconds / 1e9
            if self._rotate_deadline is not None and now_s >= self._rotate_deadline:
                self._stop_robot()
                self._finish_target()
                return

            ang = self._yaw_angle_deg()
            if ang is None:
                # No gyro: just stop.
                self._stop_robot()
                self._finish_target()
                return

            if ang > -abs(self.rotate_end_deg):
                self.robot.right(self.rotate_end_speed)
                return

            self._stop_robot()
            self._finish_target()
            return

    def _finish_target(self) -> None:
        # Move to next target or finish mission.
        self._seq_index += 1
        if self._seq_index >= len(self._seq):
            self.get_logger().info('Mission sequence finished')
            self.running = False
            self._set_state('IDLE')
            self._stop_robot()
            try:
                apriltag_lib.stop_camera()
            except Exception:
                pass
            return

        self._pending_delay_s = self.delay_between_targets_s
        self._set_state('WAIT')

        # WAIT state is handled by counting down time via state elapsed.
        # Transition to next target when elapsed >= pending delay.
        if self._pending_delay_s <= 0:
            self._start_target(self._seq[self._seq_index])

    def _handle_wait(self) -> bool:
        if self._state != 'WAIT':
            return False
        if self._elapsed_state_s() >= float(self._pending_delay_s):
            self._start_target(self._seq[self._seq_index])
        else:
            self._stop_robot()
        return True

    def destroy_node(self) -> None:
        try:
            gyro_lib.stop()
        except Exception:
            pass
        try:
            if self.lidar is not None:
                self.lidar.stop()
        except Exception:
            pass
        try:
            apriltag_lib.stop_camera()
        except Exception:
            pass
        try:
            if self.robot is not None:
                self.robot.stop()
                self.robot.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
