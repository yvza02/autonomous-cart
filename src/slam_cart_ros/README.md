# slam_cart_ros (ROS 2 Humble)

This package contains the ROS 2 nodes and a single bringup launch file for the slam_cart autonomous cart.

The bringup is **YAML-only**:
- All node parameters come from one file: `config/params.yaml`
- The launch file does **not** override ports/thresholds/modes with launch arguments
- Launch arguments are only used to enable/disable nodes and to optionally swap the YAML file

## 1) Build

From the workspace root:

```bash
cd ~/slam_cart
colcon build --packages-select slam_cart_ros
```

## 2) Source the overlay

In every new terminal:

```bash
cd ~/slam_cart
source install/setup.bash
```

## 3) Launch bringup (default params.yaml)

```bash
ros2 launch slam_cart_ros slam_cart_bringup.launch.py
```

This will load parameters from the installed YAML:
- `share/slam_cart_ros/config/params.yaml`

## 4) Launch bringup with a custom params file

Recommended workflow: copy the default YAML and edit your own.

```bash
mkdir -p ~/slam_cart_configs
cp ~/slam_cart/src/slam_cart_ros/config/params.yaml ~/slam_cart_configs/params.yaml
nano ~/slam_cart_configs/params.yaml

ros2 launch slam_cart_ros slam_cart_bringup.launch.py params_file:=~/slam_cart_configs/params.yaml
```

## 5) Enable/disable nodes at launch

These launch arguments control whether each node is started:
- `enable_motor_node` (default: true)
- `enable_gyro_node` (default: true)
- `enable_lidar_node` (default: true)
- `enable_apriltag_node` (default: true)
- `enable_mission_node` (default: true)
- `enable_mission_gui_node` (default: false)
- `enable_safety_controller_node` (default: false)

Example: run only motor + LiDAR + AprilTag (no mission, no GUI, no safety controller):

```bash
ros2 launch slam_cart_ros slam_cart_bringup.launch.py \
  enable_gyro_node:=false \
  enable_mission_node:=false \
  enable_mission_gui_node:=false \
  enable_safety_controller_node:=false
```

## 6) Editing params.yaml safely (important)

ROS 2 parameter files are scoped by node name. In `config/params.yaml`, the top-level keys match the node names used in the launch file:
- `motor_driver`
- `gyro`
- `lidar_obstacle`
- `apriltag_detector`
- `mission`
- `mission_gui`
- `safety_controller`

If you rename a node in the launch file, you must also rename the corresponding section in the YAML.

## 7) Serial ports and units

### Serial ports
Edit these in `config/params.yaml`:
- Motor controller serial: `motor_driver.ros__parameters.port`
- LiDAR serial: `lidar_obstacle.ros__parameters.port`
- Mission node serial (if used): `mission.ros__parameters.port`

Tip: on Jetson, `/dev/ttyUSB*` ordering can change between boots. For production, consider using udev rules (stable symlinks) and set the YAML ports to those stable names.

### LiDAR units
- `lidar_obstacle_node` publishes sector distances in **millimeters**.
- `safety_controller.ros__parameters.lidar_distance_unit` should be `mm` unless you change the publisher.

## 8) Starting missions

By default, the mission node is configured for GUI/topic-driven start:
- `mission.ros__parameters.auto_start: false`
- `mission.ros__parameters.mode_topic: mission_mode_cmd`

### Option A: Start the GUI node

```bash
ros2 launch slam_cart_ros slam_cart_bringup.launch.py enable_mission_gui_node:=true
```

Then press one of the buttons (A / B / A|B).

### Option B: Publish a mission command from the terminal

```bash
ros2 topic pub --once /mission_mode_cmd std_msgs/msg/String "{data: 'A'}"
# or
ros2 topic pub --once /mission_mode_cmd std_msgs/msg/String "{data: 'B'}"
# or
ros2 topic pub --once /mission_mode_cmd std_msgs/msg/String "{data: 'A|B'}"
```

## 9) Quick troubleshooting

- If a device is not connected (gyro / LiDAR / camera), either disable that node with `enable_*_node:=false` or disable the feature in YAML (for example `gyro.ros__parameters.enable: false`).
- If the mission node is running but not moving, confirm it received a mission command on `/mission_mode_cmd`.
