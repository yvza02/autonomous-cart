from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description() -> LaunchDescription:
    params_file = LaunchConfiguration('params_file')

    enable_motor_node = LaunchConfiguration('enable_motor_node')
    enable_gyro_node = LaunchConfiguration('enable_gyro_node')
    enable_lidar_node = LaunchConfiguration('enable_lidar_node')
    enable_apriltag_node = LaunchConfiguration('enable_apriltag_node')
    enable_mission_node = LaunchConfiguration('enable_mission_node')
    enable_safety_controller_node = LaunchConfiguration('enable_safety_controller_node')
    enable_mission_gui_node = LaunchConfiguration('enable_mission_gui_node')

    launch_args = [
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('slam_cart_ros'),
                'config',
                'params.yaml',
            ]),
            description='YAML parameter file for slam_cart_ros nodes',
        ),
        DeclareLaunchArgument('enable_motor_node', default_value='true', description='Start motor_driver_node'),
        DeclareLaunchArgument('enable_gyro_node', default_value='true', description='Start gyro_node (disable if no I2C gyro present)'),
        DeclareLaunchArgument('enable_lidar_node', default_value='true', description='Start lidar_obstacle_node'),
        DeclareLaunchArgument('enable_apriltag_node', default_value='true', description='Start apriltag_node'),
        DeclareLaunchArgument('enable_mission_node', default_value='true', description='Start mission_node'),
        DeclareLaunchArgument('enable_mission_gui_node', default_value='false', description='Start mission_gui_node (GUI to choose A/B/A|B)'),
        DeclareLaunchArgument('enable_safety_controller_node', default_value='false', description='Start safety_controller_node (reactive nav: apriltag_pose + lidar -> cmd_vel)'),
    ]

    motor = Node(
        package='slam_cart_ros',
        executable='motor_driver_node',
        name='motor_driver',
        output='screen',
        condition=IfCondition(enable_motor_node),
        parameters=[params_file],
    )

    gyro = Node(
        package='slam_cart_ros',
        executable='gyro_node',
        name='gyro',
        output='screen',
        condition=IfCondition(enable_gyro_node),
        parameters=[params_file],
    )

    lidar = Node(
        package='slam_cart_ros',
        executable='lidar_obstacle_node',
        name='lidar_obstacle',
        output='screen',
        condition=IfCondition(enable_lidar_node),
        parameters=[params_file],
    )

    apriltag = Node(
        package='slam_cart_ros',
        executable='apriltag_node',
        name='apriltag_detector',
        output='screen',
        condition=IfCondition(enable_apriltag_node),
        parameters=[params_file],
    )

    mission = Node(
        package='slam_cart_ros',
        executable='mission_node',
        name='mission',
        output='screen',
        condition=IfCondition(enable_mission_node),
        parameters=[params_file],
    )

    mission_gui = Node(
        package='slam_cart_ros',
        executable='mission_gui_node',
        name='mission_gui',
        output='screen',
        condition=IfCondition(enable_mission_gui_node),
        parameters=[params_file],
    )

    safety_controller = Node(
        package='slam_cart_ros',
        executable='safety_controller_node',
        name='safety_controller',
        output='screen',
        condition=IfCondition(enable_safety_controller_node),
        parameters=[params_file],
    )

    return LaunchDescription([
        *launch_args,
        motor,
        gyro,
        lidar,
        apriltag,
        mission,
        mission_gui,
        safety_controller,
    ])
