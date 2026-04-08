from setuptools import setup

package_name = 'slam_cart_ros'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name, package_name + '.driver'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/slam_cart_bringup.launch.py']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yvza02',
    maintainer_email='balaneellezer37@example.com',
    description='ROS 2 Humble nodes for the slam_cart robot (motor, gyro, LiDAR, AprilTags).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_driver_node = slam_cart_ros.motor_driver_node:main',
            'gyro_node = slam_cart_ros.gyro_node:main',
            'lidar_obstacle_node = slam_cart_ros.lidar_obstacle_node:main',
            'apriltag_node = slam_cart_ros.apriltag_node:main',
            'mission_node = slam_cart_ros.mission_node:main',
            'safety_controller_node = slam_cart_ros.safety_controller_node:main',
            'mission_gui_node = slam_cart_ros.mission_gui_node:main',
        ],
    },
)
