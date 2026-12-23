"""
real_task2.launch.py  -  TASK 2 on the REAL robot with ONE command (runs on the Pi).

    ros2 launch amr_control real_task2.launch.py

Start in the RIGHT lane. Box 1 (right lane) -> go LEFT. Box 2 (left lane) -> go RIGHT.

It starts:
  1. hardware: ESP32 + camera + robot model + front ultrasonic
  2. EKF (wheels + gyro)                     -> /odometry/filtered
  3. lane_detector     (eyes)                -> /lane/info
  4. obstacle_detector (ears)                -> /obstacles/info
  5. mission           (brain)               -> /mission/target_lane
  6. lane_follower     (driver)              -> /diff_drive_controller/cmd_vel
The robot starts moving about 10 s after the command.
All the numbers come from config/real_task2_params.yaml
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    control = get_package_share_directory('amr_control')
    params = os.path.join(control, 'config', 'real_task2_params.yaml')
    real_time = {'use_sim_time': False}

    # 1. the real robot's drivers (replaces the Gazebo simulation)
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr_hardware'), 'launch', 'hardware.launch.py')),
        launch_arguments={'serial_port': LaunchConfiguration('serial_port'),
                          'use_ultrasonic': 'true'}.items())

    # 2. EKF with the REAL clock
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(control, 'launch', 'localization.launch.py')),
        launch_arguments={'use_sim_time': 'false'}.items())

    # 3. the eyes
    lane_detector = Node(
        package='amr_perception', executable='lane_detector', name='lane_detector',
        output='screen', parameters=[params, real_time])

    # 4. the ears: ultrasonic -> "is there a box in front?"
    obstacle_detector = Node(
        package='amr_perception', executable='obstacle_detector', name='obstacle_detector',
        output='screen', parameters=[params, real_time])

    # 5. the brain: WHEN to change lane
    mission = Node(
        package='amr_control', executable='mission', name='mission',
        output='screen', parameters=[params, real_time])

    # 6. the driver: HOW to drive and change lane
    lane_follower = Node(
        package='amr_control', executable='lane_follower', name='lane_follower',
        output='screen', parameters=[params, real_time])

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='auto',
                              description="ESP32 USB port, or 'auto' to find it by name"),
        hardware,
        localization,
        # Wait until the ESP32 is connected and the camera streams (~8 s: gyro calibration)
        TimerAction(period=10.0, actions=[lane_detector, obstacle_detector, mission,
                                          lane_follower]),
    ])
