"""
real_task1.launch.py  -  TASK 1 on the REAL robot with ONE command (runs on the Pi).

    ros2 launch amr_control real_task1.launch.py

Same brain as the simulation (task1.launch.py), but:
  - amr_hardware/hardware.launch.py instead of Gazebo  (ESP32, camera, robot model)
  - real clock (use_sim_time = false)
  - real_task1_params.yaml (0.3 m/s, real camera / track numbers)
  - no dashboard here (the Pi has no screen): run it on the laptop instead

It starts:
  1. hardware: micro-ROS agent + base_bridge + camera + robot_state_publisher
  2. EKF (wheels + gyro)                     -> /odometry/filtered
  3. lane_detector (the eyes)                -> /lane/info
  4. lane_follower (the driver)              -> /diff_drive_controller/cmd_vel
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
    params = os.path.join(control, 'config', 'real_task1_params.yaml')
    real_time = {'use_sim_time': False}

    # 1. the real robot's drivers (replaces the Gazebo simulation)
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr_hardware'), 'launch', 'hardware.launch.py')),
        launch_arguments={'serial_port': LaunchConfiguration('serial_port')}.items())

    # 2. EKF with the REAL clock
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(control, 'launch', 'localization.launch.py')),
        launch_arguments={'use_sim_time': 'false'}.items())

    # 3. the eyes
    lane_detector = Node(
        package='amr_perception', executable='lane_detector', name='lane_detector',
        output='screen', parameters=[params, real_time])

    # 4. the driver
    lane_follower = Node(
        package='amr_control', executable='lane_follower', name='lane_follower',
        output='screen', parameters=[params, real_time])

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='auto',
                              description="ESP32 USB port, or 'auto' to find it by name"),
        hardware,
        localization,
        # Wait until the ESP32 is connected and the camera streams (~8 s: gyro calibration)
        TimerAction(period=10.0, actions=[lane_detector, lane_follower]),
    ])
