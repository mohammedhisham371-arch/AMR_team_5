"""
localization.launch.py  -  starts the EKF (sensor fusion: wheel odometry + IMU).

    ros2 launch amr_control localization.launch.py                      # simulation (default)
    ros2 launch amr_control localization.launch.py use_sim_time:=false  # real robot

Input : /diff_drive_controller/odom  and  /imu
Output: /odometry/filtered  and the TF  odom -> base_footprint
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ekf_params = os.path.join(get_package_share_directory('amr_control'), 'config', 'ekf.yaml')
    # NEW (real robot): simulation uses Gazebo's clock, the real robot uses the Pi's clock
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params, {'use_sim_time': use_sim_time}])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true = simulation clock, false = real robot'),
        ekf,
    ])
