"""
task1.launch.py  -  TASK 1 with ONE command.

    ros2 launch amr_control task1.launch.py                     # start 8 cm left, turned 10 deg
    ros2 launch amr_control task1.launch.py start_y:=0 start_yaw_deg:=0   # start centred
    ros2 launch amr_control task1.launch.py start_y:=-0.08 start_yaw_deg:=-10  # other side
    ros2 launch amr_control task1.launch.py debug_view:=false   # no picture window

It starts:
  1. the simulation (Gazebo + robot + bridge + controllers)  <- amr_gazebo/sim.launch.py
     + the EKF (wheels + IMU fusion)                         <- amr_control/localization.launch.py
  2. lane_detector  (the eyes)                                 <- amr_perception
  3. lane_follower  (the driver)                               <- amr_control
  4. (optional) the dashboard window: camera + bird's-eye + status + log

All the numbers come from config/task1_params.yaml
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import math
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    control = get_package_share_directory('amr_control')
    params = os.path.join(control, 'config', 'task1_params.yaml')

    debug_view = LaunchConfiguration('debug_view')

    # NEW: the start pose (a "disturbance" to show the steering works)
    start_y = float(LaunchConfiguration('start_y').perform(context))
    start_yaw = math.radians(float(LaunchConfiguration('start_yaw_deg').perform(context)))

    # 1. the simulation, Task 1 world, robot placed at the chosen start pose
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr_gazebo'), 'launch', 'sim.launch.py')),
        launch_arguments={'world': 'task1',
                          'y': str(start_y),
                          'yaw': str(start_yaw)}.items())

    # 1b. NEW 5.2: localization (EKF) -> /odometry/filtered + TF odom -> base_footprint
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(control, 'launch', 'localization.launch.py')))

    # 2. the eyes
    lane_detector = Node(
        package='amr_perception', executable='lane_detector', name='lane_detector',
        output='screen',
        parameters=[params, {'use_sim_time': True}])

    # 3. the driver
    lane_follower = Node(
        package='amr_control', executable='lane_follower', name='lane_follower',
        output='screen',
        parameters=[params, {'use_sim_time': True}])

    # 4. optional dashboard window (camera + bird's-eye + status + log)
    viewer = Node(
        package='amr_control', executable='dashboard', name='dashboard',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(debug_view))

    return [
        sim,
        localization,
        # Wait a few seconds so Gazebo + the robot are ready before the brain starts
        # (like waiting for the car engine to warm up before driving).
        TimerAction(period=8.0, actions=[lane_detector, lane_follower, viewer]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('debug_view', default_value='true',
                              description='show the dashboard window'),
        # NEW: start off-centre by default, to SHOW that the robot steers back
        DeclareLaunchArgument('start_y', default_value='0.08',
                              description='start position, metres to the LEFT of the lane centre'),
        DeclareLaunchArgument('start_yaw_deg', default_value='10',
                              description='start angle, degrees turned LEFT'),
        OpaqueFunction(function=launch_setup),
    ])
