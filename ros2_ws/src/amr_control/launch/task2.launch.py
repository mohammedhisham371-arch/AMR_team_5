"""
task2.launch.py  -  TASK 2 (overtake 2 obstacles) with ONE command.

    ros2 launch amr_control task2.launch.py
    ros2 launch amr_control task2.launch.py debug_view:=false

It starts:
  1. the simulation, Task 2 world, robot in the RIGHT lane   <- amr_gazebo/sim.launch.py
     + the EKF                                              <- amr_control/localization.launch.py
  2. lane_detector      (eyes: camera)                       <- amr_perception
  3. obstacle_detector  (eyes: 3 ultrasonics)                <- amr_perception
  4. mission            (brain: WHEN to change lane)         <- amr_control
  5. lane_follower      (driver: HOW to drive / change lane) <- amr_control
  6. (optional) the dashboard window: camera + bird's-eye + status + log

All the numbers come from config/task2_params.yaml
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    control = get_package_share_directory('amr_control')
    params = os.path.join(control, 'config', 'task2_params.yaml')
    sim_time = {'use_sim_time': True}

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr_gazebo'), 'launch', 'sim.launch.py')),
        launch_arguments={'world': 'task2'}.items())   # world default = right lane

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(control, 'launch', 'localization.launch.py')))

    lane_detector = Node(package='amr_perception', executable='lane_detector',
                         name='lane_detector', output='screen',
                         parameters=[params, sim_time])
    obstacle_detector = Node(package='amr_perception', executable='obstacle_detector',
                             name='obstacle_detector', output='screen',
                             parameters=[sim_time])
    mission = Node(package='amr_control', executable='mission',
                   name='mission', output='screen',
                   parameters=[sim_time])
    lane_follower = Node(package='amr_control', executable='lane_follower',
                         name='lane_follower', output='screen',
                         parameters=[params, sim_time])
    viewer = Node(package='amr_control', executable='dashboard', name='dashboard',
                  parameters=[sim_time],
                  condition=IfCondition(LaunchConfiguration('debug_view')))

    return LaunchDescription([
        DeclareLaunchArgument('debug_view', default_value='true',
                              description='show the dashboard window'),
        sim,
        localization,
        TimerAction(period=8.0, actions=[lane_detector, obstacle_detector, mission,
                                         lane_follower, viewer]),
    ])
