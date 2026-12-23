"""
sim.launch.py  -  puts the robot into Gazebo with ONE command.

    ros2 launch amr_gazebo sim.launch.py                  # empty world
    ros2 launch amr_gazebo sim.launch.py world:=task1     # Task 1 track
    ros2 launch amr_gazebo sim.launch.py world:=task2     # Task 2 track
    ros2 launch amr_gazebo sim.launch.py world:=task1 y:=0.08 yaw:=0.17   # start off-centre

Order of things (like opening a shop in the morning):
  1. Open the building        -> start Gazebo with the chosen world
  2. Bring the worker in       -> robot_state_publisher + spawn the robot
  3. Connect the phone line    -> ros_gz_bridge (clock + sensors)
  4. Start the machines        -> controllers (ONLY after the robot exists)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# NEW 1.7: a small "menu" of worlds.
#   name  : (world file,             start x, start y, start yaw)
# Task 2 starts in the RIGHT lane (lane centre y = -0.2095 m)
WORLDS = {
    'empty': ('empty_world.sdf',     0.0,  0.0,    0.0),
    'task1': ('task1_lane.sdf',      0.0,  0.0,    0.0),
    'task2': ('task2_obstacles.sdf', 0.0, -0.2095, 0.0),
}


def launch_setup(context, *args, **kwargs):
    desc_pkg = get_package_share_directory('amr_description')
    gz_pkg = get_package_share_directory('amr_gazebo')

    # read the "world:=..." choice from the command line
    world_name = LaunchConfiguration('world').perform(context)
    if world_name not in WORLDS:
        raise RuntimeError(f"world must be one of {list(WORLDS)}, not '{world_name}'")
    world_file, x, y, yaw = WORLDS[world_name]

    # NEW: start pose can be changed from the command line (empty = world default)
    def override(name, default):
        value = LaunchConfiguration(name).perform(context)
        return float(value) if value != '' else default
    x = override('x', x)
    y = override('y', y)
    yaw = override('yaw', yaw)
    world = os.path.join(gz_pkg, 'worlds', world_file)

    xacro_file = os.path.join(desc_pkg, 'urdf', 'amr.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # 1. Gazebo (-r = start playing right away)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}',
                          'on_exit_shutdown': 'true'}.items())

    # 2a. robot_state_publisher (using Gazebo's clock)
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}])

    # 2b. put the robot into Gazebo at the start position of this world
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'amr',
                   '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)])

    # 3. bridge = translator Gazebo <-> ROS (clock + sensors)
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(gz_pkg, 'config', 'gz_bridge.yaml'),
                     'use_sim_time': True}])

    # 4. controllers: start them only AFTER "spawn" has finished
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'])
    diff = Node(package='controller_manager', executable='spawner',
                arguments=['diff_drive_controller'])
    start_jsb_after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[jsb]))
    start_diff_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=jsb, on_exit=[diff]))

    return [gazebo, rsp, spawn, bridge, start_jsb_after_spawn, start_diff_after_jsb]


def generate_launch_description():
    desc_pkg = get_package_share_directory('amr_description')

    return LaunchDescription([
        # 0. Gazebo must know where "package://amr_description/meshes/..." is
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_pkg)),

        # NEW 1.7: the "world:=..." switch (default = empty world)
        DeclareLaunchArgument('world', default_value='empty',
                              description='empty, task1 or task2'),
        # NEW: optional start pose (metres, radians). Empty = the world's default start.
        DeclareLaunchArgument('x', default_value='', description='start x [m]'),
        DeclareLaunchArgument('y', default_value='', description='start y [m] (+ = left)'),
        DeclareLaunchArgument('yaw', default_value='', description='start yaw [rad] (+ = turned left)'),

        OpaqueFunction(function=launch_setup),
    ])
