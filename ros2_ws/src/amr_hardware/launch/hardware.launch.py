"""
hardware.launch.py  -  starts the REAL robot's "drivers" (replaces amr_gazebo/sim.launch.py).

    ros2 launch amr_hardware hardware.launch.py                      # everything automatic
    ros2 launch amr_hardware hardware.launch.py serial_port:=/dev/ttyACM0   # force a port
    ros2 launch amr_hardware hardware.launch.py video_device:=/dev/video2   # force a camera
    ros2 launch amr_hardware hardware.launch.py use_camera:=false

Starts:
  1. micro_ros_agent        USB link to the ESP32 (wheels, encoders, gyro)
  2. robot_state_publisher  robot model -> TF (camera position for the lane detector)
  3. base_bridge            cmd_vel -> /wheel_cmd ;  /esp32/feedback -> odom + imu
  4. v4l2_camera            USB webcam -> /camera/image_raw + /camera/camera_info

AUTOMATIC at every start:
  a) FREE the devices: a camera driver or micro-ROS agent left over from an earlier run
     keeps the camera/USB port "busy" -> we stop them first.
  b) FIND the devices by NAME (not by number):
       camera -> /dev/v4l/by-id/...WebCamera...-video-index0   (fixed name)
       ESP32  -> /dev/serial/by-id/...CP210x...                 (fixed name)
     The numbers (video0, ttyUSB0) can change after unplugging; the by-id names do not.

  5. ultrasonic_node        HC-SR04 -> /ultrasonic_front/scan   (only if use_ultrasonic:=true)
"""
import glob
import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ----------------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------------
def free_old_drivers():
    """Stop a camera driver / micro-ROS agent left over from an earlier run.
    (Only ONE robot program may use the camera and the ESP32 port at a time.)"""
    stopped = []
    for name in ('v4l2_camera_node', 'micro_ros_agent'):
        r = subprocess.run(['pkill', '-f', name], capture_output=True)
        if r.returncode == 0:          # 0 = something was found and stopped
            stopped.append(name)
    if stopped:
        time.sleep(1.5)                # give the kernel time to release the devices
    return stopped


def find_camera():
    """Webcam: prefer the fixed by-id name (capture node = video-index0)."""
    links = sorted(glob.glob('/dev/v4l/by-id/*-video-index0'))
    for link in links:                 # prefer our webcam if there are several
        if 'WebCamera' in link or 'Webcam' in link or 'webcam' in link:
            return link
    if links:
        return links[0]
    return '/dev/video0'               # fallback


def find_esp32():
    """ESP32: prefer the fixed by-id name of its USB-serial chip (CP210x / CH340)."""
    links = sorted(glob.glob('/dev/serial/by-id/*'))
    for key in ('CP210', 'Silicon_Labs', 'CH340', 'CH9102', '1a86'):
        for link in links:
            if key in link:
                return link
    if links:
        return links[0]
    for dev in ('/dev/ttyUSB0', '/dev/ttyACM0'):   # fallback
        if os.path.exists(dev):
            return dev
    return '/dev/ttyUSB0'


# ----------------------------------------------------------------------------
def launch_setup(context, *args, **kwargs):
    actions = []

    # a) free the devices
    stopped = free_old_drivers()
    if stopped:
        actions.append(LogInfo(msg=f'[hardware] stopped leftover programs: {", ".join(stopped)}'))

    # b) find the devices
    serial_port = LaunchConfiguration('serial_port').perform(context)
    video_device = LaunchConfiguration('video_device').perform(context)
    use_camera = LaunchConfiguration('use_camera').perform(context).lower() == 'true'
    if serial_port == 'auto':
        serial_port = find_esp32()
    if video_device == 'auto':
        video_device = find_camera()
    actions.append(LogInfo(msg=f'[hardware] ESP32 port: {serial_port}'))
    if use_camera:
        actions.append(LogInfo(msg=f'[hardware] camera:     {video_device}'))

    hw_share = get_package_share_directory('amr_hardware')
    hw_params = os.path.join(hw_share, 'config', 'hardware_params.yaml')
    xacro_file = os.path.join(get_package_share_directory('amr_description'),
                              'urdf', 'amr.urdf.xacro')
    # real_robot:=true -> wheel size and camera position of the REAL robot
    robot_description = ParameterValue(Command(['xacro ', xacro_file, ' real_robot:=true']), value_type=str)

    # 1. ESP32 link
    actions.append(Node(
        package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
        arguments=['serial', '--dev', serial_port, '-b', '115200'],
        output='screen'))

    # 2. robot model -> TF
    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        output='screen'))

    # 3. ESP32 <-> ROS translator
    actions.append(Node(
        package='amr_hardware', executable='base_bridge', name='base_bridge',
        parameters=[hw_params, {'use_sim_time': False}],
        output='screen'))

    # 4. camera (namespace 'camera' -> /camera/image_raw, /camera/camera_info)
    if use_camera:
        camera_params = {
            'video_device': video_device,
            'pixel_format': 'YUYV',            # raw format: 1280x720 at 10 fps on this webcam
            'image_size': [1280, 720],         # 16:9 = full sensor width (both tapes visible)
            'output_encoding': 'rgb8',
            'camera_frame_id': 'camera_link_optical',   # same frame name as in the URDF
            'use_sim_time': False,
        }
        # Calibration file in the package (optional). If it does not exist, the driver
        # uses its default: ~/.ros/camera_info/<camera name>.yaml
        calib_file = os.path.join(hw_share, 'config', 'camera_info.yaml')
        if os.path.exists(calib_file):
            camera_params['camera_info_url'] = 'file://' + calib_file
        actions.append(Node(
            package='v4l2_camera', executable='v4l2_camera_node', name='camera',
            namespace='camera', parameters=[camera_params], output='screen'))

    # 5. ultrasonic sensor(s) on the Pi pins (Task 2)
    if LaunchConfiguration('use_ultrasonic').perform(context).lower() == 'true':
        actions.append(Node(
            package='amr_hardware', executable='ultrasonic_node', name='ultrasonic_node',
            parameters=[hw_params, {'use_sim_time': False}],
            output='screen'))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='auto',
                              description="ESP32 USB port, or 'auto' to find it by name"),
        DeclareLaunchArgument('video_device', default_value='auto',
                              description="webcam device, or 'auto' to find it by name"),
        DeclareLaunchArgument('use_camera', default_value='true',
                              description='start the webcam driver'),
        DeclareLaunchArgument('use_ultrasonic', default_value='false',
                              description='start the ultrasonic sensor(s) (Task 2)'),
        OpaqueFunction(function=launch_setup),
    ])
