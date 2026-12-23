"""
base_bridge.py  -  the translator between our ROS nodes and the ESP32 (the "feet").

In simulation, Gazebo's diff_drive_controller did this job. On the real robot this
node does it, with the SAME topic names, so lane_follower, mission and the EKF do
not notice any difference.

GOING DOWN  (brain -> feet)
    /diff_drive_controller/cmd_vel  (TwistStamped: v, w)   from lane_follower
        -> wheel speeds  wL = (v - w*L/2) / r ,  wR = (v + w*L/2) / r
        -> /wheel_cmd  (Vector3: x = left, y = right rad/s, z = 0 = PID mode)

GOING UP  (feet -> brain)
    /esp32/feedback  (Vector3: x = left, y = right rad/s, z = gyro yaw rate rad/s)
        -> v = r*(wR + wL)/2 ,  w = r*(wR - wL)/L
        -> /diff_drive_controller/odom   (nav_msgs/Odometry)   -> EKF "odom0"
        -> /imu                           (sensor_msgs/Imu)     -> EKF "imu0"
        -> /joint_states                  (wheel angles, so RViz can turn the wheels)
    /esp32/diag      (Vector3: x = gyro noise variance measured at ESP32 boot)

SAFETY: if lane_follower goes silent for cmd_timeout seconds, we send ZERO wheel
speeds (the ESP32 also stops by itself if /wheel_cmd stops for 0.5 s).

Why time stamps are made HERE: the micro-ROS clock on the ESP32 moves in 1-second
steps, so the Pi stamps every message when it arrives (USB delay is ~1-2 ms).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TwistStamped, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState


class BaseBridge(Node):
    def __init__(self):
        super().__init__('base_bridge')

        # ---------- parameters (real numbers are in config/hardware_params.yaml) ----------
        self.declare_parameter('wheel_radius', 0.0325)        # m  (6.5 cm wheel)
        self.declare_parameter('wheel_separation', 0.365)     # m  (centre to centre)
        self.declare_parameter('max_wheel_speed', 20.0)       # rad/s, never ask the ESP32 for more
        self.declare_parameter('cmd_timeout', 0.5)            # s, no cmd_vel -> wheels 0
        self.declare_parameter('cmd_rate', 20.0)              # Hz, how often /wheel_cmd is sent
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('gyro_variance', 1.0e-5)       # (rad/s)^2, replaced by /esp32/diag
        self.declare_parameter('odom_vx_variance', 4.0e-4)    # (m/s)^2   ~ 2 cm/s noise
        self.declare_parameter('odom_wz_variance', 2.5e-3)    # (rad/s)^2 ~ 0.05 rad/s (gyro is better)
        self.declare_parameter('left_joint', 'left_wheel_joint')
        self.declare_parameter('right_joint', 'right_wheel_joint')
        self.declare_parameter('debug_log', True)             # 1 Hz line: target vs measured wheels

        self.r = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_separation').value
        self.w_max = self.get_parameter('max_wheel_speed').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.gyro_var = self.get_parameter('gyro_variance').value
        self.vx_var = self.get_parameter('odom_vx_variance').value
        self.wz_var = self.get_parameter('odom_wz_variance').value
        self.joint_names = [self.get_parameter('left_joint').value,
                            self.get_parameter('right_joint').value]
        self.debug_log = self.get_parameter('debug_log').value

        # ---------- state ----------
        self.target_l = 0.0          # wheel targets we send (rad/s)
        self.target_r = 0.0
        self.last_cmd_time = None    # time of the last cmd_vel
        self.x = 0.0                 # wheel-only pose (the EKF makes the good one)
        self.y = 0.0
        self.yaw = 0.0
        self.angle_l = 0.0           # wheel angles for /joint_states
        self.angle_r = 0.0
        self.last_fb_time = None
        self.meas_l = 0.0
        self.meas_r = 0.0
        self.fb_count = 0

        # ---------- topics ----------
        # ESP32 topics are BEST EFFORT -> subscribe with the sensor-data profile
        self.create_subscription(Vector3, '/esp32/feedback', self.on_feedback, qos_profile_sensor_data)
        self.create_subscription(Vector3, '/esp32/diag', self.on_diag, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel', self.on_cmd_vel, 10)

        self.pub_wheel_cmd = self.create_publisher(Vector3, '/wheel_cmd', 10)
        self.pub_odom = self.create_publisher(Odometry, '/diff_drive_controller/odom', 10)
        self.pub_imu = self.create_publisher(Imu, '/imu', 10)
        self.pub_joints = self.create_publisher(JointState, '/joint_states', 10)

        rate = self.get_parameter('cmd_rate').value
        self.create_timer(1.0 / rate, self.send_wheel_cmd)
        if self.debug_log:
            self.create_timer(1.0, self.print_debug)

        self.get_logger().info(
            f'base_bridge ready: r={self.r:.4f} m, L={self.L:.4f} m, '
            f'max wheel {self.w_max:.1f} rad/s ({self.w_max * self.r:.2f} m/s)')

    # =====================================================================
    # GOING DOWN: cmd_vel (v, w) -> wheel speeds -> /wheel_cmd
    # =====================================================================
    def on_cmd_vel(self, msg: TwistStamped):
        v = msg.twist.linear.x
        w = msg.twist.angular.z
        wl = (v - w * self.L / 2.0) / self.r
        wr = (v + w * self.L / 2.0) / self.r

        # If one wheel would go faster than allowed, slow BOTH down by the same
        # factor -> the robot keeps the same curve, it just drives it slower.
        biggest = max(abs(wl), abs(wr))
        if biggest > self.w_max:
            scale = self.w_max / biggest
            wl *= scale
            wr *= scale

        self.target_l = wl
        self.target_r = wr
        self.last_cmd_time = self.get_clock().now()

    def send_wheel_cmd(self):
        # Safety: lane_follower silent (stopped, crashed) -> wheels 0
        now = self.get_clock().now()
        if self.last_cmd_time is None or \
                (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout:
            self.target_l = 0.0
            self.target_r = 0.0

        cmd = Vector3()
        cmd.x = float(self.target_l)
        cmd.y = float(self.target_r)
        cmd.z = 0.0                       # 0 = PID mode (rad/s) on the ESP32
        self.pub_wheel_cmd.publish(cmd)

    # =====================================================================
    # GOING UP: wheel speeds + gyro -> odometry, imu, joint states
    # =====================================================================
    def on_diag(self, msg: Vector3):
        if msg.x > 0.0:                               # -1 means "no IMU found"
            self.gyro_var = max(float(msg.x), 1.0e-6)

    def on_feedback(self, msg: Vector3):
        now = self.get_clock().now()
        stamp = now.to_msg()
        wl, wr, gz = msg.x, msg.y, msg.z
        self.meas_l, self.meas_r = wl, wr
        self.fb_count += 1

        if self.last_fb_time is None:
            self.last_fb_time = now
            return
        dt = (now - self.last_fb_time).nanoseconds * 1e-9
        self.last_fb_time = now
        if dt <= 0.0 or dt > 0.5:          # first message after a pause: skip integration
            dt = 0.0

        # ---- robot speed from the two wheel speeds ----
        v = self.r * (wr + wl) / 2.0
        w = self.r * (wr - wl) / self.L

        # ---- wheel-only pose (midpoint integration). The EKF publishes the TF. ----
        mid = self.yaw + w * dt / 2.0
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))

        # ---- /diff_drive_controller/odom ----
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        odom.pose.covariance[0] = 1e3          # pose not used by the EKF (only speeds)
        odom.pose.covariance[7] = 1e3
        odom.pose.covariance[35] = 1e3
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        odom.twist.covariance[0] = self.vx_var     # vx
        odom.twist.covariance[7] = 1e-6            # vy = 0 for sure (wheels can't slide sideways)
        odom.twist.covariance[35] = self.wz_var    # vyaw
        self.pub_odom.publish(odom)

        # ---- /imu (only the yaw rate is real) ----
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.imu_frame
        imu.orientation_covariance[0] = -1.0            # -1 = no orientation given
        imu.linear_acceleration_covariance[0] = -1.0    # -1 = no acceleration given
        imu.angular_velocity.z = gz
        imu.angular_velocity_covariance[0] = 1e3
        imu.angular_velocity_covariance[4] = 1e3
        imu.angular_velocity_covariance[8] = self.gyro_var
        self.pub_imu.publish(imu)

        # ---- /joint_states (wheel angles, for RViz) ----
        self.angle_l += wl * dt
        self.angle_r += wr * dt
        js = JointState()
        js.header.stamp = stamp
        js.name = self.joint_names
        js.position = [self.angle_l, self.angle_r]
        js.velocity = [wl, wr]
        self.pub_joints.publish(js)

    # =====================================================================
    def print_debug(self):
        self.get_logger().info(
            f'wheels  target L {self.target_l:6.2f}  R {self.target_r:6.2f} | '
            f'measured L {self.meas_l:6.2f}  R {self.meas_r:6.2f} rad/s | '
            f'feedback {self.fb_count} Hz | odom x {self.x:5.2f} y {self.y:5.2f} '
            f'yaw {math.degrees(self.yaw):6.1f} deg')
        self.fb_count = 0


def main(args=None):
    rclpy.init(args=args)
    node = BaseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Last word to the ESP32: stop
        try:
            node.pub_wheel_cmd.publish(Vector3(x=0.0, y=0.0, z=0.0))
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
