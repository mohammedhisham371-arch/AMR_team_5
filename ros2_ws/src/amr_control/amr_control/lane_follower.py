"""
lane_follower.py  -  the DRIVER (motion controller). Used by Task 1 AND Task 2.

It READS:
  /lane/info            (amr_interfaces/LaneInfo)  <- lane_detector (camera)
  /odometry/filtered    (nav_msgs/Odometry)        <- EKF (wheels + IMU)
  /mission/target_lane  (std_msgs/String)          <- mission brain (Task 2 only): "left" / "right"
It WRITES:
  /diff_drive_controller/cmd_vel  (geometry_msgs/TwistStamped) -> the motors
  /controller/current_lane        (std_msgs/String)            -> "I am now in lane X"

It has 3 driving MODES:

  1. FOLLOW  (camera):   w = k_heading * heading_error + k_lateral * lateral_error
       heading_error: "am I pointing along the lane?"   lateral_error: "am I in the middle?"
       Both are + when the lane is to my LEFT -> w + -> turn LEFT.

  2. CHANGE  (EKF):      move sideways by ONE lane width (0.419 m), using the SAME rule,
       but the errors come from the EKF position instead of the camera:
         lateral error = "how far am I from the NEW lane centre"  (clipped, so the turn stays gentle)
         heading error = "angle between me and the road"
       Why not the camera? During a lane change the robot crosses the middle tape and points
       ~30 deg away from the road: the camera is confused for a moment. The IMU is not. (EKF!)

  3. HOLD (EKF): just after a lane change, until the camera gives a fresh valid lane:
       drive straight along the road using the EKF heading.

Speed control: slow down when the heading error is big. Stop at goal_distance.
Safety: no valid lane for lane_timeout in FOLLOW mode -> STOP.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from amr_interfaces.msg import LaneInfo


def wrap(angle):
    """Keep an angle between -pi and +pi (like a clock: 13 o'clock = 1 o'clock)."""
    return math.atan2(math.sin(angle), math.cos(angle))


class LaneFollower(Node):

    def __init__(self):
        super().__init__('lane_follower')

        # ---------------- Parameters (knobs) ----------------
        self.declare_parameter('steering_enabled', True)
        self.declare_parameter('max_speed', 0.4)
        self.declare_parameter('min_speed', 0.12)
        self.declare_parameter('k_heading', 2.5)
        self.declare_parameter('k_lateral', 6.0)
        self.declare_parameter('max_turn_rate', 1.5)
        self.declare_parameter('slow_down_angle', 0.5)
        self.declare_parameter('goal_distance', 10.3)
        self.declare_parameter('lane_timeout', 0.6)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('odom_topic', '/odometry/filtered')
        # NEW 6: lane change
        self.declare_parameter('start_lane', 'right')       # Task 2 starts in the right lane
        self.declare_parameter('lane_width', 0.419)         # m, one lane = one sideways step
        self.declare_parameter('change_speed', 0.3)         # m/s during a lane change
        self.declare_parameter('change_max_error', 0.25)    # m, clip -> max heading ~33 deg
        self.declare_parameter('change_done_lateral', 0.03) # m: "arrived" when closer than this
        self.declare_parameter('change_done_heading_deg', 5.0)

        # ---------------- Memory ----------------
        self.last_valid_lane = None
        self.last_valid_time = None
        self.odom = None                 # (x, y, yaw) from the EKF
        self.start_xy = None
        self.distance = 0.0
        self.start_time = None
        self.finished = False

        self.current_lane = self.get_parameter('start_lane').value
        self.target_lane = self.current_lane
        self.mode = 'FOLLOW'
        self.change = None               # data of the running lane change
        self.hold_since = None           # when HOLD mode started
        self.road_yaw = None             # direction of the road (EKF yaw), learned from the camera

        # ---------------- Talk to other nodes ----------------
        self.create_subscription(LaneInfo, '/lane/info', self.on_lane, 10)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10)
        self.create_subscription(String, '/mission/target_lane', self.on_target_lane, 10)
        self.pub_cmd = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.pub_lane = self.create_publisher(String, '/controller/current_lane', 10)

        self.create_timer(1.0 / self.get_parameter('control_rate').value, self.control_loop)
        self.create_timer(0.2, self.publish_current_lane)     # tell everybody 5x per second
        self.get_logger().info('Lane follower started. Waiting for lane info + odometry...')

    # ------------------------------------------------------------------
    def on_lane(self, msg: LaneInfo):
        if self.get_clock().now().nanoseconds == 0:
            return
        if not msg.valid:
            return
        if self.mode == 'CHANGE':
            return                   # camera is confused during a lane change -> ignore
        self.last_valid_lane = msg
        self.last_valid_time = self.get_clock().now()
        # Learn the road direction in EKF coordinates:
        #   heading_error = road direction - robot direction  ->  road = robot + heading_error
        if self.odom is not None:
            self.road_yaw = wrap(self.odom[2] + msg.heading_error)

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (p.position.x, p.position.y, yaw)
        if self.start_xy is None:
            self.start_xy = (p.position.x, p.position.y)
        self.distance = math.hypot(p.position.x - self.start_xy[0], p.position.y - self.start_xy[1])

    def on_target_lane(self, msg: String):
        if msg.data in ('left', 'right') and msg.data != self.target_lane:
            self.target_lane = msg.data
            self.get_logger().info(f'Mission asks for the {msg.data.upper()} lane')

    def publish_current_lane(self):
        self.pub_lane.publish(String(data=self.current_lane))

    # ------------------------------------------------------------------
    def control_loop(self):
        p = lambda name: self.get_parameter(name).value
        now = self.get_clock().now()

        if self.odom is None or (self.last_valid_lane is None and self.mode == 'FOLLOW'):
            self.send(0.0, 0.0)
            return

        # ---- Finished? ----
        if self.distance >= p('goal_distance'):
            if not self.finished:
                self.finished = True
                t = (now - self.start_time).nanoseconds * 1e-9 if self.start_time else 0.0
                self.get_logger().info(
                    f'FINISHED! Drove {self.distance:.2f} m in {t:.1f} s (simulation time)')
            self.send(0.0, 0.0)
            return

        if self.start_time is None:
            self.start_time = now
            self.get_logger().info('GO!')

        # ---- Start a lane change? ----
        if self.mode == 'FOLLOW' and self.target_lane != self.current_lane:
            self.start_lane_change()

        if self.mode == 'CHANGE':
            self.do_lane_change(p)
        elif self.mode == 'HOLD':
            self.do_hold(p, now)
        else:
            self.do_follow(p, now)

    # ------------------------------------------------------------------
    def do_follow(self, p, now):
        age = (now - self.last_valid_time).nanoseconds * 1e-9
        if age > p('lane_timeout'):
            self.get_logger().warn(f'No valid lane for {age:.1f} s -> STOP', throttle_duration_sec=1.0)
            self.send(0.0, 0.0)
            return
        lane = self.last_valid_lane
        w = 0.0
        if p('steering_enabled'):
            w = p('k_heading') * lane.heading_error + p('k_lateral') * lane.lateral_error
            w = max(-p('max_turn_rate'), min(p('max_turn_rate'), w))
        slow = min(1.0, abs(lane.heading_error) / p('slow_down_angle'))
        v = p('max_speed') - slow * (p('max_speed') - p('min_speed'))
        self.send(v, w)
        self.get_logger().info(
            f'[FOLLOW {self.current_lane}] d={self.distance:5.2f} m  v={v:.2f}  w={w:+.2f}  '
            f'(lat {lane.lateral_error * 100:+.1f} cm, head {math.degrees(lane.heading_error):+.1f} deg)',
            throttle_duration_sec=1.0)

    # ------------------------------------------------------------------
    def start_lane_change(self):
        """Remember where the road is, and where the NEW lane centre is (sideways)."""
        x, y, yaw = self.odom
        road = self.road_yaw if self.road_yaw is not None else yaw
        side = +1.0 if self.target_lane == 'left' else -1.0       # left = +y
        lane = self.last_valid_lane
        # sideways distance to the NEW lane centre, measured from where we are now:
        #   one lane width to the side + how far we already are from our lane centre
        offset = side * self.get_parameter('lane_width').value
        if lane is not None:
            offset += lane.lateral_error
        self.change = {'x0': x, 'y0': y, 'road': road, 'target': offset}
        self.mode = 'CHANGE'
        self.get_logger().info(
            f'LANE CHANGE {self.current_lane.upper()} -> {self.target_lane.upper()} '
            f'at d={self.distance:.2f} m (move {offset * 100:+.0f} cm sideways)')

    def sideways_and_heading(self):
        """Where am I compared to the road, using the EKF?"""
        x, y, yaw = self.odom
        c = self.change
        dx, dy = x - c['x0'], y - c['y0']
        # project the movement onto the "sideways" direction of the road (left = +)
        sideways = -dx * math.sin(c['road']) + dy * math.cos(c['road'])
        heading_error = wrap(c['road'] - yaw)          # + = road points more left than me
        return sideways, heading_error

    def do_lane_change(self, p):
        sideways, h = self.sideways_and_heading()
        e = self.change['target'] - sideways          # how far from the NEW lane centre
        e_clip = max(-p('change_max_error'), min(p('change_max_error'), e))
        w = p('k_heading') * h + p('k_lateral') * e_clip
        w = max(-p('max_turn_rate'), min(p('max_turn_rate'), w))
        self.send(p('change_speed'), w)
        self.get_logger().info(
            f'[CHANGE -> {self.target_lane}] d={self.distance:5.2f} m  '
            f'still {e * 100:+.1f} cm to go, heading {math.degrees(-h):+.1f} deg',
            throttle_duration_sec=0.5)

        if abs(e) < p('change_done_lateral') and abs(h) < math.radians(p('change_done_heading_deg')):
            self.current_lane = self.target_lane
            self.mode = 'HOLD'
            self.hold_since = self.get_clock().now()
            self.last_valid_lane = None                # old lane info is from the OLD lane
            self.get_logger().info(f'Lane change DONE: now in the {self.current_lane.upper()} lane')

    def do_hold(self, p, now):
        """After a lane change: drive straight (EKF) until the camera sees the new lane."""
        if self.last_valid_lane is not None:
            self.mode = 'FOLLOW'
            self.do_follow(p, now)
            return
        waited = (now - self.hold_since).nanoseconds * 1e-9
        if waited > p('lane_timeout'):
            self.get_logger().warn('Camera does not see the new lane -> STOP', throttle_duration_sec=1.0)
            self.send(0.0, 0.0)
            return
        _, h = self.sideways_and_heading()
        w = p('k_heading') * h
        self.send(p('change_speed'), w)

    # ------------------------------------------------------------------
    def send(self, v, w):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_footprint'
        cmd.twist.linear.x = float(v)
        cmd.twist.angular.z = float(w)
        self.pub_cmd.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    try:
        node.send(0.0, 0.0)
    except Exception:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
