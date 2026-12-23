"""
mission.py  -  the MISSION BRAIN for Task 2 (a "state machine").

Task 2 (course PDF, section 4.2):
  1. start in the RIGHT lane
  2. detect obstacle 1 -> switch to the LEFT lane
  3. detect obstacle 2 -> switch back to the RIGHT lane
  4. finish the track
  "Lane changes must be triggered by the vehicle detecting the obstacle with its sensors."

CHANGED 7.1: works with ANY number of boxes, not only 2.
  The rule is now simple: "box in MY lane -> go to the OTHER lane", again and again.

A state machine is like a board game: you are always on ONE square (state),
and you move to the next square only when a rule (event) says so.

        ┌─────────────┐  front obstacle   ┌─────────────┐
   ──►  │ DRIVE_RIGHT │ ────────────────► │   GO_LEFT   │
        └─────────────┘                   └─────────────┘
               ▲ lane change done                │ lane change done
        ┌─────────────┐  front obstacle   ┌─────────────┐
        │  GO_RIGHT   │ ◄──────────────── │ DRIVE_LEFT  │
        └─────────────┘                   └─────────────┘
              (the driver stops at the finish line)

It READS:  /obstacles/info (obstacle_detector), /controller/current_lane (lane_follower)
It WRITES: /mission/target_lane ("left"/"right") and /mission/state (for us to watch)

It does NOT drive the motors. It only DECIDES. The driver (lane_follower) DOES.
Like a co-pilot who says "change lane now!", and the pilot turns the wheel.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from amr_interfaces.msg import ObstacleInfo


class Mission(Node):

    def __init__(self):
        super().__init__('mission')

        # 0 = no limit. 2 = stop reacting after 2 boxes (the old behaviour).
        self.declare_parameter('max_lane_changes', 0)
        # After a lane change, wait this long before we believe the front sensor again:
        # the last readings may still be from the box we just passed.
        self.declare_parameter('settle_time', 0.4)

        self.state = 'DRIVE_RIGHT'
        self.target_lane = 'right'
        self.current_lane = 'right'
        self.obstacles = None
        self.changes = 0             # how many lane changes we have started
        self.arrived_time = None     # when the last lane change finished

        self.create_subscription(ObstacleInfo, '/obstacles/info', self.on_obstacles, 10)
        self.create_subscription(String, '/controller/current_lane', self.on_current_lane, 10)
        self.pub_target = self.create_publisher(String, '/mission/target_lane', 10)
        self.pub_state = self.create_publisher(String, '/mission/state', 10)

        self.create_timer(0.05, self.step)       # think 20 times per second
        self.get_logger().info(f'Mission started in state {self.state}')

    def on_obstacles(self, msg: ObstacleInfo):
        self.obstacles = msg

    def on_current_lane(self, msg: String):
        self.current_lane = msg.data

    def go_to(self, new_state, why):
        self.get_logger().info(f'{self.state} -> {new_state}   ({why})')
        self.state = new_state

    def ready(self):
        """May we react to the front sensor now?"""
        limit = self.get_parameter('max_lane_changes').value
        if limit > 0 and self.changes >= limit:
            return False
        if self.arrived_time is None:
            return True
        waited = (self.get_clock().now() - self.arrived_time).nanoseconds * 1e-9
        return waited >= self.get_parameter('settle_time').value

    # ------------------------------------------------------------------
    def step(self):
        """20 times per second: look at the facts, maybe move to the next state."""
        obs = self.obstacles
        if obs is not None:
            if self.state in ('DRIVE_RIGHT', 'DRIVE_LEFT'):
                if obs.front_detected and self.ready():
                    other = 'left' if self.state == 'DRIVE_RIGHT' else 'right'
                    busy = obs.left_detected if other == 'left' else obs.right_detected
                    if busy:
                        self.get_logger().warn(
                            f'Obstacle ahead but {other.upper()} lane is busy -> wait',
                            throttle_duration_sec=1.0)
                    else:
                        self.changes += 1
                        self.target_lane = other
                        self.go_to(f'GO_{other.upper()}',
                                   f'obstacle {self.changes} ahead at '
                                   f'{obs.front_distance:.2f} m')

            elif self.current_lane == self.target_lane:      # GO_LEFT / GO_RIGHT: arrived
                self.arrived_time = self.get_clock().now()
                self.go_to(f'DRIVE_{self.target_lane.upper()}', 'lane change finished')

        self.pub_target.publish(String(data=self.target_lane))
        self.pub_state.publish(String(data=self.state))


def main(args=None):
    rclpy.init(args=args)
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
