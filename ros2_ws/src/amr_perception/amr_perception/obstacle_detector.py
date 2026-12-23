"""
obstacle_detector.py  -  the robot's "ears": 3 ultrasonic sensors -> one simple form.

It READS (each sensor = 5 rays spread over 15 deg, like the cone of a real HC-SR04):
  /ultrasonic_front/scan   /ultrasonic_left/scan   /ultrasonic_right/scan
It WRITES (20 times per second):
  /obstacles/info   (amr_interfaces/ObstacleInfo)

For every sensor:
  1. distance = the CLOSEST valid ray ("the closest thing in my torch beam")
  2. "detected" only if the distance is below a threshold for several readings
     IN A ROW (confirm_count). One noisy reading is not enough.
     Like a guard who sees something move: he looks twice before shouting "STOP!"
  3. If a sensor stops talking (no message for sensor_timeout) -> distance = inf,
     detected = false, and a WARNING. A broken sensor must never look like "obstacle!"
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from amr_interfaces.msg import ObstacleInfo

SENSORS = ('front', 'left', 'right')


class ObstacleDetector(Node):

    def __init__(self):
        super().__init__('obstacle_detector')

        # ---------------- Parameters (knobs) ----------------
        self.declare_parameter('front_threshold', 1.2)   # m: closer than this in front = obstacle
        self.declare_parameter('side_threshold', 0.4)    # m: closer than this at the side = obstacle
        self.declare_parameter('confirm_count', 3)       # readings in a row needed to say "detected"
        self.declare_parameter('sensor_timeout', 0.5)    # s: no message for this long = sensor dead
        self.declare_parameter('publish_rate', 20.0)     # Hz

        # ---------------- Memory: one small "box" per sensor ----------------
        self.distance = {s: math.inf for s in SENSORS}
        self.hits_in_a_row = {s: 0 for s in SENSORS}
        self.detected = {s: False for s in SENSORS}
        self.last_time = {s: None for s in SENSORS}

        # ---------------- Listen to the 3 sensors ----------------
        # One callback for all 3. "lambda" just remembers WHICH sensor called.
        for s in SENSORS:
            self.create_subscription(
                LaserScan, f'/ultrasonic_{s}/scan',
                lambda msg, name=s: self.on_scan(name, msg),
                qos_profile_sensor_data)

        self.pub = self.create_publisher(ObstacleInfo, '/obstacles/info', 10)
        self.create_timer(1.0 / self.get_parameter('publish_rate').value, self.publish)
        self.get_logger().info('Obstacle detector started. Listening to 3 ultrasonic sensors...')

    # ------------------------------------------------------------------
    def on_scan(self, name, msg: LaserScan):
        """A new reading from one sensor."""
        # 1. keep only VALID rays (inside the sensor's range, not inf / nan)
        valid = [r for r in msg.ranges
                 if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        d = min(valid) if valid else math.inf          # the closest thing in the beam
        self.distance[name] = d
        self.last_time[name] = self.get_clock().now()

        # 2. confirmation: count readings in a row that are "close"
        limit = self.get_parameter(
            'front_threshold' if name == 'front' else 'side_threshold').value
        if d < limit:
            self.hits_in_a_row[name] += 1
        else:
            self.hits_in_a_row[name] = 0
        self.detected[name] = self.hits_in_a_row[name] >= self.get_parameter('confirm_count').value

    # ------------------------------------------------------------------
    def publish(self):
        """20 times per second: fill the form and send it."""
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return                                      # sim clock not running yet

        timeout = self.get_parameter('sensor_timeout').value
        for s in SENSORS:
            t = self.last_time[s]
            if t is None or (now - t).nanoseconds * 1e-9 > timeout:
                if t is not None:
                    self.get_logger().warn(f'{s} ultrasonic is silent!', throttle_duration_sec=2.0)
                self.distance[s] = math.inf             # 3. dead sensor = "I don't know"
                self.hits_in_a_row[s] = 0
                self.detected[s] = False

        info = ObstacleInfo()
        info.header.stamp = now.to_msg()
        info.header.frame_id = 'base_footprint'
        info.front_distance = float(self.distance['front'])
        info.left_distance = float(self.distance['left'])
        info.right_distance = float(self.distance['right'])
        info.front_detected = self.detected['front']
        info.left_detected = self.detected['left']
        info.right_detected = self.detected['right']
        self.pub.publish(info)

        flags = ''.join(f' [{s.upper()} OBSTACLE]' for s in SENSORS if self.detected[s])
        self.get_logger().info(
            f'front {self.distance["front"]:5.2f} m | left {self.distance["left"]:5.2f} m | '
            f'right {self.distance["right"]:5.2f} m{flags}',
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
