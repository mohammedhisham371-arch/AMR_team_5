"""
ultrasonic_node.py  -  reads the REAL HC-SR04 sensor(s) on the Raspberry Pi pins.

It WRITES  /ultrasonic_front/scan  (sensor_msgs/LaserScan with 1 ray), the same topic
as the simulation. So obstacle_detector and mission work without any change.

How an HC-SR04 works (like shouting at a mountain and timing the echo):
  1. we give TRIG a very short pulse        -> the sensor shouts (too high for our ears)
  2. ECHO goes HIGH, and goes LOW again when the sound comes back
  3. distance = time * speed of sound / 2   (/2 because the sound goes there AND back)

What is published:
  a distance  -> something is there
  inf         -> the sensor answered, but nothing is within max_range
  no message  -> the sensor did NOT answer (loose wire?) + a warning here.
                 obstacle_detector then also says "front ultrasonic is silent!"

Later, for the side sensors: only add them to `sensors` in hardware_params.yaml.
"""
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SPEED_OF_SOUND = 343.0       # m/s at 20 deg C
NO_ANSWER = None             # the sensor said nothing at all


class HCSR04:
    """One sensor: 1 trigger pin + 1 echo pin."""

    def __init__(self, trigger, echo, max_range, clock=time.perf_counter, sleep=time.sleep):
        self.trigger, self.echo = trigger, echo
        self.max_range = max_range
        self.clock, self.sleep = clock, sleep
        self.last = deque(maxlen=3)          # last 3 readings, for the median
        self.waiting_since = None            # ECHO is still HIGH from the measurement before

    def measure_once(self):
        """One shout. Returns metres, inf (nothing there) or NO_ANSWER."""
        if self.echo.value:
            # With nothing in front, many sensors keep ECHO high for up to 0.2 s: normal.
            now = self.clock()
            if self.waiting_since is None:
                self.waiting_since = now
            return math.inf if now - self.waiting_since < 0.4 else NO_ANSWER
        self.waiting_since = None

        self.trigger.on()
        self.sleep(0.00002)                  # 20 microseconds
        self.trigger.off()

        t0 = self.clock()
        while not self.echo.value:           # wait for the echo pulse to start
            if self.clock() - t0 > 0.02:
                return NO_ANSWER
        start = self.clock()
        longest = 2 * self.max_range / SPEED_OF_SOUND
        while self.echo.value:               # wait for the sound to come back
            if self.clock() - start > longest:
                return math.inf              # too far = nothing there
        return (self.clock() - start) * SPEED_OF_SOUND / 2

    def read(self):
        """Median of the last 3 shouts: one crazy reading is ignored."""
        d = self.measure_once()
        if d is NO_ANSWER:
            self.last.clear()
            return NO_ANSWER
        self.last.append(d)
        return sorted(self.last)[len(self.last) // 2]


class UltrasonicNode(Node):

    def __init__(self):
        super().__init__('ultrasonic_node')
        from gpiozero import InputDevice, OutputDevice     # only exists on the Pi

        self.declare_parameter('sensors', ['front'])       # later: ['front', 'left', 'right']
        self.declare_parameter('rate', 15.0)               # shouts per second (all sensors)
        self.declare_parameter('max_range', 3.0)           # m
        # GPIO numbers (BCM), not the physical pin numbers
        self.declare_parameter('front_trigger', 23)
        self.declare_parameter('front_echo', 24)
        self.declare_parameter('left_trigger', 17)
        self.declare_parameter('left_echo', 27)
        self.declare_parameter('right_trigger', 5)
        self.declare_parameter('right_echo', 6)

        p = lambda name: self.get_parameter(name).value
        self.max_range = float(p('max_range'))
        self.sensors, self.pubs, self.silent = {}, {}, {}
        for name in p('sensors'):
            trig, echo = p(f'{name}_trigger'), p(f'{name}_echo')
            self.sensors[name] = HCSR04(OutputDevice(trig), InputDevice(echo), self.max_range)
            self.pubs[name] = self.create_publisher(
                LaserScan, f'/ultrasonic_{name}/scan', qos_profile_sensor_data)
            self.silent[name] = 0
            self.get_logger().info(f'{name} ultrasonic: TRIG GPIO {trig}, ECHO GPIO {echo}')

        self.create_timer(1.0 / p('rate'), self.step)

    def step(self):
        for name, sensor in self.sensors.items():
            d = sensor.read()
            if d is NO_ANSWER:
                self.silent[name] += 1
                if self.silent[name] >= 5:
                    self.get_logger().error(
                        f'{name} ultrasonic does NOT ANSWER -> check the wires!',
                        throttle_duration_sec=2.0)
                continue
            self.silent[name] = 0
            msg = LaserScan()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = f'ultrasonic_{name}_link'
            msg.range_min, msg.range_max = 0.02, self.max_range
            msg.ranges = [float(d)]
            self.pubs[name].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
