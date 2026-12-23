"""
dashboard.py  -  ONE window that shows EVERYTHING (like a car dashboard).

   ┌──────────────────────────────┬──────────────────────────────┐
   │  CAMERA (what the robot sees)│  BIRD'S-EYE (lane from above)│
   ├──────────────────────────────┼──────────────────────────────┤
   │  STATUS: mission state, lane,│  LOG: the important terminal │
   │  speed, distance, time,      │  messages (colours: white =  │
   │  lane errors, 3 ultrasonics  │  info, yellow = warn, red)   │
   └──────────────────────────────┴──────────────────────────────┘

It only LISTENS (it never drives). Like the screen behind the wheel of a car:
it shows the speed, but it does not press the pedal.

Keys in the window:   s = save a screenshot     q = close the dashboard
Parameter: record_video:=/path/file.mp4  -> also records the window (for the report video!)
"""
import math
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from rcl_interfaces.msg import Log
from amr_interfaces.msg import LaneInfo, ObstacleInfo

W, H = 1280, 760          # window size
TOP_H = 480               # height of the 2 pictures
FONT = cv2.FONT_HERSHEY_SIMPLEX
WHITE, GREY, GREEN = (235, 235, 235), (140, 140, 140), (80, 220, 80)
YELLOW, RED, BLUE = (40, 210, 240), (70, 70, 240), (240, 170, 60)
BG = (30, 30, 30)

# Log level numbers (from rcl_interfaces/Log)
LEVEL_COLOUR = {10: GREY, 20: WHITE, 30: YELLOW, 40: RED, 50: RED}


class Dashboard(Node):

    def __init__(self):
        super().__init__('dashboard')
        self.declare_parameter('title', 'AMR dashboard')
        self.declare_parameter('record_video', '')
        self.declare_parameter('log_nodes', ['mission', 'lane_follower', 'obstacle_detector',
                                             'lane_detector'])
        self.declare_parameter('front_threshold', 1.2)   # only for the colour of the bars
        self.declare_parameter('side_threshold', 0.4)

        self.bridge = CvBridge()
        self.camera = None
        self.bird = None
        self.lane = None
        self.obs = None
        self.state = None
        self.current_lane = None
        self.v = self.w = 0.0
        self.start_xy = None
        self.distance = 0.0
        self.start_time = None       # sim time when the robot first moved
        self.end_time = None
        self.logs = deque(maxlen=14)
        self.finished_text = None

        self.create_subscription(Image, '/lane/debug/frame', self.on_camera, 1)
        self.create_subscription(Image, '/lane/debug/birdeye', self.on_bird, 1)
        self.create_subscription(LaneInfo, '/lane/info', lambda m: setattr(self, 'lane', m), 10)
        self.create_subscription(ObstacleInfo, '/obstacles/info',
                                 lambda m: setattr(self, 'obs', m), 10)
        self.create_subscription(String, '/mission/state',
                                 lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(String, '/controller/current_lane',
                                 lambda m: setattr(self, 'current_lane', m.data), 10)
        self.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_subscription(Log, '/rosout', self.on_log, 100)

        self.window = self.get_parameter('title').value
        cv2.namedWindow(self.window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window, W, H)

        self.writer = None
        path = self.get_parameter('record_video').value
        if path:
            self.writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), 10, (W, H))
            self.get_logger().info(f'Recording the dashboard to {path}')

        self.create_timer(0.1, self.draw)      # redraw 10x per second

    # ---------------- listeners ----------------
    def on_camera(self, msg):
        self.camera = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def on_bird(self, msg):
        self.bird = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def on_cmd(self, msg):
        self.v, self.w = msg.twist.linear.x, msg.twist.angular.z
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None and self.v > 0.01 and now > 0:
            self.start_time = now

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.start_xy is None:
            self.start_xy = (p.x, p.y)
        self.distance = math.hypot(p.x - self.start_xy[0], p.y - self.start_xy[1])

    def on_log(self, msg: Log):
        if msg.name not in self.get_parameter('log_nodes').value:
            return
        self.logs.append((msg.level, f'[{msg.name}] {msg.msg}'))
        if 'FINISHED' in msg.msg:
            self.finished_text = msg.msg
            self.end_time = self.get_clock().now().nanoseconds * 1e-9

    # ---------------- drawing helpers ----------------
    @staticmethod
    def put(img, text, x, y, colour=WHITE, scale=0.55, thick=1):
        cv2.putText(img, text, (x, y), FONT, scale, colour, thick, cv2.LINE_AA)

    @staticmethod
    def fit(picture, w, h):
        """Resize a picture to fit inside w x h, keeping its shape, centred on black."""
        out = np.zeros((h, w, 3), np.uint8)
        if picture is None:
            return out
        if picture.ndim == 2:
            picture = cv2.cvtColor(picture, cv2.COLOR_GRAY2BGR)
        ph, pw = picture.shape[:2]
        s = min(w / pw, h / ph)
        small = cv2.resize(picture, (int(pw * s), int(ph * s)))
        y0, x0 = (h - small.shape[0]) // 2, (w - small.shape[1]) // 2
        out[y0:y0 + small.shape[0], x0:x0 + small.shape[1]] = small
        return out

    def bar(self, img, x, y, label, dist, detected, max_range=2.0):
        """One ultrasonic: a bar that gets RED and SHORT when something is close."""
        self.put(img, label, x, y + 12, WHITE, 0.5)
        bx, bw = x + 65, 200
        cv2.rectangle(img, (bx, y), (bx + bw, y + 16), (70, 70, 70), -1)
        if dist is not None and math.isfinite(dist):
            frac = max(0.0, min(1.0, dist / max_range))
            cv2.rectangle(img, (bx, y), (bx + int(bw * frac), y + 16),
                          RED if detected else GREEN, -1)
            self.put(img, f'{dist:.2f} m' + ('  DETECTED' if detected else ''),
                     bx + bw + 10, y + 13, RED if detected else WHITE, 0.5)
        else:
            self.put(img, 'clear', bx + bw + 10, y + 13, GREY, 0.5)

    # ---------------- the main drawing ----------------
    def draw(self):
        img = np.full((H, W, 3), BG, np.uint8)

        # --- top: the 2 pictures ---
        img[0:TOP_H, 0:640] = self.fit(self.camera, 640, TOP_H)
        img[0:TOP_H, 640:1280] = self.fit(self.bird, 640, TOP_H)
        self.put(img, 'CAMERA', 10, 470, GREEN, 0.6, 2)
        self.put(img, "BIRD'S-EYE (lane from above)", 650, 470, GREEN, 0.6, 2)
        cv2.line(img, (640, 0), (640, H), (90, 90, 90), 2)
        cv2.line(img, (0, TOP_H), (W, TOP_H), (90, 90, 90), 2)

        # --- bottom left: status ---
        x, y = 15, TOP_H + 32
        state = self.state if self.state else 'TASK 1 (lane keeping)'
        colour = YELLOW if self.state and self.state.startswith('GO_') else GREEN
        if self.finished_text:
            state, colour = 'FINISHED', BLUE
        self.put(img, state, x, y, colour, 0.9, 2)
        if self.current_lane:
            self.put(img, f'lane: {self.current_lane.upper()}', 470, y, WHITE, 0.6, 1)

        now = self.get_clock().now().nanoseconds * 1e-9
        t = 0.0
        if self.start_time is not None:
            t = (self.end_time if self.end_time else now) - self.start_time
        y += 32
        self.put(img, f'speed {self.v:.2f} m/s   turn {self.w:+.2f} rad/s', x, y)
        y += 24
        self.put(img, f'distance {self.distance:5.2f} m   time {t:5.1f} s (sim)', x, y)

        y += 24
        if self.lane is not None and self.lane.valid:
            self.put(img, f'lane: lateral {self.lane.lateral_error * 100:+5.1f} cm   '
                          f'heading {math.degrees(self.lane.heading_error):+5.1f} deg',
                     x, y, WHITE)
        elif self.lane is not None:
            self.put(img, f'lane: NOT VALID ({self.lane.reason})', x, y, YELLOW)
        else:
            self.put(img, 'lane: waiting...', x, y, GREY)

        y += 16
        o = self.obs
        ft = self.get_parameter('front_threshold').value
        self.bar(img, x, y, 'front', o.front_distance if o else None,
                 o.front_detected if o else False, max_range=3 * ft)
        self.bar(img, x, y + 24, 'left', o.left_distance if o else None,
                 o.left_detected if o else False)
        self.bar(img, x, y + 48, 'right', o.right_distance if o else None,
                 o.right_detected if o else False)

        # --- bottom right: the log ---
        self.put(img, 'LOG', 655, TOP_H + 25, GREEN, 0.6, 2)
        ly = TOP_H + 48
        for level, text in self.logs:
            if len(text) > 82:
                text = text[:79] + '...'
            self.put(img, text, 655, ly, LEVEL_COLOUR.get(level, WHITE), 0.4)
            ly += 16

        cv2.imshow(self.window, img)
        if self.writer is not None:
            self.writer.write(img)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('s'):
            name = time.strftime('dashboard_%H%M%S.png')
            cv2.imwrite(name, img)
            self.get_logger().info(f'Screenshot saved: {name}')
        elif key == ord('q'):
            raise SystemExit

    def close(self):
        if self.writer is not None:
            self.writer.release()
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = Dashboard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    node.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
