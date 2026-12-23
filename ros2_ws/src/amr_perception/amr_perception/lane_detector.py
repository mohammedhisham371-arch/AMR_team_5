"""
lane_detector.py  -  Step 3.1: works on the REAL robot (bent wide lens).

What this node does (so far):
  2.1  LISTEN to /camera/image_raw and translate it to OpenCV         (done)
  2.2  CUT the picture to the road part                              (done)
  2.3  BIRD'S-EYE VIEW: re-draw the road as if seen from above       (done)
         - the 2 tapes become PARALLEL and VERTICAL
         - 1 pixel = 2.5 mm on the floor  -> we can measure in metres!
       The rectangle on the floor we look at REPLACES the ROI of step 2.2:
       in the camera picture it looks like a TRAPEZOID (green shape).
  2.4  BLACK PIXELS: tape -> white, floor -> black ("binary" picture)  (done)
  2.5  LINES: follow each tape, fit a straight line, find the centre   (done)
         lateral error : how far the lane centre is from me (+ = to my left)
         heading error : angle between the lane and me      (+ = lane turns left)
  2.6  PUBLISH /lane/info (amr_interfaces/LaneInfo) + sanity checks    (done)
  3.1  LENS DISTORTION: the bird's-eye view now removes the barrel
       bending of the real wide lens (numbers D from camera_info).    (NEW)
       - waits for a REAL calibration (an uncalibrated camera sends K = all zeros)
       - parameter use_distortion: false = old behaviour (to compare)

Debug pictures:
  /lane/debug/frame   : camera picture + the green shape we "cut"
                        (with a bent lens its edges are curved)
  /lane/debug/birdeye : the road from above, 10 cm grid, and what we found:
                        yellow boxes = search windows, blue = left tape,
                        pink = right tape, green = lane centre
  /lane/debug/binary  : black & white: white = "I think this is tape"

Output for other nodes:
  /lane/info : valid, source, reason, lateral_error [m], heading_error [rad], lane_width [m]
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener

from amr_perception.lane_geometry import (BirdEye, quaternion_to_matrix, find_dark_pixels,
                                          find_tape_by_contrast,
                                          detect_lane, draw_lane, check_lane)
from amr_interfaces.msg import LaneInfo


class LaneDetector(Node):

    def __init__(self):
        super().__init__('lane_detector')

        # ---------- Parameters: the floor rectangle we look at ----------
        # (metres, measured from base_footprint = the floor under the wheel axle)
        self.declare_parameter('bird_x_min', 0.40)       # nearest  point: 40 cm in front
        self.declare_parameter('bird_x_max', 1.10)       # farthest point: 1.10 m in front
        self.declare_parameter('bird_y_half', 0.40)      # 40 cm to the left AND right
        self.declare_parameter('bird_resolution', 0.0025) # 1 pixel = 2.5 mm (FIX 2.4: was 5 mm)
        self.declare_parameter('base_frame', 'base_footprint')
        # NEW 2.4: how dark is "black tape"? (0 = black ... 255 = white)
        self.declare_parameter('dark_threshold', 80)
        # NEW 3.4: how to find the tape
        #   'threshold' = darker than dark_threshold (simulation)
        #   'contrast'  = darker than the floor on both sides (real robot: any floor, any light)
        self.declare_parameter('tape_method', 'threshold')
        self.declare_parameter('min_contrast', 0.20)      # 0.20 = 20 % darker than the floor
        # NEW 2.5: distance between the CENTRES of the 2 tapes of one lane (metres)
        #          40 cm lane + 2 x half tape (19 mm) = 0.419 m
        self.declare_parameter('lane_width', 0.419)
        # NEW 2.6: sanity check limits
        self.declare_parameter('max_heading_deg', 30.0)   # bigger heading = do not trust
        self.declare_parameter('width_tolerance', 0.03)   # lane width may be +- 3 cm off
        # NEW 3.1: remove the lens bending (true = use D from camera_info)
        self.declare_parameter('use_distortion', True)

        self.bridge = CvBridge()
        self.K = None          # camera matrix (from /camera/camera_info)
        self.D = None          # NEW 3.1: lens distortion numbers (from /camera/camera_info)
        self.info_size = None  # NEW 3.1: picture size the calibration was made for
        self.bird = None       # BirdEye object (made once, when we know K and the camera pose)

        # TF = "where is every part of the robot?" (published by robot_state_publisher)
        # We use it to ask: "where is the camera, compared to the floor?"
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Listen
        self.sub_info = self.create_subscription(
            CameraInfo, '/camera/camera_info', self.on_camera_info, qos_profile_sensor_data)
        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

        # Debug pictures
        self.pub_frame = self.create_publisher(Image, '/lane/debug/frame', 1)
        self.pub_bird = self.create_publisher(Image, '/lane/debug/birdeye', 1)
        self.pub_binary = self.create_publisher(Image, '/lane/debug/binary', 1)

        # NEW 2.6: the REAL output of this node (the debug pictures are only for us)
        self.pub_info = self.create_publisher(LaneInfo, '/lane/info', 10)

        self.get_logger().info('Lane detector started. Waiting for camera info + TF...')

    # ------------------------------------------------------------------
    def on_camera_info(self, msg: CameraInfo):
        """The camera's 'ID card': focal length, picture centre, lens bending. We need it once."""
        if self.K is not None:
            return
        K = np.array(msg.k, dtype=float).reshape(3, 3)
        # NEW 3.1: an UNCALIBRATED camera sends K = all zeros -> do not use it
        if K[0, 0] <= 0 or K[1, 1] <= 0:
            self.get_logger().warn(
                'camera_info has no calibration (fx = 0). Calibrate the camera first!',
                throttle_duration_sec=5.0)
            return
        self.K = K
        self.info_size = (msg.width, msg.height)

        model = msg.distortion_model or 'plumb_bob'
        D = list(msg.d)
        if model != 'plumb_bob' and any(abs(v) > 0 for v in D):
            self.get_logger().warn(
                f'distortion model "{model}" is not supported - using a perfect lens')
            D = []
        if not self.get_parameter('use_distortion').value:
            D = []
        self.D = np.array((D + [0.0] * 5)[:5], dtype=float)

        self.get_logger().info(
            f'Got camera info {msg.width}x{msg.height}: fx={K[0, 0]:.1f}, fy={K[1, 1]:.1f}, '
            f'cx={K[0, 2]:.1f}, cy={K[1, 2]:.1f} | lens D = '
            f'[{", ".join(f"{v:.3f}" for v in self.D)}]')

    def try_make_birdeye(self, camera_frame, image_size):
        """Build the BirdEye object once we know the lens (K, D) AND where the camera is (TF)."""
        if self.K is None:
            return False
        base = self.get_parameter('base_frame').value
        try:
            # "Give me the transform that moves base_footprint points into the camera frame"
            tf = self.tf_buffer.lookup_transform(camera_frame, base, Time())
        except Exception as e:
            self.get_logger().warn(f'Waiting for TF {base} -> {camera_frame}: {e}',
                                   throttle_duration_sec=2.0)
            return False

        # NEW 3.1: the calibration only fits pictures of the SAME size
        if self.info_size and self.info_size[0] > 0 and tuple(self.info_size) != tuple(image_size):
            self.get_logger().warn(
                f'Picture is {image_size[0]}x{image_size[1]} but the calibration is for '
                f'{self.info_size[0]}x{self.info_size[1]} -> results will be WRONG')

        q = tf.transform.rotation
        tr = tf.transform.translation
        R = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        t = np.array([tr.x, tr.y, tr.z])

        p = lambda name: self.get_parameter(name).value
        self.bird = BirdEye(p('bird_x_min'), p('bird_x_max'), p('bird_y_half'),
                            p('bird_resolution'), R, t, self.K, self.D, image_size)
        seen = 100.0 * np.count_nonzero(self.bird.valid_mask) / self.bird.valid_mask.size
        self.get_logger().info(
            f'Bird\'s-eye view ready: {self.bird.width} x {self.bird.height} px, '
            f'1 px = {p("bird_resolution") * 1000:.1f} mm, camera sees {seen:.0f}% of it, '
            f'camera height {self.camera_height(R, t) * 100:.1f} cm')
        return True

    @staticmethod
    def camera_height(R, t):
        """Height of the lens above the floor (for the log - an easy sanity check)."""
        lens_in_base = -R.T @ t        # camera origin written in base_footprint
        return float(lens_in_base[2])

    # ------------------------------------------------------------------
    def on_image(self, msg: Image):
        """Called automatically for EVERY new camera picture."""
        if self.bird is None and not self.try_make_birdeye(msg.header.frame_id,
                                                           (msg.width, msg.height)):
            return   # not ready yet -> skip this picture

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # ---------- 2.3 + 3.1: bird's-eye view (lens bending removed) ----------
        bird = self.bird.warp(frame)

        # ---------- NEW 2.4: tape -> white, floor -> black ----------
        threshold = self.get_parameter('dark_threshold').value
        if self.get_parameter('tape_method').value == 'contrast':
            binary = find_tape_by_contrast(bird, self.bird.valid_mask, self.bird.res,
                                           self.get_parameter('min_contrast').value)
        else:
            binary = find_dark_pixels(bird, threshold, self.bird.valid_mask)

        # ---------- NEW 2.5: lines + lane centre ----------
        lane_width = self.get_parameter('lane_width').value
        lane = detect_lane(binary, self.bird, lane_width,
                           width_tolerance=self.get_parameter('width_tolerance').value)

        # ---------- NEW 2.6: sanity checks + publish ----------
        valid, reason = check_lane(
            lane, lane_width,
            np.radians(self.get_parameter('max_heading_deg').value),
            self.get_parameter('width_tolerance').value)

        info = LaneInfo()
        info.header.stamp = msg.header.stamp        # same time as the camera picture
        info.header.frame_id = self.get_parameter('base_frame').value
        info.valid = valid
        info.reason = reason
        info.source = lane.get('source', 'none')
        if lane['ok']:
            info.lateral_error = float(lane['lateral_error'])
            info.heading_error = float(lane['heading_error'])
            info.lane_width = float(lane.get('measured_width', 0.0))
        self.pub_info.publish(info)

        # Debug pictures are only made when someone is watching (saves CPU on the Pi)
        if self.count_subscribers('/lane/debug/frame') > 0:
            # ---------- Debug picture 1: camera + green outline (curved edges) ----------
            frame_dbg = self.bird.draw_outline(frame.copy())
            cv2.putText(frame_dbg, 'area seen from above', (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            self.publish_image(self.pub_frame, frame_dbg, msg)

        if self.count_subscribers('/lane/debug/birdeye') > 0:
            # ---------- Debug picture 2: bird's-eye + 10 cm grid ----------
            bird_dbg = self.bird.draw_grid(bird, step=0.10)
            bird_dbg = draw_lane(bird_dbg, self.bird, lane)
            self.publish_image(self.pub_bird, bird_dbg, msg)

        if self.count_subscribers('/lane/debug/binary') > 0:
            self.publish_image(self.pub_binary, binary, msg, encoding='mono8')

        if valid:
            extra = ''
            if 'measured_width' in lane:
                extra = f', lane width {lane["measured_width"] * 100:.1f} cm'
            self.get_logger().info(
                f'[{lane["source"]}] lateral error {lane["lateral_error"] * 100:+.1f} cm, '
                f'heading error {np.degrees(lane["heading_error"]):+.1f} deg{extra}',
                throttle_duration_sec=1.0)
        else:
            self.get_logger().warn(f'NOT VALID: {reason}', throttle_duration_sec=1.0)

    def publish_image(self, publisher, image, original_msg, encoding='bgr8'):
        """OpenCV picture -> ROS picture, and send it.
        encoding: 'bgr8' = colour picture, 'mono8' = black & white picture."""
        out = self.bridge.cv2_to_imgmsg(image, encoding=encoding)
        out.header = original_msg.header
        publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
