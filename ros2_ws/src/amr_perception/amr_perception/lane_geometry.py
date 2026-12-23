"""
lane_geometry.py  -  the MATH of the lane detector (no ROS inside).

Why a separate file?
  The node (lane_detector.py) does the "ROS work": listen, publish.
  This file does the "math work": geometry and pictures.
  -> We can test the math alone, and the node stays short and easy to read.

Frames used here:
  base_footprint : on the floor under the robot. x forward, y left, z up (metres)
  camera optical : z = where the lens looks, x = right in the picture, y = down

NEW 3.1 (real robot): LENS DISTORTION
  The real webcam has a wide lens with strong "barrel" bending
  (straight lines near the edges of the picture look curved).
  The calibration gave us 5 numbers D = [k1, k2, p1, p2, k3] that describe the bending.
  The bird's-eye view now uses them, so the 2 tapes come out STRAIGHT again.
  In the simulation D is all zeros -> the result is exactly the same as before.
"""
import numpy as np
import cv2


def quaternion_to_matrix(x, y, z, w):
    """Turn a rotation written as a quaternion (x, y, z, w) into a 3x3 matrix."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


# =====================================================================
# NEW 3.1: lens distortion (the "plumb_bob" model used by ROS calibration)
# =====================================================================
def clean_distortion(D):
    """Any list of distortion numbers -> exactly 5 numbers [k1, k2, p1, p2, k3].
    Empty / missing -> all zeros (= a perfect lens, like the simulation)."""
    d = [] if D is None else [float(v) for v in np.asarray(D).ravel()]
    return np.array((d + [0.0] * 5)[:5])


def distort_normalized(xn, yn, D):
    """
    Bend "perfect lens" points the way the REAL lens bends them.

    xn, yn : point positions on a perfect pinhole picture, before the focal length
             (xn = X/Z, yn = Y/Z)
    D      : [k1, k2, p1, p2, k3]

    Like looking through the bottom of a glass: points far from the centre
    are pulled toward the centre (barrel distortion, k1 < 0).

    returns: xd, yd   = the bent positions
             ok       = True where the formula is trustworthy. Far outside the
                        picture the formula can "fold back" and give a WRONG point
                        inside the picture; ok = False marks those points.
    """
    k1, k2, p1, p2, k3 = clean_distortion(D)
    r2 = xn * xn + yn * yn                                   # distance^2 from the centre
    radial = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3       # how much to shrink/stretch
    xd = xn * radial + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn)
    yd = yn * radial + p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn
    # "Moving outward on the floor must move outward in the picture."
    # (derivative of r * radial must stay positive)
    ok = (1 + 3 * k1 * r2 + 5 * k2 * r2 ** 2 + 7 * k3 * r2 ** 3) > 0
    return xd, yd, ok


def camera_points_to_pixels(p_cam, K, D=None):
    """
    Camera-frame points (N x 3) -> pixels (u, v), with lens distortion.

    returns u, v, ok   (ok = False: behind the camera, or where distortion is not trustworthy)
    """
    X, Y, Z = p_cam[:, 0], p_cam[:, 1], p_cam[:, 2]
    in_front = Z > 1e-3                               # points behind the lens are never seen
    Zs = np.where(in_front, Z, 1.0)                   # avoid dividing by 0
    xd, yd, ok = distort_normalized(X / Zs, Y / Zs, D)
    u = K[0, 0] * xd + K[0, 1] * yd + K[0, 2]         # u = fx * xd + cx
    v = K[1, 1] * yd + K[1, 2]                        # v = fy * yd + cy
    return u, v, in_front & ok


def ground_to_pixel(points_xy, R, t, K, D=None):
    """
    Where does a point on the FLOOR appear in the PICTURE?

    points_xy : list of (x, y) on the floor in base_footprint (metres, z = 0)
    R, t      : rotation + translation that move a base_footprint point
                into the camera optical frame:  p_cam = R @ p + t
    K         : 3x3 camera matrix (focal length fx, fy and centre cx, cy)
    D         : NEW 3.1 - lens distortion [k1, k2, p1, p2, k3] (None = perfect lens)

    returns   : list of (u, v) pixels  (u = column, v = row)

    This is the "pinhole camera" model - like the hole in a
    camera obscura: every floor point travels in a straight line
    through ONE point (the lens) onto the picture. Then the real lens
    bends it a little (D).
    """
    pts = np.array([[x, y, 0.0] for x, y in points_xy])
    p_cam = pts @ R.T + t                               # floor points seen from the camera
    u, v, _ = camera_points_to_pixels(p_cam, K, D)
    return np.stack([u, v], axis=1).astype(np.float32)


class BirdEye:
    """
    Makes the "bird's-eye view": the road seen from ABOVE.

    We choose a rectangle on the floor in front of the robot:
        x from x_min to x_max   (forward, metres)
        y from -y_half to +y_half (left/right, metres)
    and we draw it as a picture where 1 pixel = `resolution` metres.

    In that picture:
        top row     = far  (x = x_max)
        bottom row  = near (x = x_min)
        left column = left (y = +y_half)
        centre col  = straight in front of the robot (y = 0)

    NEW 3.1: HOW the picture is made changed.
      Before: one 3x3 matrix (homography). That only works for a PERFECT lens.
      Now:    a "look-up table" (remap). For EVERY bird's-eye pixel we compute once:
                bird pixel -> floor point (metres) -> camera -> lens bending -> camera pixel
              Then each new frame only needs cv2.remap = "copy the colour from
              that camera pixel". Like a seating plan: worked out once, used every time.
              It is exact for the bent lens, and just as fast.
    """

    def __init__(self, x_min, x_max, y_half, resolution, R, t, K, D=None, image_size=None):
        self.x_min, self.x_max = x_min, x_max
        self.y_half, self.res = y_half, resolution
        self.width = int(round(2 * y_half / resolution))
        self.height = int(round((x_max - x_min) / resolution))
        self.D = clean_distortion(D)

        # Size of the CAMERA picture (width, height). Old behaviour if not given.
        if image_size is None:
            image_size = (int(round(2 * K[0, 2])), int(round(2 * K[1, 2])))
        self.img_w, self.img_h = int(image_size[0]), int(image_size[1])

        # The 4 corners of the floor rectangle (base_footprint, metres):
        #   far-left, far-right, near-right, near-left
        corners_xy = [(x_max, y_half), (x_max, -y_half),
                      (x_min, -y_half), (x_min, y_half)]

        # Where those 4 corners are in the CAMERA picture (with lens bending)
        self.src = ground_to_pixel(corners_xy, R, t, K, self.D)
        # Where they must go in the BIRD'S-EYE picture
        self.dst = np.array([self.metres_to_bird(x, y) for x, y in corners_xy],
                            dtype=np.float32)

        # Perfect-lens homography: kept only for comparison / old tools.
        # warp() does NOT use it any more.
        self.H = cv2.getPerspectiveTransform(
            ground_to_pixel(corners_xy, R, t, K, None), self.dst)

        # NEW 3.1: the outline of the floor rectangle in the camera picture.
        # With a bent lens its edges are CURVES, so we keep many points, not just 4.
        n = 40
        edge = []
        for a, b in zip(corners_xy, corners_xy[1:] + corners_xy[:1]):
            for s in np.linspace(0, 1, n, endpoint=False):
                edge.append((a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])))
        self.outline = ground_to_pixel(edge, R, t, K, self.D)

        # ---- NEW 3.1: the look-up table (done ONCE) ----
        cols, rows = np.meshgrid(np.arange(self.width, dtype=np.float64),
                                 np.arange(self.height, dtype=np.float64))
        x = x_max - rows * resolution                  # same formulas as bird_to_metres
        y = y_half - cols * resolution
        floor = np.stack([x.ravel(), y.ravel(), np.zeros(x.size)], axis=1)
        p_cam = floor @ R.T + t
        u, v, ok = camera_points_to_pixels(p_cam, K, self.D)

        # Which bird's-eye pixels really come from the camera?
        # (Some corners are OUTSIDE the camera view. They are black, but they are
        #  NOT tape! So we remember where they are.)
        ok &= (u >= 0) & (u <= self.img_w - 1) & (v >= 0) & (v <= self.img_h - 1)
        u = np.where(ok, u, -1.0)                      # -1 = "outside" -> black
        v = np.where(ok, v, -1.0)
        map_x = u.reshape(self.height, self.width).astype(np.float32)
        map_y = v.reshape(self.height, self.width).astype(np.float32)
        # Faster fixed-point version of the table (good for the Raspberry Pi)
        self.map1, self.map2 = cv2.convertMaps(map_x, map_y, cv2.CV_16SC2)
        self.valid_mask = (ok.reshape(self.height, self.width) * 255).astype(np.uint8)
        # Shrink the mask by 1 pixel: pixels on the border mix in the black outside
        self.valid_mask = cv2.erode(self.valid_mask, np.ones((3, 3), np.uint8))

    def metres_to_bird(self, x, y):
        """Floor point (x, y) in metres -> (column, row) in the bird's-eye picture."""
        col = (self.y_half - y) / self.res
        row = (self.x_max - x) / self.res
        return (col, row)

    def bird_to_metres(self, col, row):
        """(column, row) in the bird's-eye picture -> floor point (x, y) in metres."""
        x = self.x_max - row * self.res
        y = self.y_half - col * self.res
        return (x, y)

    def warp(self, frame):
        """Camera picture -> bird's-eye picture (lens bending removed)."""
        return cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))

    def draw_outline(self, frame, colour=(0, 255, 0), thickness=2):
        """NEW 3.1: draw the floor rectangle on the camera picture (curved edges)."""
        pts = self.outline
        inside = ((pts[:, 0] > -2000) & (pts[:, 0] < 4000) &
                  (pts[:, 1] > -2000) & (pts[:, 1] < 4000))
        pts = np.round(pts[inside]).astype(np.int32).reshape(-1, 1, 2)
        if len(pts) > 1:
            cv2.polylines(frame, [pts], True, colour, thickness)
        return frame

    def draw_grid(self, bird, step=0.1):
        """Draw a thin grid every `step` metres, so we can SEE the scale."""
        out = bird.copy()
        y = -self.y_half
        while y <= self.y_half + 1e-6:
            col = int(round(self.metres_to_bird(0, y)[0]))
            colour = (0, 0, 255) if abs(y) < 1e-6 else (200, 160, 0)   # red = centre
            cv2.line(out, (col, 0), (col, self.height - 1), colour, 1)
            y += step
        x = self.x_min
        while x <= self.x_max + 1e-6:
            row = int(round(self.metres_to_bird(x, 0)[1]))
            cv2.line(out, (0, row), (self.width - 1, row), (200, 160, 0), 1)
            x += step
        return out


def find_dark_pixels(bird_bgr, dark_threshold, valid_mask):
    """
    NEW 2.4: make a black-and-white picture:  TAPE = white (255), everything else = black (0).

    Step by step:
      1. colour -> grey      : we only care about "how bright", not the colour
      2. blur a little       : removes tiny noise dots (like squinting your eyes)
      3. threshold           : every pixel DARKER than dark_threshold -> white (tape)
      4. remove the corners  : pixels the camera cannot see are never tape
      5. "opening"           : erase white dots smaller than 3x3 pixels (noise)

    dark_threshold: 0..255. Floor is about 200 (light grey), tape about 25 (black).
                    80 is safely in between.
    """
    grey = cv2.cvtColor(bird_bgr, cv2.COLOR_BGR2GRAY)                 # 1
    grey = cv2.GaussianBlur(grey, (5, 5), 0)                          # 2
    # THRESH_BINARY_INV: "INV" = inverted -> DARK pixels become WHITE     3
    _, binary = cv2.threshold(grey, dark_threshold, 255, cv2.THRESH_BINARY_INV)
    binary = cv2.bitwise_and(binary, valid_mask)                       # 4
    kernel = np.ones((3, 3), np.uint8)
    binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)          # 5
    return binary


def _side_mean(value, weight, shift, half_w, half_h):
    """Average brightness of a small patch `shift` pixels to the side of every pixel.
    Pixels that the camera cannot see (weight 0) are not counted."""
    size = (2 * half_w + 1, 2 * half_h + 1)
    total = cv2.boxFilter(value * weight, cv2.CV_32F, size, normalize=False,
                          borderType=cv2.BORDER_CONSTANT)
    count = cv2.boxFilter(weight, cv2.CV_32F, size, normalize=False,
                          borderType=cv2.BORDER_CONSTANT)
    move = np.float32([[1, 0, -shift], [0, 1, 0]])
    h, w = value.shape
    total = cv2.warpAffine(total, move, (w, h), flags=cv2.INTER_NEAREST)
    count = cv2.warpAffine(count, move, (w, h), flags=cv2.INTER_NEAREST)
    return total / np.maximum(count, 1), count > 0.3 * size[0] * size[1]


def find_tape_by_contrast(bird_bgr, valid_mask, resolution, min_contrast=0.20):
    """
    NEW 3.4 (real robot): find the tape on ANY floor and in ANY light.

    The old rule was "darker than 80 = tape". It fails when the floor is dark, or when
    a lamp shines on the tape. The new rule compares with the NEIGHBOURS:
        "darker than the floor on my LEFT side AND on my RIGHT side" = tape
    Like finding a pencil line on paper: it works on white, grey or red paper.

    min_contrast: 0.20 = the tape must be 20 % darker than the floor next to it.

    We use the RED channel: black tape is dark in red, a red or a light floor is bright
    in red, and the blue-white shine of the lamps disturbs red the least.
    """
    red = cv2.GaussianBlur(bird_bgr[:, :, 2], (5, 9), 0).astype(np.float32)
    weight = (valid_mask > 0).astype(np.float32)
    shift = int(round(0.035 / resolution))         # look 3.5 cm to the left and right
    half_w = int(round(0.010 / resolution))        # patch 2 cm wide ...
    half_h = int(round(0.015 / resolution))        # ... and 3 cm long
    left, left_ok = _side_mean(red, weight, -shift, half_w, half_h)
    right, right_ok = _side_mean(red, weight, shift, half_w, half_h)
    # The darker one of the 2 sides counts (both sides must be brighter than the tape).
    # At the border of the view only one side exists -> use that one.
    floor = np.where(left_ok & right_ok, np.minimum(left, right),
                     np.where(left_ok, left, np.where(right_ok, right, 0)))
    tape = (floor - red > min_contrast * floor) & (floor - red > 4) & (valid_mask > 0)
    binary = tape.astype(np.uint8) * 255
    return cv2.morphologyEx(binary, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


# =====================================================================
# NEW 2.5: find each tape line, and the lane centre
# =====================================================================
def find_line_pixels(binary, start_col, n_windows=10, margin=24, min_pixels=15):
    """
    "Sliding windows": follow ONE tape from the bottom of the picture to the top.

    Like climbing a ladder in the dark with a torch:
      - start at the bottom where we know the tape is (start_col)
      - look in a small box (window) around it
      - collect the white pixels in the box
      - move the next box UP, and re-centre it on the pixels we just found
    This way we can follow a tape even when it is a bit slanted.

    returns: (cols, rows) of all white pixels that belong to this tape,
             and the list of boxes (only for drawing)
    """
    height, width = binary.shape
    win_h = height // n_windows
    ys, xs = binary.nonzero()            # rows and columns of ALL white pixels
    current = start_col
    keep = np.zeros(len(xs), dtype=bool)
    boxes = []
    for w in range(n_windows):
        y_low = height - (w + 1) * win_h          # top of this box
        y_high = height - w * win_h               # bottom of this box
        x_low, x_high = current - margin, current + margin
        boxes.append((x_low, y_low, x_high, y_high))
        inside = (ys >= y_low) & (ys < y_high) & (xs >= x_low) & (xs < x_high)
        keep |= inside
        if inside.sum() >= min_pixels:            # enough pixels -> re-centre the next box
            current = int(xs[inside].mean())
    return xs[keep], ys[keep], boxes


def fit_line_in_metres(bird_eye, cols, rows):
    """
    Turn the tape pixels into metres, and fit a straight line:
        y = slope * x + offset
    x = distance in front of the robot, y = distance to the left (metres)
    offset = where the tape is at x = 0 (next to the robot)
    slope  = how much the tape "leans" (0 = parallel to the robot)
    """
    x_m = bird_eye.x_max - rows * bird_eye.res
    y_m = bird_eye.y_half - cols * bird_eye.res
    slope, offset = np.polyfit(x_m, y_m, 1)    # least squares: the "best" straight line
    return slope, offset


def remove_wide_things(binary, bird_eye, max_tape_width=0.045):
    """
    NEW 3.3: erase everything that is too WIDE to be tape (a bag, a shoe, a shadow).

    Our tape is about 2 cm wide. A dark thing wider than 4.5 cm is not tape.
    How: "opening" with a long flat brush keeps only things at least that wide.
    Those are the wide things -> we make them a little bigger and erase them.
    """
    brush = max(3, int(round(max_tape_width / bird_eye.res)))
    wide = cv2.morphologyEx(binary, cv2.MORPH_OPEN, np.ones((3, brush), np.uint8))
    if not wide.any():
        return binary
    wide = cv2.dilate(wide, np.ones((9, 9), np.uint8))
    return cv2.bitwise_and(binary, cv2.bitwise_not(wide))


def find_tape_candidates(binary, bird_eye, min_line_pixels, max_candidates=6):
    """
    NEW 3.3: find ALL lines that could be tape (not only the 2 strongest).

    returns a list of dicts: line (slope, offset), px (cols, rows), boxes, near_y
      near_y = how far left (+) or right (-) of the robot the line is,
               in the near part of the picture (metres). Only used to see if
               2 candidates are the same tape.
    """
    height, width = binary.shape
    histogram = (binary[height // 2:, :] > 0).sum(axis=0).astype(float)
    histogram = np.convolve(histogram, np.ones(5) / 5, mode='same')     # smooth it a little
    x_near = bird_eye.x_min + 0.25 * (bird_eye.x_max - bird_eye.x_min)
    gap = int(round(0.06 / bird_eye.res))        # 2 different tapes are > 6 cm apart

    found = []
    for _ in range(max_candidates):
        base = int(np.argmax(histogram))
        if histogram[base] < 4:                  # nothing left
            break
        histogram[max(0, base - gap):base + gap + 1] = 0      # do not find this one again
        cols, rows, boxes = find_line_pixels(binary, base)
        if len(cols) < min_line_pixels:
            continue
        slope, offset = fit_line_in_metres(bird_eye, cols, rows)
        # NEW 3.4: throw away pixels far from the line (lamp spots), then fit again
        for limit in (0.02, 0.012):
            x_m = bird_eye.x_max - rows * bird_eye.res
            y_m = bird_eye.y_half - cols * bird_eye.res
            good = np.abs(y_m - (slope * x_m + offset)) < limit
            if good.sum() < min_line_pixels:
                break
            cols, rows = cols[good], rows[good]
            slope, offset = fit_line_in_metres(bird_eye, cols, rows)
        # How well do the pixels sit on the line? Tape: about 0.6 cm. Junk: much more.
        x_m = bird_eye.x_max - rows * bird_eye.res
        y_m = bird_eye.y_half - cols * bird_eye.res
        spread = float(np.std(y_m - (slope * x_m + offset)))
        length = float(np.ptp(x_m))
        if spread > 0.015 or length < 0.15:      # not straight, or too short
            continue
        near_y = slope * x_near + offset
        if any(abs(near_y - c['near_y']) < 0.06 for c in found):
            continue                             # same tape found twice
        found.append({'line': (slope, offset), 'px': (cols, rows),
                      'boxes': boxes, 'near_y': near_y})
    return found


def detect_lane(binary, bird_eye, lane_width, min_line_pixels=150, width_tolerance=0.03):
    """
    Find the LEFT and RIGHT tape of the lane the robot is in, and the lane centre.

    CHANGED 3.3: before, we took the strongest dark column on each side. A dark bag next
    to the track could be "stronger" than the tape -> wrong lane width -> robot stops.
    Now:
    1. ERASE things that are too wide to be tape
    2. find ALL lines that could be tape (histogram + sliding windows + line fit)
    3. choose the PAIR that is really a lane: one lane_width apart and parallel.
       Several pairs (2 lanes)? -> the lane whose centre is nearest to the robot.
    4. CENTRE = the middle of the 2 lines.
       Only 1 tape seen? -> centre = that tape +- half a lane width.

    returns a dict with everything we found (or 'ok': False if nothing found)
    """
    binary = remove_wide_things(binary, bird_eye)
    lines = find_tape_candidates(binary, bird_eye, min_line_pixels)

    result = {'ok': False, 'left': None, 'right': None, 'boxes': [],
              'left_px': None, 'right_px': None}
    if not lines:
        return result                            # nothing found

    # ---- 3. which 2 lines are a real lane? ----
    best = None
    for a in lines:
        for b in lines:
            if a['line'][1] <= b['line'][1]:
                continue                         # a must be the LEFT one
            slope = (a['line'][0] + b['line'][0]) / 2
            width = (a['line'][1] - b['line'][1]) * np.cos(np.arctan(slope))
            if abs(width - lane_width) > width_tolerance:
                continue                         # not one lane apart
            if abs(a['line'][0] - b['line'][0]) > 0.15:
                continue                         # not parallel
            centre_distance = abs(a['line'][1] + b['line'][1]) / 2    # at x = 0
            if centre_distance > lane_width / 2:
                continue                         # I am not between these 2 -> the NEIGHBOUR lane
            if best is None or centre_distance + 2 * abs(width - lane_width) < best[0]:
                best = (centre_distance + 2 * abs(width - lane_width), a, b)

    if best is not None:
        left, right = best[1], best[2]
    else:
        # No real pair: take the nearest line on each side (check_lane judges the result)
        # "Left or right" is decided NEXT TO THE ROBOT (x = 0 -> the offset), not in the
        # picture: when the robot is turned, a left tape can appear on the right side!
        lefts = [c for c in lines if c['line'][1] >= 0]
        rights = [c for c in lines if c['line'][1] < 0]
        left = min(lefts, key=lambda c: c['line'][1]) if lefts else None
        right = max(rights, key=lambda c: c['line'][1]) if rights else None

    for side, c in (('left', left), ('right', right)):
        if c is not None:
            result[side] = c['line']
            result[side + '_px'] = c['px']
            result['boxes'] += c['boxes']
    left, right = result['left'], result['right']

    # ---- 4. lane centre ----
    if left is not None and right is not None:
        slope = (left[0] + right[0]) / 2
        offset = (left[1] + right[1]) / 2
        result['measured_width'] = left[1] - right[1]
        result['source'] = 'both'
    elif left is not None:
        slope = left[0]                          # half a lane, a bit more when we are turned
        offset = left[1] - lane_width / 2 / np.cos(np.arctan(slope))
        result['source'] = 'left only'
    else:
        slope = right[0]
        offset = right[1] + lane_width / 2 / np.cos(np.arctan(slope))
        result['source'] = 'right only'

    result['ok'] = True
    result['centre'] = (slope, offset)
    # Lateral error: where is the lane centre compared to the robot, next to the robot (x = 0)?
    #   + = centre is to my LEFT  (I should move left)
    #   - = centre is to my RIGHT (I should move right)
    result['lateral_error'] = offset
    # Heading error: angle between the lane and the robot
    #   + = the lane turns to my LEFT compared to where I point (I should turn left)
    result['heading_error'] = float(np.arctan(slope))
    return result


def draw_lane(bird_dbg, bird_eye, result):
    """Draw what detect_lane found, on the bird's-eye debug picture."""
    out = bird_dbg
    for (x1, y1, x2, y2) in result['boxes']:                 # yellow search boxes
        cv2.rectangle(out, (int(x1), int(y1)), (int(x2), int(y2)), (0, 220, 220), 1)

    def draw_metric_line(line, colour, thickness):
        slope, offset = line
        pts = []
        for x in (bird_eye.x_min, bird_eye.x_max):
            col, row = bird_eye.metres_to_bird(x, slope * x + offset)
            pts.append((int(round(col)), int(round(row))))
        cv2.line(out, pts[0], pts[1], colour, thickness)

    if result['left'] is not None:
        draw_metric_line(result['left'], (255, 0, 0), 2)     # blue  = left tape
    if result['right'] is not None:
        draw_metric_line(result['right'], (255, 0, 255), 2)  # pink  = right tape
    if result['ok']:
        draw_metric_line(result['centre'], (0, 200, 0), 3)   # green = lane centre
    return out


# =====================================================================
# NEW 2.6: sanity checks - "never lie"
# =====================================================================
def check_lane(result, lane_width, max_heading, width_tolerance):
    """
    Is this result believable?  Returns (valid, reason).

    A good detector says "I am not sure" instead of giving a wrong answer.
      - nothing found                        -> not valid
      - heading bigger than max_heading      -> not valid (robot is spinning,
                                                tapes may be on the wrong side)
      - both tapes seen, but the distance between them is not a lane width
                                             -> not valid (we found something else)
    """
    if not result['ok']:
        return False, 'no tape found'
    if abs(result['heading_error']) > max_heading:
        return False, f'heading too big ({np.degrees(result["heading_error"]):.0f} deg)'
    if 'measured_width' in result:
        # When the robot is turned, the tapes cross our "x = 0" line at a slant,
        # so the gap looks a bit wider:  measured = real / cos(heading).
        # Multiply by cos(heading) to get the real (perpendicular) width back.
        width = result['measured_width'] * np.cos(result['heading_error'])
        if abs(width - lane_width) > width_tolerance:
            return False, f'lane width wrong ({width * 100:.0f} cm)'
    return True, ''
