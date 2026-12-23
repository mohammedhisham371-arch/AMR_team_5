"""
twin.py  -  the "digital twin": where is the REAL robot on the track right now?

The track picture (metres):   x = along the lane,  y = to the LEFT,  (0, 0) = start point,
right lane centre  y = 0,     left lane centre  y = +lane_width.

Two helpers work together, like in the robot itself:
  * EKF (wheels + gyro) moves the twin forward and turns it, all the time.
  * the camera pulls it gently to the correct place inside the lane.
Boxes: ONLY from the ultrasonic.
  * live box: something is in front (up to 3 m). It moves with the readings and goes away
    when the sensor does not see it any more.
  * real box: the robot itself said "box!" (closer than its trigger distance). It stays.
"""
import math
import re
from collections import deque
from statistics import median

SENSOR_X = 0.225        # m, front ultrasonic is this far in front of the wheels
PULL = 0.15             # how strongly one camera reading corrects the twin (0..1)
SAME_BOX = 0.6          # m, two readings closer than this = the same box


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Twin:
    def __init__(self):
        self.lane_width = 0.41
        self.goal = 10.7
        self.reset(1)

    def reset(self, task, settings=None):
        settings = settings or {}
        self.task = task
        self.lane_width = settings.get('lane_width') or self.lane_width
        self.goal = settings.get('goal') or self.goal
        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.distance = 0.0
        self.old = (0.0, 0.0, 0.0)      # the EKF starts at 0 when the task starts
        self.in_lane = 'right'
        self.to_lane = 'right'
        self.lane = None
        self.front = None
        self.cmd = None
        self.seen = {}                  # number of the last used message
        self.near = deque(maxlen=5)     # last box positions from the ultrasonic
        self.boxes = []
        self.live = None                # the box that the ultrasonic sees right now
        self.echo = deque(maxlen=5)     # where the last readings were on the track
        self.missed = 0
        self.told = None                # box distance from the terminal text
        self.trail = [(0.0, 0.0)]
        self.moving = False             # 'GO!' was printed
        self.finished = None            # text of the finish line
        self.gave_up = None

    # ------------------------------------------------------------------
    @property
    def changing(self):
        return self.in_lane != self.to_lane

    def centre(self, lane):
        return self.lane_width if lane == 'left' else 0.0

    def is_new(self, data, key):
        m = data.get(key)
        if m is None or self.seen.get(key) == m['n']:
            return None
        self.seen[key] = m['n']
        return m

    def update(self, data):
        """One 'data' message from the Pi."""
        was_changing = self.changing
        if 'in_lane' in data:
            self.in_lane = data['in_lane']['v']
            if 'to_lane' not in data:
                self.to_lane = self.in_lane
        if 'to_lane' in data:
            self.to_lane = data['to_lane']['v']
        self.lane, self.front = data.get('lane'), data.get('front')
        self.cmd = data.get('cmd')

        odom = self.is_new(data, 'odom')
        if odom:
            self.move(odom)
        lane = self.is_new(data, 'lane')
        if lane and lane['valid'] and not self.changing:
            self.pull_to_lane(lane)
        front = self.is_new(data, 'front')
        # The robot decides very fast: "box!" and "change lane" often come in the SAME message.
        # So the first message of a lane change also counts: the change is the proof of the box.
        decided = self.changing and not was_changing
        if self.task == 2 and ((front and not self.changing) or decided):
            self.look_for_box(front or self.front or {'d': None, 'hit': False}, decided)
        if self.task == 2 and self.changing:
            self.forget_live()              # the robot turns: the sensor looks at other things
        elif self.task == 2 and front:
            self.see_live(front['d'])

    def move(self, o):
        x0, y0, th0 = self.old
        dx, dy = o['x'] - x0, o['y'] - y0
        # movement as the ROBOT feels it (forward, left) -> then into the track picture
        fwd = dx * math.cos(th0) + dy * math.sin(th0)
        left = -dx * math.sin(th0) + dy * math.cos(th0)
        self.x += fwd * math.cos(self.th) - left * math.sin(self.th)
        self.y += fwd * math.sin(self.th) + left * math.cos(self.th)
        self.th = wrap(self.th + wrap(o['th'] - th0))
        self.old = (o['x'], o['y'], o['th'])
        self.v, self.w = o['v'], o['w']
        self.distance = math.hypot(o['x'], o['y'])      # the same number as in the terminal
        if math.dist(self.trail[-1], (self.x, self.y)) > 0.03:
            self.trail.append((round(self.x, 3), round(self.y, 3)))

    def pull_to_lane(self, lane):
        # lateral_error > 0: the lane centre is on my LEFT, so I am right of it
        y = self.centre(self.in_lane) - lane['lat']
        if abs(y - self.y) > 0.25:                      # looks like the other lane: ignore
            return
        self.y += PULL * (y - self.y)
        self.th = wrap(self.th + PULL * wrap(-lane['head'] - self.th))

    def forget_live(self):
        self.live, self.missed = None, 0
        self.echo.clear()

    def see_live(self, d):
        if d is None:
            self.missed += 1
            if self.missed > 8:                         # 0.5 s without an echo: it is gone
                self.forget_live()
            return
        self.missed = 0
        x = self.x + (SENSOR_X + d) * math.cos(self.th)
        if self.echo and abs(median(self.echo) - x) > 0.4:      # it jumped: another thing
            self.echo.clear()
        self.echo.append(x)
        if len(self.echo) < 3:                          # 3 readings that agree = not a mistake
            return
        x = round(median(self.echo), 3)
        known = any(b['lane'] == self.in_lane and abs(b['x'] - x) < SAME_BOX for b in self.boxes)
        self.live = None if known else {'x': x, 'lane': self.in_lane, 'd': round(d, 2),
                                        'y': self.centre(self.in_lane)}

    def look_for_box(self, front, decided):
        d = front['d']
        if d is not None and d <= 1.5:
            self.near.append((self.x + (SENSOR_X + d) * math.cos(self.th), d))
        elif not decided:
            self.near.clear()
        if not self.near or not (front['hit'] or decided):   # the robot is not sure -> no box
            return
        x = round(median(p for p, _ in self.near), 3)
        for box in self.boxes:
            if box['lane'] == self.in_lane and abs(box['x'] - x) < SAME_BOX:
                box['x'] = x
                return
        self.boxes.append({'x': x, 'lane': self.in_lane, 'y': self.centre(self.in_lane),
                           'd': round(self.near[-1][1], 2), 'at': round(self.distance, 2)})

    def read_log(self, line):
        """Facts from the terminal text. After a WiFi problem the whole text comes again,
        so a box that the robot met without WiFi is found here."""
        m = re.search(r'obstacle \d+ ahead at ([\d.]+) m', line)
        if m:
            self.told = float(m[1])
        m = re.search(r'LANE CHANGE (LEFT|RIGHT) -> \w+ at d=\s*([\d.]+) m', line)
        if m and self.told is not None:
            lane, d = m[1].lower(), float(m[2])
            x = round(d + SENSOR_X + self.told, 3)
            if not any(b['lane'] == lane and abs(b['x'] - x) < SAME_BOX for b in self.boxes):
                self.boxes.append({'x': x, 'lane': lane, 'y': self.centre(lane),
                                   'd': self.told, 'at': d})
            self.told = None
        if 'lane_follower' in line and 'GO!' in line:
            self.moving = True
        if 'FINISHED!' in line:
            self.finished = line[line.index('FINISHED!'):].replace('(simulation time)', '').strip()

    # ------------------------------------------------------------------
    def picture(self):
        """Everything the 3D view needs."""
        r = lambda v: round(v, 4)
        return {'task': self.task, 'x': r(self.x), 'y': r(self.y), 'th': r(self.th),
                'v': r(self.v or 0), 'w': r(self.w or 0), 'd': r(self.distance),
                'goal': self.goal, 'lane_width': self.lane_width,
                'in_lane': self.in_lane, 'to_lane': self.to_lane, 'changing': self.changing,
                'lane': self.lane, 'front': self.front, 'cmd': self.cmd, 'boxes': self.boxes,
                'live': self.live,
                'moving': self.moving, 'finished': self.finished}
