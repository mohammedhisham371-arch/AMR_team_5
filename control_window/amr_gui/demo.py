"""
demo.py  -  a pretend Pi, for practice WITHOUT the robot:   python3 amr_gui.py --demo

It answers exactly like pi_agent.py, but the numbers come from a tiny simulation.
"""
import math
import random
import threading
import time

BOXES = [(4.0, 'right'), (8.0, 'left')]          # (front face in metres, lane)
LANE = 0.41
SPEED = {1: 0.3, 2: 0.3}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class DemoPi:
    """The same functions as SshPi in amr_gui.py: open / start / stop / close."""

    def __init__(self, on_message, on_lost, speedup=1.0):
        self.say = lambda t, **d: on_message(dict(d, t=t))
        self.speedup = speedup
        self.stop_flag = threading.Event()
        self.thread = None

    def open(self, host, user, password, **_):
        time.sleep(0.4)
        self.say('hello', workspace='demo', tasks={
            '1': {'ok': True, 'speed': 0.3, 'goal': 10.7, 'lane_width': LANE},
            '2': {'ok': True, 'speed': 0.3, 'goal': 10.7, 'lane_width': LANE, 'trigger': 0.5}})

    def start(self, task):
        self.stop_flag.clear()
        self.thread = threading.Thread(target=self.drive, args=(task,), daemon=True)
        self.thread.start()
        return {'ok': True}

    def stop(self):
        self.stop_flag.set()
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(3)
        return {'ok': True}

    def close(self):
        self.stop()

    # ------------------------------------------------------------------
    def drive(self, task):
        t0 = time.time()

        def log(node, text, level='INFO'):
            self.say('log', lines=[f'[{node}-1] [{level}] [{time.time():.9f}] [{node}]: {text}'])

        self.say('newlog', name=f'demo_task{task}.log', task=task)
        self.say('run', alive=True, task=task, age=0)
        log('launch', '[hardware] ESP32 port: DEMO (no real robot)')
        log('base_bridge', 'base_bridge ready: r=0.0325 m, L=0.3650 m, max wheel 10.0 rad/s')
        if self.stop_flag.wait(3 / self.speedup):
            return self.end(task, t0)
        log('lane_detector', 'Lane detector started')
        log('lane_follower', 'Lane follower started. Waiting for lane info + odometry...')
        if task == 2:
            log('mission', 'Mission started in state DRIVE_RIGHT')
        log('lane_follower', 'GO!')

        x, y, th = 0.0, 0.015, math.radians(3)       # a little crooked at the start
        ox, oy, oth = 0.0, 0.0, 0.0                  # what the EKF believes
        cur = tgt = 'right'
        n = hits = changes = 0
        dt, go, last = 0.05, time.time(), 0.0
        steps = 0
        while not self.stop_flag.is_set():
            steps += 1
            centre = LANE if tgt == 'left' else 0.0
            e, h = centre - y, -th
            changing = cur != tgt
            v = 0.25 if changing else SPEED[task]
            w = max(-2, min(2, 2.5 * h + 8 * max(-0.42, min(0.42, e))))
            if math.hypot(ox, oy) >= 10.7:
                v = w = 0.0
            x += v * math.cos(th) * dt
            y += v * math.sin(th) * dt
            th = wrap(th + w * dt)
            ox += v * math.cos(oth) * dt
            oy += v * math.sin(oth) * dt
            oth = wrap(oth + w * dt + random.gauss(0, 0.0003))
            d = math.hypot(ox, oy)

            seen = None                              # ultrasonic: closest box in the beam
            for bx, lane in BOXES if task == 2 else []:
                by = LANE if lane == 'left' else 0.0
                gap = bx - (x + 0.225 * math.cos(th))
                if 0.03 < gap < 3 and abs(y + gap * math.tan(th) - by) < 0.15 + gap * 0.13:
                    seen = min(seen or 9, gap / max(0.3, math.cos(th)) + random.gauss(0, 0.004))
            hits = hits + 1 if seen and seen < 0.5 else 0
            if hits >= 3 and not changing and changes < 2 and task == 2:
                changes += 1
                tgt = 'left' if cur == 'right' else 'right'
                log('mission', f'DRIVE_{cur.upper()} -> GO_{tgt.upper()}   '
                               f'(obstacle {changes} ahead at {seen:.2f} m)')
                log('lane_follower', f'LANE CHANGE {cur.upper()} -> {tgt.upper()} at d={d:.2f} m '
                                     f'(move {(LANE if tgt == "left" else -LANE) * 100:+.0f} cm sideways)')
            elif changing and abs(e) < 0.03 and abs(h) < math.radians(5):
                cur = tgt
                log('lane_follower', f'Lane change DONE: now in the {cur.upper()} lane')
                log('mission', f'GO_{cur.upper()} -> DRIVE_{cur.upper()}   (lane change finished)')

            n += 1
            valid = not changing
            data = {'odom': {'n': n, 'x': ox, 'y': oy, 'th': oth, 'v': v, 'w': w},
                    'lane': {'n': n, 'valid': valid, 'source': 'both' if valid else 'none',
                             'reason': '' if valid else 'heading too big',
                             'lat': e + random.gauss(0, 0.002), 'head': h, 'width': LANE},
                    'in_lane': {'n': n, 'v': cur}, 'cmd': {'n': n, 'v': v, 'w': w}}
            if task == 2:
                data['to_lane'] = {'n': n, 'v': tgt}
                data['front'] = {'n': n, 'd': seen, 'hit': hits >= 3}
            self.say('data', **data)
            if steps * dt - last >= 1.0:
                last = steps * dt
                log('lane_follower', (f'[CHANGE -> {tgt}] d=' if changing else f'[FOLLOW {cur}] d=') + f'{d:5.2f} m  v={v:.2f}  w={w:+.2f}  '
                                     f'(lat {e * 100:+.1f} cm, head {math.degrees(h):+.1f} deg)')
            if d >= 10.7:
                log('lane_follower', f'FINISHED! Drove {d:.2f} m in {steps * dt:.1f} s (simulation time)')
                self.stop_flag.wait(1.5)
                break
            self.stop_flag.wait(max(0.0, go + steps * dt / self.speedup - time.time()))
        self.end(task, t0)

    def end(self, task, t0):
        self.say('run', alive=False, task=task, age=round(time.time() - t0, 1))
