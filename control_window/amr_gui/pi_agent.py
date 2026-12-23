"""
pi_agent.py  -  the GUI's small helper ON THE PI.

You never start it by hand. The GUI copies it to ~/.amr_gui/ on the Pi and uses it:

    pi_agent.py start 1     start Task 1 (ros2 launch amr_control real_task1.launch.py)
    pi_agent.py stop        stop the running task (the same as Ctrl+C)
    pi_agent.py watch       read the ROS topics + the terminal text, send them to the laptop

It only LISTENS to the ROS topics. It never sends a drive command.
Every line it prints is one JSON message.
"""
import glob
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

HOME = os.path.expanduser('~')
BASE = os.path.join(HOME, '.amr_gui')
LOGS = os.path.join(BASE, 'logs')
RUN_FILE = os.path.join(BASE, 'run.json')
WORKSPACE = os.path.expanduser(os.environ.get('AMR_WS', '~/amr_ws'))

_lock = threading.Lock()


def say(kind, **data):
    """Print one JSON message (one line)."""
    data['t'] = kind
    with _lock:
        sys.stdout.write(json.dumps(data) + '\n')
        sys.stdout.flush()


# ----------------------------------------------------------------------------
# the running task (we remember it in a file, so the GUI can reconnect to it)
# ----------------------------------------------------------------------------
def boot_id():
    try:
        with open('/proc/sys/kernel/random/boot_id') as f:
            return f.read().strip()
    except OSError:
        return ''


def processes():
    """Yield (pid, group, command line) of every living process."""
    for d in glob.glob('/proc/[0-9]*'):
        try:
            with open(d + '/stat') as f:
                after_name = f.read().rsplit(')', 1)[1].split()
            if after_name[0] == 'Z':                 # zombie = already dead
                continue
            with open(d + '/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace')
            yield int(d[6:]), int(after_name[2]), cmd
        except (OSError, IndexError, ValueError):
            continue


def group_alive(group):
    return any(g == group for _, g, _ in processes())


def read_run():
    """The last run we started, or None. 'alive' says if it still runs."""
    try:
        with open(RUN_FILE) as f:
            run = json.load(f)
    except (OSError, ValueError):
        return None
    run['alive'] = run.get('boot') == boot_id() and group_alive(run['group'])
    return run


def start(task):
    if task not in ('1', '2'):
        return say('result', ok=False, error='Unknown task.')
    run = read_run()
    if run and run['alive']:
        return say('result', ok=False, error=f'Task {run["task"]} is still running. Stop it first.')
    for _, _, cmd in processes():
        if '/lane_follower' in cmd:                  # two drivers at once = dangerous
            return say('result', ok=False,
                       error='The robot program already runs in another terminal. '
                             'Press Ctrl+C there first.')

    os.makedirs(LOGS, exist_ok=True)
    for old in sorted(glob.glob(LOGS + '/*.log'), key=os.path.getmtime)[:-19]:
        os.remove(old)                               # keep the newest 20 logs
    log = os.path.join(LOGS, time.strftime(f'task{task}_%Y%m%d_%H%M%S.log'))

    env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0')
    with open(log, 'wb') as out:
        # start_new_session: the task gets its own group, so "stop" reaches all its nodes,
        # and a WiFi problem does not touch it.
        p = subprocess.Popen(['ros2', 'launch', 'amr_control', f'real_task{task}.launch.py'],
                             stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT,
                             env=env, start_new_session=True,
                             # make sure that Ctrl+C (SIGINT) really reaches the nodes
                             preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
    run = {'task': int(task), 'group': p.pid, 'log': log, 'time': time.time(), 'boot': boot_id()}
    with open(RUN_FILE + '.new', 'w') as f:
        json.dump(run, f)
    os.replace(RUN_FILE + '.new', RUN_FILE)
    say('result', ok=True)


def stop():
    run = read_run()
    if not run or not run['alive']:
        return say('result', ok=True)
    for sig, wait in ((signal.SIGINT, 6.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        try:
            os.killpg(run['group'], sig)             # SIGINT = the same as Ctrl+C
        except ProcessLookupError:
            break
        end = time.time() + wait
        while time.time() < end:
            if not group_alive(run['group']):
                return say('result', ok=True)
            time.sleep(0.1)
    say('result', ok=not group_alive(run['group']), error='Some programs did not close.')


# ----------------------------------------------------------------------------
# watch: ROS topics + terminal text -> laptop
# ----------------------------------------------------------------------------
def task_settings():
    """Read speed, goal, lane width... from the YAML files that are INSTALLED on the Pi."""
    share = os.path.join(WORKSPACE, 'install', 'amr_control', 'share', 'amr_control')
    out = {}
    for task in ('1', '2'):
        info = {'ok': os.path.exists(f'{share}/launch/real_task{task}.launch.py')}
        try:
            import yaml
            with open(f'{share}/config/real_task{task}_params.yaml') as f:
                y = yaml.safe_load(f)
            drive = y.get('lane_follower', {}).get('ros__parameters', {})
            boxes = y.get('obstacle_detector', {}).get('ros__parameters', {})
            info.update(speed=drive.get('max_speed'), goal=drive.get('goal_distance'),
                        lane_width=drive.get('lane_width'), change_speed=drive.get('change_speed'),
                        trigger=boxes.get('front_threshold'))
            if info['lane_width'] is None:
                info['lane_width'] = y.get('lane_detector', {}).get(
                    'ros__parameters', {}).get('lane_width')
        except Exception as e:                       # the GUI then uses its default numbers
            info['note'] = str(e)
        out[task] = info
    return out


def finite(x):
    x = float(x)
    return round(x, 4) if math.isfinite(x) else None


def ros_listener(data):
    """Runs in its own thread. Fills the dictionary 'data' with the newest messages."""
    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from amr_interfaces.msg import LaneInfo, ObstacleInfo
    except ImportError as e:
        return say('problem', text=f'The 3D view cannot read the robot: {e}. '
                                   f'Is the workspace built on the Pi?')

    rclpy.init()
    node = rclpy.create_node('amr_gui_agent')
    count = {'n': 0}

    def put(key, value):
        count['n'] += 1
        value['n'] = count['n']                      # number of the message: new or old?
        value['at'] = time.monotonic()
        data[key] = value

    def on_odom(m):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        put('odom', {'x': finite(p.x), 'y': finite(p.y), 'th': finite(yaw),
                     'v': finite(v.linear.x), 'w': finite(v.angular.z)})

    def on_lane(m):
        put('lane', {'valid': bool(m.valid), 'source': m.source, 'reason': m.reason,
                     'lat': finite(m.lateral_error), 'head': finite(m.heading_error),
                     'width': finite(m.lane_width)})

    def on_box(m):
        put('front', {'d': finite(m.front_distance), 'hit': bool(m.front_detected)})

    sensor = qos_profile_sensor_data
    node.create_subscription(Odometry, '/odometry/filtered', on_odom, sensor)
    node.create_subscription(LaneInfo, '/lane/info', on_lane, sensor)
    node.create_subscription(ObstacleInfo, '/obstacles/info', on_box, sensor)
    node.create_subscription(String, '/controller/current_lane',
                             lambda m: put('in_lane', {'v': m.data}), 10)
    node.create_subscription(String, '/mission/target_lane',
                             lambda m: put('to_lane', {'v': m.data}), 10)
    node.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel',
                             lambda m: put('cmd', {'v': finite(m.twist.linear.x),
                                                   'w': finite(m.twist.angular.z)}), 10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def watch():
    data = {}
    say('hello', tasks=task_settings(), workspace=WORKSPACE)
    threading.Thread(target=ros_listener, args=(data,), daemon=True).start()

    began = time.time()
    log = None            # the open log file
    log_name = None
    shown = None          # what we told the laptop about the run
    rest = b''
    finish_time = None
    last_check = 0.0
    last_word = 0.0
    last_sent = 0
    while True:
        now = time.monotonic()

        # 1. is a task running? (2x per second)
        if now - last_check > 0.5:
            last_check = now
            run = read_run()
            state = (run['log'], run['alive']) if run else None
            if state != shown and run:
                if run['log'] != log_name and (run['alive'] or run['time'] > began):
                    data.clear()                     # a new run: forget the old numbers
                    log_name, rest, finish_time = run['log'], b'', None
                    log = open(log_name, 'rb')
                    say('newlog', name=os.path.basename(log_name), task=run['task'])
                say('run', alive=run['alive'], task=run['task'],
                    age=round(time.time() - run['time'], 1))
                last_word = now
            shown = state

        # 2. new terminal text?
        if log:
            chunk = log.read(65536)
            if chunk:
                lines = (rest + chunk).split(b'\n')
                rest = lines.pop()
                lines = [x.decode(errors='replace').rstrip() for x in lines]
                if lines:
                    say('log', lines=lines)
                    last_word = now
                if finish_time is None and any('FINISHED!' in x for x in lines):
                    finish_time = now

        # 3. finished -> close the programs after 2 s
        if finish_time and now - finish_time > 2.0:
            finish_time = math.inf
            subprocess.Popen([sys.executable, os.path.abspath(__file__), 'stop'],
                             stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)

        # 4. newest sensor numbers (15x per second, only if something is new)
        fresh = {k: {a: b for a, b in v.items() if a != 'at'}
                 for k, v in list(data.items()) if now - v['at'] < 1.0}
        newest = max([v['n'] for v in fresh.values()], default=0)
        if newest != last_sent and fresh:
            last_sent = newest
            say('data', **fresh)
            last_word = now

        # 5. nothing to say? say "I am here" once per second
        if now - last_word > 1.0:
            say('here')
            last_word = now
        time.sleep(1 / 15)


if __name__ == '__main__':
    what = sys.argv[1] if len(sys.argv) > 1 else ''
    try:
        if what == 'start':
            start(sys.argv[2])
        elif what == 'stop':
            stop()
        elif what == 'watch':
            watch()
        else:
            print(__doc__)
    except (BrokenPipeError, KeyboardInterrupt):     # the laptop closed the connection
        os._exit(0)
