#!/usr/bin/env python3
"""
amr_gui.py  -  the control window for our robot. Runs on the LAPTOP (WSL).

    python3 amr_gui.py            the real robot
    python3 amr_gui.py --demo     practice without the robot

What happens:
   window (web page)  <-->  this program  <--- SSH --->  pi_agent.py on the Pi  <-->  ROS 2

The Pi password: only in the memory of this program while it runs. Never saved, never printed.
The window works only on this laptop (127.0.0.1), other people in the WiFi cannot open it.
"""
import argparse
import base64
import json
import os
import platform
import queue
import re
import secrets
import shlex
import socket
import subprocess
import sys
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from twin import Twin

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, 'web')
CONFIG = os.path.join(HERE, 'config.json')
TYPES = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css',
         '.woff2': 'font/woff2', '.glb': 'model/gltf-binary', '.txt': 'text/plain',
         '.svg': 'image/svg+xml', '.ogg': 'audio/ogg'}


class PiError(Exception):
    """A problem that we can explain to the user."""

    def __init__(self, text, **extra):
        super().__init__(text)
        self.extra = extra


# ----------------------------------------------------------------------------
# SSH connection to the Pi
# ----------------------------------------------------------------------------
class SshPi:
    AGENT = '.amr_gui/pi_agent.py'

    def __init__(self, on_message, on_lost):
        self.on_message, self.on_lost = on_message, on_lost
        self.client = None
        self.open_now = False

    def open(self, host, user, password, workspace='~/amr_ws', trust=False, port=22):
        import paramiko
        known = os.path.expanduser('~/.ssh/known_hosts')

        class Ask(paramiko.MissingHostKeyPolicy):      # a computer we never met before
            def missing_host_key(self, client, hostname, key):
                if not trust:
                    raise PiError('This laptop never connected to this Pi before.',
                                  fingerprint=key.get_fingerprint().hex(':'))
                os.makedirs(os.path.dirname(known), mode=0o700, exist_ok=True)
                with open(known, 'a') as f:
                    f.write(f'{hostname} {key.get_name()} {key.get_base64()}\n')

        c = paramiko.SSHClient()
        if os.path.exists(known):
            c.load_system_host_keys(known)
        c.set_missing_host_key_policy(Ask())
        try:
            c.connect(host, port=port, username=user, password=password, timeout=8,
                      banner_timeout=10, auth_timeout=15, allow_agent=False, look_for_keys=False)
        except paramiko.AuthenticationException:
            c.close()
            raise PiError('Wrong user name or password.')
        except paramiko.BadHostKeyException:
            c.close()
            raise PiError('Another computer answers on this address now. If you installed the Pi '
                          f'again, run this in WSL and retry:  ssh-keygen -R {host}')
        except PiError:
            c.close()
            raise
        except socket.gaierror:
            raise PiError(f'"{host}" is not a correct address.')
        except (OSError, EOFError, paramiko.SSHException):
            c.close()
            raise PiError(f'No answer from {host}. Is the Pi on, and in the same WiFi as the laptop?')
        self.client = c
        self.workspace = workspace

        # copy our helper to the Pi (small file, always the newest version)
        sftp = c.open_sftp()
        try:
            sftp.mkdir('.amr_gui')
        except OSError:
            pass                                        # it is already there
        sftp.put(os.path.join(HERE, 'pi_agent.py'), self.AGENT)
        sftp.close()

        self.open_now = True
        self.last_word = time.monotonic()
        _, out, err = c.exec_command(self.command('watch', ros=True))
        self.watch_channel = out.channel
        threading.Thread(target=self.listen, args=(out,), daemon=True).start()
        threading.Thread(target=self.guard, args=(err,), daemon=True).start()

    def command(self, words, ros):
        """The command line for the Pi. ros=True: prepare the ROS terminal first."""
        go = f'python3 -u ~/{self.AGENT} {words}'
        if ros:
            ws = self.workspace
            safe = '~/' + shlex.quote(ws[2:]) if ws.startswith('~/') else shlex.quote(ws)
            go = ('eval "$(grep -E "^ *export +(ROS_|RMW_|FASTRTPS_|CYCLONEDDS_)" ~/.bashrc)"; '
                  'source /opt/ros/jazzy/setup.bash; '
                  # micro_ros_agent lives in its own workspace (~/uros_ws): open it too
                  'for w in ~/*/install; do [ -d "$w/micro_ros_agent" ] && '
                  'source "$w/local_setup.bash"; done; '
                  f'source {safe}/install/setup.bash; '
                  f'export AMR_WS={safe}; exec {go}')
        return 'bash -c ' + shlex.quote(go)

    def listen(self, out):
        try:
            for line in out:
                self.last_word = time.monotonic()
                try:
                    self.on_message(json.loads(line))
                except ValueError:
                    pass                                # not our message
        except (OSError, EOFError):
            pass
        self.lost()

    def guard(self, err):
        """The helper speaks at least once per second. 5 s of silence = connection lost."""
        while self.open_now:
            time.sleep(0.5)
            if err.channel.recv_stderr_ready():
                text = err.channel.recv_stderr(4096).decode(errors='replace').strip()
                if text:
                    self.on_message({'t': 'log', 'lines': ['[pi] ' + x for x in text.split('\n')]})
            if time.monotonic() - self.last_word > 5.0:
                self.lost()

    def lost(self):
        if self.open_now:
            self.open_now = False
            self.client.close()
            self.on_lost()

    def ask(self, words, ros=False, timeout=15):
        if not self.open_now:
            raise PiError('No connection to the Pi.')
        try:
            _, out, err = self.client.exec_command(self.command(words, ros), timeout=timeout)
            for line in out:
                if line.startswith('{'):
                    return json.loads(line)
            return {'ok': False, 'error': err.read().decode(errors='replace').strip()[-300:]
                    or 'The Pi did not answer.'}
        except Exception as e:
            raise PiError(f'The Pi did not answer ({type(e).__name__}).')

    def start(self, task):
        return self.ask(f'start {int(task)}', ros=True)

    def stop(self):
        return self.ask('stop')

    def close(self):
        self.open_now = False
        if self.client:
            self.client.close()


# ----------------------------------------------------------------------------
# the brain of the GUI
# ----------------------------------------------------------------------------
class Gui:
    def __init__(self, demo=False, demo_speed=1.0):
        self.demo = demo
        self.demo_speed = demo_speed
        self.lock = threading.RLock()
        self.twin = Twin()
        self.log = deque(maxlen=4000)
        self.windows = []                   # one queue per open window
        self.pi = None
        self.login = None
        self.link = 'off'                   # off / connecting / on / lost
        self.tasks = {}
        self.run = {'alive': False, 'task': None, 'state': 'idle', 'since': 0}
        self.problem = ''
        self.stop_wanted = False
        self.busy = threading.Lock()        # only one connect/start at a time
        self.dirty = True
        try:
            with open(CONFIG) as f:
                self.config = json.load(f)
        except (OSError, ValueError):
            self.config = {}
        threading.Thread(target=self.send_pictures, daemon=True).start()

    # ---------------- to the windows ----------------
    def send(self, kind, data):
        text = f'event: {kind}\ndata: {json.dumps(data)}\n\n'.encode()
        with self.lock:
            for q in list(self.windows):
                try:
                    q.put_nowait(text)
                except queue.Full:
                    self.windows.remove(q)

    def state(self):
        c = self.config
        return {'demo': self.demo, 'link': self.link, 'problem': self.problem,
                'host': c.get('host', '192.168.180.16'), 'user': c.get('user', 'mohammed-hisham'),
                'tasks': self.tasks,
                'run': dict(self.run, age=time.time() - self.run['since']),
                'twin': self.twin.picture()}

    def send_pictures(self):
        last = 0
        while True:
            time.sleep(1 / 20)
            if self.dirty or time.time() - last > 1:
                self.dirty, last = False, time.time()
                with self.lock:
                    s = self.state()
                self.send('state', s)

    def open_window(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            for kind, data in (('state', self.state()), ('trail', self.twin.trail),
                               ('clear', None), ('log', list(self.log))):
                q.put_nowait(f'event: {kind}\ndata: {json.dumps(data)}\n\n'.encode())
            self.windows.append(q)
        return q

    # ---------------- from the Pi ----------------
    def on_message(self, m):
        kind = m.pop('t', '')
        with self.lock:
            self.dirty = True
            if kind == 'data':
                if not self.run.get('log'):             # numbers of an older run: ignore
                    return
                before = len(self.twin.trail)
                self.twin.update(m)
                if len(self.twin.trail) != before:
                    self.send('point', self.twin.trail[-1])
            elif kind == 'log':
                m['lines'] = [re.sub(r'\x1b\[[0-9;]*m', '', x) for x in m['lines']]   # no colour codes
                for line in m['lines']:
                    self.log.append(line)
                    self.twin.read_log(line)
                self.send('log', m['lines'])
            elif kind == 'hello':
                self.tasks = m['tasks']
            elif kind == 'problem':
                self.problem = m['text']
            elif kind == 'newlog':
                self.run['blind'] = False                   # the whole text comes again
                same = self.run.get('log') == m['name']     # reconnected to the same run?
                self.run['log'] = m['name']
                self.log.clear()
                self.send('clear', None)
                if not same:
                    self.new_twin(m['task'])
            elif kind == 'run':
                self.on_run(m)

    def new_twin(self, task):
        self.twin.reset(task, self.tasks.get(str(task)))
        self.send('trail', self.twin.trail)

    def on_run(self, m):
        r = self.run
        if not m['alive'] and r['state'] == 'starting' and m['age'] > time.time() - r['since'] + 1.5:
            return                                      # this is the run BEFORE: not interesting
        if m['alive']:
            r.update(alive=True, task=m['task'], since=time.time() - m['age'])
            if r['state'] != 'stopping':
                r['state'] = 'running'
        elif r['alive'] or r['state'] == 'starting':
            r['alive'] = False
            if self.twin.finished:
                r['state'] = 'finished'
            elif r['state'] == 'stopping':
                r['state'] = 'stopped'
            else:
                r['state'] = 'ended' if r.get('blind') else 'crashed'

    def on_lost(self):
        with self.lock:
            if self.link != 'on':
                return
            self.link, self.dirty = 'lost', True
            self.run['blind'] = True                    # we do not see what the robot does
        threading.Thread(target=self.reconnect, daemon=True).start()

    def reconnect(self):
        while self.link == 'lost':
            time.sleep(2)
            with self.busy:
                if self.link != 'lost' or not self.login:
                    return
                try:
                    self.open_pi()
                except PiError:
                    continue

    # ---------------- buttons ----------------
    def open_pi(self):
        if self.demo:
            from demo import DemoPi
            pi = DemoPi(self.on_message, self.on_lost, self.demo_speed)
        else:
            pi = SshPi(self.on_message, self.on_lost)
        self.pi = pi
        self.problem = ''
        pi.open(**self.login)
        self.link, self.dirty = 'on', True
        if self.stop_wanted:                            # you pressed Stop while it was lost
            threading.Thread(target=self.stop, daemon=True).start()

    def connect(self, d):
        host, user = str(d.get('host', '')).strip(), str(d.get('user', '')).strip()
        if not self.demo and not (host and user and d.get('password')):
            raise PiError('Write the address, the user name and the password.')
        if not self.busy.acquire(blocking=False):
            raise PiError('Please wait, still working.')
        try:
            if self.link == 'on':
                return
            self.login = {'host': host, 'user': user, 'password': d.get('password', ''),
                          'trust': bool(d.get('trust')),
                          'port': int(self.config.get('port', 22)),
                          'workspace': self.config.get('workspace', '~/amr_ws')}
            self.link, self.dirty = 'connecting', True
            try:
                self.open_pi()
            except BaseException:
                self.link, self.login = 'off', None
                raise
        finally:
            self.dirty = True
            self.busy.release()
        if not self.demo:                               # remember the address, NOT the password
            self.config.update(host=host, user=user)
            with open(CONFIG, 'w') as f:
                json.dump(self.config, f, indent=2)

    def disconnect(self, _=None):
        if self.run['alive'] and self.link == 'on':
            raise PiError('The robot is running. Stop it first.')
        self.link, self.login, self.stop_wanted, self.dirty = 'off', None, False, True
        if self.pi:
            self.pi.close()

    def start(self, d):
        task = int(d.get('task', 0))
        if self.link != 'on':
            raise PiError('Connect to the Pi first.')
        if task not in (1, 2):
            raise PiError('Choose a task first.')
        if not self.busy.acquire(blocking=False):
            raise PiError('Please wait, still working.')
        try:
            with self.lock:
                if self.run['alive'] or self.run['state'] == 'starting':
                    raise PiError('A task is already running.')
                self.stop_wanted = False
                self.run.update(state='starting', task=task, since=time.time(), alive=False, log=None)
                self.log.clear()
                self.send('clear', None)
                self.new_twin(task)
                self.dirty = True
            try:
                answer = self.pi.start(task)
            except PiError:
                self.run['state'] = 'idle'
                raise
            if not answer.get('ok'):
                self.run['state'] = 'idle'
                raise PiError(answer.get('error', 'The task did not start.'))
            if self.run['state'] in ('stopping', 'stopped'):    # Stop was pressed meanwhile
                self.pi.stop()
        finally:
            self.dirty = True
            self.busy.release()

    def stop(self, _=None):
        """Never waits for other buttons: Stop must always work."""
        self.stop_wanted = True
        if self.link != 'on':
            raise PiError('No connection to the Pi, so the robot did not get your Stop. Use the '
                          'power switch on the robot. The GUI sends Stop when the Pi answers again.')
        with self.lock:
            if self.run['alive'] or self.run['state'] == 'starting':
                self.run['state'] = 'stopping'
            self.dirty = True
        answer = self.pi.stop()
        if not answer.get('ok'):
            raise PiError(answer.get('error', 'Stop did not work.') + ' Use the power switch.')
        self.stop_wanted = False
        with self.lock:
            if self.run['state'] == 'stopping' and not self.run['alive']:
                self.run['state'] = 'stopped'
            self.dirty = True

    def goodbye(self):
        if self.pi and self.link == 'on':
            if self.run['alive']:
                print('Stopping the robot...')
                try:
                    self.pi.stop()
                except PiError as e:
                    print(f'{e} USE THE POWER SWITCH ON THE ROBOT.')
            self.link = 'off'
            self.pi.close()


# ----------------------------------------------------------------------------
# the small web server for the window
# ----------------------------------------------------------------------------
def whole_page(token):
    """The start page as ONE piece: text, colours, fonts and program together.
    So the window can never open half (one lost file = a dead window)."""
    def read(name, mode='r'):
        with open(os.path.join(WEB, name), mode, **({} if 'b' in mode else {'encoding': 'utf-8'})) as f:
            return f.read()

    def font(m):
        return 'url(data:font/woff2;base64,' + base64.b64encode(read(m[1], 'rb')).decode() + ')'

    css = re.sub(r'url\((fonts/[^)]+)\)', font, read('style.css'))
    page = read('index.html').replace('%KEY%', token)
    page = page.replace('<link rel="stylesheet" href="style.css">', f'<style>{css}</style>')
    page = page.replace('<script type="module" src="app.js"></script>',
                        '<script type="module">' + read('bundle.js').replace('</script', '<\\/script') + '</script>')
    return page.encode()


class WebServer(ThreadingHTTPServer):
    request_queue_size = 128                            # normal is 5: too small for a browser
    daemon_threads = True

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], OSError):  # a closed window is not a problem
            super().handle_error(request, client_address)


def make_handler(gui, token, port):
    good_hosts = {f'localhost:{port}', f'127.0.0.1:{port}'}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *a):
            pass

        def reply(self, code, body, kind='application/json'):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            if self.headers.get('Host') in good_hosts:
                return True
            self.reply(403, b'{}')
            return False

        def do_GET(self):
            if not self.allowed():
                return
            path, _, question = self.path.partition('?')
            if path == '/events':
                if question != 'key=' + token:
                    return self.reply(403, b'{}')
                return self.events()
            if path in ('/', '/index.html'):
                return self.reply(200, whole_page(token), TYPES['.html'])
            name = os.path.normpath(os.path.join(WEB, path.lstrip('/')))
            if not name.startswith(WEB + os.sep) or not os.path.isfile(name):
                return self.reply(404, b'{}')
            with open(name, 'rb') as f:
                body = f.read()
            self.reply(200, body, TYPES.get(os.path.splitext(name)[1], 'application/octet-stream'))

        def events(self):
            q = gui.open_window()
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            try:
                while True:
                    self.wfile.write(q.get())
                    self.wfile.flush()
            except OSError:                             # window closed
                with gui.lock:
                    if q in gui.windows:
                        gui.windows.remove(q)

        def do_POST(self):
            if not self.allowed():
                return
            size = int(self.headers.get('Content-Length') or 0)
            body = self.rfile.read(size) if size < 10000 else b''
            if not secrets.compare_digest(self.headers.get('X-Key') or '', token):
                return self.reply(403, b'{}')
            action = {'/connect': gui.connect, '/disconnect': gui.disconnect,
                      '/start': gui.start, '/stop': gui.stop}.get(self.path)
            if not action:
                return self.reply(404, b'{}')
            try:
                action(json.loads(body or b'{}'))
                answer = {'ok': True}
            except PiError as e:
                answer = dict(e.extra, ok=False, error=str(e))
            except Exception as e:
                answer = {'ok': False, 'error': f'Problem in the GUI: {type(e).__name__}: {e}'}
            self.reply(200, json.dumps(answer).encode())

    return Handler


def open_browser(url):
    """Open the page like a normal program window (Edge or Chrome without the address bar)."""
    try:
        if 'microsoft' in platform.release().lower():   # we are inside WSL
            ok = subprocess.run(['cmd.exe', '/c', 'start', 'msedge', f'--app={url}'], cwd='/mnt/c',
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=15)
            if ok.returncode == 0:
                return
        elif webbrowser.open(url):
            return
    except (OSError, subprocess.SubprocessError):
        pass
    print(f'Open this address in Edge or Chrome:  {url}')


def main():
    a = argparse.ArgumentParser(description='Control window for the AMR robot')
    a.add_argument('--demo', action='store_true', help='practice without the robot')
    a.add_argument('--demo-speed', type=float, default=1.0, help=argparse.SUPPRESS)
    a.add_argument('--port', type=int, default=8765)
    a.add_argument('--no-window', action='store_true', help='do not open the window')
    a = a.parse_args()
    if not a.demo:
        try:
            import paramiko  # noqa: F401
        except ImportError:
            sys.exit('One package is missing. Run this once:\n'
                     '    sudo apt install -y python3-paramiko')

    gui = Gui(a.demo, a.demo_speed)
    try:
        server = WebServer(('127.0.0.1', a.port),
                           make_handler(gui, secrets.token_urlsafe(24), a.port))
    except OSError:
        sys.exit(f'The GUI is already open: http://localhost:{a.port}\n'
                 f'(or start a second one with  --port {a.port + 1})')
    url = f'http://localhost:{a.port}'
    print(f'AMR GUI is running:  {url}\nKeep this terminal open. Ctrl+C closes the GUI'
          f'{"" if a.demo else " and stops the robot"}.')
    if not a.no_window:
        threading.Thread(target=open_browser, args=(url,), daemon=True).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()
    gui.goodbye()


if __name__ == '__main__':
    main()
