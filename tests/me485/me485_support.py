"""Support code for the ME485 course-workflow tests: process management, a ROS probe node and TurtleBot3
simulation helpers. (Fixtures live in conftest.py; this module has a unique name so it cannot clash with the
support modules of other test directories.)

Every test (or module-scoped fixture) gets its own ROS_DOMAIN_ID and Gazebo partition, runs headless, starts
its processes in their own process groups and, on teardown, kills them and checks that nothing started by the
test is still alive.
"""

import os
import shutil
import signal
import subprocess
import threading
import time
import uuid
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
SHARED = REPO / 'shared'
ME485 = SHARED / 'ME485'
CLASS_DEMOS = SHARED / 'class_demos'
HERE = Path(__file__).resolve().parent
LAUNCH_DIR = HERE / 'launch'

ROS_DISTRO = os.environ.get('ROS_DISTRO', 'jazzy')

# The test runner multiplies pytest timeouts by $WSU_TIMEOUT_SCALE (e.g. 4 under emulation); waits follow.
TIME_SCALE = float(os.environ.get('WSU_TIMEOUT_SCALE', '1') or 1)


def scaled(seconds):
    return seconds * TIME_SCALE


# --------------------------------------------------------------------------------------
# Process management
# --------------------------------------------------------------------------------------

def _proc_state(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            return f.read().rsplit(')', 1)[1].split()[0]
    except (OSError, IndexError):
        return None


def _processes_with_token(token):
    """(pid, cmdline) of every live, non-zombie process whose environment carries this test's token."""
    needle = f'ME485_TEST_TOKEN={token}'.encode()
    found = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit() or int(entry) == os.getpid():
            continue
        try:
            with open(f'/proc/{entry}/environ', 'rb') as f:
                if needle not in f.read().split(b'\0'):
                    continue
            if _proc_state(entry) in (None, 'Z', 'X'):
                continue
            with open(f'/proc/{entry}/cmdline', 'rb') as f:
                cmdline = f.read().replace(b'\0', b' ').decode(errors='replace').strip()
        except OSError:
            continue
        found.append((int(entry), cmdline))
    return found


class Proc:
    """A child process started in its own session (so its whole tree can be signalled)."""

    def __init__(self, popen, name, log_path):
        self.popen = popen
        self.name = name
        self.log_path = log_path

    @property
    def returncode(self):
        return self.popen.poll()

    def alive(self):
        return self.popen.poll() is None

    def log(self):
        try:
            return Path(self.log_path).read_text(errors='replace')
        except OSError:
            return ''

    def tail(self, n=40):
        return '\n'.join(self.log().splitlines()[-n:])

    def signal_group(self, sig):
        try:
            os.killpg(self.popen.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    def stop(self, grace=15.0):
        """SIGINT (what Ctrl-C does), then SIGTERM, then SIGKILL, for the whole process group."""
        for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            self.signal_group(sig)
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                if self.popen.poll() is not None:
                    break
                time.sleep(0.2)
            if self.popen.poll() is not None:
                break
        self.signal_group(signal.SIGKILL)  # grandchildren that outlived the leader
        try:
            self.popen.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass


class Stack:
    """Environment + processes of one test: unique ROS domain / Gazebo partition, headless."""

    def __init__(self, tmp_path, domain_id, partition):
        """`domain_id` / `partition` come from tests/conftest.py (fixture ros_domain_id, $GZ_PARTITION) for per-test
        stacks and are derived from the module name for module-scoped ones, so every stack is isolated."""
        self.domain_id = domain_id
        self.token = uuid.uuid4().hex
        self.tmp_path = Path(tmp_path)
        self.log_dir = self.tmp_path / 'logs'
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.procs = []
        self.env = dict(os.environ)
        self.env.update({
            'ROS_DOMAIN_ID': str(self.domain_id),
            'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
            'GZ_PARTITION': partition,
            'GZ_IP': '127.0.0.1',
            'ME485_TEST_TOKEN': self.token,
            'LIBGL_ALWAYS_SOFTWARE': '1',
            'PYTHONUNBUFFERED': '1',
            'RCUTILS_COLORIZED_OUTPUT': '0',
            'ROS_LOG_DIR': str(self.tmp_path / 'ros_log'),
            'MPLBACKEND': 'Agg',
        })
        self.env.setdefault('TURTLEBOT3_MODEL', 'waffle')
        self._saved_environ = None

    # -- process control -----------------------------------------------------------------
    def start(self, cmd, name=None, cwd=None, env=None, xvfb=False):
        """Start `cmd` in the background; its output goes to <tmp>/logs/<name>.log."""
        name = name or Path(str(cmd[0])).name
        if xvfb:
            cmd = ['xvfb-run', '-a', '-s', '-screen 0 1280x720x24'] + list(cmd)
        log_path = self.log_dir / f'{len(self.procs)}_{name}.log'
        full_env = dict(self.env)
        full_env.update(env or {})
        log = open(log_path, 'wb')
        popen = subprocess.Popen([str(c) for c in cmd], cwd=cwd, env=full_env, stdout=log,
                                 stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                 start_new_session=True)
        log.close()
        proc = Proc(popen, name, log_path)
        self.procs.append(proc)
        return proc

    def run(self, cmd, timeout=60, name=None, cwd=None, env=None, xvfb=False):
        """Run `cmd` to completion; returns (returncode, output). Kills the group on timeout."""
        proc = self.start(cmd, name=name, cwd=cwd, env=env, xvfb=xvfb)
        try:
            proc.popen.wait(timeout=scaled(timeout))
        except subprocess.TimeoutExpired:
            proc.stop(grace=5.0)
            return None, proc.log()
        proc.signal_group(signal.SIGKILL)
        return proc.returncode, proc.log()

    def stray_processes(self):
        return _processes_with_token(self.token)

    def shutdown(self):
        for proc in reversed(self.procs):
            proc.stop()
        # Anything that left its process group (daemons, setsid children) still carries our token.
        for pid, _ in self.stray_processes():
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + 10
        while self.stray_processes() and time.monotonic() < deadline:
            time.sleep(0.2)
        leftovers = self.stray_processes()
        assert not leftovers, f'processes left running after teardown: {leftovers}'


class Collector:
    """Stores messages received on a topic."""

    def __init__(self, maxlen=None):
        self.msgs = []
        self.maxlen = maxlen
        self._lock = threading.Lock()

    def _callback(self, msg):
        with self._lock:
            self.msgs.append(msg)
            if self.maxlen and len(self.msgs) > self.maxlen:
                del self.msgs[0]

    @property
    def count(self):
        with self._lock:
            return len(self.msgs)

    @property
    def latest(self):
        with self._lock:
            return self.msgs[-1] if self.msgs else None

    def wait(self, n=1, timeout=30.0):
        """Block until at least `n` messages arrived; returns the list (possibly short on timeout)."""
        deadline = time.monotonic() + scaled(timeout)
        while time.monotonic() < deadline:
            if self.count >= n:
                break
            time.sleep(0.05)
        with self._lock:
            return list(self.msgs)


class Probe:
    """A rclpy node on the test's private ROS domain, spun in a background thread."""

    def __init__(self, stack):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        self._saved = {k: os.environ.get(k) for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')}
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        os.environ['ROS_DOMAIN_ID'] = str(stack.domain_id)
        self.context = Context()
        self.context.init(domain_id=stack.domain_id)
        self.node = rclpy.create_node('me485_test_probe', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._thread.start()

    def collect(self, topic, msg_type, qos=None, maxlen=None):
        from rclpy.qos import qos_profile_sensor_data
        collector = Collector(maxlen)
        collector._subscription = self.node.create_subscription(
            msg_type, topic, collector._callback, qos or qos_profile_sensor_data)
        return collector

    def stop_collecting(self, collector):
        """Drop the subscription of a collector (what the collector holds so far stays readable)."""
        self.node.destroy_subscription(collector._subscription)

    def publisher(self, topic, msg_type, qos=10):
        return self.node.create_publisher(msg_type, topic, qos)

    def topics(self):
        return {name for name, _ in self.node.get_topic_names_and_types()}

    def wait_for_topic(self, topic, timeout=30.0):
        deadline = time.monotonic() + scaled(timeout)
        while time.monotonic() < deadline:
            if topic in self.topics():
                return True
            time.sleep(0.2)
        return False

    def wait_for_subscriber(self, publisher, timeout=30.0):
        deadline = time.monotonic() + scaled(timeout)
        while time.monotonic() < deadline:
            if publisher.get_subscription_count() > 0:
                return True
            time.sleep(0.1)
        return False

    def close(self):
        try:
            self.executor.shutdown()
            self._thread.join(timeout=5)
            self.node.destroy_node()
            self.context.try_shutdown()
        finally:
            for key, value in self._saved.items():
                if value is None:
                    os.environ.pop(key, None)
                else:
                    os.environ[key] = value


# --------------------------------------------------------------------------------------
# TurtleBot3 simulation helpers
# --------------------------------------------------------------------------------------

def tb3_share(package='turtlebot3_gazebo'):
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package))


def start_tb3_sim(stack, probe, world='empty_world', model='burger', x=0.0, y=0.0,
                  resource_path=None, timeout=300.0, extra_args=(), launch_file=None, env=None):
    """Launch gz sim (server only) + TurtleBot3 + bridges, headless, and wait for /scan and /odom.

    By default tests/me485/launch/tb3_headless.launch.py is used with a stock world name (or an absolute world
    path). Pass `launch_file` (with `extra_args` such as 'gui:=false') to start another launch file that takes
    x_pose / y_pose, e.g. the ME485 turtlebot3_house_closed.launch.py.

    Returns (launch_proc, {'scan': Collector, 'odom': Collector}).
    """
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    env = dict(env or {})
    env['TURTLEBOT3_MODEL'] = model
    if launch_file is None:
        world_path = world if os.path.isabs(world) else str(tb3_share() / 'worlds' / f'{world}.world')
        launch_cmd = [str(LAUNCH_DIR / 'tb3_headless.launch.py'), f'world:={world_path}']
    else:
        launch_cmd = [str(launch_file)]
    if resource_path:
        env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
            [str(resource_path), os.environ.get('GZ_SIM_RESOURCE_PATH', '')]).rstrip(os.pathsep)
    scan = probe.collect('/scan', LaserScan)
    odom = probe.collect('/odom', Odometry)
    proc = stack.start(
        ['ros2', 'launch', *launch_cmd, f'x_pose:={x}', f'y_pose:={y}', *extra_args],
        name=f'tb3_{world}_{model}', env=env)
    deadline = time.monotonic() + scaled(timeout)
    while time.monotonic() < deadline:
        if not proc.alive():
            pytest.fail(f'TurtleBot3 simulation exited early:\n{proc.tail()}')
        if scan.count and odom.count:
            break
        time.sleep(0.5)
    else:
        pytest.fail(f'/scan and /odom did not appear within {timeout}s:\n{proc.tail()}')
    return proc, {'scan': scan, 'odom': odom}


def odom_xy(msg):
    return msg.pose.pose.position.x, msg.pose.pose.position.y


def sim_real_time_factor(stack, seconds=10.0, world='default'):
    """Measure gz sim's real-time factor over a short window (None if stats are unavailable)."""
    def read():
        rc, out = stack.run(['gz', 'topic', '-e', '-t', f'/world/{world}/stats', '-n', '1'], timeout=20)
        if rc != 0:
            return None
        sim = real = None
        section = None
        values = {}
        for line in out.splitlines():
            line = line.strip()
            if line.endswith('{'):
                section = line[:-1].strip()
            elif line == '}':
                section = None
            elif section in ('sim_time', 'real_time') and ':' in line:
                key, value = line.split(':')
                values[(section, key.strip())] = int(value)
        if ('sim_time', 'sec') not in values and ('sim_time', 'nsec') not in values:
            return None
        sim = values.get(('sim_time', 'sec'), 0) + values.get(('sim_time', 'nsec'), 0) * 1e-9
        real = values.get(('real_time', 'sec'), 0) + values.get(('real_time', 'nsec'), 0) * 1e-9
        return sim, real
    first = read()
    time.sleep(seconds)
    second = read()
    if not first or not second or second[1] == first[1]:
        return None
    return (second[0] - first[0]) / (second[1] - first[1])
