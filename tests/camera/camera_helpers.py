"""Helpers for the floating camera tests: geometry, image analysis, sim process, ROS client."""
import math
import os
import re
import signal
import subprocess
import threading
import time
import zlib
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "shared" / "ros2_camera_ws" / "src"
PACKAGES = ("floating_camera", "floating_rgbd_camera")

# Camera intrinsics of floating_camera when no `intrinsics_file` is given.
DEFAULT_CAMERA_K = dict(width=1920, height=1080, fx=2100.0, fy=2100.0, cx=960.0, cy=540.0)


# --------------------------------------------------------------------------------------
# geometry helpers (optical frame: Z forward, X right, Y down; pose = optical frame in world)
# --------------------------------------------------------------------------------------
def quat_from_axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    s = math.sin(angle / 2.0)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2.0))


def rotation_matrix(q):
    """Rotation matrix of quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def project(points_world, position, quaternion, k):
    """Pixel coordinates (u, v) and depth of world points seen by the optical frame pose."""
    pts = np.atleast_2d(np.asarray(points_world, dtype=float))
    p_cam = (pts - np.asarray(position, dtype=float)) @ rotation_matrix(quaternion)
    z = p_cam[:, 2]
    u = k["fx"] * p_cam[:, 0] / z + k["cx"]
    v = k["fy"] * p_cam[:, 1] / z + k["cy"]
    return np.stack([u, v], axis=1), z


def image_to_array(msg):
    """sensor_msgs/Image (rgb8) -> HxWx3 uint8 array."""
    assert msg.encoding == "rgb8", msg.encoding
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    return rows[:, : msg.width * 3].reshape(msg.height, msg.width, 3)


def detect_color_blobs(rgb, min_area=12):
    """Saturated blobs on the grey background: list of dicts (centre, area, hue 0..360, rgb)."""
    import cv2

    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = ((hsv[:, :, 1] > 100) & (hsv[:, :, 2] > 30)).astype(np.uint8)
    n, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    blobs = []
    for i in range(1, n):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        cx, cy = centroids[i]
        pix = rgb[labels == i]
        hue = float(np.median(hsv[:, :, 0][labels == i])) * 2.0
        blobs.append(dict(centre=(float(cx), float(cy)), area=area, hue=hue,
                          rgb=np.median(pix, axis=0)))
    return blobs


def me583_blob_count(rgb):
    """Dark-blob detector with the parameters of ME583_Helpers_F25.find_sphere_centers."""
    import cv2

    gray = cv2.GaussianBlur(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), (5, 5), 0)
    p = cv2.SimpleBlobDetector_Params()
    p.filterByArea, p.minArea, p.maxArea = True, 12.0, 1e6
    p.filterByCircularity, p.minCircularity = True, 0.6
    p.filterByInertia, p.minInertiaRatio = True, 0.2
    p.filterByConvexity = False
    p.minThreshold, p.maxThreshold, p.thresholdStep = 10, 220, 10
    return len(cv2.SimpleBlobDetector_create(p).detect(gray))


def hue_distance(a, b):
    d = abs(a - b) % 360.0
    return min(d, 360.0 - d)


def view_blobs(rgb, spheres, position, quaternion, k, radius, count=None, pixel_tol=3.0,
               hue_tol=4.0, rgb_tol=None):
    """Check an image against the spheres a camera at `position`/`quaternion` should see.

    Every sphere that is inside the image and not overlapped by another one must show up as a
    blob at its projected centre, with hue 360 * index / count and (optionally) the flat colour
    0.4 * c within `rgb_tol`.  Returns the detected blobs; raises AssertionError otherwise.
    """
    count = count or len(spheres)
    uv, depth = project(spheres, position, quaternion, k)
    r_px = k["fx"] * radius / np.maximum(depth, 1e-3)
    margin = 12

    def within(i, m):
        return depth[i] > 0.5 and -m < uv[i, 0] < k["width"] + m and -m < uv[i, 1] < k["height"] + m

    def isolated(i):
        return all(j == i or depth[j] <= 0 or math.hypot(*(uv[i] - uv[j])) > r_px[i] + r_px[j] + 3
                   for j in range(len(spheres)))

    clear = [i for i in range(len(spheres)) if within(i, -margin) and isolated(i)]
    partly = [i for i in range(len(spheres)) if within(i, margin)]
    assert len(clear) >= min(3, len(spheres)), "test pose hides most spheres"
    blobs = detect_color_blobs(rgb)
    problems = []
    for i in clear:
        d = [math.hypot(b["centre"][0] - uv[i, 0], b["centre"][1] - uv[i, 1]) for b in blobs]
        j = int(np.argmin(d)) if d else None
        if j is None or d[j] > pixel_tol:
            problems.append(f"sphere {i}: no blob near ({uv[i, 0]:.1f}, {uv[i, 1]:.1f})")
            continue
        want_hue = 360.0 * i / count
        if hue_distance(blobs[j]["hue"], want_hue) > hue_tol:
            problems.append(f"sphere {i}: hue {blobs[j]['hue']:.0f} != {want_hue:.0f}")
        if rgb_tol is not None:
            import colorsys

            want_rgb = np.array(colorsys.hsv_to_rgb(i / count, 1.0, 1.0)) * 0.4 * 255.0
            if np.abs(blobs[j]["rgb"] - want_rgb).max() > rgb_tol:
                problems.append(f"sphere {i}: colour {blobs[j]['rgb']} != {want_rgb}")
    assert not problems, "; ".join(problems)
    assert len(clear) <= len(blobs) <= len(partly), \
        f"{len(blobs)} blobs for {len(clear)} isolated and {len(partly)} visible spheres"
    return blobs


def wait_for_view(client, key, timeout=90.0, **view):
    """Wait for a frame on `key` that passes view_blobs(**view); returns that Image message."""
    deadline = time.monotonic() + timeout
    last_error = None
    while time.monotonic() < deadline:
        client.clear(key)
        msg = client.wait_for(key, timeout=max(1.0, deadline - time.monotonic()),
                              what="camera image")
        try:
            view_blobs(image_to_array(msg), **view)
            return msg
        except AssertionError as e:
            last_error = e
    pytest.fail(f"camera never showed the expected view: {last_error}")


# --------------------------------------------------------------------------------------
# process handling
# --------------------------------------------------------------------------------------
def _group_members(pgid):
    """PIDs of live (non-zombie) processes in process group `pgid`."""
    members = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/stat") as f:
                stat = f.read()
        except OSError:
            continue
        fields = stat.rpartition(")")[2].split()
        if fields[0] != "Z" and int(fields[2]) == pgid:
            members.append(int(entry))
    return members


def own_isolation(tag):
    """(env, ROS domain id) for tests marked `own_domain` (module-scoped simulators).

    The isolation fixture of tests/conftest.py is function-scoped, so a simulator that several
    tests of a module share has to set up the same kind of isolation itself.
    """
    domain = 1 + zlib.crc32(f"{os.getpid()}:{tag}".encode()) % 100
    env = dict(os.environ)
    env.update(
        ROS_DOMAIN_ID=str(domain),
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        GZ_PARTITION=f"camtest_{os.getpid()}_{domain}",
        GZ_IP="127.0.0.1",
    )
    return env, domain


class SimProcess:
    """`ros2 launch <package> <file> key:=value ...` in its own process group."""

    def __init__(self, package, launch_file, args, tag, log_dir, env, domain_id):
        self.package, self.launch_file, self.args, self.tag = package, launch_file, args, tag
        self.log_path = Path(log_dir) / f"{tag}.log"
        self.env, self.domain_id = env, domain_id
        self.proc = None
        self._log = None

    def start(self):
        cmd = ["ros2", "launch", self.package, self.launch_file]
        cmd += [f"{k}:={v}" for k, v in self.args.items()]
        self._log = open(self.log_path, "w")
        self.proc = subprocess.Popen(cmd, env=self.env, stdout=self._log,
                                     stderr=subprocess.STDOUT, start_new_session=True)
        return self

    def assert_alive(self):
        if self.proc.poll() is not None:
            pytest.fail(f"{self.launch_file} exited with {self.proc.returncode}; "
                        f"log:\n{self.log_path.read_text()[-3000:]}")

    def stop(self):
        """Ctrl-C the launch, then SIGTERM/SIGKILL the process group; fail if anything survives."""
        pgid = self.proc.pid
        # first like a user would: SIGINT to `ros2 launch` only, it stops its children itself
        steps = ((signal.SIGINT, False, 30.0), (signal.SIGTERM, True, 10.0),
                 (signal.SIGKILL, True, 5.0))
        for sig, whole_group, grace in steps:
            if not _group_members(pgid):
                break
            try:
                if whole_group:
                    os.killpg(pgid, sig)
                else:
                    os.kill(pgid, sig)
            except ProcessLookupError:
                pass
            deadline = time.monotonic() + grace
            while _group_members(pgid) and time.monotonic() < deadline:
                time.sleep(0.2)
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self._log.close()
        assert not _group_members(pgid), f"processes survived teardown: {_group_members(pgid)}"
        # the package's own nodes (the *.py executables) must exit on Ctrl-C without a traceback
        crashed = re.findall(r"\[ERROR\] \[\w+\.py-\d+\]: process has died.*",
                             self.log_path.read_text())
        assert not crashed, crashed


# --------------------------------------------------------------------------------------
# ROS client
# --------------------------------------------------------------------------------------
class CameraClient:
    """rclpy node on the simulation's ROS domain that records the latest messages."""

    def __init__(self, domain_id, namespace):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor

        self.namespace = namespace
        self._rclpy = rclpy
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain_id)
        self.node = rclpy.create_node("camera_test_client", context=self.context)
        self._executor = SingleThreadedExecutor(context=self.context)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()
        self._cond = threading.Condition()
        self._latest = {}
        self._history = {}
        self._publishers = {}

    def subscribe(self, key, msg_type, topic, depth=1, history=0):
        def cb(msg):
            with self._cond:
                self._latest[key] = msg
                if history:
                    self._history.setdefault(key, []).append(msg)
                self._cond.notify_all()
        self.node.create_subscription(msg_type, topic, cb, depth)

    def clear(self, key):
        with self._cond:
            self._latest.pop(key, None)
            self._history.pop(key, None)

    def history(self, key):
        with self._cond:
            return list(self._history.get(key, []))

    def wait_for(self, key, timeout, predicate=None, what=None):
        """Latest message of `key` (satisfying `predicate`); fails after `timeout` seconds."""
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                msg = self._latest.get(key)
                if msg is not None and (predicate is None or predicate(msg)):
                    return msg
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    pytest.fail(f"timed out after {timeout:.0f} s waiting for {what or key}")
                self._cond.wait(min(remaining, 0.5))

    def publish(self, key, msg_type, topic, msg):
        if key not in self._publishers:
            self._publishers[key] = self.node.create_publisher(msg_type, topic, 10)
        pub = self._publishers[key]
        # wait for the controller's subscription so the single message is not lost
        deadline = time.monotonic() + 30.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert pub.get_subscription_count() > 0, f"nobody subscribed to {topic}"
        pub.publish(msg)

    def set_pose(self, position, quaternion=(0.0, 0.0, 0.0, 1.0)):
        from geometry_msgs.msg import Pose

        msg = Pose()
        msg.position.x, msg.position.y, msg.position.z = (float(v) for v in position)
        (msg.orientation.x, msg.orientation.y,
         msg.orientation.z, msg.orientation.w) = (float(v) for v in quaternion)
        self.publish("set_pose", Pose, f"{self.namespace}/set_pose", msg)

    def cmd_vel(self, linear=(0.0, 0.0, 0.0), angular=(0.0, 0.0, 0.0)):
        from geometry_msgs.msg import Twist

        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z = (float(v) for v in linear)
        msg.angular.x, msg.angular.y, msg.angular.z = (float(v) for v in angular)
        self.publish("cmd_vel", Twist, f"{self.namespace}/cmd_vel", msg)

    def close(self):
        self._executor.shutdown()
        self._thread.join(timeout=5)
        self.node.destroy_node()
        self._rclpy.shutdown(context=self.context)


def pose_tuple(msg):
    """PoseStamped -> (position ndarray, quaternion (x, y, z, w))."""
    p, q = msg.pose.position, msg.pose.orientation
    return np.array([p.x, p.y, p.z]), (q.x, q.y, q.z, q.w)


class SimManager:
    """Starts camera worlds and clients; close() tears everything down."""

    def __init__(self, log_dir, env, domain_id):
        self.log_dir, self.env, self.domain_id = log_dir, env, domain_id
        self.sims = []
        self.clients = []

    def launch(self, package, launch_file, tag, **args):
        args.setdefault("headless", "true")
        sim = SimProcess(package, launch_file, args, tag, self.log_dir, self.env,
                         self.domain_id).start()
        self.sims.append(sim)
        return sim

    def client(self, sim, namespace="/floating_camera"):
        client = CameraClient(sim.domain_id, namespace)
        self.clients.append(client)
        return client

    def close(self):
        for client in reversed(self.clients):
            client.close()
        errors = []
        for sim in reversed(self.sims):
            try:
                sim.stop()
            except AssertionError as e:
                errors.append(str(e))
        assert not errors, "; ".join(errors)
