#!/usr/bin/env python3
"""TurtleBot3 controller node framework for ME485.

Includes an optional autotuning mode (AUTOTUNE_MODE = True) that drives
repeated laps of the square and uses a (1+1)-ES hill-climbing search to
optimise five controller parameters.

Performance metric (lower is better):
  score = W_CTE  * RMS_cross_track_error  [m]
        + W_SLIP * mean(|v * omega|)       [m·rad/s²]
        + W_TIME * lap_time               [s]

  RMS_cross_track_error  – how closely the robot tracked the ideal square
  mean(|v * omega|)      – centripetal traction demand proxy; equals v²·κ
                           (κ = curvature), so minimising it limits wheel slip
  lap_time               – wall-clock seconds for the lap; rewards speed

After NUM_AUTOTUNE_LAPS laps the best parameters are logged and the node
continues driving with them indefinitely.
"""

import copy
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from transform3d import Transform


# ── Autotuning configuration ───────────────────────────────────────────────
AUTOTUNE_MODE     = True    # False → run with the initial PARAM_SPACE values
NUM_AUTOTUNE_LAPS = 30      # Total evaluation laps (set 0 to disable)
LAP_TIMEOUT_S     = 120.0   # Seconds; lap is forfeited if not finished in time

# Parameter search space  { name: (initial_value, lower_bound, upper_bound) }
PARAM_SPACE = {
    'Kp_dist':     (1.0,  0.30, 3.0),
    'Kp_angle':    (3.5,  1.0,  8.0),
    'dist_thresh': (0.1,  0.05, 0.40),
    'max_linear':  (0.5,  0.10, 1.0),
    'max_angular': (2.5,  0.50, 5.0),
}

# (1+1)-ES hill-climbing noise schedule
INIT_SIGMA_FRAC = 0.15   # Initial perturbation as fraction of each param range
SIGMA_DECAY     = 0.95   # Multiply sigma by this factor after each improvement
SIGMA_MIN       = 0.005  # Minimum sigma (prevents the search from freezing)

# Score metric weights
W_CTE  = 1.0   # RMS cross-track error  [m]
W_SLIP = 0.3   # Mean |v·ω| slip proxy  [m·rad/s²]
W_TIME = 0.01  # Lap time penalty       [s] – rewards faster laps

TIMEOUT_PENALTY = 1_000.0   # Score for laps that exceed LAP_TIMEOUT_S


# ── Stateless helper functions ─────────────────────────────────────────────

def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _point_to_segment_dist(p, a, b) -> float:
    """Minimum distance from 2-D point *p* to line segment *a–b*."""
    ab = b - a
    t  = float(np.clip(np.dot(p - a, ab) / (np.dot(ab, ab) + 1e-12), 0.0, 1.0))
    return float(np.linalg.norm(p - (a + t * ab)))


def _rms_cte(positions, segments) -> float:
    """RMS cross-track error of an Nx2 position array against path segments."""
    if len(positions) == 0:
        return TIMEOUT_PENALTY
    sq = [min(_point_to_segment_dist(p, a, b) for a, b in segments) ** 2
          for p in positions]
    return float(np.sqrt(np.mean(sq)))


def _mean_slip(cmds) -> float:
    """Mean |v·ω| – proxy for centripetal traction demand / wheel-slip risk."""
    if len(cmds) == 0:
        return 0.0
    return float(np.mean(np.abs(cmds[:, 0] * cmds[:, 1])))


def _perturb(params: dict, sigma_frac: float, rng: np.random.Generator) -> dict:
    """Return a copy of *params* with independent Gaussian perturbations."""
    return {
        k: _clamp(
            v + rng.standard_normal() * sigma_frac * (PARAM_SPACE[k][2] - PARAM_SPACE[k][1]),
            PARAM_SPACE[k][1], PARAM_SPACE[k][2],
        )
        for k, v in params.items()
    }


# ── Controller node ────────────────────────────────────────────────────────

class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')

        self.waypoints = [[0.0, 0.0], [1.5, 0.0], [1.5, 1.5], [0.0, 1.5], [0.0, 0.0]]
        self.current_waypoint_index = 0

        # Pre-computed ideal path segments for CTE scoring
        wps = self.waypoints
        self._path_segments = [
            (np.array(wps[i][:2], dtype=float), np.array(wps[i + 1][:2], dtype=float))
            for i in range(len(wps) - 1)
        ]

        # --- Shared state (protected by lock) ---
        self._lock = threading.Lock()
        self._pose = None            # Latest Odometry message
        self._scan_cartesian = None  # Latest scan as Nx2 numpy array (laser frame)

        # --- Current controller parameters (dict, mutated during autotuning) ---
        self._params = {k: v[0] for k, v in PARAM_SPACE.items()}

        # --- Autotuning state ---
        self._autotuning_done = False
        if AUTOTUNE_MODE and NUM_AUTOTUNE_LAPS > 0:
            self._autotune_trial = 0
            self._sigma_frac     = INIT_SIGMA_FRAC
            self._rng            = np.random.default_rng(42)
            self._best_params    = dict(self._params)
            self._best_score     = float('inf')
            # Per-lap accumulators (reset each lap)
            self._lap_positions  = []     # [[px, py], ...]
            self._lap_cmds       = []     # [[v, omega], ...]
            self._lap_start_time = None   # set by _start_lap
            self.get_logger().info(
                f'[Autotune] Mode active – {NUM_AUTOTUNE_LAPS} laps planned  '
                f'sigma_init={INIT_SIGMA_FRAC:.2f}  decay={SIGMA_DECAY:.3f}')
        else:
            self._autotuning_done = True  # Skip autotune if disabled or 0 laps
            self._lap_start_time  = None

        # --- Subscribers ---
        self.create_subscription(Odometry, '/odom', self._odom_callback, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_callback, 10)

        # --- Publisher ---
        # On ROS 2 Jazzy the TurtleBot3 (simulated and real) takes
        # geometry_msgs/TwistStamped on /cmd_vel (a plain Twist is ignored).
        self._cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        # --- 100 Hz control timer ---
        self._timer = self.create_timer(1.0 / 100.0, self._control_loop)

        self.get_logger().info('Controller node started (100 Hz)')

    # ------------------------------------------------------------------ #
    #  Sensor callbacks                                                    #
    # ------------------------------------------------------------------ #
    def _odom_callback(self, msg: Odometry):
        """Store the most recent odometry (pose + twist)."""
        with self._lock:
            self._pose = msg

    def _scan_callback(self, msg: LaserScan):
        """Convert polar laser scan to cartesian and store.

        Rays that returned range_max (or inf/nan) are treated as "didn't
        see anything" and are excluded from the stored point cloud.
        """
        angles = np.arange(msg.angle_min,
                           msg.angle_min + len(msg.ranges) * msg.angle_increment,
                           msg.angle_increment)[:len(msg.ranges)]
        ranges = np.array(msg.ranges, dtype=np.float64)

        # Mask out invalid / max-range readings
        valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        r = ranges[valid]
        a = angles[valid]

        # Polar -> Cartesian (in the laser frame, which is base_scan)
        xs = r * np.cos(a)
        ys = r * np.sin(a)
        cartesian = np.column_stack((xs, ys))  # Nx2

        with self._lock:
            self._scan_cartesian = cartesian

    # ------------------------------------------------------------------ #
    #  Autotuning helpers                                                  #
    # ------------------------------------------------------------------ #

    def _start_lap(self):
        """Reset per-lap accumulators and (for trial > 0) perturb parameters."""
        if self._autotune_trial > 0:
            # Perturb from the current best solution
            self._params = _perturb(self._best_params, self._sigma_frac, self._rng)
        self.current_waypoint_index = 0
        self._lap_positions  = []
        self._lap_cmds       = []
        self._lap_start_time = time.monotonic()
        p = self._params
        self.get_logger().info(
            f'[Autotune] >>> Lap {self._autotune_trial + 1}/{NUM_AUTOTUNE_LAPS}  '
            f'Kp_dist={p["Kp_dist"]:.3f}  Kp_angle={p["Kp_angle"]:.3f}  '
            f'dist_thresh={p["dist_thresh"]:.3f}  '
            f'max_linear={p["max_linear"]:.3f}  max_angular={p["max_angular"]:.3f}')

    def _end_lap(self, timed_out: bool):
        """Score the completed lap, update the best solution, start the next."""
        self._autotune_trial += 1
        elapsed = time.monotonic() - self._lap_start_time

        if timed_out:
            score = TIMEOUT_PENALTY
        else:
            pos  = (np.array(self._lap_positions)
                    if self._lap_positions else np.empty((0, 2)))
            cmds = (np.array(self._lap_cmds)
                    if self._lap_cmds else np.empty((0, 2)))
            score = (W_CTE  * _rms_cte(pos, self._path_segments)
                   + W_SLIP * _mean_slip(cmds)
                   + W_TIME * elapsed)

        improved = score < self._best_score
        if improved:
            self._best_score  = score
            self._best_params = dict(self._params)
            self._sigma_frac  = max(self._sigma_frac * SIGMA_DECAY, SIGMA_MIN)

        tag = 'NEW BEST ★' if improved else f'best={self._best_score:.4f}'
        self.get_logger().warn(
            f'[Autotune] <<< Lap {self._autotune_trial}/{NUM_AUTOTUNE_LAPS}  '
            f'score={score:.4f}  ({tag})  t={elapsed:.1f}s'
            + ('  TIMEOUT' if timed_out else ''))

        if self._autotune_trial >= NUM_AUTOTUNE_LAPS:
            self._autotuning_done = True
            self._params          = dict(self._best_params)
            self._log_best_params()
            return

        self._start_lap()

    def _log_best_params(self):
        p   = self._best_params
        sep = '─' * 44
        self.get_logger().warn('\n'.join([
            '', sep,
            '  AUTOTUNING COMPLETE',
            f'  Best score  : {self._best_score:.6f}',
            sep,
            f'  Kp_dist     = {p["Kp_dist"]:.4f}',
            f'  Kp_angle    = {p["Kp_angle"]:.4f}',
            f'  dist_thresh = {p["dist_thresh"]:.4f}',
            f'  max_linear  = {p["max_linear"]:.4f}',
            f'  max_angular = {p["max_angular"]:.4f}',
            sep, '',
        ]))

    # ------------------------------------------------------------------ #
    #  Control loop (100 Hz)                                              #
    # ------------------------------------------------------------------ #
    def _control_loop(self):
        # --- Atomic snapshot of the latest sensor data ---
        with self._lock:
            pose = copy.deepcopy(self._pose)
            scan_xy = self._scan_cartesian.copy() if self._scan_cartesian is not None else None

        # If we haven't received data yet, do nothing
        if pose is None or scan_xy is None:
            return

        # --- Start first autotune lap once we have valid sensor data ---
        if not self._autotuning_done and self._lap_start_time is None:
            self._start_lap()

        # --- Extract useful pose quantities ---
        px = pose.pose.pose.position.x
        py = pose.pose.pose.position.y
        q = pose.pose.pose.orientation

        g_wr = Transform(p=[px,py,0], quat=[q.x, q.y, q.z, q.w])

        # scan_xy is an Nx2 numpy array of (x, y) points in the laser frame
        # that actually hit an obstacle (max-range / inf rays are excluded).

        # ============================================================== #
        # Implement your controller here.                          #
        #                                                                 #
        #  Available variables:                                           #
        #    px, py  – robot position (odom frame)                        #
        #    g_wr    – robot pose as a Transform object                    #
        #    scan_xy – Nx2 array of obstacle points (laser frame)         #
        #                                                                 #
        #  Set linear_x and angular_z to command the robot.               #
        # ============================================================== #
        linear_x = 0.0
        angular_z = 0.0

        p_desired_w = np.array([self.waypoints[self.current_waypoint_index][0],
                                 self.waypoints[self.current_waypoint_index][1],
                                 0.0, 1.0])

        p_r = g_wr.inv.matrix @ p_desired_w

        # compute the distance of the point from the robot in body-fixed frame
        distance = float(np.linalg.norm(p_r[:2]))

        # compute the angle of the point from the robot x axis in the body-fixed frame
        angle = math.atan2(float(p_r[1]), float(p_r[0]))

        # --- Load current (possibly autotuned) parameters ---
        Kp_dist     = self._params['Kp_dist']
        Kp_angle    = self._params['Kp_angle']
        dist_thresh = self._params['dist_thresh']
        max_linear  = self._params['max_linear']
        max_angular = self._params['max_angular']

        linear_x  = Kp_dist  * distance
        angular_z = Kp_angle * angle

        # --- Waypoint advancement ---
        at_last = (self.current_waypoint_index == len(self.waypoints) - 1)

        if distance < dist_thresh:
            if not at_last:
                self.current_waypoint_index += 1
            else:
                # Reached the final waypoint – lap complete
                linear_x  = 0.0
                angular_z = 0.0
                if not self._autotuning_done:
                    self._end_lap(timed_out=False)
                # When autotuning is done (or disabled) the robot simply stops here

        # --- Autotune: detect lap timeout ---
        # _end_lap resets _lap_start_time; a freshly started lap can't timeout yet
        if (not self._autotuning_done
                and self._lap_start_time is not None
                and time.monotonic() - self._lap_start_time > LAP_TIMEOUT_S):
            linear_x  = 0.0
            angular_z = 0.0
            self.get_logger().warn('[Autotune] Lap timed out – forfeiting')
            self._end_lap(timed_out=True)

        # --- Velocity saturation ---
        if abs(linear_x) > max_linear:
            linear_x = max_linear * np.sign(linear_x)

        if abs(angular_z) > max_angular:
            angular_z = max_angular * np.sign(angular_z)

        # --- Record position and commands for lap scoring ---
        if not self._autotuning_done and self._lap_start_time is not None:
            self._lap_positions.append([px, py])
            self._lap_cmds.append([linear_x, angular_z])

        # --- Publish velocity command ---
        self._publish_cmd(linear_x, angular_z)

    def _publish_cmd(self, linear_x: float, angular_z: float):
        """Publish a velocity command as a stamped twist."""
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.twist.linear.x = float(linear_x)
        cmd.twist.angular.z = float(angular_z)
        self._cmd_pub.publish(cmd)


def main(args=None):
    # Without rclpy's own SIGINT handler, Ctrl-C raises KeyboardInterrupt here and the ROS context stays valid,
    # so the stop command below can still be published.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop the robot before shutting down (cancel the control timer first so it cannot overwrite the stop)
        node._timer.cancel()
        node._publish_cmd(0.0, 0.0)
        time.sleep(0.2)  # give the middleware a moment to deliver it
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
