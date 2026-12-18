from __future__ import annotations

import os
import sys
import time
import math
import threading
import argparse
import numpy as np
# cv2 can pull in system GDAL/libspatialite and fail to import on some systems.
# Make it optional at import time to avoid breaking the whole module.
try:
    import cv2  # optional; only required if vision utilities below are used
except Exception:
    cv2 = None
from scipy.spatial.transform import Rotation as R
import scipy.optimize as opt

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
# Avoid importing cv_bridge at module import time, since it pulls cv2.
# We'll implement a numpy-based conversion in _image_cb instead.
from transform3d import Transform  # pip: transform3d==0.0.4 (pulls numpy, scipy, werkzeug)


# ------------------------------
# Shared utilities
# ------------------------------

def display_available() -> bool:
    """True if an OpenCV window can be shown here.

    macOS and Windows have a window server; on Linux a window needs DISPLAY (X11) or
    WAYLAND_DISPLAY.
    """
    if sys.platform in ('darwin', 'win32'):
        return True
    return bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Quaternion [x, y, z, w] for R = Rz(yaw) @ Ry(pitch) @ Rx(roll) (fixed axes).

    Same values as tf_transformations.quaternion_from_euler(roll, pitch, yaw) (axes 'sxyz').
    """
    return R.from_euler('xyz', [roll, pitch, yaw]).as_quat()


def pose_to_transform(pose: Pose) -> Transform:
    """geometry_msgs/Pose -> transform3d.Transform.

    transform3d passes quat= to scipy Rotation.from_quat, which is scalar-last [x, y, z, w],
    the same order as geometry_msgs/Quaternion.
    """
    p = [pose.position.x, pose.position.y, pose.position.z]
    q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    return Transform(p=p, quat=q)


# encoding -> (channels in the buffer, index map to BGR order)
_IMAGE_LAYOUT = {
    'bgr8': (3, [0, 1, 2]),
    'bgra8': (4, [0, 1, 2]),
    'rgb8': (3, [2, 1, 0]),
    'rgba8': (4, [2, 1, 0]),
    'mono8': (1, [0, 0, 0]),
}


def image_msg_to_bgr(msg: Image) -> np.ndarray:
    """sensor_msgs/Image -> (H, W, 3) uint8 BGR array, owned by the caller (writable, contiguous).

    Supports bgr8, rgb8, bgra8, rgba8 and mono8. Rows may be padded (step > width * channels).
    Raises ValueError for any other encoding or a truncated buffer.
    """
    try:
        channels, order = _IMAGE_LAYOUT[msg.encoding]
    except KeyError:
        raise ValueError(f"unsupported image encoding '{msg.encoding}'; expected one of {sorted(_IMAGE_LAYOUT)}") from None
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    if step < w * channels:
        raise ValueError(f'row step {step} is smaller than width*channels {w * channels}')
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if buf.size < h * step:
        raise ValueError(f'Image buffer too small: got {buf.size}, expected at least {h * step}')
    # Drop row padding, split into pixels, then select channels in BGR order.
    # np.take returns a fresh C-contiguous array; non-leading fancy indexing would return a transposed view.
    px = buf[:h * step].reshape((h, step))[:, :w * channels].reshape((h, w, channels))
    return np.take(px, order, axis=2)


def Lmat(X: np.ndarray) -> np.ndarray:
    """Point-feature interaction matrix, (2N, 6), for N points in the camera frame.

    Port of the MATLAB Lmat() from the F25 template (MATLAB retired), with 0-based indexing.
    X is (3, N): columns [X, Y, Z] with Z > 0. Point i has normalized image coordinates
    x = X/Z, y = Y/Z; its rows are 2i (x) and 2i+1 (y). For a camera twist
    v = [vx, vy, vz, wx, wy, wz] in the camera frame, the feature rates are L @ v.
    """
    X = np.asarray(X, dtype=float)
    x, y, Z = X[0] / X[2], X[1] / X[2], X[2]
    n = X.shape[1]
    L = np.zeros((2 * n, 6))
    L[0::2] = np.column_stack([-1 / Z, np.zeros(n), x / Z, x * y, -(1 + x**2), y])
    L[1::2] = np.column_stack([np.zeros(n), -1 / Z, y / Z, 1 + y**2, -x * y, -x])
    return L


# ------------------------------
# ROS2 Node: subscribe image, publish pose
# ------------------------------
class FloatingCamClient(Node):
    def __init__(self, image_topic='/floating_camera/floating_camera/image_raw', pose_topic='/floating_camera/set_pose'):
        super().__init__('hw4_solutions_client')
        self._last_image = None
        self._last_pose = None
        self._last_stamp = None
        self._lock = threading.Lock()
        self.pose_pub = self.create_publisher(Pose, pose_topic, 1)
        self.image_sub = self.create_subscription(Image, image_topic, self._image_cb, 1)
        self.pose_sub = self.create_subscription(PoseStamped, '/floating_camera/pose', self._pose_cb, 1)  # dummy to ensure pub-sub connection
        self.cmd_vel_pub = self.create_publisher(Twist, '/floating_camera/cmd_vel', 1)  # dummy to ensure pub-sub connection

        # Background executor
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spinning = False

    def start(self):
        if not self._spinning:
            self._spinning = True
            self._thread.start()
            self.get_logger().info('Executor thread started')

    def stop(self):
        if self._spinning:
            self._executor.shutdown()
            self._spinning = False
            try:
                self._thread.join(timeout=1.0)
            except Exception:
                pass
            self.get_logger().info('Executor thread stopped')

    def _pose_cb(self, msg: PoseStamped):
        self._last_pose = msg.pose

    def get_pose(self) -> Transform | None:

        if self._last_pose is None:
            return None
        return pose_to_transform(self._last_pose)


    def set_camera_velocity(self, linear=(0.0, 0.0, 0.0), angular=(0.0, 0.0, 0.0)):
        """Set camera velocity; robustly cast inputs to native Python floats.
        Accepts tuples/lists/numpy arrays/py objects containing 3 elements each.
        """
        vel_msg = Twist()
        try:
            lx = float(linear[0]); ly = float(linear[1]); lz = float(linear[2])
            ax = float(angular[0]); ay = float(angular[1]); az = float(angular[2])
        except Exception as e:
            raise TypeError(f"Invalid velocity inputs: {e}")
        vel_msg.linear.x = lx
        vel_msg.linear.y = ly
        vel_msg.linear.z = lz
        vel_msg.angular.x = ax
        vel_msg.angular.y = ay
        vel_msg.angular.z = az
        self.cmd_vel_pub.publish(vel_msg)

    def _image_cb(self, msg: Image):
        """Store the latest frame as a BGR uint8 array (any encoding image_msg_to_bgr accepts)."""
        try:
            img = image_msg_to_bgr(msg)
            with self._lock:
                self._last_image = img
                self._last_stamp = getattr(msg.header, 'stamp', None)
        except Exception as e:
            self.get_logger().error(f'Image conversion failed: {e}')
    
    def try_get_image(self):
        """Return the most recent image as numpy array or None without blocking."""
        with self._lock:
            if self._last_image is None:
                return None
            return self._last_image.copy()

    def publish_pose_rpy(self, position=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position
        qx, qy, qz, qw = quaternion_from_rpy(*rpy)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        self.pose_pub.publish(pose)

    def publish_pose_quat(self, position=(0.0,0.0,0.0), quat_xyzw=(0.0,0.0,0.0,1.0)):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position
        qx, qy, qz, qw = quat_xyzw
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        self.pose_pub.publish(pose)

    def publish_wait_pose_rpy(self, position=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position
        qx, qy, qz, qw = quaternion_from_rpy(*rpy)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        self.pose_pub.publish(pose)
    
        while self._last_pose is None or position_error(self._last_pose, pose) > 1e-3:
            time.sleep(0.01)

    def publish_wait_pose_quat(self, position=(0.0,0.0,0.0), quat_xyzw=(0.0,0.0,0.0,1.0)):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position
        qx, qy, qz, qw = quat_xyzw
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        self.pose_pub.publish(pose)

        while self._last_pose is None or position_error(self._last_pose, pose) > 1e-3:
            time.sleep(0.01)

    def wait_for_image(self, timeout=5.0):
        """Return the first image published after this call starts (not a frame already seen)."""
        with self._lock:
            seen = self._last_stamp
        start = time.time()
        while time.time() - start < timeout:
            with self._lock:
                if self._last_image is not None and self._last_stamp != seen:
                    return self._last_image.copy()
            time.sleep(0.05)
        raise TimeoutError('No fresh image within timeout')


def position_error(pose1, pose2):
    p1 = np.array([pose1.position.x, pose1.position.y, pose1.position.z])
    p2 = np.array([pose2.position.x, pose2.position.y, pose2.position.z])
    error_vec = p2 - p1
    distance = np.linalg.norm(error_vec)
    return distance


# ------------------------------
# Image utilities: sphere detection
# ------------------------------

def object_mask(gray_blur: np.ndarray) -> np.ndarray:
    """Binary 0/255 mask of the objects in a blurred grayscale image.

    One Otsu threshold t splits pixels into bright (> t) and dark (<= t). Objects are the minority,
    so the polarity covering the smaller fraction of pixels is returned as foreground.
    """
    t, _ = cv2.threshold(gray_blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    _, bright = cv2.threshold(gray_blur, t, 255, cv2.THRESH_BINARY)
    _, dark = cv2.threshold(gray_blur, t, 255, cv2.THRESH_BINARY_INV)
    return bright if cv2.countNonZero(bright) <= cv2.countNonZero(dark) else dark

def cc_centers(mask: np.ndarray, min_area_px: int = 12, min_area_frac: float = 2e-5,
               aspect_min: float = 0.3, aspect_max: float = 2.5) -> list[tuple[float, float]]:
    """Centroids (x, y) of mask components that pass morphology, area and aspect filters.

    3x3 open then close, then 8-connected components. A component is kept if its area is in
    [max(min_area_px, min_area_frac * W * H), 0.25 * W * H] and width/height is in [aspect_min, aspect_max].
    """
    H, W = mask.shape[:2]
    k = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=1)
    num, _, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    min_area = max(min_area_px, int(min_area_frac * W * H))
    max_area = int(0.25 * W * H)
    centers = []
    for i in range(1, num):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < min_area or area > max_area:
            continue
        ww = stats[i, cv2.CC_STAT_WIDTH]
        hh = stats[i, cv2.CC_STAT_HEIGHT]
        if hh == 0:
            continue
        asp = ww/float(hh)
        if asp < aspect_min or asp > aspect_max:
            continue
        cx, cy = cents[i]
        centers.append((float(cx), float(cy)))
    return centers

def find_sphere_centers(img_bgr: np.ndarray, merge_tol_px: float = 10.0) -> np.ndarray:
    if cv2 is None:
        raise ImportError('cv2 not available; find_sphere_centers requires OpenCV.')
    """Detect sphere-like blobs robustly and return centers as Nx2 array (x,y).
    Combines the minority-polarity Otsu mask (object_mask), connected components (cc_centers), and
    SimpleBlobDetector (dark blobs). Blob centers within merge_tol_px of a component center are dropped.
    """
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    gray_blur = cv2.GaussianBlur(gray, (5,5), 0)

    comps = cc_centers(object_mask(gray_blur))

    # Blob detector
    sbd = cv2.SimpleBlobDetector_Params()
    sbd.filterByArea = True
    sbd.minArea = 12.0
    sbd.maxArea = 1e6
    sbd.filterByCircularity = True
    sbd.minCircularity = 0.6
    sbd.filterByInertia = True
    sbd.minInertiaRatio = 0.2
    sbd.filterByConvexity = False
    sbd.minThreshold = 10
    sbd.maxThreshold = 220
    sbd.thresholdStep = 10
    try:
        detector = cv2.SimpleBlobDetector_create(sbd)
    except AttributeError:
        detector = cv2.SimpleBlobDetector(sbd)
    kps = detector.detect(gray_blur)
    blobs = [(kp.pt[0], kp.pt[1]) for kp in kps]

    # Merge near duplicates
    merged = list(comps)
    def near(p,q,tol=merge_tol_px):
        return (p[0]-q[0])**2 + (p[1]-q[1])**2 <= tol*tol
    for b in blobs:
        if not any(near(b, c) for c in merged):
            merged.append(b)

    if len(merged) == 0:
        return np.zeros((0,2), dtype=float)
    # deterministic ordering (by y then x)
    merged = sorted(merged, key=lambda t: (t[1], t[0]))
    return np.array(merged, dtype=float)


# ------------------------------
# Linear algebra utilities for HW4
# ------------------------------

# Convert to homogeneous pixels and normalized rays
def to_homog_xy(centers: np.ndarray) -> np.ndarray:
    if centers.shape[0] == 0:
        return np.zeros((3,0))
    return np.vstack([centers[:,0], centers[:,1], np.ones((centers.shape[0],))])

def K_intrinsic(f: float, sx: float, sy: float, st: float, ox: float, oy: float) -> np.ndarray:
    Ks = np.array([[sx, st, ox],[0.0, sy, oy],[0.0, 0.0, 1.0]])
    Kf = np.array([[f, 0.0, 0.0],[0.0, f, 0.0],[0.0, 0.0, 1.0]])
    return Ks @ Kf

def skew3(x: np.ndarray) -> np.ndarray:
    x = np.asarray(x)
    if x.shape == (3,3):
        # unskew
        return np.array([x[2,1], x[0,2], x[1,0]])
    x = x.reshape(3,)
    return np.array([[0.0, -x[2], x[1]],[x[2], 0.0, -x[0]],[-x[1], x[0], 0.0]])

def essential_from_RT(Rmat: np.ndarray, Tvec: np.ndarray) -> np.ndarray:
    """E = [T]x R for X1 = R X2 + T, so x1^T E x2 = 0 (the convention motion_from_E and triangulate_points use).
    For the x2^T E x1 = 0 convention of essential_algebraic and correspondence, pass E.T.
    """
    return skew3(Tvec) @ Rmat

def correspondence(E: np.ndarray, x1: np.ndarray, x2: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Greedy matching by epipolar distance. x1,x2 are (3,N) in normalized coords.
    Returns (x1Matched, x2Matched) both (3,N2) where N2 = N of x2.
    Epipolar convention: E must satisfy x2^T E x1 = 0 (the essential_algebraic convention).
    For E from essential_from_RT or for motion_from_E (x1^T E x2 = 0), pass E.T.
    """
    if x1.size == 0 or x2.size == 0:
        return x1.copy(), x2.copy()
    x1_pool = x1.copy()
    N2 = x2.shape[1]
    x1m = np.zeros((3, N2))
    x2m = x2.copy()
    for i in range(N2):
        x2p = x2[:, i]
        ell = (x2p.T @ E)  # (3,)
        denom = max(1e-9, np.linalg.norm(ell[:2]))
        d = np.abs(ell @ x1_pool) / denom
        idx = int(np.argmin(d))
        x1m[:, i] = x1_pool[:, idx]
        x1_pool = np.delete(x1_pool, idx, axis=1)
        if x1_pool.shape[1] == 0 and i < N2-1:
            # no more x1 to match; truncate x2 accordingly
            x2m = x2m[:, :i+1]
            x1m = x1m[:, :i+1]
            break
    return x1m, x2m


def findMatchedPointsByColor(imgG, img):
    if cv2 is None:
        raise ImportError('cv2 not available; findMatchedPointsByColor requires OpenCV.')

    #Convert both images to BW
    grayG = cv2.cvtColor(imgG,cv2.COLOR_BGR2GRAY).astype(np.uint8) 
    gray = cv2.cvtColor(img,cv2.COLOR_BGR2GRAY).astype(np.uint8) 
    _, grayG = cv2.threshold(grayG, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    _, gray = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)

    # Use the connectedComponents function to get the centroids of all the points
    retG, labelsG, statsG, centroidsG = cv2.connectedComponentsWithStats(grayG,connectivity=8)
    ret, labels, stats, centroids = cv2.connectedComponentsWithStats(gray,connectivity=8)

    pntsG = centroidsG[1:]
    pnts = centroids[1:]

    # Use the hue at the centroids to find out which ones match
    matchIdx = np.zeros((pnts.shape[0],1))
    colorsG = imgG[pntsG[:,1].astype(int),pntsG[:,0].astype(int)].T
    colors = img[pnts[:,1].astype(int),pnts[:,0].astype(int)].T

    xGMatched = pntsG.copy()
    xTmp = pnts.copy()
    xMatched = 0*pnts.copy()
    for I in range(colors.shape[1]):
        # Compute the distance between the current color and all the colors in the goal image
        colorDist = np.linalg.norm(np.subtract(colorsG,colors[:,I].reshape((3,1))),axis=0)
        idx = np.argmin(colorDist)
        xMatched[idx,:] = pnts[I,:]


    # for I in range(len(pnts)):
    #     centroid = pnts[I]
    #     color = img[int(centroid[1]),int(centroid[0]),:]
    #     print(f'Centroid: ({centroid[0],centroid[1]})  Color: {color}')
    return xGMatched, xMatched     


# Algebraic E from matched points
def essential_algebraic(x1Matched: np.ndarray, x2Matched: np.ndarray) -> np.ndarray:
    """Essential matrix from M >= 8 matched normalized points (x1Matched, x2Matched are (3,M)).
    Convention: x2^T E x1 = 0 (the convention correspondence uses). motion_from_E expects
    x1^T E x2 = 0, so pass E.T to motion_from_E.
    """
    M = x1Matched.shape[1]
    A = np.zeros((M, 9))
    for i in range(M):
        a = np.kron(x1Matched[:, i].T, x2Matched[:, i].T)
        A[i, :] = a
    Ua, Da, Va = np.linalg.svd(A)
    Ea = np.reshape(Va[-1, :], (3,3), order='F')
    Ue, De, Ve = np.linalg.svd(Ea)
    De = np.diag((1.0, 1.0, 0.0))
    E = Ue @ De @ Ve
    return E

# Optimize E to minimize Sampson-like error sum (simple algebraic residual squared)

def E_cost(Eflat: np.ndarray, x1Matched: np.ndarray, x2Matched: np.ndarray) -> float:
    Emat = np.reshape(Eflat, (3,3), order='F')
    cost = 0.0
    for i in range(x1Matched.shape[1]):
        r = float(x2Matched[:, i].T @ Emat @ x1Matched[:, i])
        cost += r*r
    return cost

def essential_minimization(x1Matched: np.ndarray, x2Matched: np.ndarray) -> np.ndarray:
    E0 = essential_from_RT(np.eye(3), np.array([1.0, 0.0, 0.0]))
    print(E0)
    E0f = E0[:]
    print(E0f.flatten())
    result = opt.minimize(E_cost, E0f.flatten(), args=(x1Matched, x2Matched), method='Powell', options={'xtol':1e-4,'ftol':1e-6,'maxiter':1e4})
    Em = np.reshape(result.x, (3,3), order='F')
    Ue, De, Ve = np.linalg.svd(Em)
    De = np.diag((1.0, 1.0, 0.0))
    E = Ue @ De @ Ve
    return E

# Triangulation by reprojection-error minimization in normalized coordinates

def triangulation_cost(Xflat: np.ndarray, x1m: np.ndarray, x2m: np.ndarray, R12: np.ndarray, T12: np.ndarray) -> float:
    N = x1m.shape[1]
    X1 = np.reshape(Xflat, (3, N), order='F')  # points in cam1 frame (homog scale arbitrary)
    # Project in cam1: normalized
    xp1 = X1 / X1[-1, :]
    # Transform to cam2: X2 = R21 @ (X1 - T12)
    R21 = R12.T
    T21 = -R12.T @ T12
    X2 = R21 @ (X1 - T12.reshape(3,1))
    xp2 = X2 / X2[-1, :]
    # Sum of squared residuals
    cost = 0.0
    for i in range(N):
        cost += np.sum((x1m[:, i] - xp1[:, i])**2) + np.sum((x2m[:, i] - xp2[:, i])**2)
    return float(cost)

def _reprojection_residuals(Xflat: np.ndarray, x1m: np.ndarray, x2m: np.ndarray, R12: np.ndarray, T12: np.ndarray) -> np.ndarray:
    """Normalized-plane reprojection residuals; the sum of squares equals triangulation_cost."""
    N = x1m.shape[1]
    X1 = np.reshape(Xflat, (3, N), order='F')
    xp1 = X1[:2] / X1[2]
    X2 = R12.T @ (X1 - T12.reshape(3, 1))
    xp2 = X2[:2] / X2[2]
    return np.concatenate([(x1m[:2] - xp1).ravel(), (x2m[:2] - xp2).ravel()])

def triangulate_points(x1m: np.ndarray, x2m: np.ndarray, R12: np.ndarray, T12: np.ndarray, X0: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Points in camera-1 frame X1 (3xN) and camera-2 frame X2 (3xN), for X1 = R12 @ X2 + T12.
    Minimizes the same squared normalized reprojection error as triangulation_cost (scipy least_squares
    on _reprojection_residuals, whose sum of squares equals triangulation_cost). X0 defaults to unit-depth
    camera-1 rays.
    """
    N = x1m.shape[1]
    if X0 is None:
        # initialize along the first camera rays with unit depth
        X0 = []
        for i in range(N):
            d = x1m[:, i].copy()
            if abs(d[-1]) < 1e-9:
                d[-1] = 1.0
            X0.extend((d / d[-1]).tolist())
        X0 = np.array(X0)
    lo = np.tile([-10.0, -10.0, 0.0], N)
    hi = np.tile([10.0, 10.0, 50.0], N)
    res = opt.least_squares(_reprojection_residuals, X0, bounds=(lo, hi), args=(x1m, x2m, R12, T12), method='trf', xtol=1e-12, ftol=1e-12, gtol=1e-12)
    X1 = np.reshape(res.x, (3, N), order='F')
    R21 = R12.T
    T21 = -R12.T @ T12
    X2 = R21 @ (X1 - T12.reshape(3,1))
    return X1, X2


def triangulate_points_algebraic(x1m: np.ndarray, x2m: np.ndarray, R12: np.ndarray, T12: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Linear DLT triangulation per point, in the module convention X1 = R12 X2 + T12 (X1 in camera-1 frame).
    x1m, x2m are normalized image coordinates (3xN) with last row 1.
    P1 = [I | 0] and P2 = [R12^T | -R12^T T12] project X1 into both cameras (X2 = R12^T (X1 - T12)).
    Returns X1 (3xN) from the DLT and X2 = R12^T (X1 - T12) (3xN), the same convention as triangulate_points.
    """
    N = x1m.shape[1]
    X1 = np.zeros((3, N))
    # Projection matrices in normalized coordinates
    P1 = np.hstack([np.eye(3), np.zeros((3,1))])          # [I | 0]
    R21 = R12.T
    P2 = np.hstack([R21, (-R21 @ T12).reshape(3,1)])      # [R12^T | -R12^T T12]
    for i in range(N):
        u1, v1, w1 = x1m[:, i]
        u2, v2, w2 = x2m[:, i]
        # Build 4x4 system
        A = np.zeros((4,4))
        A[0,:] = u1*P1[2,:] - P1[0,:]
        A[1,:] = v1*P1[2,:] - P1[1,:]
        A[2,:] = u2*P2[2,:] - P2[0,:]
        A[3,:] = v2*P2[2,:] - P2[1,:]
        _, _, Vt = np.linalg.svd(A)
        Xh = Vt[-1,:]
        X1[:, i] = Xh[:3] / Xh[3]
    X2 = R21 @ (X1 - T12.reshape(3,1))
    return X1, X2

# Recover motion (up to scale) from E by SVD disambiguation (cheirality test)

def motion_from_E(E: np.ndarray, x1m: np.ndarray, x2m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Recover motion (R12, T12 direction) from an Essential matrix using the four canonical
    decompositions from the SVD E = U Σ V^T:

      R1 = U W  V^T,  T = ±u3
      R2 = U W^T V^T,  T = ±u3

    where W = [[0,-1,0],[1,0,0],[0,0,1]] and u3 is the third column of U.
    The valid solution is selected by cheirality: the candidate with the most points in front of
    both cameras (X1_z > 0 and X2_z > 0) wins. Ties go to the first candidate in the order listed above.

    Convention: E must satisfy x1^T E x2 = 0, i.e. E = essential_from_RT(R12, T12) for X1 = R12 X2 + T12.
    x1m, x2m are (3,N) normalized points in camera 1 and camera 2. Returns R12 and the unit T12 direction
    in the triangulate_points convention. For E from essential_algebraic (x2^T E x1 = 0), pass E.T.
    """
    U, S, Vt = np.linalg.svd(E)
    # The sign of each singular-vector pair is arbitrary (LAPACK builds differ). Normalize U and Vt to
    # proper rotations; for an essential matrix S = diag(s, s, 0), so flipping the last column of U or
    # the last row of Vt leaves E unchanged.
    if np.linalg.det(U) < 0:
        U[:, -1] *= -1
    if np.linalg.det(Vt) < 0:
        Vt[-1, :] *= -1
    W = np.array([[0, -1, 0],[1, 0, 0],[0, 0, 1]])
    R1 = U @ W @ Vt
    R2 = U @ W.T @ Vt
    # Translation direction (up to scale)
    u3 = U[:, 2]
    candidates = [
        (R1,  u3),
        (R1, -u3),
        (R2,  u3),
        (R2, -u3),
    ]

    # Unconstrained DLT, so depths are not clipped. A wrong translation sign puts every point behind
    # both cameras, so it scores 0 and cannot tie with the correct candidate.
    best, best_count = None, -1
    for Rc, tc in candidates:
        X1, X2 = triangulate_points_algebraic(x1m, x2m, Rc, tc)
        count = int(np.count_nonzero((X1[2] > 0) & (X2[2] > 0)))
        if count > best_count:
            best, best_count = (Rc, tc), count
    return best
