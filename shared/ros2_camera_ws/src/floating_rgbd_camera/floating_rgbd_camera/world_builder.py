"""
Build the Gazebo (gz sim) world used by the floating RGBD camera.

The world is generated at launch time from the launch arguments, so the
spheres, the camera intrinsics, the depth range and the camera initial pose
all end up in one SDF file.  Only plain Python is used here so that the module can be imported
(and tested) without ROS or Gazebo.

Frame conventions (identical to the Gazebo Classic version of this package):

* The camera pose is the pose of the camera *optical* frame in the world:
  Z forward along the optical axis, X right, Y down.  An identity rotation
  therefore looks along world +Z with world +X to the right of the image.
* In the SDF the camera model frame *is* the optical frame.  The camera sensor
  (which looks along its own +X axis) is mounted with a fixed rotation.
"""

from __future__ import annotations

import colorsys
import logging
import math
import random
from typing import List, Optional, Sequence, Tuple

import yaml

WORLD_NAME = 'floating_rgbd_camera_world'
MODEL_NAME = 'floating_rgbd_camera'
# Base topic of the rgbd_camera sensor in Gazebo (image, depth_image, points,
# camera_info); config/rgbd_camera_bridge.yaml maps it to the ROS topics.
SENSOR_TOPIC = '/floating_rgbd_camera/gz'
FRAME_ID = 'floating_rgbd_camera_optical_frame'

# Scene defaults of Gazebo Classic: ambient 0.4, background 0.7; a sphere
# without lights is then shown as 0.4 * its colour on a 0.7 grey background.
# Gazebo Harmonic encodes its output with the sRGB transfer function and
# treats the ambient colour and the albedo as linear light, so the values
# below are chosen to give the same pixel values:
#   * the background is the linear value that encodes to 0.7,
#   * the ambient (0.408, measured) makes an albedo of 1.0 encode to 0.4,
#   * the albedo of a colour channel c is the linear value that encodes to
#     0.4 * c (see classic_albedo).
SCENE_AMBIENT = 0.408
SCENE_BACKGROUND = ((0.7 + 0.055) / 1.055) ** 2.4

# Fixed rotation (roll=pi/2, pitch=-pi/2) from the sensor frame (X forward,
# Y left, Z up) to the optical frame (Z forward, X right, Y down).
SENSOR_POSE_RPY = (math.pi / 2.0, -math.pi / 2.0, 0.0)
_R_OPTICAL_FROM_SENSOR = (
    (0.0, -1.0, 0.0),
    (0.0, 0.0, -1.0),
    (1.0, 0.0, 0.0),
)

_LOG = logging.getLogger(__name__)


class Intrinsics:
    """Image size and horizontal field of view from an intrinsics YAML."""

    def __init__(self, width: int = 640, height: int = 480,
                 fx: Optional[float] = None, data: Optional[dict] = None):
        self.width = width
        self.height = height
        self.fx = fx
        self.data = data or {}
        self.depth = self.data.get('depth') or {}

    @property
    def h_fov(self) -> float:
        """Horizontal field of view in radians (60 degrees without fx)."""
        if self.fx and self.width > 0:
            return 2.0 * math.atan2(self.width, 2.0 * self.fx)
        return 1.047


def load_intrinsics(path: str) -> Intrinsics:
    """Read a camera intrinsics YAML; fall back to defaults if unreadable."""
    try:
        with open(path, 'r') as f:
            data = yaml.safe_load(f) or {}
    except Exception as e:  # noqa: BLE001 - any read/parse error -> defaults
        _LOG.warning('Failed to read intrinsics file %s: %s. '
                     'Falling back to defaults.', path, e)
        data = {}
    fx = None
    try:
        matrix = data.get('camera_matrix', {}).get('data', [])
        if isinstance(matrix, list) and matrix:
            fx = float(matrix[0])
    except Exception:  # noqa: BLE001
        fx = None
    return Intrinsics(int(data.get('image_width', 640)),
                      int(data.get('image_height', 480)), fx, data)


def parse_bool(value) -> bool:
    """Parse a launch-argument boolean ('True', 'true', '1', ...)."""
    if isinstance(value, str):
        return value.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(value)


def resolve_headless(value, environ) -> bool:
    """
    Decide whether to run without a GUI window.

    ``value`` is the ``headless`` launch argument: a boolean string, or
    ``auto`` to run headless when no X11/Wayland display is available.
    """
    if str(value).strip().lower() == 'auto':
        return not (environ.get('DISPLAY') or environ.get('WAYLAND_DISPLAY'))
    return parse_bool(value)


def parse_float_list(value, expected_len: int,
                     default: Sequence[float]) -> List[float]:
    """Parse a YAML list string such as '[0, 0, 1]' of a fixed length."""
    try:
        data = yaml.safe_load(value) if isinstance(value, str) else value
        if isinstance(data, (list, tuple)) and len(data) == expected_len:
            return [float(v) for v in data]
    except Exception:  # noqa: BLE001
        pass
    if value not in (None, ''):
        _LOG.warning('Expected a list of %d numbers, got %r; using %s',
                     expected_len, value, list(default))
    return [float(v) for v in default]


def parse_sphere_positions(text: str) -> List[Tuple[float, float, float]]:
    """Parse a YAML string like '[[x,y,z], ...]' into world positions."""
    if not text:
        return []
    try:
        data = yaml.safe_load(text)
    except Exception as e:  # noqa: BLE001
        _LOG.warning('Failed to parse sphere_positions: %s', e)
        return []
    out = []
    if isinstance(data, list):
        for p in data:
            if isinstance(p, (list, tuple)) and len(p) == 3:
                out.append((float(p[0]), float(p[1]), float(p[2])))
    return out


def hsv_to_rgb(h: float, s: float, v: float) -> Tuple[float, float, float]:
    """Convert HSV to RGB (all values in [0, 1])."""
    return colorsys.hsv_to_rgb(h % 1.0, s, v)


def _srgb_to_linear(x: float) -> float:
    return x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4


def classic_albedo(c: float) -> float:
    """Albedo that Harmonic shows as 0.4 * c, the shade of colour c in Classic."""
    return _srgb_to_linear(0.4 * c) / _srgb_to_linear(0.4)


def quantize_1mm(x: float) -> float:
    """Round to 1 mm."""
    return round(x * 1000.0) / 1000.0


def quantize_100mm(x: float) -> float:
    """Round to 0.1 m."""
    return round(x * 10.0) / 10.0


def axis_angle_to_quaternion(angle: float, ax: float, ay: float,
                             az: float) -> List[float]:
    """Return [x, y, z, w] for a rotation of ``angle`` about (ax, ay, az)."""
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-9:
        return [0.0, 0.0, 0.0, 1.0]
    s = math.sin(angle * 0.5) / norm
    return [ax * s, ay * s, az * s, math.cos(angle * 0.5)]


def quaternion_to_matrix(q: Sequence[float]) -> List[List[float]]:
    """Convert a unit quaternion [x, y, z, w] to a rotation matrix."""
    x, y, z, w = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def camera_pose_from_axis_angle(values: Sequence[float]):
    """Split [x, y, z, angle, ax, ay, az] into position and quaternion."""
    x, y, z, angle, ax, ay, az = values
    return (float(x), float(y), float(z)), axis_angle_to_quaternion(
        float(angle), float(ax), float(ay), float(az))


def random_grid_positions(
        n: int, distance: float, camera_values: Sequence[float],
        intrinsics: Intrinsics) -> List[Tuple[float, float, float]]:
    """
    Camera-relative grid of ``n`` spheres in front of the initial pose.

    Reproduces the layout of the Gazebo Classic version: a near-square grid
    inside the field of view, with a seeded random depth in
    [distance, distance + 2] metres, quantised to 0.1 m / 1 mm.
    """
    if n <= 0:
        return []
    origin, q_user = camera_pose_from_axis_angle(camera_values)
    # Rotation of the X-forward / Y-left / Z-up camera link in the world.
    rot = _matmul(quaternion_to_matrix(q_user), _R_OPTICAL_FROM_SENSOR)

    aspect = (intrinsics.width / intrinsics.height
              if intrinsics.height > 0 else 4.0 / 3.0)
    h_fov = intrinsics.h_fov
    v_fov = 2.0 * math.atan(math.tan(h_fov / 2.0) / aspect)

    cols = math.ceil(math.sqrt(n))
    rows = math.ceil(n / cols)
    margin = 0.6
    half_w = distance * math.tan(h_fov / 2.0) * margin
    half_h = distance * math.tan(v_fov / 2.0) * margin

    rng = random.Random(42)
    positions = []
    for i in range(rows):
        for j in range(cols):
            if len(positions) >= n:
                break
            y = -half_w + 2.0 * half_w * (j / (cols - 1)) if cols > 1 else 0.0
            z = -half_h + 2.0 * half_h * (i / (rows - 1)) if rows > 1 else 0.0
            x = quantize_100mm(distance + rng.uniform(0.0, 2.0))
            y = quantize_100mm(y)
            z = quantize_100mm(z)
            positions.append(tuple(
                quantize_1mm(rot[k][0] * x + rot[k][1] * y + rot[k][2] * z + origin[k])
                for k in range(3)))
    return positions


def sphere_sdf(index: int, position: Tuple[float, float, float],
               radius: float, rgb: Tuple[float, float, float]) -> str:
    """SDF model for one static sphere with the given RGB colour (0..1)."""
    r, g, b = (classic_albedo(c) for c in rgb)
    color = f'{r:.4f} {g:.4f} {b:.4f} 1'
    px, py, pz = position
    return f"""
    <model name="sphere_{index:02d}">
      <static>true</static>
      <pose>{px} {py} {pz} 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><sphere><radius>{radius}</radius></sphere></geometry>
          <material>
            <ambient>{color}</ambient>
            <diffuse>{color}</diffuse>
            <specular>0 0 0 1</specular>
            <emissive>0 0 0 1</emissive>
          </material>
        </visual>
        <collision name="collision">
          <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        </collision>
      </link>
    </model>"""


def spheres_sdf(positions: Sequence[Tuple[float, float, float]],
                radius: float) -> str:
    """SDF for all spheres, coloured with evenly spaced hues."""
    n = len(positions)
    models = []
    for idx, pos in enumerate(positions):
        rgb = hsv_to_rgb(idx / n, 1.0, 1.0)
        models.append(sphere_sdf(idx, pos, radius, rgb))
    return ''.join(models)


def camera_model_sdf(position: Sequence[float], quaternion: Sequence[float],
                     intrinsics: Intrinsics, update_rate: float,
                     depth_min: float, depth_max: float) -> str:
    """SDF model of the floating RGBD camera (model frame == optical frame)."""
    x, y, z = position
    qx, qy, qz, qw = quaternion
    roll, pitch, yaw = SENSOR_POSE_RPY
    return f"""
    <model name="{MODEL_NAME}">
      <static>false</static>
      <pose rotation_format="quat_xyzw">{x} {y} {z} {qx} {qy} {qz} {qw}</pose>
      <link name="link">
        <gravity>false</gravity>
        <inertial>
          <mass>0.1</mass>
          <inertia>
            <ixx>1e-4</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>1e-4</iyy><iyz>0</iyz><izz>1e-4</izz>
          </inertia>
        </inertial>
        <visual name="camera_visual">
          <geometry>
            <box><size>0.12 0.03 0.05</size></box>
          </geometry>
          <material>
            <ambient>0.2 0.2 0.2 1</ambient>
            <diffuse>0.3 0.3 0.3 1</diffuse>
          </material>
        </visual>
        <sensor name="rgbd_camera" type="rgbd_camera">
          <pose>0 0 0 {roll} {pitch} {yaw}</pose>
          <always_on>true</always_on>
          <update_rate>{update_rate}</update_rate>
          <visualize>true</visualize>
          <topic>{SENSOR_TOPIC}</topic>
          <gz_frame_id>{FRAME_ID}</gz_frame_id>
          <camera>
            <horizontal_fov>{intrinsics.h_fov}</horizontal_fov>
            <image>
              <width>{intrinsics.width}</width>
              <height>{intrinsics.height}</height>
            </image>
            <clip>
              <near>{depth_min}</near>
              <far>{depth_max}</far>
            </clip>
            <depth_camera>
              <clip>
                <near>{depth_min}</near>
                <far>{depth_max}</far>
              </clip>
            </depth_camera>
          </camera>
        </sensor>
      </link>
    </model>"""


# Gazebo Classic's stock ground_plane and sun models (the RGBD world used them).
GROUND_PLANE_SDF = """
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane><normal>0 0 1</normal><size>100 100</size></plane>
          </geometry>
        </collision>
        <visual name="visual">
          <cast_shadows>false</cast_shadows>
          <geometry>
            <plane><normal>0 0 1</normal><size>100 100</size></plane>
          </geometry>
          <material>
            <ambient>0.3 0.3 0.3 1</ambient>
            <diffuse>0.7 0.7 0.7 1</diffuse>
            <specular>0.01 0.01 0.01 1</specular>
          </material>
        </visual>
      </link>
    </model>"""

SUN_SDF = """
    <light name="sun" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>"""


def _gui_plugin(filename: str, name: str) -> str:
    """Return a GUI plugin that has no window of its own."""
    return f"""
    <plugin filename="{filename}" name="{name}">
      <gz-gui>
        <property key="resizable" type="bool">false</property>
        <property key="width" type="double">5</property>
        <property key="height" type="double">5</property>
        <property key="state" type="string">floating</property>
        <property key="showTitleBar" type="bool">false</property>
      </gz-gui>
    </plugin>"""


def gui_sdf(camera_pose: Sequence[float]) -> str:
    """
    Return the GUI layout with the 3D view placed at ``camera_pose``.

    ``camera_pose`` is (x, y, z, roll, pitch, yaw) of the GUI viewport in the
    world frame; the viewport looks along its own +X axis.
    """
    pose = ' '.join(repr(float(v)) for v in camera_pose)
    bg = f'{SCENE_BACKGROUND:.4f}'
    return f"""
  <gui fullscreen="0">
    <plugin filename="MinimalScene" name="3D View">
      <gz-gui>
        <title>3D View</title>
        <property type="bool" key="showTitleBar">false</property>
        <property type="string" key="state">docked</property>
      </gz-gui>
      <engine>ogre2</engine>
      <scene>scene</scene>
      <ambient_light>{SCENE_AMBIENT} {SCENE_AMBIENT} {SCENE_AMBIENT}</ambient_light>
      <background_color>{bg} {bg} {bg}</background_color>
      <camera_pose>{pose}</camera_pose>
    </plugin>{_gui_plugin('GzSceneManager', 'Scene Manager')}\
{_gui_plugin('InteractiveViewControl', 'Interactive view control')}\
{_gui_plugin('CameraTracking', 'Camera Tracking')}\
{_gui_plugin('MarkerManager', 'Marker manager')}\
{_gui_plugin('SelectEntities', 'Select Entities')}\
{_gui_plugin('VisualizationCapabilities', 'Visualization Capabilities')}
    <plugin filename="WorldControl" name="World control">
      <gz-gui>
        <title>World control</title>
        <property type="bool" key="showTitleBar">false</property>
        <property type="bool" key="resizable">false</property>
        <property type="double" key="height">72</property>
        <property type="double" key="width">121</property>
        <property type="double" key="z">1</property>
        <property type="string" key="state">floating</property>
        <anchors target="3D View">
          <line own="left" target="left"/>
          <line own="bottom" target="bottom"/>
        </anchors>
      </gz-gui>
      <play_pause>true</play_pause>
      <step>false</step>
      <start_paused>false</start_paused>
    </plugin>
    <plugin filename="WorldStats" name="World stats">
      <gz-gui>
        <title>World stats</title>
        <property type="bool" key="showTitleBar">false</property>
        <property type="bool" key="resizable">false</property>
        <property type="double" key="height">110</property>
        <property type="double" key="width">290</property>
        <property type="double" key="z">1</property>
        <property type="string" key="state">floating</property>
        <anchors target="3D View">
          <line own="right" target="right"/>
          <line own="bottom" target="bottom"/>
        </anchors>
      </gz-gui>
      <sim_time>true</sim_time>
      <real_time>true</real_time>
      <real_time_factor>true</real_time_factor>
      <iterations>true</iterations>
    </plugin>
    <plugin filename="EntityTree" name="Entity tree"/>
  </gui>"""


def world_sdf(models: str, gui_camera_pose: Sequence[float]) -> str:
    """Assemble the complete world SDF around the given model SDF."""
    bg = f'{SCENE_BACKGROUND:.4f}'
    return f"""<?xml version="1.0" ?>
<sdf version="1.10">
  <world name="{WORLD_NAME}">
    <physics name="default_physics" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>{SCENE_AMBIENT} {SCENE_AMBIENT} {SCENE_AMBIENT} 1</ambient>
      <background>{bg} {bg} {bg} 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
      <origin_visual>false</origin_visual>
    </scene>{gui_sdf(gui_camera_pose)}
    {models}
  </world>
</sdf>
"""


def build_world(
        num_spheres: int = 12,
        sphere_radius: float = 0.05,
        sphere_distance: float = 3.0,
        random_spheres: bool = False,
        sphere_positions: str = '',
        camera_update_rate: float = 30.0,
        intrinsics_file: str = '',
        camera_initial_pose: str = '[0, 0, 0, 0, 0, 0, 1]',
        depth_min_range: float = 0.1,
        depth_max_range: float = 10.0,
        gui_camera_pose: Sequence[float] = (0.0, 0.0, -7.0, 0.0,
                                            -1.5707963268, 1.5707963268),
) -> str:
    """Return the world SDF for the given launch arguments."""
    intrinsics = load_intrinsics(intrinsics_file)
    depth_min, depth_max = depth_min_range, depth_max_range
    # The YAML only overrides arguments that were left at their defaults.
    if depth_min == 0.1 and 'min_range' in intrinsics.depth:
        depth_min = float(intrinsics.depth['min_range'])
    if depth_max == 10.0 and 'max_range' in intrinsics.depth:
        depth_max = float(intrinsics.depth['max_range'])

    pose_values = parse_float_list(camera_initial_pose, 7,
                                   [0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0])
    position, quaternion = camera_pose_from_axis_angle(pose_values)

    if random_spheres:
        spheres = random_grid_positions(num_spheres, sphere_distance,
                                        pose_values, intrinsics)
    else:
        spheres = [(quantize_1mm(x), quantize_1mm(y), quantize_1mm(z))
                   for x, y, z in parse_sphere_positions(sphere_positions)]
        if not spheres:
            _LOG.warning('random_spheres=False but no sphere_positions '
                         'provided. No spheres spawned.')
    models = (GROUND_PLANE_SDF + SUN_SDF
              + camera_model_sdf(position, quaternion, intrinsics,
                                 camera_update_rate, depth_min, depth_max)
              + spheres_sdf(spheres, sphere_radius))
    return world_sdf(models, gui_camera_pose)
