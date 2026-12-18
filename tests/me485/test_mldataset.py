"""map_interpret/gazebo_explore_mldataset: RGB-D waffle model generator and the pose-labelled dataset collection."""

import csv
import json
import re
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from me485_support import ME485, scaled

DATASET = ME485 / 'map_interpret' / 'gazebo_explore_mldataset'


@pytest.mark.ros
def test_generated_waffle_model_is_a_valid_gz_sdf_with_rgbd_camera_and_pose_publisher(stack, tmp_path):
    out = tmp_path / 'model'
    rc, log = stack.run(['python3', DATASET / 'scripts' / 'make_rgbd_waffle_model.py', '--output-dir', out], timeout=60)
    assert rc == 0, log

    root = ET.parse(out / 'model.sdf').getroot()
    sensors = {s.get('name'): s.get('type') for s in root.iter('sensor')}
    assert sensors['intel_realsense_r200'] == 'rgbd_camera'
    assert 'camera' not in sensors.values()                    # the 1080p camera is gone
    assert sensors['hls_lfcd_lds'] == 'gpu_lidar'              # ...but the lidar is kept
    plugins = {p.get('name') for p in root.iter('plugin')}
    assert 'gz::sim::systems::PosePublisher' in plugins
    assert 'gz::sim::systems::DiffDrive' in plugins
    assert not re.search(r'gazebo_ros|libgazebo', (out / 'model.sdf').read_text())

    rc, log = stack.run(['gz', 'sdf', '-k', out / 'model.sdf'], timeout=60)
    assert rc == 0 and 'Valid' in log, log
    assert '<name>turtlebot3_waffle_rgbd</name>' in (out / 'model.config').read_text()


@pytest.mark.ros
def test_list_worlds_lists_the_installed_turtlebot3_worlds(stack):
    rc, out = stack.run(['bash', DATASET / 'bash' / 'list_worlds.sh'], timeout=60)
    assert rc == 0, out
    assert 'turtlebot3_house.world' in out and 'empty_world.world' in out


@pytest.mark.sim
@pytest.mark.slow
@pytest.mark.timeout(2400)
def test_wall_following_collection_saves_rgbd_frames_with_exact_poses(stack, tmp_path):
    import cv2

    out_dir = tmp_path / 'datasets'
    rc, log = stack.run(
        ['bash', DATASET / 'bash' / 'run_collection.sh', '--world', 'turtlebot3_house', '--duration', '1500',
         '--max-samples', '2', '--output-dir', out_dir, '--topic-timeout', '300'],
        timeout=2000)
    assert rc == 0, log[-3000:]

    run_dirs = list(out_dir.glob('*_turtlebot3_house_waffle'))
    assert len(run_dirs) == 1, log[-2000:]
    run = run_dirs[0]

    rows = list(csv.DictReader((run / 'metadata.csv').open()))
    assert len(rows) == 2
    for row in rows:
        rgb = cv2.imread(str(run / row['rgb_path']), cv2.IMREAD_UNCHANGED)
        assert rgb.shape == (480, 640, 3) and rgb.std() > 3
        depth = np.load(run / row['depth_raw_path'])
        assert depth.shape == (480, 640) and depth.dtype == np.float32
        finite = depth[np.isfinite(depth)]
        assert finite.size > 0.5 * depth.size and 0.1 <= finite.min() and finite.max() <= 20.0
        depth_mm = cv2.imread(str(run / row['depth_mm_path']), cv2.IMREAD_UNCHANGED)
        assert depth_mm.dtype == np.uint16 and depth_mm.shape == (480, 640)
        assert row['model_name'] == 'waffle'
        # The exact pose comes from the simulator (same clock as the images), not from odometry.
        assert abs(float(row['pose_stamp_sec']) - float(row['rgb_stamp_sec'])) < 5.0
        assert abs(float(row['x']) + 2.0) < 1.5 and abs(float(row['y']) + 0.5) < 1.5   # started at (-2.0, -0.5)
        assert abs(float(row['z']) - 0.01) < 0.05
    first, second = rows
    assert (float(first['x']), float(first['y'])) != (float(second['x']), float(second['y'])) or \
        first['yaw'] != second['yaw']

    manifest = json.loads((run / 'manifest.json').read_text())
    assert manifest['topics']['ground_truth'] == '/ground_truth/pose'
    info = json.loads((run / 'camera_info.json').read_text())
    assert info['rgb']['width'] == 640 and info['depth']['height'] == 480
