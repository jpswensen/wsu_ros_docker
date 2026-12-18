# Tests: how to run and how to write them

## Run

```bash
tests/run_in_docker.sh                                   # native arch, everything
tests/run_in_docker.sh -- -m "not slow" -k camera        # pytest args after `--`
tests/run_in_docker.sh --platform linux/arm64 -- tests/platform
tests/run_in_docker.sh --network none -- -m sim          # prove offline operation
tests/run_in_docker.sh --shell                           # interactive shell, same mounts
```

`run_in_docker.sh` starts a fresh `docker run --rm` of `wsu-ros:jazzy-<arch>` (or
`--image TAG`) as user **me485**, bypassing the linuxserver `/init` desktop, and runs
`tests/run_all.sh` with `shared/` -> `/home/me485/shared` (rw), `tests/` and
`pytest.ini` read-only next to it. Results (`junit.xml`, `xvfb.log`) land in the
directory printed at the start (`--results DIR` to choose).

Inside an already running container (desktop terminal or ssh): `~/tests/run_all.sh [pytest args]`
(needs `tests/` mounted there).

`run_all.sh`: sources ROS, starts Xvfb, `colcon build`s `shared/ros2_camera_ws`
into `/tmp/wsu_colcon/{build,install,log}` (never into `shared/`), sources that
install, then `python3 -m pytest tests/ -v --junitxml=...` (it adds `tests/` only if you
did not pass a path). `WSU_SKIP_BUILD=1` skips the colcon step.

## Markers (pytest.ini)

| marker | meaning |
|---|---|
| `unit` | pure Python, no ROS graph, no simulator |
| `ros`  | needs the ROS 2 environment/graph, no simulator |
| `sim`  | needs `gz sim` (headless, software rendering) |
| `slow` | > 60 s (SLAM, Nav2, ...); skip with `-m "not slow"` |
| `own_domain` | test sets ROS_DOMAIN_ID / GZ_PARTITION itself |

Default timeout 120 s per test (pytest-timeout); use `@pytest.mark.timeout(N)` for
longer ones. All timeouts are multiplied by `$WSU_TIMEOUT_SCALE` (the runner sets 4
when the image architecture differs from the host, i.e. QEMU).

## Isolation and headless rendering (what your tests can rely on)

* `tests/conftest.py` gives **every test** its own `ROS_DOMAIN_ID` (1..100, from the test id),
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, its own `GZ_PARTITION` and `GZ_IP=127.0.0.1`.
  Subprocesses inherit them. For rclpy use `rclpy.init(context=ctx, domain_id=ros_domain_id)`
  (fixture `ros_domain_id`), not the global default context. `tests/platform/conftest.py`
  shows `rclpy_context` and `procs` (process groups that are always killed) fixtures to copy.
* **Display / rendering**: `run_all.sh` starts `Xvfb` (GLX + RENDER, 1280x1024x24) and exports
  `DISPLAY`, `LIBGL_ALWAYS_SOFTWARE=1`, `GALLIUM_DRIVER=llvmpipe`, `QT_QPA_PLATFORM=xcb`,
  `QT_X11_NO_MITSHM=1`, `XDG_RUNTIME_DIR`. Mesa's llvmpipe is the CPU OpenGL implementation, so
  `gz sim -s -r world.sdf` with `gz-sim-sensors-system` + `<render_engine>ogre2</render_engine>`
  renders `camera`, `depth_camera` and `gpu_lidar` sensors without a GPU.
  Reference: `tests/platform/test_platform_gz_headless.py`.
  Do not use `--headless-rendering` (EGL) unless you test it yourself.
* Bridge sensor data with `ros2 run ros_gz_bridge parameter_bridge /topic@sensor_msgs/msg/Image[gz.msgs.Image`.
* The Gazebo Fuel cache (`~/.gz/fuel`) is pre-warmed at image build time with **Ground Plane (5), Sun (3),
  Construction Cone (3) and Fire Hydrant (3)** (`docker/prewarm-fuel.sh`), so those worlds start offline.
  Any other Fuel model your world `<include>`s needs network (or add it to `docker/prewarm-fuel.sh`).
  `tests/platform/test_platform_fuel_offline.py` shows how to prove offline use: point
  `http(s)_proxy` at a dead port in the subprocess environment so every download attempt fails.
* Software-rendered sensors are slow: keep images small (<= 320x240), low update rates, use the
  server only (`gz sim -s`), and give sim tests `@pytest.mark.timeout(300)`.
* The stock TurtleBot3 (waffle) camera is **on demand** in this image: `spawn_turtlebot3.launch.py` bridges
  `/camera/image_raw` and `/camera/camera_info` with `lazy: true` (docker/patch-tb3-sim.sh), so gz sim renders it
  only while a ROS node subscribes. A test that needs images must subscribe first (a subscription made before the
  simulator starts is fine); a test that does not is not slowed down by the camera. `gz topic -i -t /camera/image_raw`
  lists the gz subscribers (see tests/platform/test_platform_tb3_camera_on_demand.py).
* Use unique test file names across directories (no `__init__.py` packages), and keep outputs in
  `tmp_path` - `tests/` is mounted read-only.
