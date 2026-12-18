# Why the TurtleBot3 house world runs at RTF ≈ 0.37 on Harmonic but ≈ 1.0 on Classic (same CPU-only machine)

Status: investigation of the as-shipped image of 2026-12-16 (camera always rendered, lidar 10 Hz). The fixes chosen from section 7 are described in section 10.

The investigation itself changed nothing in the repo; the changes it led to are in section 10. The measurements were made 2026-12-17 with a throw-away harness and raw logs in /tmp that were not kept; the method is in section 1.

## 0. Answer

1. **Sensor rendering is on the critical path of the simulation in Gazebo Sim, and it is expensive under llvmpipe.** Gazebo Sim (Harmonic) renders every due sensor on one render thread and makes the physics thread wait for it; sensor rates in sim time are exact, so the RTF pays the whole render cost. Measured render cost per sim-second on this machine (ogre2 + llvmpipe): **one 360° `gpu_lidar` scan ≈ 145 ms** (x 10 Hz = 1.45 s per sim-s) and **one 640x480 camera frame ≈ 87 ms** (x 15 Hz = 1.32 s per sim-s). The two add up (2.77 s of render per sim-s), the physics (DART, 4 ms) needs only 1.06 s per sim-s and is hidden behind the rendering: RTF = 1/2.7 = **0.37** (a model with only these three numbers predicts 0.36 and 5 other configurations within 4 %, section 4).
2. **Classic does not pay this price**, for two reasons that both show up in the data: (a) its sensor manager is asynchronous by default (the opt-in `--lockstep` made the stock waffle go from 0.75 to 0.50), and (b) the Humble waffle's lidar is a **CPU `ray` sensor at 5 Hz** (essentially free), whereas the Jazzy waffle's is a **rendered `gpu_lidar` at 10 Hz**. With the *same* sensor load the Jazzy image has (cam 640x480@15, scan 10 Hz, 4 ms) Classic runs at **RTF 1.00 and delivers 15.0 Hz camera and 10.0 Hz scan** while using 1.6 CPU cores; Harmonic: 0.37 with 3.1 cores.
3. **Ranking by measured contribution (waffle, house world, server only, 8 CPUs, all numbers are RTF):**
   - rendered `gpu_lidar` at 10 Hz: removing it takes 0.37 -> **0.76**; at 5 Hz 0.37 -> 0.50; 52 % of the render time;
   - camera render (640x480@15): removing it takes 0.37 -> **0.69**; 48 % of the render time; unsubscribed camera costs nothing (0.69), but TB3's bridges subscribe permanently;
   - render engine: ogre (1.9) instead of ogre2 in the same Harmonic server: 0.39 -> **0.88** (ogre2 costs about 2.3x more render time per sim-s; ogre 1.x cannot show the PBR wood textures and has a lidar bug, see section 8);
   - **not causes** (measured): physics engine (DART 0.37 vs bullet-featherstone 0.38), 1 ms vs 4 ms step (0.31 vs 0.37), Gazebo window (0.36 vs 0.37 waffle; -0.10 on burger), ROS bridges (0.38 with no bridge at all), CPU count (8 -> 14 CPUs: 0.36 -> 0.36), Xvfb/EGL vs GLX (0.39 vs 0.37), `type="ode"` being ignored (cannot be A/B'd, but the no-sensor Harmonic world runs at 0.95 vs Classic's 1.00).
4. **Reproducing "Classic ≈ 1.0":** it holds for the Jazzy-equivalent sensor load (1.00), for the burger (0.99 with window) and without sensors (1.00); the *stock* Classic waffle (1920x1080@30) did **not** reach 1.0 here: 0.56 with gzclient / 0.75 server only at 8 CPUs, 0.76 / 0.86 at 14 CPUs (CPU-saturated: 7.7–9.8 cores, CFS-throttled in every period). So the old semesters' ≈ 1.0 is consistent with burger or lighter sensor settings; if the instructor remembers the stock waffle at 1.0, that run was not on this configuration. [INFERENCE]


## 1. Setup and method

- Host: Intel i9-9980HK (8 cores / 16 threads), Docker Desktop VM with 14 CPUs / 15.9 GiB; every run in a fresh `docker run --rm --cpus 8 --shm-size=1g` container (the 14-CPU rows say so), `amd64`, software rendering (`LIBGL_ALWAYS_SOFTWARE=1`, `GALLIUM_DRIVER=llvmpipe`), Xvfb `:99` 1600x900x24 (as `tests/bench_rtf.sh`). Before each run `docker ps` was checked: only the user's idle `webtop` container ran (its `docker stats` CPU at run start was 0.2–9 % of one core); no other project's containers were present in any run (`other=[]` in every header).
- **Harmonic** = `wsu-ros:jazzy-amd64` (gz-sim 8.15.0, gz-sensors 8.3.0, gz-rendering 8.3.0, gz-physics 7.9.0, Mesa 25.2.8, TB3 2.3.7 patched by `docker/patch-tb3-sim.sh`), `turtlebot3_house.world` (4 ms step, DART default), waffle spawned from a throw-away copy of the installed `model.sdf` by `ros_gz_sim create`, `parameter_bridge` with the stock `turtlebot3_waffle_bridge.yaml` and `ros_gz_image image_bridge /camera/image_raw` (exactly what `spawn_turtlebot3.launch.py` starts). "Stock launch" rows use `ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py` (server + `gz sim -g`).
- **Classic** = throw-away image `gzperf-humble:tmp` = `ros:humble-ros-base` + `ros-humble-turtlebot3-gazebo` 2.3.8 + `ros-humble-gazebo-ros-pkgs` 3.9.0 + xvfb + mesa utils (Gazebo 11.10.2, OGRE 1.9.0, Mesa 23.2.1, libode 0.16.2); stock house world (ODE, 1 ms), stock waffle/burger; `gzserver` via `gazebo_ros` `gzserver.launch.py` with `DISPLAY=:99` (Classic cameras need an X display), `gzclient` on Xvfb. `models.gazebosim.org` downloads hang inside gzserver now, so the four online models the Humble house needs (mailbox, trash can, table_marble, cafe_table) were fetched once with curl into a local models folder (the Jazzy house bundles them).
- **RTF** = Δsim/Δreal over a 30 s window after 25 s warm-up (+5–8 s start-up). Harmonic: bench-style `gz topic -e -t /world/default/stats` sim_time/real_time (two single reads), cross-checked against the `/clock` stamps seen by the monitor (identical to ±0.01). Classic: `gz stats` mean Factor over the window (cross-check `/clock` ±0.01). My Harmonic reading of the same setup (0.37, 0.36 with window, 0.84 burger+window) matches `tests/bench_rtf.sh` (0.38, 0.36, 0.86).
- **Actual sensor rates**: a ROS 2 monitor (`mon.py`, raw subscriptions, stamp parsed from the CDR header) gives wall Hz (receive time) and sim Hz (header stamps) for `/scan`, `/camera/image_raw`, `/imu`, `/odom`; `mon_gz.py` does the same on gz-transport topics. **Caveat found on the way:** with a BEST_EFFORT subscription the big image messages are partly lost between the bridge and the subscriber (camera "sim Hz" 6–8 instead of 15); gz-level and RELIABLE-QoS monitors show the true 15.0 Hz. So camera columns of rows without "reliable"/"no bridge" in the label are lower bounds; the RTF, scan and IMU columns are not affected.
- **CPU** = `utime+stime` of all threads of the process class (from `/proc`, over the same window; "server cores" = `gz sim -s` or `gzserver`, GUI = `gz sim -g` or `gzclient`, bridge = `parameter_bridge` + `image_bridge`) in CPU cores; the cgroup `cpu.stat` throttling counters were recorded too.
- n = number of valid runs (round 1 + round 2 interleaved where time allowed; rows with n = 1 were measured once, rounds were not repeated for every secondary ablation because of the time budget). Median (min–max) is shown for n ≥ 2. Invalid runs (corrupted by me editing the harness in place: `H_wgui_r1`; ogre server without X display crash: `H_ogre_r1`) are excluded from the tables.


## 2. Tables

All values are medians (min–max) of the valid runs; `sim`/`wall` Hz = rate in simulated / real seconds (rate × RTF = wall Hz). Camera columns: see the method note (rows labelled "reliable" or "no bridge" are exact, the others are lower bounds).


### Table A. Classic (Humble image, Gazebo 11) vs Harmonic (Jazzy image, gz-sim 8.15), waffle, TurtleBot3 house world
| Scenario | RTF median (min–max) | n | /scan Hz sim / wall | /camera Hz sim / wall | /imu Hz sim | server cores | GUI cores | bridge cores |
|---|---|---|---|---|---|---|---|---|
| Classic, stock waffle (cam 1920x1080@30, CPU ray scan 5 Hz, 1 ms): gzserver + gzclient, 8 CPUs | 0.56 | 1 | 4.99 / 2.78 | 3.64 / 2.03 | 183.29 | 4.44 | 3.33 | 0.00 |
| Classic, same, 14 CPUs (whole VM, = old compose file, no limit) | 0.76 | 1 | 4.95 / 3.78 | 3.87 / 2.96 | 189.69 | 6.61 | 4.93 | 0.00 |
| Classic, stock waffle, gzserver only, 8 CPUs (best-effort monitor) | 0.75 (0.72–0.77) | 2 | 4.99 (4.99–4.99) / 3.76 (3.67–3.85) | 15.35 (14.95–15.75) / 11.55 (11.54–11.57) | 190.09 (189.24–190.95) | 7.69 (7.68–7.69) | 0.00 (0.00–0.00) | 0.00 (0.00–0.00) |
| Classic, stock waffle, gzserver only, 8 CPUs (reliable-QoS monitor) | 0.78 | 1 | 4.98 / 3.88 | 18.24 / 14.24 | 187.37 | 7.66 | 0.00 | 0.00 |
| Classic, stock waffle, gzserver only, 14 CPUs | 0.86 | 1 | 4.99 / 4.28 | 18.78 / 16.10 | 193.90 | 9.84 | 0.00 | 0.00 |
| Classic, stock waffle, gzserver only, `--lockstep` | 0.50 | 1 | 5.00 / 2.52 | 16.86 / 8.48 | n/a | 7.78 | 0.00 | 0.00 |
| Classic with the Jazzy image's sensor load (cam 640x480@15, scan 10 Hz, 4 ms), server only (best-effort monitor) | 1.00 (1.00–1.00) | 2 | 10.00 (10.00–10.00) / 9.99 (9.99–9.99) | 12.12 (11.86–12.39) / 12.11 (11.85–12.37) | 124.98 (124.97–125.00) | 1.54 (1.53–1.56) | 0.00 (0.00–0.00) | 0.00 (0.00–0.00) |
| same, reliable-QoS monitor | 1.00 | 1 | 10.00 / 9.99 | 15.00 / 15.02 | 125.00 | 1.56 | 0.00 | 0.00 |
| Classic, camera and lidar removed, server only | 1.00 | 1 | n/a / n/a | n/a / n/a | 200.00 | 0.52 | 0.00 | 0.00 |
| Classic burger (CPU ray 5 Hz, no camera): gzserver + gzclient | 0.99 | 1 | 5.00 / 4.96 | n/a / n/a | 199.09 | 0.56 | 2.97 | 0.00 |
| Harmonic, image as shipped (cam 640x480@15, gpu_lidar 10 Hz, 4 ms), stock launch (server + `gz sim -g`), 8 CPUs | 0.36 | 1 | 10.00 / 3.67 | 7.41 / 2.71 | 200.02 | 2.63 | 1.99 | 0.10 |
| same, reliable-QoS monitor | 0.36 | 1 | 10.00 / 3.59 | 15.00 / 5.40 | 200.06 | 2.64 | 1.97 | 0.12 |
| same, 14 CPUs | 0.36 | 1 | 10.00 / 3.62 | 8.40 / 3.04 | 200.00 | 2.64 | 1.98 | 0.10 |
| Harmonic as shipped, server only, 8 CPUs (best-effort monitor) | 0.37 (0.37–0.37) | 2 | 10.00 (10.00–10.00) / 3.71 (3.67–3.75) | 7.17 (6.48–7.86) / 2.67 (2.38–2.96) | 200.05 (200.04–200.05) | 3.08 (3.08–3.09) | 0.00 (0.00–0.00) | 0.09 (0.09–0.09) |
| Harmonic as shipped, server only (reliable-QoS monitor) | 0.37 | 1 | 10.00 / 3.66 | 15.00 / 5.50 | 200.00 | 3.06 | 0.00 | 0.11 |
| Harmonic as shipped, server only, NO ROS bridges (gz-transport python monitor) | 0.38 | 1 | 10.03 / 3.74 | 15.05 / 5.50 | n/a | 2.92 | 0.00 | 0.00 |
| Harmonic, camera and lidar removed, server only | 0.95 (0.93–0.96) | 2 | n/a / n/a | n/a / n/a | 200.01 (200.00–200.02) | 1.17 (1.17–1.18) | 0.00 (0.00–0.00) | 0.14 (0.14–0.14) |
| Harmonic burger (gpu_lidar 5 Hz, no camera), stock launch with window | 0.84 | 1 | 5.00 / 4.18 | n/a / n/a | 199.98 | 1.54 | 2.80 | 0.16 |
| Harmonic burger, server only | 0.94 | 1 | 5.00 / 4.72 | n/a / n/a | 200.00 | 1.61 | 0.00 | 0.14 |

### Table B. Harmonic ablations (waffle, house world, server only, 8 CPUs, as-shipped sensors unless stated)
| Scenario | RTF median (min–max) | n | /scan Hz sim / wall | /camera Hz sim / wall | /imu Hz sim | server cores | GUI cores | bridge cores |
|---|---|---|---|---|---|---|---|---|
| as shipped (cam 640x480@15 + gpu_lidar 10 Hz, 4 ms, DART, ogre2) | 0.37 (0.37–0.37) | 2 | 10.00 (10.00–10.00) / 3.71 (3.67–3.75) | 7.17 (6.48–7.86) / 2.67 (2.38–2.96) | 200.05 (200.04–200.05) | 3.08 (3.08–3.09) | 0.00 (0.00–0.00) | 0.09 (0.09–0.09) |
| no camera, no lidar | 0.95 (0.93–0.96) | 2 | n/a / n/a | n/a / n/a | 200.01 (200.00–200.02) | 1.17 (1.17–1.18) | 0.00 (0.00–0.00) | 0.14 (0.14–0.14) |
| lidar only (gpu_lidar 10 Hz) | 0.69 (0.69–0.69) | 2 | 10.00 (10.00–10.00) / 6.89 (6.89–6.89) | n/a / n/a | 200.00 (199.97–200.03) | 2.20 (2.20–2.20) | 0.00 (0.00–0.00) | 0.12 (0.12–0.12) |
| camera only (640x480@15) | 0.76 (0.74–0.78) | 2 | n/a / n/a | 7.53 (7.23–7.82) / 5.61 (5.40–5.82) | 200.00 (199.98–200.03) | 4.93 (4.90–4.95) | 0.00 (0.00–0.00) | 0.15 (0.15–0.15) |
| lidar 5 Hz (Classic's rate) + camera 15 Hz | 0.50 | 1 | 5.00 / 2.50 | 7.99 / 3.98 | 200.00 | 3.69 | 0.00 | 0.11 |
| camera 10 Hz + lidar 5 Hz | 0.58 | 1 | 5.00 / 2.88 | 5.76 / 3.33 | 200.03 | 3.28 | 0.00 | 0.12 |
| camera 5 Hz + lidar 5 Hz | 0.84 | 1 | 5.00 / 4.18 | 2.46 / 2.05 | 200.02 | 3.31 | 0.00 | 0.15 |
| camera 320x240@15 + lidar 10 Hz | 0.39 | 1 | 10.00 / 3.90 | 15.00 / 5.85 | 200.05 | 2.61 | 0.00 | 0.09 |
| camera 640x480@15 + lidar 10 Hz with 180 samples | 0.37 | 1 | 10.00 / 3.72 | 6.90 / 2.57 | 200.00 | 3.09 | 0.00 | 0.09 |
| stock camera 1920x1080@30 + lidar 10 Hz, 4 ms | 0.15 | 1 | 10.00 / 1.54 | 5.71 / 0.88 | 199.96 | 6.08 | 0.00 | 0.09 |
| stock camera 1920x1080@30, 1 ms (= stock TB3 files) | 0.15 | 1 | 10.00 / 1.49 | 5.12 / 0.76 | 200.00 | 6.05 | 0.00 | 0.13 |
| as shipped, 1 ms step | 0.31 | 1 | 10.00 / 3.16 | 9.57 / 3.03 | 200.00 | 3.19 | 0.00 | 0.17 |
| as shipped, physics bullet-featherstone (4 ms) | 0.38 | 1 | 10.00 / 3.75 | 7.46 / 2.80 | 199.98 | 3.08 | 0.00 | 0.09 |
| as shipped, server with DISPLAY=:99 (ogre2 via GLX; control for next row) | 0.39 | 1 | 10.00 / 3.90 | 9.89 / 3.86 | 199.96 | 2.80 | 0.00 | 0.09 |
| as shipped, render engine ogre (1.9), server with DISPLAY=:99 | 0.88 | 1 | 10.00 / 8.87 | 7.88 / 6.98 | 200.02 | 3.05 | 0.00 | 0.16 |
| camera present; image NOT bridged but `camera/camera_info` bridged (stock yaml) | 0.52 | 1 | 10.00 / 5.21 | n/a / n/a | 200.01 | 1.62 | 0.00 | 0.09 |
| camera present; nothing bridged for it (no image, no camera_info) | 0.69 | 1 | 10.00 / 6.89 | n/a / n/a | 200.01 | 2.19 | 0.00 | 0.12 |
| image via parameter_bridge `lazy: true`, no ROS subscriber; camera_info bridged | 0.52 | 1 | 10.00 / 5.19 | n/a / n/a | 199.96 | 1.61 | 0.00 | 0.09 |
| image via `lazy: true`, no ROS subscriber, camera_info not bridged | 0.69 | 1 | 10.00 / 6.87 | n/a / n/a | 199.98 | 2.19 | 0.00 | 0.12 |
| image via `lazy: true` + a ROS subscriber on the image, camera_info bridged | 0.34 | 1 | 10.00 / 3.52 | 7.15 / 2.68 | 200.00 | 2.92 | 0.00 | 0.08 |

### Table C. gz-sim 8.16 / gz-sensors 8.4 from ros2-testing (throw-away container, same harness)
| Scenario | RTF median (min–max) | n | /scan Hz sim / wall | /camera Hz sim / wall | /imu Hz sim | server cores | GUI cores | bridge cores |
|---|---|---|---|---|---|---|---|---|
| gpu_lidar 10 Hz + camera 640x480@15 (control, same packages) | 0.38 | 1 | 10.00 / 3.73 | 7.23 / 2.71 | 200.00 | 3.10 | 0.00 | 0.09 |
| CPU lidar (`type=lidar`, `gz-sim-cpu-lidar-system`, DART+bullet collision detector) + camera | 0.30 | 1 | 10.00 / 2.99 | 5.42 / 1.62 | 200.07 | 2.64 | 0.00 | 0.08 |
| gpu_lidar only (no camera) | 0.69 | 1 | 10.00 / 6.91 | n/a / n/a | 200.03 | 2.18 | 0.00 | 0.12 |
| CPU lidar only (no camera) | 0.32 | 1 | 10.00 / 3.17 | n/a / n/a | 200.06 | 1.11 | 0.00 | 0.06 |
| no sensors at all, DART + bullet collision detector (what the CPU lidar needs) | 0.33 | 1 | n/a / n/a | n/a / n/a | 200.04 | 1.11 | 0.00 | 0.07 |


## 3. CPU by process (cores, median over the runs of each row, from the tables above)

In the tables the *server*, *GUI* and *bridge* columns are CPU cores. Harmonic as shipped: server 3.1 cores (llvmpipe workers 1.7 + main/render thread 1.3), bridges 0.09, never throttled by the 8-CPU cgroup limit. Classic stock waffle: server 7.7 cores (llvmpipe 6.8), throttled in all 301 periods of the window; Classic with the Jazzy sensor load: 1.56 cores. Harmonic ogre 1.x: 3.05 cores at RTF 0.88.

## 4. Mechanism (source-confirmed, then checked against the measurements)

**Gazebo Sim (Harmonic): one render thread, simulation waits for it.** All rendering sensors of the server (camera, `gpu_lidar`) are rendered one after the other by a single `RenderThread` in the `Sensors` system. The physics thread (`PostUpdate`) does not wait while a render runs, *until the next sensor update is due*: then it must wait for the previous render to finish before it can hand over the next one, and it also waits for the render thread to apply the pending scene update.

- gz-sim8 `src/systems/sensors/Sensors.cc` (https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/src/systems/sensors/Sensors.cc), comment L275–280: "The caller of PostUpdate will not be blocked if there is no rendering operation currently ongoing. Rendering will occur asyncronously. / The caller of PostUpdate will be blocked if there is a rendering operation currently ongoing, until that completes."
- Same file, L1020–1031 (`PostUpdate`): `if (... this->dataPtr->nextUpdateTime <= _info.simTime || ...) { ... this->dataPtr->renderCv.wait(cvLock, [this] { return !this->dataPtr->running || !this->dataPtr->updateAvailable; });` and L982–985 the sim thread also waits on `updateTimeCv` until `updateTimeToApply == updateTimeApplied`.
- There is no switch to turn this off. Maintainers (gz-sim#2669, iche033): "If you set a camera sensor to run at 30 Hz, it should run at the specified rate in sim time. If the camera can not render fast enough, it would block the main / physics thread and hence lowering the sim RTF." azeey: "Sensors and Physics do run in lockstep by default in the new Gazebo." (https://github.com/gazebosim/gz-sim/issues/2669)
- Consequence: **sensor rates in sim time are exact** (measured: /scan 10.00 Hz, /camera 15.00 Hz sim time, IMU 200 Hz) and the **RTF absorbs the slowness**.

**Gazebo Classic: async, sensors slip.** `Sensor::useStrictRate = rendering::lockstep_enabled()` and `--lockstep` is opt-in (`Server.cc` L186, L322–326; `Sensor.cc` L50, L145, L239–245; https://raw.githubusercontent.com/gazebosim/gazebo-classic/gazebo11/gazebo/sensors/Sensor.cc). Official tutorial http://classic.gazebosim.org/tutorials?cat=sensors&tut=lockstep_physics_sensors: "without enabling lockstep, the default behavior updates the sensors as fast as the computing resources allow. For a sensor that demands high computing power, it may never reach the specified update rate." and (performance_metrics tutorial, http://classic.gazebosim.org/tutorials?cat=tools_utilities&tut=performance_metrics) RTF 0.998 without lockstep vs 0.508 with. Measured here: Classic with the Jazzy image's sensor load keeps RTF 1.00 and the camera delivers 12.1 Hz of 15 Hz; the same world with `--lockstep` goes 0.75 -> 0.50.

**Rendered lidar.** Jazzy's TB3 waffle lidar is `type="gpu_lidar"`, 10 Hz (Humble: CPU `type="ray"`, 5 Hz); the burger is `gpu_lidar` at 5 Hz. In gz-sim 8.15 / gz-sensors 8.3 there is no CPU lidar path (`Sensors.cc` `CreateSensor` has only a `GPU_LIDAR` branch, L1154). gz-rendering's ogre2 `GpuRays` renders a cube map: `kCubeCameraCount = 6` (`ogre2/src/Ogre2GpuRays.cc` L204, loop L553, https://raw.githubusercontent.com/gazebosim/gz-rendering/gz-rendering8/ogre2/src/Ogre2GpuRays.cc), i.e. every 360 degree scan is up to six scene renders on llvmpipe.

**A camera with *any* gz-transport subscriber keeps the Sensors system cycling.** gz-sensors8 `CameraSensor.cc` L860–862: `HasConnections() { return this->HasImageConnections() || this->HasInfoConnections(); }`; `Update()` L482–511 publishes camera_info for info subscribers but only calls `Render()` for image subscribers (L488 early return, L511). Maintainer statement (https://github.com/gazebosim/gz-sensors/issues/332, iche033): "in gazebo cameras do not actually update if there are no subscribers ... It's only when you subscribe to the image topic e.g. through `gz topic -e` or `ros_gz` bridge, cameras start rendering".
- TurtleBot3 Jazzy bridges `/camera/image_raw` with `ros_gz_image/image_bridge`, which subscribes to the gz topic unconditionally (no `lazy` option: `ros_gz_image/src/image_bridge.cpp`), and `camera/camera_info` with `parameter_bridge` (non-lazy). So the camera renders at 15 Hz from the moment the robot is spawned, whether or not any ROS node uses the image.
- `parameter_bridge` supports a per-topic YAML `lazy: true` (`ros_gz_bridge/src/bridge_config.cpp` L39, L206–207; gating in `bridge_handle.cpp` `Start()/Spin()`; heartbeat `subscription_heartbeat` 1000 ms) (https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_bridge). The command-line `lazy` parameter is a no-op in the jazzy branch (`parameter_bridge.cpp` L82–85).

**Physics.** gz-sim 8 ignores `<physics type="ode">` of the TB3 worlds: engine = CLI/`<engine>` element, default `gz-physics-dartsim-plugin` (`Physics.cc` L954–976, https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/src/systems/physics/Physics.cc); gz-physics7 has no ODE plugin (plugin dirs: bullet-featherstone bullet dartsim heightmap mesh sdf tpe). Classic reads the SDF `type` (`World.cc` L357–358) = ODE. So ODE vs DART cannot be A/B'd inside Harmonic; DART vs bullet-featherstone was measured instead.

**CPU lidar.** Present only in gz-sim 8.16 / gz-sensors 8.4 (gz-sim#4327, #4338, gz-sensors#725); the pinned image (snapshot 2026-11-16) and live `packages.ros.org/ros2` have gz-sim 8.15.0 (vendor 0.0.13) / gz-sensors 8.3.0; 8.16.0 (vendor 0.0.14) / 8.4.0 (vendor 0.0.8) are only in `packages.ros.org/ros2-testing`. It needs the `gz-sim-cpu-lidar-system` plugin and DART with `<collision_detector>bullet</collision_detector>` (example world https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/examples/worlds/cpu_lidar_sensor.sdf).

### Render-cost model (fits the ablations)

The sim thread blocks only when a sensor is due *and* the previous render has not finished. With one serial render thread, `RTF ≈ 1 / max(P, Σ rate_i · t_i)` where `P` = wall seconds of physics per sim-second and `t_i` = wall time to render one frame/scan of sensor `i`. Calibrating from three runs only (`P` from no sensors, `t_lidar` from lidar only, `t_cam` from camera only):

| Quantity | Derived from | Value |
|---|---|---|
| `P` (DART, 4 ms, house world, bridges up) | 1 / RTF(no sensors) = 1 / 0.95 | 1.06 s per sim-s |
| `t_lidar` (360° gpu_lidar, 6 cube faces) | (1 / RTF(lidar only 10 Hz)) / 10 = 1 / 0.69 / 10 | **145 ms** per scan |
| `t_cam` (640x480) | (1 / RTF(camera only 15 Hz)) / 15 = 1 / 0.76 / 15 | **87 ms** per frame |
| `t_cam` (1920x1080, stock) | (1 / RTF(stock cam 30 Hz + lidar 10 Hz) − 10·t_lidar) / 30 = (1/0.15 − 1.45) / 30 | 169 ms per frame |

Predictions with those three numbers vs. measured (not used for calibration except the first two rows):

| Configuration | Σ render s per sim-s | Predicted RTF | Measured RTF |
|---|---|---|---|
| lidar only 10 Hz | 1.45 | 0.69 | 0.69 |
| camera only 15 Hz | 1.30 | 0.76 | 0.76 |
| **both (as shipped)** | 2.75 | 0.36 | **0.37** |
| lidar 5 Hz + camera 15 Hz | 2.03 | 0.49 | 0.50 |
| lidar 5 Hz + camera 10 Hz | 1.60 | 0.62 | 0.58 |
| lidar 5 Hz + camera 5 Hz | 1.16 | 0.86 | 0.84 |
| burger (lidar 5 Hz, no camera) | 0.73 < P → physics-bound | 0.95 | 0.94 |

Reading: in the as-shipped waffle the lidar is 52 % and the camera 48 % of the render time; physics is not the bottleneck at all (1.06 s) but it runs in the shadow of rendering. Two sensors that alone cost 0.31 and 0.24 RTF cost 0.63 together because render times add. [INFERENCE: the additive/serial form is a fit, not a trace of the render thread; it reproduces all seven points within 4 %.] Thread accounting agrees: the lidar's work is on the single sim/render thread (main thread 1.8 cores, llvmpipe workers 0.3), the camera's is in llvmpipe's rasterizer threads (3.2 cores for 15 fps at 640x480), and the whole server uses only **3.1 of the 8 cores** (never throttled by the cgroup), so more CPUs do not help (14 CPUs: 0.36 vs 0.36); Classic's stock waffle, in contrast, saturates 7.7–9.8 cores and was CFS-throttled in every period at 8 CPUs.


## 5. Hypothesis scorecard (what the measurements say)

| # | Hypothesis | Verdict | Evidence |
|---|---|---|---|
| H1 | Sensors lock-step in Gazebo Sim vs async Classic | **Confirmed, and it is the coupling that turns render cost into lost RTF** | Harmonic: sim-time rates exact (scan 10.00, camera 15.00, IMU 200 Hz) while RTF = 0.37. Classic, same sensors: RTF 1.00, scan 10.00, camera 15.00 (reliable monitor). Classic stock waffle (1080p@30 overload): async keeps physics going (RTF 0.75–0.78) and sensors slip (camera 18 Hz sim of 30 at 14 wall Hz; scan 4.98 of 5); with `--lockstep` the same world falls to 0.50 (scan 5.0, camera ≥ 16.9 sim Hz, best-effort monitor). Mechanism: Sensors.cc L1020–1031, Classic `Sensor.cc` L145/L239–245. |
| H2 | Rendered `gpu_lidar` (10 Hz) vs Classic CPU `ray` (5 Hz) | **Confirmed — the largest single sensor term** | TB3 SDF diff: Humble waffle `ray` 5 Hz, 360 samples, plugin `libgazebo_ros_ray_sensor`; Jazzy waffle `gpu_lidar` 10 Hz, 360 samples. Lidar only: 0.69 (145 ms/scan, 1.45 s per sim-s = 52 % of the render time); lidar 5 Hz: 0.37 -> 0.50; Harmonic burger (5 Hz gpu_lidar, no camera) 0.94 headless / 0.84 with window vs Classic burger 0.99 with window. CPU lidar in 8.16: see Table C (not a gain here). |
| H3 | ogre2 + PBR + shadows on llvmpipe vs Classic's Ogre 1.9 | **Confirmed — the engine multiplies both sensor costs** | Same Harmonic server, `ogre` (1.9) vs `ogre2`, both with DISPLAY set: **0.88 vs 0.39** (scan 10.0, camera produced; server 3.05 cores); render time per sim-s about 2.3x lower with ogre 1.x. Caveats in section 8 (PBR textures, lidar bug). Camera-only ogre2 frame ≈ 87 ms, 1080p ≈ 169 ms. Classic keeps 640x480@15 + 10 Hz CPU lidar at RTF 1.00 with 1.56 cores total. |
| H4 | Physics: DART vs ODE; bullet-featherstone; 1 ms vs 4 ms | **Rejected as a cause** (ODE cannot be run in Harmonic) | No sensors: 0.95 (Classic no sensors 1.00). bullet-featherstone 0.38 vs DART 0.37. 1 ms step: 0.31 vs 4 ms 0.37 (small, 1 ms costs 0.06); stock camera at 1 ms vs 4 ms: 0.15 vs 0.15. gz-sim 8 ignores `<physics type="ode">` (Physics.cc L954–976; no ODE plugin in gz-physics7). |
| H5 | Qt Quick GUI vs gzclient | **Rejected for the waffle; minor for the burger** | Harmonic waffle with window 0.36 vs server only 0.37 (GUI process 2.0 cores, server 2.6 cores in that run); burger 0.84 vs 0.94. Classic: window costs more (waffle 0.75 -> 0.56 at 8 CPUs, 0.86 -> 0.76 at 14; gzclient 3.3–4.9 cores). |
| H6 | ros_gz_bridge / ros_gz_image vs in-process plugins | **Rejected** | Bridges use 0.09–0.16 cores in total; Harmonic with NO bridge at all: 0.38 (gz-transport monitor), with bridges 0.37. Bridging *does* matter through the subscription it creates (next row). |
| X1 | The bridge's gz subscription keeps the camera rendering although no ROS node uses it | **Confirmed** | `image_bridge` subscribes unconditionally (source), so the shipped robot renders at 15 Hz always. Camera present but image not bridged and camera_info not bridged: **0.69** (= lidar-only); `camera/camera_info` bridged alone (stock yaml, image not bridged): 0.52 (the camera is "active" for the Sensors system = scene-sync cycles at 15 Hz, but no frame rendered: CameraSensor.cc L482–511); `parameter_bridge` image entry with `lazy: true` and no ROS subscriber: 0.52 (camera_info bridged) / **0.69** (camera_info not bridged); with a ROS image subscriber the lazy bridge starts the subscription: 0.34 (as shipped 0.37). |
| X2 | ROS-side camera rate lower than expected | **Measurement artifact, not a Gazebo limit** | BEST_EFFORT subscriber: 6–8 Hz sim; RELIABLE subscriber or gz-transport: 15.0 Hz sim. |
| X3 | CPU count | **No effect for Harmonic** | 14 vs 8 CPUs: 0.36 vs 0.36 (server uses 2.6–3.1 cores; render thread-bound). |
| X4 | Mesa/llvmpipe version differs (Humble image: Mesa 23.2.1; Jazzy image: Mesa 25.2.8) | **Not isolated (confounder)** | Both images use their distro's llvmpipe; not A/B-tested. Ogre 1.x in Harmonic (Mesa 25.2.8) gets 0.88, so the Mesa version cannot explain a factor 2.3 by itself. [INFERENCE] |


## 6. Ranked causes (as-shipped waffle: Harmonic 0.37, Classic with the same sensor load 1.00)

Share = part of the render time per sim-second (2.76 s, which is what the RTF 0.37 pays) and the RTF you get back by removing/relaxing just that item from the as-shipped waffle (server only, 8 CPUs).

| Rank | Cause | Measured share / effect |
|---|---|---|
| 1 | **Lock-step with a serial render thread** (the mechanism that turns any render time into lost RTF; Classic is async) | Not removable by configuration in gz-sim 8. Evidence: sim-time rates exact, RTF 0.37 vs Classic 1.00 for the same sensor load; Classic forced into `--lockstep` loses 0.25 RTF at stock settings (0.75 -> 0.50). |
| 2 | **Rendered `gpu_lidar` at 10 Hz** (Humble: CPU ray, 5 Hz) | 145 ms per scan = **1.45 s per sim-s, 52 %** of the render time. Remove: 0.37 -> **0.76** (+0.39). 5 Hz: 0.37 -> 0.50 (+0.13). Burger (5 Hz, no camera) is already 0.94 because 5 Hz fits behind physics. |
| 3 | **Camera render, 640x480@15** (always on because the bridges subscribe) | 87 ms per frame = **1.31 s per sim-s, 48 %**. Remove/unsubscribe: 0.37 -> **0.69** (+0.32). At the stock 1920x1080@30 it would be 0.15 (169 ms per frame, 5.1 s per sim-s). |
| 4 | **ogre2 on llvmpipe** (the multiplier on 2 and 3) | Switching only the engine to ogre 1.x: 0.39 -> **0.88** (+0.49), i.e. 2.3x less render time per sim-s. Costs PBR textures and trusts a lidar path with a known ogre-1 bug (section 8). |
| 5 | DART 4 ms physics | Negligible (no-sensor RTF 0.95; bullet-featherstone 0.38 vs 0.37; 1 ms step 0.31). Hidden behind rendering. |
| 6 | Window / bridges / Xvfb vs EGL / CPU count / Mesa | ≈ 0 for the waffle: window ≤ 0.01 (burger 0.10), bridges 0.09–0.16 cores and RTF-neutral, GLX vs EGL +0.02, 14 vs 8 CPUs 0. |

Rank 2 + 3 are the same mechanism viewed per sensor: they are additive (0.31 + 0.24 = 0.55 RTF individually, 0.63 together because render times add), so fixing only one of them gives about half of the possible gain (0.37 -> 0.69 or 0.76); fixing both gives 0.95 (no-sensor RTF).


## 7. Options to get closer to 1.0 (nothing was changed in the image; all effects measured on this machine, waffle, house world, server only, 8 CPUs, from as-shipped 0.37 unless stated)

| Option | Measured RTF | Trade-off |
|---|---|---|
| **A. Do not render the camera unless somebody uses it**: replace `image_bridge` by a `parameter_bridge` YAML entry `camera/image_raw` (`sensor_msgs/msg/Image`, `gz.msgs.Image`, `GZ_TO_ROS`, `lazy: true`) and drop `camera/camera_info` from the bridge YAML | **0.69** with no ROS image subscriber (0.52 if `camera/camera_info` stays bridged: the camera stays "active" and forces scene syncs; 0.34 once a ROS node subscribes the image) | The first image subscriber starts the gz subscription (≤ 1 s heartbeat), RTF drops to the as-shipped value for as long as the subscription lives. Labs that use the camera are unaffected, labs that do not (Nav2/SLAM/odometry) gain +0.32. `camera/camera_info` would need its own lazy entry (not measured) if still wanted. Needs a changed bridge YAML and launch file (the stock `spawn_turtlebot3.launch.py` hard-codes `image_bridge`). |
| **B. Lidar at 5 Hz** (Classic's rate) via `<update_rate>5</update_rate>` in the model | **0.50** (camera 15 Hz); with A as well: ≈ 0.94 (waffle without camera + 5 Hz lidar ≙ the burger measurement: 0.94) | SLAM/Nav2 get half the scans per sim-second (what the humble Classic waffle had). Cheap, no code. |
| **C. Lower camera load**: 10 Hz + lidar 5 Hz / 5 Hz + 5 Hz / 320x240@15 + lidar 10 Hz | 0.58 / **0.84** / 0.39 | Image rate no longer matches the real Waffle (640x480@15). **Resolution is not the lever**: 320x240 gains only +0.02 because the cost per frame is mostly fixed (87 ms at 640x480, 169 ms at 1080p with 6.75x the pixels); the *rate* is what matters. |
| **D. Fewer lidar samples** (180 instead of 360) | 0.37 (no gain) | Not worth it: the per-scan cost does not depend on the sample count (360 vs 180 give the same RTF), and the scan would differ from the real LDS-01. Rate (option B) is the lever, not samples. |
| **E. Burger instead of waffle** (no camera, 5 Hz lidar) | **0.94** server only, 0.84 with the Gazebo window (Classic burger + gzclient: 0.99) | Different robot; no camera. |
| **F. Render engine `ogre` (1.x)** for the server's sensors (`<render_engine>ogre</render_engine>` in the world's Sensors plugin; needs an X display for the server) | **0.88** (vs 0.39 ogre2 with the same display) | No PBR wood textures (images look wrong), ogre-1 GPU-lidar bug reports (gz-sensors#665): validate scans before use; the Gazebo window itself stays ogre2 unless `--render-engine-gui ogre`. |
| **G. CPU lidar** (gz-sim 8.16 + gz-sensors 8.4 from `ros2-testing`, `type="lidar"`, `gz-sim-cpu-lidar-system`, DART + `<collision_detector>bullet</collision_detector>`) | lidar only 0.32 vs 0.69 (gpu_lidar, same packages); with camera 0.30 vs 0.38; collision detector bullet without any sensor: 0.33 | Not available on the pinned snapshot or live `ros2` (8.15 / 8.3); **no gain here, it is slower**: the required bullet collision detector alone costs RTF 0.95 -> 0.33, see section 7.1. |
| **H. Physics engine / step** | DART 0.37, bullet-featherstone 0.38, 1 ms step 0.31 (4 ms stays) | Nothing to gain; keep 4 ms. |
| **I. Gazebo window off** | 0.37 -> 0.37 waffle (window 0.36); burger 0.84 -> 0.94 | Window rendering is not the bottleneck for the waffle. |
| **J. More CPUs / no CPU limit** | 14 CPUs: 0.36 | Render-thread bound, not CPU bound. |
| **K. Classic-style async sensors** | not available | gz-sim 8 has no lock-step opt-out (Sensors.cc); Classic's `--lockstep` model shows what the other behaviour costs (0.75 -> 0.50). |

Combination that is supported by measurements: **A + B (camera only while subscribed, lidar 5 Hz) ≈ 0.94** for the many assignments that never open the camera; **B + camera 5–10 Hz = 0.58–0.84** for the camera assignments; the stock-sensor waffle (1080p@30) is 0.15.

### 7.1 CPU lidar result (gz-sim 8.16, ros2-testing)

Packages: `ros-jazzy-gz-sim-vendor` 0.0.14 (gz-sim **8.16.0**), `ros-jazzy-gz-sensors-vendor` 0.0.8 (gz-sensors 8.4.0) from `packages.ros.org/ros2-testing`, upgraded inside a throw-away container; `gz sim --versions` printed 8.16.0. Same harness, one run each:

| gz-sim 8.16 run | RTF |
|---|---|
| gpu_lidar only (no camera) | 0.69 (same as 8.15: 0.69) |
| **CPU lidar only** (`type="lidar"` + CpuLidar system, DART + bullet collision detector), scan 10.0 Hz sim, 360 ranges (154 `inf`) | **0.32** |
| no sensors at all, but DART + bullet collision detector (the world change the CPU lidar requires) | **0.33** (vs 0.95 with the default collision detector) |
| gpu_lidar + camera (control) | 0.38 (8.15: 0.37) |
| CPU lidar + camera | 0.30 |

So on this world the CPU lidar is **not** cheaper: the whole loss comes from DART's **bullet collision detector** (0.33 with no sensor at all; CPU lidar adds nothing measurable on top of it), which runs on one thread (the server uses only 1.1 cores in those runs); the 360-ray cast itself adds nothing measurable (0.32 vs 0.33). [INFERENCE: the detector is slow on the house's collision meshes.] The only documented way to get the CPU lidar (`<collision_detector>bullet`) therefore trades the lidar render (145 ms per scan) for a ~3x slower physics step. A faster CPU lidar would need a cheaper collision model of the house (not tested). [INFERENCE for the last sentence.]

## 8. Caveats and confounders

- **Quiet VM:** every run had only the idle `webtop` container beside it (0.2–9 % of one core at run start); no other project's containers were present. Round 2 (interleaved repeat) exists for `C_wsrv`, `C_jz`, `H_d`, `H_a`, `H_b`, `H_c` (n = 2); their min–max is ≤ 0.04 RTF (H_c 0.74–0.78, others ≤ 0.03). `H_wgui`, `H_wguirel`, `H_drel`, `H_nobridge` and `H_d` agree with each other (0.36–0.38), which also bounds the run-to-run spread of the as-shipped configuration. The ablation rows with n = 1 (lid5, c10l5, c5l5, e/e2, step1, bf4, ogre, ogre2x, nocam*, lazy*, 8.16 rows, burger rows, 14-CPU rows) were measured once; their effects (0.1–0.5 RTF) are much larger than the repeat spread, but treat the second decimal as ±0.02–0.04.
- **Different distro stacks:** Classic image = Ubuntu 22.04 / Mesa 23.2.1 / LLVM of jammy; Jazzy image = Ubuntu 24.04 / Mesa 25.2.8. The llvmpipe version difference was not A/B-tested. The Harmonic server with ogre 1.x on the *same* Mesa reaches 0.88, so Mesa alone does not explain the gap. [INFERENCE]
- **Classic baseline is not 1.0 for the stock waffle.** Stock Classic waffle: 0.56 (window) / 0.75 (server) at 8 CPUs; 0.76 / 0.86 at 14 CPUs (the old compose file had no CPU limit); CPU-bound (7.7–9.8 cores, CFS-throttled at 8). It is ≈ 1.0 with the sensor load the new image has (640x480@15, 10 Hz scan, 4 ms), without sensors, and for the burger. If the instructor's ≈ 1.0 memory is for the stock waffle, it was not reproduced on this VM. [INFERENCE: it matches burger or a lighter sensor/step setup.]
- **ogre (1.x) in gz-sim 8:** measured RTF 0.88, but (from the project's own `patch-tb3-sim.sh` note, which found no RTF gain with the Gazebo window on; I measured server only, not with the window) it cannot render the PBR wood texture (yellow/black walls), and gz-sensors#665 (Sept 2026, closed Oct 2026) reports GPU-lidar rays "receding" with the OGRE 1 server engine; I did not verify image/scan correctness in the ogre run beyond rates (scan 10.0 Hz, camera frames produced). Not recommended without checking the scan.
- **8.16 rows** come from the `ros2-testing` repo (gz-sim vendor 0.0.14, gz-sensors vendor 0.0.8, gz-rendering/physics vendor re-pulled as dependencies), not from the pinned snapshot; `ros-jazzy-turtlebot3-gazebo` and the bridges are unchanged (installed with `--only-upgrade` of the four vendor packages). Single runs. The CPU-lidar scan content was spot-checked once (360 ranges, 154 `inf` at 3.5 m max range, i.e. valid).
- **Render-cost model** is an empirical fit of seven configurations, not a profile of the render thread.
- The `lazy: true` test used a `parameter_bridge` YAML entry (`sensor_msgs/msg/Image` <-> `gz.msgs.Image`) in place of `image_bridge`; the image topic QoS/transport (`image_transport` raw) differs slightly from `image_bridge` (same topic name `/camera/image_raw`, no `camera_info` change except as noted).
- Rate columns: see the BEST_EFFORT note in section 1.

## 9. Reproducing

The README performance table is produced by `tests/bench_rtf.sh` (see its header). The Classic baseline was a throw-away `ros:humble-ros-base` + `ros-humble-turtlebot3-gazebo` + `ros-humble-gazebo-ros-pkgs` container (Gazebo 11.10.2). Its four online house models (mailbox, trash can, table_marble, cafe_table) had to be pre-fetched with curl, because downloads from models.gazebosim.org hang inside gzserver.

## 10. Implemented (2026-12-17)

The changes below follow from sections 0–8. They are in the repo: `docker/patch-tb3-sim.sh` (build step 6b, the installed TurtleBot3 files) and `shared/ME485/other/nav2_params.orig`.

- **A. Lazy camera.** `camera/image_raw` and `camera/camera_info` are bridged with `lazy: true` in `parameter_bridge`, and `image_bridge` is removed from `spawn_turtlebot3.launch.py`. Gazebo renders the camera only while a ROS node subscribes. A `camera_info` subscriber alone keeps it rendering (no images); the first image arrives within a few seconds after a node subscribes to `image_raw` (about 1 s heartbeat plus one render; 3.3 s measured on a busy machine). The compressed sub-topics (`compressed`, `compressedDepth`, `theora`, `zstd`) are gone: raw only. No repo code uses them.
- **B. Waffle and Waffle Pi lidar 10 → 5 Hz** (the Burger was already 5 Hz). `/scan` (360 samples, frame `base_scan`) and its topic are unchanged.
- **C. Nav2 `collision_monitor` `scan.source_timeout` 0.2 → 0.5 s on every TurtleBot3 model** (`burger.yaml`, `burger_cam.yaml`, `waffle.yaml`, `waffle_pi.yaml`, set by the patch script). At 5 Hz the stock 0.2 s timeout let the monitor count scans as stale (table below). Cost: when a scan really goes stale, the robot stops after up to 0.13 m of travel at 0.26 m/s instead of 0.05 m. The Burger had 0 forced stops at 0.2 s in two runs (0 of 212, 0 of 289) but gets 0.5 s too, because 0.2 s is exactly one 5 Hz scan period, which is marginal. The Burger at 0.5 s was not measured.
- **D. Unchanged:** the 640x480 @ 15 Hz camera and the 4 ms physics step (sections 0–8).

Measurements (house world, server only, 8 CPUs, one run each, RTF from `gz stats`):

| Configuration | RTF |
|---|---|
| Before: camera always rendered, lidar 10 Hz | 0.37 |
| Waffle, `camera_info` bridged non-lazy, lidar 10 Hz (intermediate) | 0.52 |
| Waffle, nobody subscribed to the camera | 0.95 |
| Waffle, `camera_info` subscriber only | 0.55 |
| Waffle, `image_raw` subscriber (image at 15.0 Hz) | 0.45 |

Collision monitor (headless SLAM + Nav2, forward runs). Count: `/cmd_vel` outputs forced to zero by the collision monitor ("Robot to stop due to invalid source") out of the commands sent on `/cmd_vel_smoothed`:

| Model, scan rate, timeout | forced to zero / commands |
|---|---|
| Waffle, 5 Hz, 0.2 s (stock timeout) | 47 of 204; 60 of 269 |
| Waffle, 10 Hz, 0.2 s (stock lidar) | 0 of 242 |
| Burger, 5 Hz, 0.2 s | 0 of 212; 0 of 289 |
| Waffle, 5 Hz, 0.5 s (chosen) | 0 of 217 |

### Post-change benchmark

`tests/bench_rtf.sh` with its defaults (6 scenarios, 3 rounds, 8 CPUs), the same table as the README "Performance notes". Machine: Intel i9-9980HK MacBook Pro, Docker Desktop, container limited to 8 CPUs. Gazebo-window rows use Xvfb. Image `97716210dd41`, run 2026-12-17 17:47–18:07.

| Simulation | RTF median (min–max) | runs |
|---|---|---|
| `floating_camera`, `headless:=true resolution:=half` (960x540) | 0.92 (0.91–0.92) | 3 |
| `floating_camera`, `headless:=true` (1920x1080) | 0.70 (0.68–0.71) | 3 |
| TurtleBot3 **waffle**, `turtlebot3_house`, server only, nobody subscribed to the camera | 0.76 (0.73–0.80) | 3 |
| TurtleBot3 **waffle**, `turtlebot3_house`, server only, a ROS node subscribed to `/camera/image_raw` | 0.38 (0.21–0.39) | 3 |
| TurtleBot3 **waffle**, `turtlebot3_house`, with the Gazebo window, nobody subscribed to the camera | 0.56 (0.27–0.65) | 3 |
| TurtleBot3 **burger**, `turtlebot3_house`, with the Gazebo window | 0.60 (0.57–0.63) | 3 |

**Load during this run.** Other programs were using the Mac during the run: a native Rust build in round 1 (host load average up to 42), then about 1–2 cores of other apps, with host load average 7–9 in rounds 2–3. The table is therefore a busy-machine figure, and an idle machine is faster. Clean spot checks with the same simulation settings on an idle host gave 0.95 for the waffle, server only, nobody subscribed to the camera, and 0.45 with a ROS node subscribed to `/camera/image_raw`. The table will be re-measured on an idle machine in the final validation batch.
