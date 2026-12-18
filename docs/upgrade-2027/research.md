# WSU ROS Docker image: Spring 2027 platform upgrade research

Research date: 2026-12-16. Research only; no repo files were edited.
Scope update from instructor: MATLAB is dropped (course switches to Python). MATLAB research was stopped; see Appendix A for the three facts already collected.
Everything marked **[VERIFIED]** was observed by me today with the command/URL given. Everything marked **[UNVERIFIED]** or **[INFERENCE]** was not.

---------------------------------------------------------------------------------------------------

## 0. TL;DR

| Item | Recommendation | Why (one line) |
|---|---|---|
| Ubuntu | **24.04 LTS (Noble)**, standard support to 2029-06-01 | Only Tier-1 Ubuntu for Jazzy; Lyrical's TurtleBot3 stack is not binary-complete yet |
| ROS 2 | **Jazzy Jalisco** (LTS, EOL May 2029) | Tier 1 amd64+arm64 debs; every TB3/Nav2/Cartographer/SLAM package we need exists for both arches |
| Gazebo | **Harmonic** (gz sim 8, LTS, EOL May 2029), delivered by ROS `ros-jazzy-gz-*-vendor` + `ros-jazzy-ros-gz*` debs | No osrfoundation repo needed; arm64 vendor debs exist |
| TurtleBot3 | `ros-jazzy-turtlebot3`, `-msgs`, `-simulations` binaries (2.3.7 / 2.4.0 / 2.3.7), sources branch `jazzy` | Official binaries on packages.ros.org for amd64 and arm64 |
| Base image | **`ghcr.io/linuxserver/baseimage-kasmvnc:ubuntunoble-8076605d-ls70@sha256:c6d902c207d6e4a66ca41ce36dda549cd58a5bc8d353468b24b0cf780eb528c8`** | Only Noble multi-arch desktop base that is a drop-in for the current Dockerfile (same ports/s6/kclient). Frozen but pinned. See Risks |
| Humble? | **Do not stay on Humble** | (a) EOL May 2027 = mid-semester; (b) **Gazebo Classic cannot be installed on Ubuntu 22.04 arm64** (verified, section 3.4) so the TB3 simulator is impossible natively on Apple Silicon |
| Lyrical / 26.04? | **Not for Spring 2027** | `ros-lyrical-turtlebot3*` core packages and Cartographer are not in the main apt repo yet (section 3.3). Revisit for Fall 2027 |

Key surprises the instructor should know:
1. **linuxserver has deprecated every Noble desktop base**: `baseimage-selkies:ubuntunoble` carries a DEPRECATION NOTICE (commit "deprecate Ubuntu Noble", 2026-06-21) and `baseimage-kasmvnc` has had no commit since 2025-07-12. The only maintained Ubuntu desktop base is `baseimage-selkies:ubunturesolute` (26.04). All current `webtop:ubuntu-*` tags are Resolute (26.04), so they cannot host ROS Jazzy.
2. **Humble on arm64 cannot run the TB3 Gazebo simulation** (`gazebo`/`libgazebo-dev` not installable on jammy arm64; `ros-humble-gazebo-ros-pkgs`, `ros-humble-turtlebot3-gazebo`, `ros-humble-turtlebot3-simulations` do not exist for arm64).
3. **Course-material impact of Jazzy**: `/cmd_vel` in the Jazzy TB3 simulator is `geometry_msgs/msg/TwistStamped` (bridge yaml), not `Twist`. Student code and handouts that publish `Twist` must change.
4. `snapshots.ros.org` signing key **expires 2027-06-01**; builds from that snapshot after that date will fail apt signature checks unless the key is refreshed.

---------------------------------------------------------------------------------------------------

## 1. Which ROS 2 distro for Spring 2027

### 1.1 Distro table

| Distro | Released | EOL | LTS | Ubuntu base (Tier 1) | amd64 + arm64 Ubuntu debs? |
|---|---|---|---|---|---|
| Humble Hawksbill | May 2022 | **May 2027** | yes | 22.04 Jammy | yes (3827 amd64 / 3716 arm64 `ros-humble-*` pkgs in repo index) |
| Iron Irwini | May 2023 | Nov 2024 (EOL) | no | 22.04 | EOL; ignore |
| Jazzy Jalisco | May 2024 | **May 2029** | yes | 24.04 Noble | yes (4023 amd64 / 4017 arm64) |
| Kilted Kaiju | May 2025 | **Nov 2026, already EOL** (listed under "End-of-Life Distributions") | no | 24.04 Noble | yes, but EOL |
| Lyrical Luth | GA 2026-05-22 | **May 2031** | **yes** ("It is a Long Term Support (LTS) release, supported until May 2031") | **26.04 Resolute** | yes (2874 amd64 / 2870 arm64 `ros-lyrical-*` pkgs) |
| Makoa Mata-mata | planned May 2027 | n/a | n/a | "TODO" in docs | not released; in development |
| Rolling | ongoing | n/a | n/a | latest | dev only |

Sources:
- REP 2000 headings: "Humble Hawksbill (May 2022 - May 2027)", "Jazzy Jalisco (May 2024 - May 2029)", "Kilted Kaiju (May 2025 - November 2026)": https://www.ros.org/reps/rep-2000.html (the ros.org copy has not been updated for Lyrical; see docs pages below). Also https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-2000.rst
- Distribution list incl. EOL section (Kilted under "End-of-Life Distributions") and "Development Distribution: Makoa Mata-mata (May 2027)": https://docs.ros.org/en/rolling/Releases.html and https://docs.ros.org/en/rolling/Releases/End-of-Life.html
- Lyrical LTS/EOL: https://docs.ros.org/en/rolling/Releases/Release-Lyrical-Luth.html ("twelfth release of ROS 2. It is a Long Term Support (LTS) release, and it is supported until May 2031")
- Lyrical timeline: GA "Friday May 22nd, 2026", EOL "May, 2031": https://docs.ros.org/en/rolling/Releases/lyrical/release-timeline.html
- Makoa supported platforms are "TODO": https://docs.ros.org/en/rolling/Releases/makoa/supported-platforms.html
- Package counts: my parse of http://packages.ros.org/ros2/ubuntu/dists/{jammy,noble,resolute}/main/binary-{amd64,arm64}/Packages.gz **[VERIFIED]**.

### 1.2 Tier-1 platforms

| Distro | Tier 1 | Tier 2 | Notes |
|---|---|---|---|
| Humble | Ubuntu 22.04 **amd64 and arm64** [d][a][s]; Windows 10 amd64 | RHEL 8 | https://docs.ros.org/en/rolling/Releases/Release-Humble-Hawksbill.html |
| Jazzy | Ubuntu 24.04 **amd64 and arm64** [d][a][s]; Windows 10 (VS2019) amd64 | RHEL 9 amd64 | https://docs.ros.org/en/rolling/Releases/Release-Jazzy-Jalisco.html |
| Kilted | Ubuntu 24.04 amd64 + arm64; Windows | RHEL 9 | https://docs.ros.org/en/rolling/Releases/Release-Kilted-Kaiju.html |
| Lyrical | Ubuntu **26.04 Resolute** amd64 + arm64 [d][a]; Windows 11 amd64 [a] | RHEL 10 amd64 [d][a] | Ubuntu Noble 24.04 is only **Tier 3 (source build)** for Lyrical, "Early EOL per the platform EOL policy": https://docs.ros.org/en/rolling/Releases/lyrical/supported-platforms.html |

So **Lyrical cannot be installed from debs on Ubuntu 24.04**; it needs Ubuntu 26.04. Confirmed in the repo: `packages.ros.org/ros2/ubuntu/dists/resolute` only contains `ros-lyrical-*` (and build/dev tools); `noble` contains jazzy, kilted, rolling **[VERIFIED]**.

Ubuntu 26.04 (Resolute Raccoon) is out: "Ubuntu 26.04.1 LTS (Resolute Raccoon)" at https://releases.ubuntu.com/resolute/ ; Release file date 23 Apr 2026 at http://ports.ubuntu.com/ubuntu-ports/dists/resolute/InRelease **[VERIFIED]**. Ubuntu Noble is supported until 2029-06-01 (same Lyrical page above).

### 1.3 Verdict
- **Jazzy on Noble** is the only choice that has (a) a 2029 EOL, (b) arm64 debs for ROS and the whole TurtleBot3/Nav2/Cartographer/SLAM stack, and (c) a TurtleBot3 simulator that works on arm64 (new Gazebo).
- **Humble**: EOL May 2027 falls inside the Jan-May 2027 term, and the arm64 simulator problem in 3.4 is disqualifying.
- **Kilted**: already EOL (Nov 2026). Not an option.
- **Lyrical**: LTS and the long-term target, but TB3 binaries are incomplete today (3.3). Plan the move for the next offering.
- MathWorks side (now moot): ROS Toolbox "Recommended ROS 2 distribution" for R2025a-R2026b is Jazzy (Appendix A).

---------------------------------------------------------------------------------------------------

## 2. Gazebo pairing

From https://gazebosim.org/docs/latest/ros_installation/ (compatibility matrix, "recommended" = full tick):

| ROS 2 | Recommended Gazebo | Other (possible with effort) | Source of the Gazebo binaries |
|---|---|---|---|
| Humble | **Fortress** (LTS) | Harmonic (non-official `ros-humble-ros-gzharmonic` from packages.osrfoundation.org) | packages.ros.org |
| Jazzy | **Harmonic** (LTS) | none recommended | ROS vendor packages `ros-jazzy-gz-*-vendor` on packages.ros.org |
| Kilted | **Ionic** | Harmonic | ROS vendor packages |
| Lyrical | **Jetty** (LTS) | Harmonic, Ionic | ROS vendor packages |
| Rolling | Rotary (pre-release builds) | | |

Gazebo release dates / EOL (https://gazebosim.org/docs/latest/releases/): Fortress LTS Sep 2021 - **May 2027**; Harmonic LTS Sep 2023 - **May 2029**; Ionic Sep 2024 - **Dec 2026 (EOL)**; Jetty LTS Sep 2025 - **May 2031**; "M" Mar 2027 - Dec 2028; Rotary rolling.

Gazebo Classic (gazebo11): "long term support with an end-of-life on **January 29, 2025**" (https://gazebosim.org/docs/latest/gazebo_classic_migration/). It is EOL; there are no `ros-jazzy-gazebo-ros-pkgs` / `ros-lyrical-gazebo-ros-pkgs` (verified MISSING in the indexes). Only Humble still ships Classic bindings.

The Jazzy release notes state the policy: "For every ROS 2 release, there will be a recommended, supported Gazebo release ... For Jazzy Jalisco, the recommended Gazebo release will be Harmonic" and introduce `gz_*_vendor` packages: https://docs.ros.org/en/rolling/Releases/Release-Jazzy-Jalisco.html

### 2.1 arm64 binaries for Gazebo + ros_gz **[VERIFIED]** from the repo indexes (2026-12-16)

| ROS | pkg | amd64 | arm64 |
|---|---|---|---|
| Jazzy (noble) | `ros-jazzy-ros-gz` / `-ros-gz-sim` / `-ros-gz-bridge` / `-ros-gz-image` / `-ros-gz-interfaces` | 1.0.25-1 | 1.0.25-1 |
| Jazzy | `ros-jazzy-gz-sim-vendor` (Harmonic gz-sim) | 0.0.13-1 | 0.0.13-1 |
| Kilted (noble) | `ros-kilted-ros-gz` | 2.1.19-1 | 2.1.19-1 |
| Lyrical (resolute) | `ros-lyrical-ros-gz` (3.0.12-1), `ros-lyrical-gz-sim-vendor` (0.4.8-1) | yes | yes |
| Humble (jammy) | `ros-humble-ros-gz` (0.244.27-1; Fortress) | yes | yes |
| Humble | `ros-humble-gazebo-ros-pkgs`, `-gazebo-ros`, `-gazebo-plugins` (Classic) | yes | **MISSING** |

The Jazzy `ros-jazzy-ros-gz-sim` and `ros-jazzy-gz-sim-vendor` Depends fields reference only `ros-jazzy-gz-*-vendor` and Ubuntu libs (no osrfoundation packages) **[VERIFIED]** from the arm64 Packages index. So the Dockerfile does not need `packages.osrfoundation.org` or the `gz-harmonic` install used in the ROBOTIS e-manual.

Note the ROBOTIS Jazzy e-manual installs `gz-harmonic` from osrfoundation (https://raw.githubusercontent.com/ROBOTIS-GIT/emanual/master/_includes/en/platform/turtlebot3/quick_start/quickstart_jazzy.md). That is unnecessary in a container if `ros-jazzy-ros-gz` is installed.

---------------------------------------------------------------------------------------------------

## 3. TurtleBot3

### 3.1 Official branches (GitHub API, 2026-12-16)
| Repo | Branches |
|---|---|
| ROBOTIS-GIT/turtlebot3 | `humble`, `jazzy`, **`lyrical`**, `main`, `noetic` |
| ROBOTIS-GIT/turtlebot3_simulations | `humble`, `jazzy`, `main`, `noetic`, `feature-gazebo-sim-migration`, `feature-autorace-2025` (no `lyrical`; rosdistro points Lyrical at `main`) |
| ROBOTIS-GIT/turtlebot3_msgs | `humble`, `jazzy`, `main`, `noetic` |

https://api.github.com/repos/ROBOTIS-GIT/turtlebot3/branches , .../turtlebot3_simulations/branches , .../turtlebot3_msgs/branches **[VERIFIED]**. `turtlebot3` branches were all pushed today (main merge "feature-bump-2.4.1" 2026-12-16); `turtlebot3_simulations` last pushed 2025-07-14, `turtlebot3_msgs` 2025-06-20.

E-manual (https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/ ; source https://github.com/ROBOTIS-GIT/emanual/blob/master/docs/en/platform/turtlebot3/quick_start/quick_start.md): tabs are **Humble / Jazzy / Noetic only**. No Lyrical, no Kilted. The intro text is stale ("Currently, ROS 1 Noetic and ROS 2 Humble are officially supported ... extend support to Jazzy by Q2" with a "Jazzy(soon)" column), but the Jazzy tab exists and says "tested on the Ubuntu 24.04 linux distribution running ROS 2 Jazzy Jalisco". The e-manual master last commit is 2026-08-10. Feature chart for Jazzy: Teleop/SLAM/Navigation/Simulation available; Manipulation, Home Service, Autonomous Driving marked X (although binaries for `turtlebot3-manipulation`/`-autorace`/home-service exist for Jazzy in the repo).

### 3.2 Binary packages on packages.ros.org **[VERIFIED]** (index parse, 2026-12-16)

| Package | Humble jammy amd64 | Humble arm64 | **Jazzy noble amd64** | **Jazzy arm64** | Kilted | Lyrical resolute amd64 / arm64 |
|---|---|---|---|---|---|---|
| `ros-<d>-turtlebot3` (meta) | 2.3.7 | 2.3.7 | **2.3.7** | **2.3.7** | 2.3.7 | **MISSING** |
| `-turtlebot3-msgs` | 2.4.0 | 2.4.0 | **2.4.0** | **2.4.0** | 2.4.0 | 2.4.0 / 2.4.0 |
| `-turtlebot3-simulations` | 2.3.8 | **MISSING** | **2.3.7** | **2.3.7** | 2.3.7 | 2.3.7 / 2.3.7 |
| `-turtlebot3-gazebo` | 2.3.8 | **MISSING** | **2.3.7** | **2.3.7** | 2.3.7 | 2.3.7 / 2.3.7 |
| `-turtlebot3-fake-node` | 2.3.8 | 2.3.8 | 2.3.7 | 2.3.7 | 2.3.7 | 2.3.7 |
| `-turtlebot3-description / -node / -bringup / -teleop / -example / -navigation2 / -cartographer` | yes | yes | **yes** | **yes** | yes | **all MISSING in main repo** |
| `ros-<d>-navigation2`, `-nav2-bringup` | 1.1.20 | 1.1.20 | **1.3.14** | **1.3.14** | 1.4.2 | 1.5.3 / 1.5.3 |
| `ros-<d>-cartographer`, `-cartographer-ros` | yes | yes | **2.0.9004-1 / 2.0.9003-2** | **same** | yes | **MISSING** |
| `ros-<d>-slam-toolbox` | 2.6.10 | 2.6.10 | **2.8.5** | **2.8.5** | 2.9.0 | 2.10.0 |
| `ros-<d>-desktop`, `-desktop-full`, `-ros-base` | yes | yes | **0.11.0-1** | **0.11.0-1** | 0.12.0 | 0.13.0-3 |

(Every Jazzy row is identical on amd64 and arm64; also `ros-jazzy-turtlebot3-manipulation`, `-autorace`, `-applications`, `-home-service-challenge` exist for both.)

### 3.3 Lyrical status (why not now)
- rosdistro already lists `turtlebot3` for Lyrical at release 2.4.0-1 and `cartographer` 2.0.9004-3 / `cartographer_ros` 2.0.9003-3: https://raw.githubusercontent.com/ros/rosdistro/master/lyrical/distribution.yaml **[VERIFIED]**.
- The **main** apt repo (what `apt install` uses) has none of `ros-lyrical-turtlebot3-{bringup,node,description,teleop,navigation2,cartographer,example}`, nor `ros-lyrical-turtlebot3`, nor `ros-lyrical-cartographer*` **[VERIFIED]**.
- The **testing** repo (http://packages.ros.org/ros2-testing/ubuntu/dists/resolute/...) has 2.4.0-1 builds of bringup/node/description/teleop/navigation2/example for amd64 and arm64 (builds dated 2026-12-11..16) **but still no `turtlebot3_cartographer`, no `ros-lyrical-turtlebot3` meta and no `cartographer`/`cartographer-ros`** **[VERIFIED]**. So even after the next sync, Cartographer SLAM would be missing unless Cartographer for Lyrical gets built.
- Lyrical simulator packages (`turtlebot3-gazebo` 2.3.7-3) **are** in the main repo for both arches.
- I could not determine the date of the next ROS sync **[UNVERIFIED]**.

### 3.4 Humble arm64 blocker **[VERIFIED]**
Dry run (`apt-get install -s`) inside `ubuntu:22.04` `--platform linux/arm64` with the ROS repo configured:

```
apt-get install -s ros-humble-turtlebot3* ros-humble-gazebo*
The following packages have unmet dependencies:
 ros-humble-gazebo-dev : Depends: gazebo but it is not installable
                         Depends: libgazebo-dev but it is not installable
E: Unable to correct problems, you have held broken packages.
```
Plus `ros-humble-gazebo-ros-pkgs`, `-gazebo-ros`, `-gazebo-plugins`, `-turtlebot3-gazebo`, `-turtlebot3-simulations`, `-turtlebot3-manipulation-gazebo`, `-gazebo-ros2-control` are absent from the **arm64** ROS index. The current Dockerfile's `apt install 'ros-humble-gazebo*'` therefore cannot succeed on arm64. (Humble TB3 branch uses `gazebo_ros` + Classic: `turtlebot3_gazebo/package.xml` depends on `gazebo_ros_pkgs`; https://raw.githubusercontent.com/ROBOTIS-GIT/turtlebot3_simulations/humble/turtlebot3_gazebo/package.xml). I did not check whether packages.osrfoundation.org offers `gazebo` for jammy arm64 (my quick grep returned nothing, probably a path error) **[UNVERIFIED]**, but even if it did, the ROS `gazebo-ros-pkgs` debs for arm64 do not exist.

### 3.5 Jazzy simulator: new Gazebo, launch files and worlds **[VERIFIED]** from branch `jazzy` (identical to `main`)
https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/jazzy/turtlebot3_gazebo
- `turtlebot3_gazebo` 2.3.7 `package.xml` depends on `ros_gz_bridge`, `ros_gz_image`, `ros_gz_sim`, `gz_sim_vendor`, `gz_plugin_vendor`, `gz_math_vendor`. Launch files include `ros_gz_sim/launch/gz_sim.launch.py` (`gz_args: -r -s -v2 <world>` for the server, `-g -v2` for the GUI) and append models to `GZ_SIM_RESOURCE_PATH`.
- Launch files: `empty_world.launch.py`, `turtlebot3_world.launch.py`, `turtlebot3_house.launch.py`, `turtlebot3_dqn_stage1..4.launch.py`, `spawn_turtlebot3.launch.py`, `robot_state_publisher.launch.py`.
  **Not present in Jazzy (present in Humble):** `multi_robot.launch.py`, `multi_spawn_turtlebot3.launch.py`, `turtlebot3_autorace_2020.launch.py`.
- Worlds (`.world`, SDF 1.8): `empty_world`, `turtlebot3_world`, `turtlebot3_house`, `turtlebot3_dqn_stage1..4`, `turtlebot3_autorace_2020`.
- Model env var: `export TURTLEBOT3_MODEL=burger|waffle|waffle_pi` (e-manual Jazzy simulation page https://raw.githubusercontent.com/ROBOTIS-GIT/emanual/master/_includes/en/platform/turtlebot3/simulation/simulation_jazzy.md ): `ros2 launch turtlebot3_gazebo empty_world.launch.py`, `... turtlebot3_world.launch.py`, `... turtlebot3_house.launch.py`.
- SLAM: `ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True`; Nav2: `ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/map.yaml` (e-manual `slam_simulation_jazzy.md`, `nav_simulation_jazzy.md`).
- Humble simulator = Gazebo Classic (`gazebo_ros` launch files).
- **Message type change**: `params/turtlebot3_waffle_bridge.yaml` bridges `cmd_vel` as `geometry_msgs/msg/TwistStamped` (gz.msgs.Twist) in Jazzy. The e-manual Jazzy bring-up page says "From the Jazzy version, the `cmd_vel` topic uses the `TwistStamped` type." `turtlebot3_teleop` publishes `Twist` or `TwistStamped` depending on `ROS_DISTRO`. Any student/handout code publishing `Twist` to `/cmd_vel` will not move the robot in Jazzy.
- Runtime internet dependency: worlds `include` `https://fuel.gazebosim.org/1.0/OpenRobotics/models/Ground Plane` and `.../Sun` (and the house world downloads models on first launch per the e-manual). The Fuel cache can be pre-warmed at build time **[INFERENCE]** (not tested).
- Sensors: waffle / waffle_pi use an `imu`, a `gpu_lidar` and a normal `camera`; `burger_cam` uses `wideanglecamera`; world uses `gz-sim-sensors-system` with `ogre2`. There is no GPU in Docker Desktop on macOS, so rendering is Mesa software. A community post reports RTF ~0.0015 for a CPU-only headless run when a wide-angle camera is present (https://qiita.com/chinsa_evessa/items/1f193fe7ec94eb350abb , anecdote, different environment). **Whether waffle (camera + gpu_lidar) runs at usable speed in an arm64 container under Docker Desktop is UNVERIFIED and must be tested.** Gazebo docs: with no GPU OGRE "will revert to software rendering" (https://gazebosim.org/api/sim/9/headless_rendering.html).

### 3.6 Real robots note
The e-manual Jazzy SBC page installs "Ubuntu Server 24.04 for Raspberry Pi". If the lab robots currently run the Humble SBC image, check cross-distro compatibility (same `ROS_DOMAIN_ID`; message types for `cmd_vel` differ between the stacks) **[UNVERIFIED]**.

---------------------------------------------------------------------------------------------------

## 4. Base image / webtop (instructor scope A)

### 4.1 What linuxserver publishes today (ghcr.io registry API, 2026-12-16) **[VERIFIED]**
Tags (non-versioned, stripped of `-version-*`/`-lsN`) in `ghcr.io/linuxserver/`:
- `baseimage-kasmvnc`: `alpine317-321`, `arch`, `debianbookworm`, `debianbullseye`, `fedora37-41`, **`ubuntujammy`, `ubuntunoble`**. No `ubunturesolute`, no `latest` (by design: "There is no `latest` tag for any of our base images").
- `baseimage-selkies`: `alpine321-325`, `arch`, `debianbookworm`, `debiantrixie`, `el9`, `fedora42-45`, **`ubuntunoble`, `ubunturesolute`** (+ `dev`, `kali`, `master`).
- `webtop`: floating `latest` plus per-flavor tags `ubuntu-mate`, `ubuntu-xfce`, `ubuntu-kde`, `ubuntu-lxqt`, `ubuntu-i3`, `alpine-{xfce,kde,mate,i3,...}`, `arch-*`, `debian-*`, `fedora-*`; also legacy `ubuntu-mate-selkies`. `el-*` flavours deprecated 2026-05-07.

Maintenance state (GitHub API / READMEs):
| Image | State | Evidence |
|---|---|---|
| `baseimage-kasmvnc` (all) | **Superseded, no commits since 2025-07-12** ("Bot Updating Package Versions"); Selkies README: "These images replace our old base images at KasmVNC". No explicit deprecation banner on the `ubuntunoble` branch (README just points to master). | https://github.com/linuxserver/docker-baseimage-kasmvnc (branches `ubuntunoble`, `ubuntujammy`); https://github.com/linuxserver/docker-baseimage-selkies/blob/master/README.md |
| `baseimage-selkies:ubuntunoble` | **DEPRECATED, built for the last time 2026-06-21.** README: "DEPRECATION NOTICE: This image is deprecated. We will not offer support for this image and it will not be updated." Commits "deprecate Ubuntu Noble", "Disabling future builds" (2026-06-21). | https://github.com/linuxserver/docker-baseimage-selkies/blob/ubuntunoble/README.md ; commits API |
| `baseimage-selkies:ubunturesolute` | **Current / maintained** (README "Available Distros": Ubuntu -> `ubunturesolute`). Rebuilt 2026-12-12. | https://github.com/linuxserver/docker-baseimage-selkies/blob/master/README.md |
| `webtop:ubuntu-mate` etc. | Maintained; **Ubuntu flavours rebased to Resolute on 2026-04-07** ("07.04.26: Rebase Ubuntu images to Resolute"); `webtop:latest` rebased to "Ubuntu with Selkies 2.3.0" on 2026-12-04. Dockerfile `FROM ghcr.io/linuxserver/baseimage-selkies:ubunturesolute`. | https://github.com/linuxserver/docker-webtop (README changelog; branch `ubuntu-mate` Dockerfile) |

So **there is no maintained Ubuntu 24.04 linuxserver desktop base**, and no webtop flavour on Noble exists anymore (only frozen older tags).

### 4.2 Candidates with exact tags and digests **[VERIFIED]** (`docker buildx imagetools inspect` / registry API, 2026-12-16)
"Index" = the multi-arch manifest list digest to pin in `FROM`. Both amd64 and arm64 manifests exist for every row.

| Candidate | Tag(s) (all resolve to the same index) | Built | Index digest (`@sha256:...`) | linux/amd64 manifest | linux/arm64 manifest |
|---|---|---|---|---|---|
| **kasmvnc Noble** (Ubuntu 24.04.2) | `ubuntunoble`, `ubuntunoble-8076605d-ls70`, `ubuntunoble-version-8076605d` | 2025-07-12 | `c6d902c207d6e4a66ca41ce36dda549cd58a5bc8d353468b24b0cf780eb528c8` | `139962365ba29ae51727ae5d979b1a58ecf497463c6ffd5db24fa5a9e35d656e` | `a2dcafe8e89264b94755819033f01b5c698054f12932a23fc82c1540bdccc5c6` |
| kasmvnc Jammy (current Dockerfile base) | `ubuntujammy`, `ubuntujammy-b455693b-ls146`, `ubuntujammy-version-b455693b` | 2025-07-12 | `e12ec13bc247cb1fb79f4c265bb65e5a1356f0acc65a7fef6521bc58141dbd51` | `b5b8c3fcaa597deeb5deb8062b8e270980a61db7eddfc434e825d5313de46395` | `91cbc01eaa04710731a8b415b455ae108c0df9c26168c6e991a278bd39e275bf` |
| selkies Noble (DEPRECATED), final build | `ubuntunoble-7d132a8d-ls174`, `ubuntunoble-version-7d132a8d` | 2026-06-21 | `bdbdb9fa0b7505e6d8b4ed2a357e711b7bd53ab96e7f9f11a3d3bbfecafb3663` | `7129405ee9bb7177d316e45d3c93f5163d42f8ca380f07dd15522a615abade3c` | `ab5d8484863c39953987d5a5b869850a9f270d0c594e98d6ef9d7958f4d1c64d` |
| selkies Noble, floating tag (stale: still ls173) | `ubuntunoble`, `ubuntunoble-7d132a8d-ls173` | 2026-06-20 | `7cab02f9222937ad1e704cd904534d69a2300b2406af466241817be0ce1d0493` | `549dbe19733d877065547060cdba6b50d6619843c99ee243e2482f3dbe9ee636` | `5301d085488d261bd3206bb403f33142189f264fa364d34f7cca41f8ab8a8a31` |
| **selkies Resolute** (26.04) | `ubunturesolute`, `ubunturesolute-abb1f511-ls63`, `ubunturesolute-version-abb1f511` | 2026-12-12 (rebuilds often; will drift) | `55a97fdb00719e138039ccf77d7798cf7484666fc368c00d673869ee4f3109a0` | `d5e80d54569a468842720fcf6475e58543444104760aac79c31ebebbeee3dff9` | `68affef93ed4fc64eda81fd5ef96da79ea7ade99e3e7bdba441a40d5060c0151` |
| **webtop MATE** (26.04) | `ubuntu-mate`, `ubuntu-mate-5592b099-ls301`, `ubuntu-mate-version-5592b099` | 2026-12-15 | `3c866f6d9ea190368c2a555d14bb53589e394b102e64bd923acda934892e06b8` | `57254d3162a5f669708361107a6605b975bd978e7be723e26581ca56ff88f3cc` | `3756cd989259c816f387b52355d883bf1a05e4a8be1398567ba7293344c611ef` |
| webtop XFCE (26.04) | `ubuntu-xfce` (build 14282511-ls17) | 2026-12-15 | `eea1ac1fc08104b9d69684985c2e2d3795173573ce5c50e98b0c965450c4bf71` | `d6b15fcc3f2421664001761364de958ab7cfa931baceffa50d131c8f7ad8632c` | `81be6adc6d6388c985706ee3a9795e731a83cac9847718188d28321c35482ac1` |
| webtop `latest` ("Webtop", Selkies desktop shell) | `latest` (dce0b051-ls335) | 2026-12-15 | `a9e6d431e92f8c57b75bd599a96beb0e66438b07fd40d69c487b32d2a3d60c3f` | `77c7b19231cbac63c1a614d69f6db76cc72d65b025b2898016c14e67392ae62e` | `eb2dc365f7ca68f3c6ef153b0cfdda88bc25aac2e700102b0e545d1780c7100f` |
| webtop KDE (26.04) | `ubuntu-kde` (d860599b-ls198) | 2026-12-15 | `49cc87b8ca2c32191c21a8a920e166df21a56e6434104e4f72b900c003859502` | `a3c420eb9ccf281f185d13f3939bd9a0bc251d33e3469e0a8af88d70f6918666` | `f6f371130562d53bae6888b491c2154b15243e036c26660f0acf456e6acf18d6` |
| webtop LXQt (26.04) | `ubuntu-lxqt` (7c6722ff-ls9) | 2026-12-15 | `2d78c60f5a3dc5629c5c0c08ad09493747c09d75cfa816e17317c2ee414229dd` | `13eee4d2e08f6d68e07242fa25f35ea8fc4ab0bd17254078a3f6d2c37e28551d` | `2b7f819493dcba8327180ca117b00c7d62b1fa12e47568a0897d2460b21a1141` |
| webtop i3 (26.04) | `ubuntu-i3` (9cc7be19-ls305) | 2026-12-15 | `f720c61443b76e8417b66fdc786815bc95b7817344231bf54ce56d71c8e24e92` | `47d352d96770bafc6ba825ac05a743e314b0aa9857a0dea738ca70e89570fcfa` | `f492ec7956c21131027ae12dcfca31301d8f4623b0fd8860264bee9281a5aae0` |
| official `ubuntu:24.04` (for a DIY desktop) | `24.04` | | `b70dd3c4c01054b2d52f59986b17a9b070612a0a8eee1bc8a8dde885bd120e18` | `2cdbdced2e493da98397988c0b9d4da21e8d4e4294a9bda51ee17d2df95e246a` | `90aa95dc2dc1c90f4757324b71c82f19bcafc69e46b22ac44fa3aeef7541a563` |
| official `ubuntu:26.04` | `26.04` | | `a8417def3fc37c2d8cf513fe69ef871d415a45a27847779fae461c5047710edd` | `59ece4bf6b7ecc5850550e13c2703fd252715fa4b0108bddb402651f68274c4c` | `342e1ed93443c2aa3cc044a6aea80973526c163f0944115564890a18de7d2ace` |

Tag naming: `<flavour>-<hash8>-ls<N>` and `<flavour>-version-<hash8>` (e.g. `ubuntu-mate-5592b099-ls301`); the version-only tag can point to the latest ls build of that hash (as seen on selkies noble: `-version-7d132a8d` -> ls174 while floating `ubuntunoble` -> ls173). **Always pin `tag@sha256:<index digest>`.** Digest-first: https://docs.docker.com/reference/dockerfile/ ("`FROM <image>[@<digest>]`").

Sanity run of the pinned kasmvnc Noble digest on arm64 (QEMU on my Intel Mac) **[VERIFIED]**: `uname -m` = aarch64, `Ubuntu 24.04.2 LTS`, `dpkg --print-architecture` = arm64, `/usr/local/bin/Xvnc` and `/usr/sbin/nginx` present, `/kclient/public/icon.png` present, Python 3.12.3, `/etc/ssl/certs/ca-certificates.crt` present, s6 services: `svc-de svc-docker svc-kasmvnc svc-kclient svc-nginx svc-pulseaudio`, apt sources are the classic one-line `/etc/apt/sources.list` (`http://ports.ubuntu.com/ubuntu-ports/ noble ...`, with `deb-src` lines) + `/etc/apt/sources.list.d/docker.list` (download.docker.com).

### 4.3 Differences that matter for our Dockerfile
KasmVNC base (what the Dockerfile is written for; https://github.com/linuxserver/docker-baseimage-kasmvnc README):
- Ports 3000 (HTTP) / 3001 (HTTPS) via NGINX + kclient; env `CUSTOM_PORT`, `CUSTOM_HTTPS_PORT`, `CUSTOM_USER` (default abc), `PASSWORD`, `SUBFOLDER`, `TITLE`, `DRINODE`, `DISABLE_DRI`, `START_DOCKER`, `NO_DECOR`, `NO_FULL`; `HOME=/config`; `DISPLAY=:1` (Xvnc); user `abc` with `PUID/PGID` (default 911); s6-overlay v3 with `svc-de` running `/defaults/startwm.sh`-style session; passwordless sudo.
- Existing custom pieces (own `svc-sshd` s6 service, `x11vnc` on :1 / port 5901, `/kclient/public/icon.png`, `/config/home` symlink) keep working **[INFERENCE]**: same repo/branch layout, same s6 dirs (verified in the arm64 run above).
- **No GPU on Docker Desktop for Mac**, so the DRI options are irrelevant for Apple Silicon students.

Selkies base (documentation: https://docs.linuxserver.io/selkies/user-guide/configuration/ , /installation/ , /troubleshooting/ , /developer-guide/building-images/):
- No NGINX/kclient. Selkies serves directly. **Browse to `https://localhost:3001`** (self-signed cert generated in `/config/ssl/`, must be accepted). Port **3000 is plain HTTP "only for use behind a reverse proxy ... Browsing to it directly gives you a broken client, because the required browser APIs need a secure context"**; troubleshooting table: "Page loads, no video, or 'insecure context' errors | Browsing plain HTTP | Use https://host:3001". All student instructions that say `http://localhost:3000` would change (I did not test whether `localhost` is exempt) **[UNVERIFIED]**.
- Env: `PUID`, `PGID` (default 911), `TZ`, `CUSTOM_PORT/CUSTOM_HTTPS_PORT`, `CUSTOM_USER`, `PASSWORD`, `TITLE`, `SUBFOLDER`, `DRI_NODE` (encode GPU), `DRINODE` (render GPU), `AUTO_GPU`, `PIXELFLUX_WAYLAND` (true = Wayland compositor + Xwayland; false = X11 on bundled Xvfb), `SELKIES_DESKTOP`, `DISABLE_DRI3`, `NO_DECOR`, `NO_FULL`, plus many `SELKIES_*` (legacy names are auto-translated).
- `/config` is the in-container home of user `abc` ("portable across image flavors"); recommended `--shm-size=1gb`.
- Full desktops are launched by overriding `/defaults/startwm.sh` (X11) and `/defaults/startwm_wayland.sh`; that leaves Selkies' own window manager off. Reference: webtop `ubuntu-mate` (https://github.com/linuxserver/docker-webtop/blob/ubuntu-mate/Dockerfile and `root/defaults/startwm.sh`): installs `ubuntu-mate-desktop`, `mate-applets`, `mate-applet-brisk-menu`, `mate-terminal`, `pluma`, `ubuntu-mate-artwork`, `ubuntu-mate-default-settings`, `ubuntu-mate-icon-themes`, `xwayland`, `ayatana-indicator-application`..., removes `mate-power-manager`/`mate-screensaver` autostart; `startwm.sh` = `gsettings set org.mate.Marco.general compositing-manager false; exec dbus-launch --exit-with-session /usr/bin/mate-session`.
- s6-overlay v3 layout is the same (`/etc/s6-overlay/s6-rc.d/{init-*,svc-selkies,svc-docker,svc-app-exit,user}`), so a custom `svc-sshd` service is added the same way; `svc-de` becomes `svc-selkies`. Docker-in-Docker is downloaded on demand when `--privileged`.
- x11vnc on :1 only works in X11 mode (`PIXELFLUX_WAYLAND=false`) **[INFERENCE]**.

### 4.4 Build on webtop itself or on baseimage + our MATE layer?
- **Webtop** is attractive (MATE + Chromium + proot-apps, rebuilt daily) but: (a) all `ubuntu-*` flavours are Resolute (26.04), incompatible with Jazzy; (b) floating tags change daily (ls301 today), so only a digest pin is reproducible; (c) we'd inherit their defaults (Chromium, abc user, Selkies HTTPS on 3001) and must fight them for `me485`, SSH, `x11vnc`. Use webtop only as a **reference** for the MATE-on-Selkies recipe.
- **Baseimage + own MATE layer (current approach)**: recommended, as already done in the Dockerfile.
- Therefore the only questions are which base and which Ubuntu:
  1. Spring 2027 (Jazzy/Noble): **kasmvnc `ubuntunoble` pinned** (closest to current Dockerfile; frozen since July 2025; arm64 manifest verified). Alternative: selkies `ubuntunoble-7d132a8d-ls174` (frozen since June 2026, explicitly deprecated, requires the HTTPS 3001 change and a Selkies-style `startwm.sh`) - no advantage.
  2. Later (Lyrical/Resolute): `baseimage-selkies:ubunturesolute` + the webtop MATE recipe. This is the maintained path.
  3. Option "official `ubuntu:24.04` + our own KasmVNC/Selkies install": not researched in detail; most work, but it would remove the dependency on a frozen base. **[UNVERIFIED]**
- Security trade-off of a frozen base: OS packages are refreshed by our own `apt-get upgrade` (or the apt snapshot date); KasmVNC/nginx/kclient binaries inside the base stay at the July 2025 build. For a course container bound to `localhost`/lab network that is a judgement call; the compose file currently publishes ports 3000/3001/2222/5901 and mounts `/var/run/docker.sock`, which is far larger exposure than a stale KasmVNC. Recommend binding to `127.0.0.1` where possible.

---------------------------------------------------------------------------------------------------

## 5. VS Code (MATLAB part dropped)

- Microsoft's update endpoint redirects to the right architecture; the current Dockerfile uses `https://go.microsoft.com/fwlink/?LinkID=760868`, which redirects to `https://update.code.visualstudio.com/latest/linux-deb-x64/stable` = the **x64 (amd64) .deb only** **[VERIFIED]** (`curl -I`). On arm64 that installs a wrong-architecture package; this is why VS Code needs an arch switch.
- Per-arch download URLs (stable): `https://update.code.visualstudio.com/latest/linux-deb-x64/stable` and `.../linux-deb-arm64/stable` (also `linux-deb-armhf`). Version-pinned form `https://update.code.visualstudio.com/<version>/linux-deb-<x64|arm64>/stable` works **[VERIFIED]**: 1.151.0, 1.150.0 and 1.100.0 (arm64) all return 200 with a filename.
- Current stable **1.151.0** (commit `b0a88f1ae0e77a6c2f8c67a67ff4f514ab307a97`):
  - amd64: `code_1.151.0-1797318014_amd64.deb`, 263,091,182 bytes, **sha256 `052130651145c4e2d1fb95b56af56712cdba64059d3fba89025f3feb8b08cfd4`**
  - arm64: `code_1.151.0-1797317939_arm64.deb`, 236,761,386 bytes, **sha256 `60c4a8f639727b73e179e742841f3acb975606746a0f907fedb2c461753af607`**
  - Both sha256 values were computed by me from the downloaded files and match the `sha256hash` field of https://update.code.visualstudio.com/api/update/linux-deb-x64/stable/latest and `.../linux-deb-arm64/stable/latest` **[VERIFIED]**.
- The Microsoft apt repo carries both arches (docs: `Architectures: amd64,arm64`, https://code.visualstudio.com/docs/setup/linux) and keeps old versions: the `code` entries in https://packages.microsoft.com/repos/code/dists/stable/main/binary-{amd64,arm64}/Packages.gz go back to 1.77.3 (amd64) / 1.94.0 (arm64) and end with 1.149.0, 1.149.1, 1.150.0, 1.151.0 **[VERIFIED]**, so `apt-get install code=1.151.0-1797318014` (amd64) / `code=1.151.0-1797317939` (arm64) is an alternative pin.
- Non-interactive repo setup per docs: `echo "code code/add-microsoft-repo boolean true" | debconf-set-selections` before installing the .deb. The .deb "prompts to install the apt repository and signing key"; use `false` if you do not want the container to add the repo.
- Use BuildKit's automatic `ARG TARGETARCH` (`amd64`/`arm64`) to select `x64`/`arm64` (https://docs.docker.com/reference/dockerfile/ lists `TARGETARCH`). Python for students: noble ships Python 3.12.3 and `python3-venv` 3.12.3 (verified in the Ubuntu noble arm64/amd64 Packages indexes); the Dockerfile's `python3.10-venv` must become `python3-venv`.

---------------------------------------------------------------------------------------------------

## 6. Recommended stack, apt names, risks

### 6.1 Stack
| Layer | Value |
|---|---|
| Base image | `ghcr.io/linuxserver/baseimage-kasmvnc:ubuntunoble-8076605d-ls70@sha256:c6d902c207d6e4a66ca41ce36dda549cd58a5bc8d353468b24b0cf780eb528c8` (Ubuntu 24.04.2, amd64 + arm64) |
| Ubuntu archive | snapshot `20261201T000000Z` (section 7) |
| ROS 2 | Jazzy, ROS snapshot `jazzy/2026-11-16` (section 7) |
| Gazebo | Harmonic via `ros-jazzy-gz-*-vendor` (ROS repo) |
| TurtleBot3 | binaries `ros-jazzy-turtlebot3` 2.3.7-1noble.20261110.*, `-msgs` 2.4.0, `-simulations` 2.3.7; no source build required |
| Nav2 / SLAM | `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup` 1.3.14; `ros-jazzy-cartographer` 2.0.9004-1, `ros-jazzy-cartographer-ros` 2.0.9003-2; `ros-jazzy-slam-toolbox` 2.8.5 |
| VS Code | 1.151.0, arch-specific .deb with sha256 (section 5) |
| Python | Ubuntu 24.04 Python 3.12.3 |

### 6.2 Exact apt package names (all verified present for **both** amd64 and arm64 in packages.ros.org noble/jazzy)
```
ros-jazzy-desktop                    # 0.11.0-1
ros-jazzy-turtlebot3                 # meta: bringup, cartographer, description, example, navigation2, node, teleop
ros-jazzy-turtlebot3-msgs
ros-jazzy-turtlebot3-simulations     # meta: turtlebot3-fake-node + turtlebot3-gazebo
ros-jazzy-ros-gz                     # ros-gz-sim, -bridge, -image, -interfaces, -sim-demos (+ gz-sim-vendor etc.)
ros-jazzy-navigation2
ros-jazzy-nav2-bringup
ros-jazzy-cartographer
ros-jazzy-cartographer-ros
ros-jazzy-slam-toolbox               # optional
python3-colcon-common-extensions     # in ROS repo (and in the jazzy snapshot)
python3-argcomplete                  # Ubuntu noble main
python3-venv                         # replaces python3.10-venv
```
`apt-get install -s --no-install-recommends ros-jazzy-desktop 'ros-jazzy-turtlebot3*' ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-cartographer ros-jazzy-cartographer-ros python3-colcon-common-extensions python3-argcomplete` on **arm64 noble** returned `DRY-RUN OK`, 1767 packages to install **[VERIFIED]** (QEMU). The amd64 dry run was not completed; the index shows an identical package set. Avoid the `'ros-jazzy-turtlebot3*'` glob in the Dockerfile: it also pulls `-dbgsym` packages and the heavy `turtlebot3-applications`, `-yolo-object-detection`, `-autorace`, `-panorama`, `-follower` etc.; use the explicit names above.
MATE/support packages from the current Dockerfile all exist on noble for both arches (snapshot 20261201 Packages indexes): `ubuntu-mate-desktop 1.296`, `ubuntu-mate-artwork`, `ubuntu-mate-default-settings 24.04.4`, `ubuntu-mate-icon-themes`, `mate-applet-brisk-menu`, `mate-applets`, `mate-terminal`, `pluma`, `ayatana-indicator-application`, `x11vnc`, `openssh-server`, `gedit`, `python3-argcomplete`; and `ppa:mozillateam/ppa` has Firefox `162.0.1+build1-0ubuntu0.24.04.1~mt1` for noble amd64 **and** arm64 **[VERIFIED]**. The gsettings theme `Yaru-MATE-dark` was not checked **[UNVERIFIED]**.

### 6.3 Dockerfile content that must change with Jazzy/Gazebo Harmonic (from the current file)
- `ros-humble-*` -> `ros-jazzy-*`; `source /opt/ros/humble/setup.bash` -> jazzy.
- Delete the Gazebo Classic lines (`source /usr/share/gazebo/setup.bash`, the `GAZEBO_MODEL_PATH` block); the Jazzy launch files append `GZ_SIM_RESOURCE_PATH` themselves.
- Keep `ROS_DOMAIN_ID=30` and `TURTLEBOT3_MODEL=waffle`; `ros-jazzy-turtlebot3-gazebo` works with `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py`.
- VS Code arch switch; `python3.10-venv` -> `python3-venv`.
- Remove the MATLAB block (instructor decision).
- `/cmd_vel` is `TwistStamped` (course materials).

### 6.4 Risks
1. **Frozen base**: kasmvnc noble last built 2025-07-12; selkies noble deprecated 2026-06-21. Mitigation: digest pin; own `apt upgrade`/snapshot; plan the Resolute+Selkies move.
2. **Software rendering performance** of Gazebo Harmonic (ogre2 + `gpu_lidar` + camera) in an arm64 container with no GPU: untested. Mitigations if too slow: `empty_world`/burger (lidar only) for lessons, headless server (`gz sim -s`) + RViz, reduce sensor rates; check `--headless-rendering` (EGL, OGRE2 only). **Must be smoke-tested on a real Apple Silicon Mac before the term.**
3. **Humble -> Jazzy API/behaviour changes** for course material: `cmd_vel` TwistStamped; Gazebo Classic -> gz sim; launch files `multi_robot*` and `turtlebot3_autorace_2020` missing in Jazzy; world loading needs Fuel access.
4. **Jazzy snapshot key expiry 2027-06-01** (section 7).
5. Lyrical timing: TB3 binaries incomplete, Cartographer missing. Re-check `ros-lyrical-turtlebot3` and `ros-lyrical-cartographer-ros` before planning Fall 2027.
6. Cross-distro compatibility with physical TB3 robots if their SBCs run Humble [UNVERIFIED].
7. Building arm64 on an amd64 machine uses QEMU and takes very long (the arm64 apt dry run of the 1767-package set alone took several minutes under QEMU on my Intel Mac; the real install will be far longer). Prefer native arm64 builders: GitHub-hosted public-repo runners `ubuntu-24.04-arm` (arm64, 4 vCPU/16 GB for public repos) are listed at https://docs.github.com/en/actions/reference/runners/github-hosted-runners (private-repo availability/cost not checked [UNVERIFIED]).
8. Final size: the arm64 VS Code deb is 237 MB, ROS desktop + gz stack is large; budget disk accordingly [INFERENCE].

---------------------------------------------------------------------------------------------------

## 7. Reproducible / pinned builds (instructor scope B)

Goal: identical image when rebuilt at different times, "as much as possible". Bit-for-bit reproducibility is not achievable (file mtimes, `apt` logs, `/var/lib/dpkg`, random IDs); the practical target is **identical package versions**. The **best reproducibility artifact is the pushed multi-arch image itself** (tag `…:2027.01` plus its digest); rebuild only when intentionally updating.

### 7.1 Base image: `tag@sha256:<index digest>`
```
FROM ghcr.io/linuxserver/baseimage-kasmvnc:ubuntunoble-8076605d-ls70@sha256:c6d902c207d6e4a66ca41ce36dda549cd58a5bc8d353468b24b0cf780eb528c8
```
- Use the **index (manifest list) digest**, not a per-arch digest, so one `FROM` works for amd64 and arm64. Digest wins over the tag when both are present (Docker docs; the tag stays as documentation).
- Get it: `docker buildx imagetools inspect ghcr.io/linuxserver/baseimage-kasmvnc:ubuntunoble` (first line `Digest:`), or `curl -sI -H "Accept: application/vnd.oci.image.index.v1+json" -H "Authorization: Bearer $(curl -s 'https://ghcr.io/token?scope=repository:linuxserver/baseimage-kasmvnc:pull' | jq -r .token)" https://ghcr.io/v2/linuxserver/baseimage-kasmvnc/manifests/ubuntunoble | grep -i docker-content-digest`. The digests in 4.2 were obtained exactly this way.
- Pulling the digest on arm64 worked **[VERIFIED]**.
- Registry retention: linuxserver keeps the `-version-<hash>` / `-lsN` tags; digests of old builds stay pullable while those tags exist. For a frozen base this is stable; we should also mirror the base into our own registry (copy with `docker buildx imagetools create`) **[INFERENCE]**.
- Consider Renovate/Dependabot to propose digest bumps deliberately.

### 7.2 Ubuntu archive: snapshot.ubuntu.com
- Service: https://snapshot.ubuntu.com/ ("snapshots of the Ubuntu archive are available for any date and time after 1 March 2023 ... at least 2 years in the past"); snapshot ID format `YYYYMMDDTHHMMSSZ`; docs https://documentation.ubuntu.com/server/how-to/software/snapshot-service .
- **arm64 is covered**: `https://snapshot.ubuntu.com/ubuntu/<ID>/dists/noble-updates/main/binary-arm64/Packages.xz` returns 200 (1.5 MB) **[VERIFIED]**; the ports archive is mirrored under the same `/ubuntu/` path. (`https://snapshot.ubuntu.com/ubuntu-ports/...` returns 401, do not use.)
- Verified end-to-end (apt update + `apt-cache policy libc6`, arm64 and amd64, snapshot `20261201T000000Z`, which also worked for `20261115T000000Z`, `20240501T000000Z`, `20230301T000000Z` InRelease):
  - In a **stock `ubuntu:24.04`** (deb822 `ubuntu.sources`, apt 2.7.x) `apt-get update --snapshot 20261201T000000Z` works on both arches **provided `ca-certificates` is installed** (snapshot is https); without it apt just ignores the snapshot with warnings.
  - **Inside the linuxserver base** (classic one-line `/etc/apt/sources.list` with `deb-src` lines, plus `docker.list`), `apt-get --snapshot ...` and `APT::Snapshot` in `apt.conf.d` **abort** with `debmetaindex.cc:1350 ... Assertion 'List.back() == Deb' failed` (arm64, also after removing `deb-src` lines). **[VERIFIED]** Do not use `--snapshot`/`APT::Snapshot` there.
  - **Working method in the base [VERIFIED on arm64]**: rewrite sources to explicit snapshot URIs, drop `deb-src`:
    ```
    sed -E 's#https?://(ports|archive|security)\.ubuntu\.com/ubuntu(-ports)?/#https://snapshot.ubuntu.com/ubuntu/20261201T000000Z/#' /etc/apt/sources.list | grep -v -E '^(deb-src|#|$)' > /tmp/s && mv /tmp/s /etc/apt/sources.list
    ```
    (I tested the equivalent with the ports.ubuntu.com host on arm64: `apt-cache policy libc6` showed candidate `2.39-0ubuntu8.12` from `https://snapshot.ubuntu.com/ubuntu/20261201T000000Z noble-updates/main arm64`. The amd64 hosts `archive.ubuntu.com`/`security.ubuntu.com` rewrite was **not** tested inside the base, but the equivalent explicit deb822 snapshot source was tested on stock amd64 and worked.)
- Choose the snapshot date after the base's own build (July 2025) and before the build. Do **not** leave snapshot sources in the final image if students are expected to `apt upgrade` later (restore the original sources at the end of the build); otherwise they'd be stuck on Dec 2026 (no security updates).
- Pre-requisite: PPA (`ppa:mozillateam`), `download.docker.com` and Microsoft repos are not covered by the snapshot service.

### 7.3 ROS 2 apt: snapshots.ros.org vs main repo
- The main repo keeps **only the most recent version** of each package: "When a sync happens, the older versions of the updated packages are removed from the main repository and can no longer be installed" (https://docs.ros.org/en/jazzy/Installation/Snapshot-Repository.html). So version-pinned `apt install pkg=ver` against packages.ros.org is not reliable across rebuilds. Use snapshots.
- Snapshot URL format: `http://snapshots.ros.org/<distro>/<YYYY-MM-DD>/ubuntu` (apt `deb http://snapshots.ros.org/jazzy/2026-11-16/ubuntu noble main`; no `/ros2/` path). http only (https on that host has a cert-name mismatch); apt verifies the signature. Snapshots are only for LTS distros on Ubuntu, "taken for a ROS distribution's Ubuntu target platform and architectures"; I confirmed `Architectures: amd64 arm64 armhf i386` in the Release file and downloaded both `binary-amd64` and `binary-arm64` `Packages.gz` (4104 / 4098 entries; 4023 / 4017 `ros-jazzy-*`) **[VERIFIED]**. Also contains `python3-colcon-common-extensions`, `python3-rosdep`, `python3-vcstool`, `ros-dev-tools`; `python3-argcomplete` comes from Ubuntu.
- Available snapshots (http://snapshots.ros.org/<distro>/, 2026-12-16):
  - **jazzy**: 2024-10-18, 2024-11-21, 2024-12-23, 2025-01-20, 2025-04-30, 2025-05-23, 2025-08-20, 2025-11-19, 2026-01-28, 2026-04-13, 2026-06-18, 2026-09-11, 2026-10-05, **2026-11-16** (latest, created 2026-11-17)
  - humble: ..., 2026-08-07, 2026-09-14, 2026-10-12, 2026-11-16, 2026-11-23 (latest)
  - lyrical: 2026-05-22, 2026-06-08, 2026-06-23, 2026-08-07, 2026-08-19, 2026-09-18, 2026-10-05, 2026-12-04 (latest; has none of the missing TB3 packages)
  - A last snapshot `final` is taken at EOL.
- **Recommended: `jazzy/2026-11-16`.** All 9 key packages I compared (desktop, turtlebot3, -gazebo, -simulations, ros-gz, navigation2, nav2-bringup, cartographer-ros, gz-sim-vendor) have the **same versions as the live main repo today** on both arches **[VERIFIED]**.
- Verified on arm64 end-to-end **[VERIFIED]**: source file below, `apt-get update` fetched `http://snapshots.ros.org/jazzy/2026-11-16/ubuntu noble InRelease` and `noble/main arm64 Packages`; `apt-cache policy ros-jazzy-turtlebot3-gazebo` candidate `2.3.7-1noble.20261106.093806`; `apt-get install -s ros-jazzy-turtlebot3-simulations` OK.
```
# /etc/apt/sources.list.d/ros2-snapshots.sources
Types: deb
URIs: http://snapshots.ros.org/jazzy/2026-11-16/ubuntu
Suites: noble
Components: main
Signed-By: /etc/apt/keyrings/ros-snapshots-archive-keyring.gpg
```
- Key: the snapshot repo has **its own key**, not the one in `ros2-apt-source`. Fingerprint **`4B63 CF8F DE49 746E 98FA 01DD AD19 BAB3 CBF1 25EA`**, fetched with `curl -fsSL "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA" | gpg --dearmor -o /etc/apt/keyrings/ros-snapshots-archive-keyring.gpg` (docs command; run and fingerprint-checked by me on arm64). **That key reads `rsa3072 2018-11-19 [SC] [expires: 2027-06-01]`** **[VERIFIED]**. After 2027-06-01 apt will reject the repo (expired key) unless a renewed key is published. Recommendation: commit the verified keyring into the repo (so builds don't depend on keyserver availability) and re-check before 2027-06-01; keep a fallback of building from the already-pushed image. My dearmored keyring file had sha256 `2917845bafcabbf651ed70e967beb61ee467ae29292288c7ccd5d7d76e5f2a2f` (informational; a re-fetch could differ if the key gets new signatures).
- Retention: "Snapshots for released distributions are available for at least six months from their sync or end of life date" (docs FAQ). In practice jazzy snapshots from 2024-10-18 are still listed **[VERIFIED]**, but only the six-month floor is guaranteed. So the 2026-11-16 snapshot is guaranteed until at least ~2027-05-16 and then probably but not certainly. Again: push the built image.
- Snapshots "do not receive bug fixes or security updates" and "ABI compatibility between snapshots is not tested" (same page).
- **rosdep/rosdistro pin**: syncs are tagged in the rosdistro repo as `<distro>/<date>`; `https://raw.githubusercontent.com/ros/rosdistro/jazzy/2026-11-16/index-v4.yaml` returns 200 **[VERIFIED]** (tags `jazzy/2026-09-11`, `jazzy/2026-10-05`, `jazzy/2026-11-16` exist). Pin with `~/.config/rosdistro/config.yaml` (`index_url: https://raw.githubusercontent.com/ros/rosdistro/jazzy/2026-11-16/index-v4.yaml`) and `sed` of `/etc/ros/rosdep/sources.list.d/20-default.list` (`ros/rosdistro/master` -> `ros/rosdistro/jazzy/2026-11-16`), per the docs, only if students run `rosdep`.
- **ros2-apt-source .deb vs old ros.key**: current official method installs the `ros2-apt-source` package (latest release **1.3.0**, 2026-09-10; assets `ros2-apt-source_1.3.0.{jammy,noble,resolute}_all.deb`; https://github.com/ros-infrastructure/ros-apt-source/releases). It ships `/usr/share/keyrings/ros2-archive-keyring.gpg` and `/usr/share/ros-apt-source/ros2.sources` (symlinked from `/etc/apt/sources.list.d/ros2.sources`) and auto-updates repo config (that is the opposite of pinning). The old method (what the Dockerfile uses) is `curl .../rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg` + a `deb [signed-by=...] http://packages.ros.org/ros2/ubuntu noble main` line; that key is `rsa4096 2019-05-30 [SC] [expires: 2030-06-01]`, fingerprint `C1CF 6E31 E6BA DE88 68B1 72B4 F42E D6FB AB17 C654`, `Open Robotics <info@osrfoundation.org>` **[VERIFIED]**. `ros2-apt-source_1.3.0.noble_all.deb` sha256 `f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296`. **For a pinned build use neither for the install; use the snapshot source above** (the main repo key is only needed if you also want the live repo). The `ros.key` fetch from `rosdistro/master` should be avoided anyway (moving ref).

### 7.4 Gazebo packages
- With Jazzy, Gazebo Harmonic comes entirely from the ROS repo (vendor packages), so the ROS snapshot pins it. **No `packages.osrfoundation.org` source is needed** (section 2.1). If you did add it (e.g. `gz-harmonic` per the e-manual), I did not find or test any snapshot mechanism for it **[UNVERIFIED]**; avoid.

### 7.5 VS Code
Pin by version URL **and** sha256 (section 5). Sketch:
```
ARG VSCODE_VERSION=1.151.0
ARG TARGETARCH
RUN case "$TARGETARCH" in \
      amd64) A=x64;   S=052130651145c4e2d1fb95b56af56712cdba64059d3fba89025f3feb8b08cfd4 ;; \
      arm64) A=arm64; S=60c4a8f639727b73e179e742841f3acb975606746a0f907fedb2c461753af607 ;; \
      *) echo "unsupported arch $TARGETARCH" >&2; exit 1 ;; esac && \
    curl -fsSL -o /tmp/code.deb "https://update.code.visualstudio.com/${VSCODE_VERSION}/linux-deb-${A}/stable" && \
    echo "${S}  /tmp/code.deb" | sha256sum -c - && \
    echo "code code/add-microsoft-repo boolean false" | debconf-set-selections && \
    apt-get install -y /tmp/code.deb && rm /tmp/code.deb
```
(untested as a whole; the URLs and sha256 were verified individually). Alternative: `apt-get install code=1.151.0-1797318014` (amd64) / `code=1.151.0-1797317939` (arm64) from the Microsoft repo. Updating = bump version + both sha256 together (the sha256 for a new version comes from `https://update.code.visualstudio.com/api/update/linux-deb-<x64|arm64>/stable/latest`). Unversioned `latest` or the `go.microsoft.com/fwlink` URLs are not reproducible.

### 7.6 Python / pip
- Student requirements: the current Dockerfile installs no pip packages. If any are added: noble's Python 3.12 is "externally managed" (PEP 668), so use a venv (`python3 -m venv /opt/venv`) and a `requirements.txt` with `==` pins, ideally `pip install --require-hashes -r requirements.txt` generated with `pip-compile --generate-hashes` or `uv pip compile --generate-hashes`; pin per-arch if packages ship platform-specific wheels. PyPI keeps old versions (barring yanks/removals). Python system packages and ROS Python deps come from apt (pinned via snapshots). **[INFERENCE: general practice, not tested here]**

### 7.7 Other unpinned inputs in the current Dockerfile (what cannot be pinned by the above)
| Input | Issue | Suggested fix |
|---|---|---|
| `ppa:mozillateam/ppa` Firefox | Launchpad PPAs have no snapshot service; PPA retention of superseded builds not verified | Accept drift, or drop Firefox (VS Code is the main app), or download a tarball by version+sha256 **[UNVERIFIED]** |
| `curl .../ros/rosdistro/master/ros.key`, `microsoft.asc`, `docker-templates/master/.../webtop-logo.png` | Moving refs / network at build | Vendor into repo (`root/`) or pin to a commit SHA |
| `download.docker.com` apt source in the base | Not snapshotted; only matters if the build installs Docker | Don't `apt upgrade` Docker packages, or remove `docker.list` |
| Gazebo Fuel models (Ground Plane, Sun, house world assets) | Fetched at runtime from `fuel.gazebosim.org` | Pre-download into the Fuel cache at build **[INFERENCE]** |
| `apt-get upgrade` in the first RUN | Defeats pinning if run against live archive | Run it **after** switching to the snapshot sources, or remove |
| Build timestamps / apt logs / `dpkg` status order | Image bits differ even with identical packages | Accept; tag and store the built image |
| Security updates | Pinned = frozen. Snapshots (ROS and Ubuntu) get no updates | Pick the snapshot date at build time, rebuild between terms; for a 5-month course keep one snapshot for the term; optionally a deliberate mid-term bump of the Ubuntu snapshot only for `-security` |

### 7.8 Build/publish recommendation
- Build multi-arch with `docker buildx build --platform linux/amd64,linux/arm64 --push -t <registry>/<name>:<term-tag> .`; record the resulting index digest and tell students to `docker pull <registry>/<name>:<term-tag>` (no local build) so everyone has the identical bits. Native arm64 builders (e.g. GitHub `ubuntu-24.04-arm`) avoid QEMU slowness.
- Pass build args for all pins (`BASE_DIGEST`, `UBUNTU_SNAPSHOT=20261201T000000Z`, `ROS_SNAPSHOT=2026-11-16`, `VSCODE_VERSION=1.151.0`) and echo them into an image label for traceability.

---------------------------------------------------------------------------------------------------

## 8. Items I could not verify (explicit list)
1. Real runtime of Gazebo Harmonic + TB3 (waffle, `gpu_lidar`, camera) in an **arm64 container with software rendering** (Docker Desktop on Apple Silicon): not run. Performance/RTF unknown.
2. Whether the full image (MATE + KasmVNC + ROS Jazzy) boots end-to-end on arm64 and a browser session works: only the base image digest was pulled and inspected on arm64.
3. amd64 `apt-get -s` dry run for the Jazzy package set (arm64 done; indexes identical) and the amd64-host variant of the Ubuntu snapshot `sed` rewrite inside the linuxserver base.
4. When/if packages.ros.org main will receive `ros-lyrical-turtlebot3*` and `ros-lyrical-cartographer*` (testing repo status only).
5. Retention of snapshots.ros.org beyond the documented six months; renewal of the snapshot key expiring 2027-06-01.
6. Whether `http://localhost:3000` is usable on Selkies images (docs say broken; not tested). Selkies-specific details are from docs.linuxserver.io, current (Resolute) variant; the deprecated Noble variant used an older Selkies configuration (its image env shows `SELKIES_ENCODER=x264enc,jpeg`) - not evaluated.
7. Whether packages.osrfoundation.org provides `gazebo` for jammy arm64 (my grep returned nothing; likely a path error) - irrelevant for Jazzy.
8. The apt version / exact cause of the `APT::Snapshot` assertion crash in the linuxserver Noble base.
9. Launchpad retention policy for `ppa:mozillateam/ppa`.
10. Exact Humble EOL day (sources say "May 2027").
11. `Yaru-MATE-dark` theme package presence on noble; `gsettings` calls in the Dockerfile.
12. Compatibility of a Jazzy remote PC with lab robots running Humble SBC images.
13. GitHub arm64 runner availability/cost for private repositories.
14. Not-researched alternative: official `ubuntu:24.04` + own KasmVNC/Selkies install.

---------------------------------------------------------------------------------------------------

## 9. Verification log (commands run today)
- Parsed `Packages.gz` for jammy/noble/resolute x amd64/arm64 from http://packages.ros.org/ros2/ubuntu and resolute testing http://packages.ros.org/ros2-testing/ubuntu; parsed the jazzy snapshot `Packages.gz` from http://snapshots.ros.org/jazzy/2026-11-16/ubuntu/dists/noble/main/.
- `docker run --platform linux/arm64 ubuntu:24.04` / `ubuntu:22.04` apt dry runs (Jazzy OK, Humble gazebo FAILED), snapshot tests (Ubuntu + ROS), key checks; `docker run` of the pinned kasmvnc Noble digest on arm64.
- `docker buildx imagetools inspect` / ghcr.io registry API for all digests in section 4.2 and tag lists.
- GitHub API for branches/commits (ROBOTIS-GIT/*, linuxserver/*, ros/rosdistro, ros-infrastructure/ros-apt-source); raw launch/params/package.xml of turtlebot3_simulations.
- curl of update.code.visualstudio.com URLs + sha256 of downloaded debs.

---------------------------------------------------------------------------------------------------

## Appendix A: MATLAB facts already collected before the scope change (no further MATLAB research done)
- MATLAB Linux requirements (R2026b page) list **Intel/AMD x86-64 processors only** (no arm64): https://www.mathworks.com/support/requirements/matlab-linux.html
- ROS Toolbox recommended ROS 2 distro: **Jazzy for R2025a-R2026b**, Humble for R2023b-R2024b; Ubuntu 24.04 is "recommended" for R2025b+: https://www.mathworks.com/help/ros/gs/ros-system-requirements.html
- Not relevant any more since MATLAB is dropped.

## Appendix B: Source index
- ROS: https://www.ros.org/reps/rep-2000.html , https://docs.ros.org/en/rolling/Releases.html , https://docs.ros.org/en/rolling/Releases/Release-{Lyrical-Luth,Jazzy-Jalisco,Humble-Hawksbill,Kilted-Kaiju,Makoa-Mata-mata}.html , https://docs.ros.org/en/rolling/Releases/lyrical/{supported-platforms,release-timeline}.html , https://docs.ros.org/en/jazzy/Installation/Snapshot-Repository.html , https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html , http://snapshots.ros.org/ , https://github.com/ros-infrastructure/ros-apt-source/releases , https://raw.githubusercontent.com/ros/rosdistro/master/lyrical/distribution.yaml
- Gazebo: https://gazebosim.org/docs/latest/ros_installation/ , https://gazebosim.org/docs/latest/releases/ , https://gazebosim.org/docs/latest/gazebo_classic_migration/ , https://gazebosim.org/api/sim/9/headless_rendering.html
- TurtleBot3: https://github.com/ROBOTIS-GIT/turtlebot3 , .../turtlebot3_simulations , .../turtlebot3_msgs , https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/ , https://github.com/ROBOTIS-GIT/emanual (`_includes/en/platform/turtlebot3/{quick_start,simulation}/*_jazzy.md`)
- linuxserver: https://github.com/linuxserver/docker-baseimage-kasmvnc , https://github.com/linuxserver/docker-baseimage-selkies (+ branch `ubuntunoble` README), https://github.com/linuxserver/docker-webtop , https://docs.linuxserver.io/selkies/ , ghcr.io/linuxserver/{baseimage-kasmvnc,baseimage-selkies,webtop}
- Ubuntu: https://releases.ubuntu.com/resolute/ , https://snapshot.ubuntu.com/ , https://documentation.ubuntu.com/server/how-to/software/snapshot-service
- VS Code: https://code.visualstudio.com/docs/setup/linux , https://update.code.visualstudio.com/api/update/linux-deb-{x64,arm64}/stable/latest , https://packages.microsoft.com/repos/code
- Docker: https://docs.docker.com/reference/dockerfile/ ; GitHub runners: https://docs.github.com/en/actions/reference/runners/github-hosted-runners
- Community (anecdotal): https://qiita.com/chinsa_evessa/items/1f193fe7ec94eb350abb


---------------------------------------------------------------------------------------------------

## Addendum (final decisions, 2026-12-17)

The research above was written before the implementation; this is what was built.

### Chosen stack and pins (all in the `Dockerfile` as `ARG`s / `LABEL`s)
- **ROS 2 Jazzy / Ubuntu 24.04 (Noble) / Gazebo Harmonic (`gz sim`, via `ros_gz`)**, native **amd64 + arm64**. MATLAB dropped (the courses are Python-only).
- Base: `ghcr.io/linuxserver/baseimage-kasmvnc:ubuntunoble-8076605d-ls70@sha256:c6d902c207d6e4a66ca41ce36dda549cd58a5bc8d353468b24b0cf780eb528c8` (frozen: linuxserver no longer builds Noble desktop bases).
- Ubuntu archive snapshot `20261201T000000Z` (URI rewrite to `https://snapshot.ubuntu.com/ubuntu/<ts>/`, not `apt --snapshot`, which crashes in this base); ROS snapshot `2026-11-16` (`http://snapshots.ros.org/jazzy/2026-11-16/ubuntu`, vendored key in `keys/`); live apt sources restored at the end of the build.
- VS Code `1.151.0` (.deb per arch, sha256-pinned); Firefox `162.0.1` (Mozilla tarball per arch, sha256-pinned); PyPI only `transform3d==0.0.4` (hash-pinned); Gazebo Fuel models pre-cached (Ground Plane 5, Sun 3, Construction Cone 3, Fire Hydrant 3); course uses `sklearn.cluster.HDBSCAN` (apt scikit-learn 1.4.1), not the PyPI `hdbscan`.
- `docker/patch-tb3-sim.sh` (build step 6b): Waffle camera 1920x1080@30 Hz -> 640x480@15 Hz, physics step 1 ms -> 4 ms (`real_time_update_rate` 1000 -> 250) in all stock TB3 worlds. Build fails if the stock values are not found; a student `apt upgrade` of `ros-jazzy-turtlebot3-gazebo` would revert it (`sudo wsu-patch-tb3-sim` re-applies).
- Later on 2026-12-17 (`gazebo-performance.md` section 10): Waffle lidar 10 -> 5 Hz; camera bridged `lazy: true` (rendered only while a node subscribes; `image_bridge` removed; compressed sub-topics gone); Nav2 `collision_monitor` `scan.source_timeout` 0.2 -> 0.5 s on all TurtleBot3 models.
- Image size: about 3.07 GiB to pull (amd64), 10.3 GB unpacked; arm64 content 3.01 GB.

### Measured real-time factor before the lazy camera and 5 Hz lidar (software rendering, amd64 image)

Superseded for the current image: the current numbers are in the README "Performance notes" and in `gazebo-performance.md` section 10.
Output of `tests/bench_rtf.sh` with its default settings (3 interleaved rounds, 30 s windows after a 25 s warm-up, container limited to 8 CPUs), run with nothing else on the machine: Intel MacBook Pro (Core i9-9980HK, 8 cores/16 threads, 32 GB), Docker Desktop VM with 14 CPUs / 15.9 GiB, image `wsu-ros:jazzy-amd64`; Gazebo-window rows use Xvfb.

| Simulation | RTF median (min-max) | runs |
|---|---|---|
| `floating_camera`, `headless:=true resolution:=half` (960x540) | 0.97 (0.97-0.98) | 3 |
| `floating_camera`, `headless:=true` (1920x1080) | 0.80 (0.79-0.80) | 3 |
| TurtleBot3 **waffle**, `turtlebot3_house`, no Gazebo window (server only) | 0.38 (0.37-0.38) | 3 |
| TurtleBot3 **waffle**, `turtlebot3_house`, with the Gazebo window | 0.36 (0.35-0.36) | 3 |
| TurtleBot3 **burger**, `turtlebot3_house`, with the Gazebo window | 0.86 (0.86-0.87) | 3 |

Earlier measurements were taken while other builds were running on the same Docker VM and came out up to about 2x lower (waffle house 0.22-0.23, floating camera at full resolution 0.62, burger 0.45; also the 0.054 -> 0.074 waffle/house/window A/B figures quoted in the comments of the Dockerfile and `docker/patch-tb3-sim.sh` for the 1 ms -> 4 ms physics step). Only the ratios of those A/B measurements are meaningful; use the table above for absolute numbers. Apple Silicon has not been measured: run `tests/bench_rtf.sh` there to compare.

### Builds and tests
- amd64 first full build about 36 min (apt upgrade 277 s, ROS 1163 s, desktop 537 s, VS Code 149 s, Firefox 40 s); loading the image into Docker Desktop about 28 min.
- arm64 under QEMU on an Intel Mac: about 3.5 h for a complete build (apt upgrade 39 min, ROS 117 min, desktop/tools 47 min, VS Code 7 min); a late-layer rebuild takes about 42 s. A native arm64 builder (Apple Silicon Mac or an arm64 CI runner) is the practical way to produce arm64 archives.
- `tests/platform` (image sanity, ROS round trips, headless Gazebo camera + lidar, offline TB3 world, Fuel cache, TB3 patch): 111 passed on amd64 and on arm64 (QEMU).
- arm64 desktop smoke test (QEMU): KasmVNC answers on :3000, MATE session runs as `me485`, ROS environment, `code` 1.151.0, `firefox` 162.0.1.
- Acceptance runs on the final repo state, amd64, all markers (platform, camera, me583, me485 incl. slow): **228 passed, 0 failed, 0 skipped, 360 s**; per area: platform 111, camera 39, me583 51, me485 27.
- Earlier acceptance runs (before the owners' fixes): amd64 213/213 (also `--network none -m "not slow"`: 198/198); arm64 QEMU found two failures, both fixed afterwards and re-verified by their owners on arm64: (1) `motion_from_E` returned -T on arm64 because its cheirality test could not tell T from -T and the sign followed the architecture-dependent LAPACK SVD sign convention; (2) Nav2 was shut down by the lifecycle manager (`collision_monitor` heartbeat missed for 4 s on the emulated CPU); the ME485 launch wrapper now sets `bond_timeout` (default 20 s, 0 disables).

### Open items
- **Apple Silicon hardware not measured:** all performance numbers are amd64 on an Intel Mac; arm64 was tested only under QEMU (functional, not performance).
- **ROS snapshot signing key (`keys/ros-snapshots-archive-keyring.gpg`) expires 2027-06-01:** rebuilds after that date need a renewed key (`keys/README.md`); built images are not affected. The live ROS key in the image expires 2030-06-01.
- **Frozen base image:** the kasmvnc Noble base and the Noble Selkies base are deprecated upstream; only Ubuntu 26.04 (Resolute) / Selkies is maintained, which is also the natural path to ROS Lyrical (TB3 binaries and cartographer were not yet available on 2026-12-16).
- Ubuntu and ROS packages are frozen at the snapshot dates (no security updates until the image is rebuilt with newer pins).
- A student `apt upgrade` of `ros-jazzy-turtlebot3-gazebo` reverts the TB3 sim patch.
- Default credentials (`me485`/`me485`), ports published on all interfaces and a mounted `docker.sock` in `docker-compose.yml`: trusted networks only.

### Addendum 2 (2026-12-17): KasmVNC server and remote desktop
- The base's KasmVNC 1.3.3 (LSIO builds master commit `e0473187`, 2024-12-11; the Humble-era `ubuntujammy` base pins the same commit) segfaults in `rfb::VNCServerST::writeUpdate` right after a browser connects to a freshly started desktop (about 45% of connects within 2 s of the web server coming up, about 17% at 12 s; real Chrome and headless Chromium; a crash restarts the whole MATE session). KasmVNC **1.5.2** (noble .deb per architecture, pinned by sha256, Dockerfile step 6d, only `Xvnc` and the web client are taken) gave 0 crashes in 30 early connects, a 20-minute Gazebo soak and an arm64 (QEMU) boot; Xvnc used about 21% less CPU than 1.3.3 in the same Gazebo-window workload (24.4% against 31.1% of one core).
- Chrome's clipboard-permission prompt (client setting `clipboard_seamless=true` from the base's page) is unchanged on 1.5.2; it covers the top-left of the desktop until answered (README, Installation step 3 and Clipboard section). The setting was deliberately not changed.
- KasmVNC + MATE was kept after measuring xrdp and lighter window managers: [remote-desktop-eval.md](remote-desktop-eval.md).
