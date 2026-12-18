# Remote desktop evaluation: KasmVNC vs xrdp, MATE vs a lighter desktop

*Instructor's proposal: use xrdp and a much lighter window manager (no shadows/transparency) to free CPU for Gazebo/ROS. Measured on the amd64 image, Intel i9-9980HK, Docker Desktop VM with 14 CPUs / 16 GiB, TurtleBot3 waffle in `turtlebot3_house` with the Gazebo window visible. Throw-away images `wsu-rdp-eval:*`; the repo and the real images were untouched. **Decision (2026-12-17): keep KasmVNC 1.5.2 + MATE (option A); the 1.5.2 overlay is Dockerfile step 6d.** The harness, Dockerfiles, raw results and screenshots mentioned below were throw-away working files of the evaluation and are not kept in this repository; section 8 lists what they were so the study can be redone.*

## 1. Summary

**Bottom line: do not switch protocol or window manager to gain simulation speed; there is nothing to gain. Keep KasmVNC 1.5.2 + MATE for Spring 2027. Switching to xrdp is a legitimate maintenance decision (it drops the frozen linuxserver base), not a performance one.**

1. **Where the CPU goes (student-like workload, KasmVNC 1.5.2 + MATE, 4 CPUs).** Gazebo server 1.72 cores (53 %) + Gazebo GUI window 1.41 cores (43 %) + ROS bridges 0.08 (3 %) = 97 %. Display server (Xvnc) 0.02 core (0.5 %, stationary robot) to 0.10 core (3 %, continuously moving viewport). The MATE session (marco, panel, caja, applets), nginx/kclient, pulseaudio, x11vnc, sshd together: ≤ 0.01 core. An idle connected desktop costs ≤ 0.003 core. Compositing is already off (shadows/transparency do not exist today), so a lighter WM has nothing to remove.
2. **No measurable RTF difference.** 4-CPU medians (3 interleaved rounds): no desktop 0.285, KasmVNC+MATE 0.282, KasmVNC+XFCE 0.280, xrdp+MATE 0.289, xrdp+XFCE 0.284, xrdp+IceWM 0.290; moving-viewport runs 0.295 / 0.279 / 0.321; 8 CPUs 0.334 / 0.291 / 0.325; saturated 2 CPUs 0.170 / 0.179 / 0.177 (no desktop / KasmVNC+MATE / xrdp+XFCE). Run-to-run scatter of the windowed simulation (±0.04–0.08) is larger than any difference. CPU accounting bounds the possible loss: display server + protocol take 0.02–0.10 core, i.e. ≤ 3 % of a 2- or 4-CPU container.
3. **What *does* free CPU: the Gazebo window.** Server-only (no GUI window) gives +13–16 % RTF at 4 CPUs (windowed 0.285–0.295 → 0.332) and +48 % at 2 CPUs (0.170 → 0.252), and removes ≈ 1.0–1.4 cores of GUI rendering; the Gazebo window itself only updates ≈ 4 frames/s on CPU rendering, so no remote-desktop protocol limits it.
4. **xrdp, measured.** Works on noble (xrdp 0.9.24 + xorgxrdp, no `/init`): Gazebo GUI, RViz2, VS Code, MATE/XFCE/IceWM, native two-way clipboard, live resize, reconnect to the same session all verified (FreeRDP client). Versus KasmVNC 1.5.2: server CPU for Gazebo load 0.09 vs 0.02 core (static) / 0.09 vs 0.10 (moving); under full-motion video 0.27–0.29 vs 0.39–0.41 core at 29.6 vs 23 fps; key-to-pixel latency ≈ 125 ms vs 150–180 ms on loopback; client CPU 0.11 vs 0.3 core (moving) and 0.008 vs 0.05–0.06 core (idle). Small, real, irrelevant to RTF.
5. **Lighter desktops.** XFCE/IceWM vs MATE under the same protocol: same CPU; RAM −15 to −40 MiB for XFCE, −145 MiB for IceWM (xrdp arm); login work the same for XFCE, −6 CPU-s for IceWM. IceWM works (menu, toolbar with terminal/files/VS Code) but looks dated and its clock costs 0.006 core; XFCE is the closest in function to MATE.
6. **Dropping the frozen linuxserver base is feasible** (`wsu-rdp-eval:lite`: official `ubuntu:24.04` digest + snapshot apt + xrdp + XFCE + sshd + tini + 12-line supervisor, 898 MB, all working), roughly 60–80 Dockerfile lines and 2 small scripts (section 6). It costs students a client install (macOS: Windows App), a new connection recipe and certificate prompt, and removes the browser-only workflow and the clipboard-permission workaround (section 5).

Recommended order of choices (section 7): **A** keep KasmVNC 1.5.2 + MATE (recommended); **B** KasmVNC + lighter WM — no benefit, skip; **C** xrdp + XFCE — only if the maintainers want off the frozen base, as a planned project with Windows/macOS/arm64 tests; **D** "both" in one image — possible but not worth it (two desktops, or a slower RDP-to-VNC bridge). If the instructor's real goal is simulation speed, tell students to run Gazebo **without the window** (RViz for viewing), use the burger when no camera is needed, and give Docker more CPUs.

## 2. Method

**Machine.** Intel MacBook Pro (i9-9980HK, 8 cores/16 threads), Docker Desktop VM with 14 CPUs / 16 GiB, amd64 images only. No other test workload ran during the measurements. (A few unrelated idle containers were running on the VM during the later extra runs, 0–5 % of one CPU; the hygiene check below shows no load on the pinned CPUs.)

**Images (all throw-away, repo untouched).**
- `wsu-rdp-eval:amd64` = `wsu-ros-kasm152:test` (the shipped `wsu-ros:jazzy-amd64` + KasmVNC **1.5.2** Xvnc/web overlay) + `xrdp 0.9.24-4ubuntu0.1`, `xorgxrdp 0.9.19`, XFCE 4.18, IceWM 3.4.5, xdotool/xterm/ffplay helpers. One image serves every arm, so the Gazebo/ROS stack is byte-identical across arms.
- `wsu-rdp-eval:client` = Debian trixie + Chromium + FreeRDP 3 (`xfreerdp3`) + Xvfb: the client renders into its own virtual display.
- `wsu-rdp-eval:lite` = official `ubuntu:24.04@sha256:b70dd3c4…` + xrdp + XFCE + sshd + tini (proof that the linuxserver base can go, section 6).

**Arms.** `xvfb` = no desktop, no client (the method of `tests/bench_rtf.sh`: Gazebo window on a bare Xvfb), `kasm-{mate,xfce}` = shipped startup (`/init`, s6, nginx, kclient, Xvnc 1.5.2, x11vnc) with `startwm.sh` swapped for MATE (the shipped file, compositing already off by the gschema override) or XFCE (xfwm4, `use_compositing=false`), `xrdp-{mate,xfce,icewm}` = `xrdp-sesman` + `xrdp` + xorgxrdp as the only display stack (no s6/nginx/kclient/Xvnc/x11vnc), session script `startwm.sh` per desktop. IceWM has no compositor; XFCE and MATE have it off.

**Isolation.** Server container `--cpuset-cpus 0-3` (4-CPU matrix), `0-7` (8-CPU confirmation), `0-1` (extra); client container `--cpuset-cpus 8-13` and `--network container:<server>` (so the browser really uses `http://localhost:3000`, RDP uses `localhost:3389`). A fresh server+client pair per run; rounds interleave the configs (`xvfb, kasm-mate, kasm-xfce, xrdp-mate, xrdp-xfce, xrdp-icewm`, then again).

**Client.** KasmVNC: Chromium 1600x900 in kiosk mode on Xvfb (software rendering; the clipboard-permission prompt is pre-granted by a Chromium policy, see trade-offs); the browser resizes the remote screen to its viewport (1598x898 observed). xrdp: `xfreerdp3 /size:1600x900 /network:lan +clipboard`, which negotiates RemoteFX (xrdp 0.9.24 has no H.264/GFX).

**Workload and metrics per run** (`bench.py`; all numbers were in `results/runs_*.jsonl`, not kept):
1. idle desktop: 30 s window of per-process CPU after the session settled (40 s) with the client connected;
2. key-to-pixel latency of a remote `xterm` (12 keystrokes via client-side `xdotool`, 60 Hz `x11grab` of the xterm's first text line in the client's own Xvfb, timestamps on frame arrival), idle desktop;
3. synthetic full-motion stress: `ffplay testsrc2` 960x640 @ 30 fps inside the remote desktop, 20 s CPU window + frames/s seen by the client (30 Hz grab, distinct consecutive frames);
4. **Gazebo**: stock `ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py` (waffle, window visible) started as `me485` inside the session, wait for `/stats`, 25 s warm-up, then one 30 s window: **RTF** = Δsim time / Δreal time from `gz topic -e -t /stats` (same method as `tests/bench_rtf.sh`) and, over the same window, per-process CPU of the server container (`/proc/*/stat` utime+stime grouped by command line), the container's cgroup CPU, the client container's CPU and the VM-wide per-CPU busy time;
5. frames/s the client displays (15 s), key-to-pixel latency under load, screenshot.

CPU numbers are in **cores** (CPU-seconds per wall second; 1.0 = one fully busy CPU). RTF is the median of the interleaved rounds (min–max in brackets). The Gazebo robot is stationary (no teleop), as in `bench_rtf.sh`; the "moving viewport" runs (section 3.5) orbit the camera continuously.

**Contamination check.** For every run the VM-wide busy time of the pinned CPUs is compared with the container's own CPU; extra busy cores flag a run as contended (section 3.8). No run had positive extra load on the *server* CPUs beyond +0.04 core (three runs show a *negative* extra of −0.15…−0.33, an artefact of how /proc/stat classifies idle/iowait time, not contamination); two 4-CPU runs have 0.3–0.4 extra busy cores on the *client* CPUs (which have 6 CPUs and use ≈ 0.1 core) and are kept (removing them changes no median conclusion).

**Known limits.** Loopback networking (no bandwidth/latency; the real Docker Desktop port-forwarder on the host is not measured); the browser client is software-rendered (a student's GPU browser is cheaper); FreeRDP is not `mstsc`/Windows App (codec negotiation may differ); only amd64 was measured; the VM's 14 vCPUs are hyper-threads of an 8-core host, so "server CPUs" and "client CPUs" may share physical cores.

## 3. Results

### 3.1 Where the CPU goes today (question 1)

Student-like workload: stock `turtlebot3_house` launch, waffle, Gazebo window visible, robot stationary, a browser connected to KasmVNC 1.5.2 + MATE, shipped startup (s6, nginx, kclient, Xvnc, x11vnc). Median of the interleaved runs; cores = CPU-seconds per second.

**8 CPUs given to the container (n=2)**

| process group | cores | % of container |
|---|---|---|
| gz sim server | 2.208 | 54.7 % |
| gz sim GUI | 1.683 | 41.7 % |
| ROS bridges/rsp/launch | 0.119 | 2.9 % |
| Xvnc (KasmVNC) | 0.021 | 0.5 % |
| other MATE session | 0.003 | 0.1 % |
| x11vnc | 0.002 | 0.0 % |
| nginx / kclient(node) | 0.001 | 0.0 % |
| **container total** | **4.04** | |
| *client container (not part of the above)* | *0.076* | |

**4 CPUs (n=3)**

| process group | cores | % of container |
|---|---|---|
| gz sim server | 1.717 | 53.2 % |
| gz sim GUI | 1.404 | 43.5 % |
| ROS bridges/rsp/launch | 0.084 | 2.6 % |
| Xvnc (KasmVNC) | 0.017 | 0.5 % |
| x11vnc | 0.001 | 0.0 % |
| other MATE session | 0.001 | 0.0 % |
| nginx / kclient(node) | 0.001 | 0.0 % |
| **container total** | **3.23** | |
| *client container (not part of the above)* | *0.065* | |

For comparison, **xrdp + XFCE, 4 CPUs (n=3)**:

| process group | cores | % of container |
|---|---|---|
| gz sim server | 1.723 | 51.9 % |
| gz sim GUI | 1.414 | 42.6 % |
| xrdp daemon+sesman+chansrv | 0.086 | 2.6 % |
| ROS bridges/rsp/launch | 0.085 | 2.6 % |
| Xorg (xorgxrdp) | 0.008 | 0.2 % |
| **container total** | **3.32** | |
| *client container (not part of the above)* | *0.103* | |

**Reading.** The Gazebo server (≈ 53 %) and the Gazebo GUI window (≈ 42 %) are ≈ 95 % of everything the container does; the ROS nodes/bridges are ≈ 3 %. The display server (KasmVNC's Xvnc) is ≈ 0.5 %, and the whole MATE session (marco, mate-panel, caja, applets), nginx + kclient, pulseaudio, x11vnc and sshd together are below 0.5 % (≤ 0.01 core). There is no "desktop" cost to give back: with compositing off, the session processes are idle even while Gazebo redraws. The browser's own decoding (Chromium, 0.07 core here) runs on the *student's* machine, outside the container; inside Docker Desktop's VM it would share the host but not the VM's CPUs.

Gazebo never uses all the CPUs it is given: about 3.2 cores of 4 (server 1.7 + GUI 1.4) and about 4.0–4.2 of 8 (server 2.2–2.3 + GUI 1.7). [INFERENCE: the server, GUI and render threads wait for each other, so spare CPU does not turn into simulation speed.] Doubling the CPUs from 4 to 8 raises the windowed RTF only from ≈ 0.29 to ≈ 0.33, and CPU freed from the desktop (≤ 0.1 core) is a rounding error next to that.

### 3.2 4-CPU matrix (the CPU-starved case), 3 interleaved rounds

| config | n | RTF median (min–max) | RTF per run (r1, r2, r3) | server total cores | client total cores | Gazebo server | Gazebo GUI | display server+protocol | WM/panel/session (non-Gazebo) | client frames/s changed |
|---|---|---|---|---|---|---|---|---|---|---|
| xvfb | 3 | 0.285 (0.137–0.320) | 0.137, 0.285, 0.320 | 3.24 (3.11–3.24) | n/a | 1.72 (1.67–1.72) | 1.43 (1.35–1.44) | 0.000 (0.000–0.000) | 0.004 (0.003–0.004) | n/a |
| kasm-mate | 3 | 0.282 (0.275–0.323) | 0.275, 0.282, 0.323 | 3.23 (3.21–3.23) | 0.07 (0.06–0.07) | 1.72 (1.71–1.72) | 1.40 (1.39–1.41) | 0.019 (0.018–0.020) | 0.001 (0.001–0.002) | 6.8 (6.0–7.7) |
| kasm-xfce | 3 | 0.280 (0.238–0.317) | 0.280, 0.317, 0.238 | 3.25 (3.22–3.28) | 0.06 (0.06–0.07) | 1.73 (1.72–1.75) | 1.42 (1.40–1.42) | 0.020 (0.020–0.022) | 0.000 (-0.001–0.001) | 6.4 (2.3–6.9) |
| xrdp-mate | 3 | 0.289 (0.237–0.302) | 0.289, 0.302, 0.237 | 3.30 (3.26–3.30) | 0.10 (0.09–0.10) | 1.71 (1.69–1.72) | 1.41 (1.39–1.41) | 0.090 (0.087–0.092) | 0.001 (0.001–0.004) | 3.6 (3.3–3.7) |
| xrdp-xfce | 3 | 0.284 (0.265–0.284) | 0.284, 0.265, 0.284 | 3.32 (3.32–3.32) | 0.10 (0.10–0.10) | 1.72 (1.72–1.73) | 1.41 (1.41–1.42) | 0.095 (0.092–0.095) | 0.001 (-0.002–0.001) | 3.7 (2.3–3.8) |
| xrdp-icewm | 3 | 0.290 (0.284–0.292) | 0.292, 0.284, 0.290 | 3.30 (3.28–3.31) | 0.10 (0.10–0.10) | 1.70 (1.69–1.72) | 1.42 (1.41–1.42) | 0.090 (0.090–0.092) | 0.004 (0.003–0.005) | 4.4 (4.3–4.6) |

*Columns:* "server total" = the server container's CPU (cgroup) in the 30 s window; "Gazebo server/GUI" = the `gz sim -s` / `gz sim -g` processes; "display server+protocol" = Xvnc + nginx/kclient + x11vnc + pulseaudio (KasmVNC arms) or xrdp + sesman + chansrv + Xorg (xrdp arms); "WM/panel/session" = the remainder (it also contains the harness's own sampler); "client frames/s changed" = distinct consecutive frames per second in the client's own Xvfb (30 Hz grab). For KasmVNC this counter is inflated by lossy-then-lossless refinement of the same picture (section 3.5), so it is *not* a quality measure; for the full-motion stress test (section 3.7) it is meaningful.

Per-process CPU during the Gazebo window (cores, median of the 3 runs):

| process group | xvfb | kasm-mate | kasm-xfce | xrdp-mate | xrdp-xfce | xrdp-icewm |
|---|---|---|---|---|---|---|
| gz sim server | 1.717 | 1.717 | 1.726 | 1.710 | 1.723 | 1.696 |
| gz sim GUI | 1.425 | 1.404 | 1.420 | 1.408 | 1.414 | 1.419 |
| ROS bridges/rsp/launch | 0.087 | 0.084 | 0.085 | 0.084 | 0.085 | 0.084 |
| xrdp daemon+sesman+chansrv | 0.000 | 0.000 | 0.000 | 0.082 | 0.086 | 0.082 |
| Xvnc (KasmVNC) | 0.000 | 0.017 | 0.018 | 0.000 | 0.000 | 0.000 |
| Xorg (xorgxrdp) | 0.000 | 0.000 | 0.000 | 0.008 | 0.008 | 0.008 |
| Xvfb (client display) | 0.004 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| icewm | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.004 |

Client container, same window:

| process group | xvfb | kasm-mate | kasm-xfce | xrdp-mate | xrdp-xfce | xrdp-icewm |
|---|---|---|---|---|---|---|
| xfreerdp |  | 0.000 | 0.000 | 0.066 | 0.072 | 0.072 |
| chromium |  | 0.062 | 0.060 | 0.000 | 0.000 | 0.000 |
| Xvfb (client display) |  | 0.001 | 0.001 | 0.030 | 0.032 | 0.031 |

### 3.3 8-CPU confirmation, 2 interleaved rounds

| config | n | RTF median (min–max) | RTF per run (r1, r2, r3) | server total cores | client total cores | Gazebo server | Gazebo GUI | display server+protocol | WM/panel/session (non-Gazebo) | client frames/s changed |
|---|---|---|---|---|---|---|---|---|---|---|
| xvfb | 2 | 0.334 (0.314–0.354) | 0.354, 0.314 | 4.13 (4.10–4.15) | n/a | 2.26 (2.25–2.28) | 1.74 (1.74–1.75) | 0.000 (0.000–0.000) | 0.005 (0.005–0.005) | n/a |
| kasm-mate | 2 | 0.291 (0.253–0.329) | 0.253, 0.329 | 4.04 (3.92–4.16) | 0.08 (0.07–0.08) | 2.21 (2.13–2.29) | 1.68 (1.64–1.73) | 0.024 (0.023–0.024) | 0.004 (0.002–0.005) | 6.5 (6.3–6.6) |
| xrdp-xfce | 2 | 0.325 (0.313–0.336) | 0.313, 0.336 | 4.22 (4.21–4.23) | 0.11 (0.11–0.12) | 2.26 (2.25–2.27) | 1.73 (1.73–1.74) | 0.103 (0.102–0.104) | 0.001 (0.001–0.001) | 3.6 (3.3–3.8) |

Per-process CPU (cores, median of 2):

| process group | xvfb | kasm-mate | xrdp-xfce |
|---|---|---|---|
| gz sim server | 2.263 | 2.208 | 2.262 |
| gz sim GUI | 1.742 | 1.683 | 1.735 |
| ROS bridges/rsp/launch | 0.117 | 0.119 | 0.119 |
| xrdp daemon+sesman+chansrv | 0.000 | 0.000 | 0.093 |
| Xvnc (KasmVNC) | 0.000 | 0.021 | 0.000 |
| Xorg (xorgxrdp) | 0.000 | 0.000 | 0.009 |
| Xvfb (client display) | 0.005 | 0.000 | 0.000 |
| other MATE session | 0.000 | 0.003 | 0.000 |

### 3.4 Extra runs: 2 CPUs (fully saturated), Gazebo window vs server-only, OpenMP environment


#### OpenMP env of the linuxserver base (4 CPUs, Xvfb, no desktop): image ENV OMP_WAIT_POLICY=PASSIVE GOMP_SPINCOUNT=0 vs unset

| config | srv CPUs | n | RTF median (min–max) | RTF per run | container cores | Gazebo server | Gazebo GUI | display server+protocol |
|---|---|---|---|---|---|---|---|---|
| xvfb | 0-3 | 2 | 0.300 (0.294–0.306) | 0.294, 0.306 | 3.24 | 1.73 | 1.43 | 0.000 |
| xvfb-noomp | 0-3 | 2 | 0.240 (0.172–0.308) | 0.172, 0.308 | 3.17 | 1.69 | 1.39 | 0.000 |

#### 2 CPUs (saturated): no desktop vs KasmVNC+MATE vs xrdp+XFCE

| config | srv CPUs | n | RTF median (min–max) | RTF per run | container cores | Gazebo server | Gazebo GUI | display server+protocol |
|---|---|---|---|---|---|---|---|---|
| xvfb | 0-1 | 2 | 0.170 (0.170–0.171) | 0.170, 0.171 | 1.99 | 0.96 | 0.97 | 0.000 |
| kasm-mate | 0-1 | 2 | 0.179 (0.175–0.184) | 0.175, 0.184 | 2.00 | 0.98 | 0.91 | 0.051 |
| xrdp-xfce | 0-1 | 2 | 0.177 (0.170–0.184) | 0.170, 0.184 | 2.00 | 0.95 | 0.93 | 0.060 |

#### Gazebo window vs server-only, 4 CPUs

| config | srv CPUs | n | RTF median (min–max) | RTF per run | container cores | Gazebo server | Gazebo GUI | display server+protocol |
|---|---|---|---|---|---|---|---|---|
| xvfb | 0-3 | 3 | 0.285 (0.137–0.320) | 0.137, 0.285, 0.320 | 3.24 | 1.72 | 1.43 | 0.000 |
| xvfb-nogui | 0-3 | 2 | 0.332 (0.332–0.333) | 0.332, 0.333 | 2.20 | 2.14 | 0.00 | 0.000 |

#### Gazebo window vs server-only, 2 CPUs

| config | srv CPUs | n | RTF median (min–max) | RTF per run | container cores | Gazebo server | Gazebo GUI | display server+protocol |
|---|---|---|---|---|---|---|---|---|
| xvfb | 0-1 | 2 | 0.170 (0.170–0.171) | 0.170, 0.171 | 1.99 | 0.96 | 0.97 | 0.000 |
| xvfb-nogui | 0-1 | 2 | 0.252 (0.252–0.253) | 0.253, 0.252 | 1.63 | 1.58 | 0.00 | 0.000 |


**Reading.**
- **2 CPUs is the truly saturated case** (the container uses 1.99–2.00 of 2.00 cores, 0.17–0.18 RTF). Display server + protocol take 0.05 core (KasmVNC) and 0.06 core (xrdp) — at most **2.5–3 %** of the container — and the RTF of the three arms is indistinguishable: 0.170/0.171 (no desktop), 0.175/0.184 (KasmVNC + MATE), 0.170/0.184 (xrdp + XFCE). By CPU accounting the most a desktop+protocol could cost here is ≈ 3 % of RTF (≈ 0.005), below the pair spread.
- **The lever that does matter is the Gazebo window itself.** Running the same stock world with the server only (no GUI, as `bench_rtf.sh`'s `waffle_house_server`) frees ≈ 1.0–1.4 cores and raises RTF from 0.285 (median of the 3 windowed runs; 0.295 pooling all 8 windowed Xvfb runs) → **0.332** at 4 CPUs (+13–16 %) and from 0.170 → **0.252** at 2 CPUs (+48 %); the server-only runs repeat to ±0.001 while the windowed runs scatter ±0.04–0.08 (run-to-run spread is a property of the GUI, not of the desktop or protocol).
- **OpenMP env of the linuxserver base** (`OMP_WAIT_POLICY=PASSIVE GOMP_SPINCOUNT=0`, would be lost on another base): 4-CPU Xvfb, 2 rounds each: 0.294/0.306 with vs 0.172/0.308 without. One slow run, one equal run: no consistent effect; re-measure on any new base.

### 3.5 Moving viewport (camera orbit) at 4 CPUs

The stock Gazebo scene is almost static (stationary robot), which flatters any remote-desktop protocol. This series repeats the 4-CPU Gazebo run while a driver orbits the camera continuously (middle-button drag in circles inside the 3D viewport, driven from the user's side: the client's Xvfb for KasmVNC/xrdp, the local Xvfb for the reference), so the whole viewport changes all the time. 3 rounds; every reported run passed the contamination check (8 earlier runs that overlapped another project's load on the VM were discarded and re-run, see 3.8).

| config | n | RTF median (min–max) | RTF per run (r1, r2, r3) | server total cores | client total cores | Gazebo server | Gazebo GUI | display server+protocol | WM/panel/session (non-Gazebo) | client frames/s changed |
|---|---|---|---|---|---|---|---|---|---|---|
| xvfb | 3 | 0.295 (0.282–0.337) | 0.295, 0.282, 0.337 | 3.26 (3.26–3.28) | n/a | 1.72 (1.70–1.72) | 1.46 (1.45–1.48) | 0.000 (0.000–0.000) | 0.013 (0.009–0.014) | n/a |
| kasm-mate | 3 | 0.279 (0.268–0.332) | 0.268, 0.279, 0.332 | 3.29 (3.28–3.32) | 0.32 (0.25–0.35) | 1.69 (1.68–1.73) | 1.41 (1.41–1.44) | 0.098 (0.093–0.101) | 0.001 (-0.000–0.003) | 13.7 (13.2–15.3) |
| xrdp-xfce | 3 | 0.321 (0.246–0.323) | 0.246, 0.323, 0.321 | 3.25 (3.24–3.31) | 0.11 (0.11–0.12) | 1.68 (1.68–1.70) | 1.42 (1.39–1.45) | 0.088 (0.083–0.096) | 0.001 (-0.003–0.002) | 5.7 (5.5–6.1) |

Per-process CPU (cores, median):

| process group | xvfb | kasm-mate | xrdp-xfce |
|---|---|---|---|
| gz sim server | 1.716 | 1.690 | 1.678 |
| gz sim GUI | 1.464 | 1.413 | 1.415 |
| Xvnc (KasmVNC) | 0.000 | 0.093 | 0.000 |
| ROS bridges/rsp/launch | 0.082 | 0.081 | 0.079 |
| xrdp daemon+sesman+chansrv | 0.000 | 0.000 | 0.078 |
| Xorg (xorgxrdp) | 0.000 | 0.000 | 0.010 |
| Xvfb (client display) | 0.009 | 0.000 | 0.000 |
| nginx / kclient(node) | 0.000 | 0.005 | 0.000 |
| s6 / sshd / cron / sudo | 0.004 | 0.000 | 0.000 |

Client container:

| process group | xvfb | kasm-mate | xrdp-xfce |
|---|---|---|---|
| chromium |  | 0.292 | 0.000 |
| xfreerdp |  | 0.000 | 0.068 |
| Xvfb (client display) |  | 0.015 | 0.037 |
| s6 / sshd / cron / sudo |  | 0.007 | 0.007 |

**Reading.** With the viewport in constant motion, display server + protocol cost **≈ 0.10 core (KasmVNC 1.5.2: Xvnc 0.093 + nginx/kclient 0.005) and ≈ 0.09 core (xrdp: 0.078 + Xorg 0.010)** — 3 % of a 4-CPU container either way, ≈ 5x the static scene's KasmVNC cost, ≈ the same as xrdp's static cost. The RTF of the three arms is again the same (0.295 / 0.279 / 0.321 medians; 0.246–0.337 overall), and orbiting does not raise the Gazebo processes' CPU (GUI 1.41–1.46 cores with or without it). On the client side Chromium decoding costs 0.29–0.35 core against FreeRDP's 0.11.

**Why the protocol cost stays small: the window itself is slow.** On a bare local Xvfb with 4 CPUs the Gazebo window produces only ≈ **3.5–3.9 distinct frames per second** (3.93 static, 3.53 orbiting; ground truth, `results/gz_fps_truth.json`), because its CPU rendering is the bottleneck. xrdp delivered 3.3–6.1 changed frames/s to the client (≈ the same: it forwards what Gazebo draws); KasmVNC's counter reads 6.8 (static) and 13–15 (orbit), more than Gazebo draws — so those extra "changes" are not new content [INFERENCE: KasmVNC sends a lossy image first and a lossless refinement of the same area afterwards]. The practical point: at 4 frames/s of a 570x490 viewport (≈ 1 Mpixel/s) neither protocol is ever near a limit; the synthetic stress test (18 Mpixel/s) is 15x that. A student looking at Gazebo's own 4 fps is limited by Gazebo, not by the remote desktop.

### 3.6 Idle desktop, login cost, RAM (4 CPUs)

| config | n | server total | display server + protocol | session/WM (everything else) | client total |
|---|---|---|---|---|---|
| xvfb | 3 | 0.000 (0.000–0.000) | 0.000 (0.000–0.000) | 0.000 (0.000–0.000) | n/a |
| kasm-mate | 3 | 0.003 (0.003–0.003) | 0.002 (0.002–0.002) | 0.001 (0.001–0.001) | 0.060 (0.057–0.061) |
| kasm-xfce | 3 | 0.002 (0.002–0.002) | 0.001 (0.001–0.001) | 0.001 (0.001–0.001) | 0.050 (0.042–0.052) |
| xrdp-mate | 3 | 0.001 (0.001–0.001) | 0.000 (0.000–0.000) | 0.001 (0.001–0.001) | 0.009 (0.009–0.009) |
| xrdp-xfce | 3 | 0.000 (0.000–0.000) | 0.000 (0.000–0.000) | 0.000 (0.000–0.000) | 0.008 (0.007–0.010) |
| xrdp-icewm | 3 | 0.007 (0.006–0.007) | 0.000 (0.000–0.001) | 0.006 (0.006–0.007) | 0.008 (0.008–0.009) |

Per-process idle CPU (cores, median):

| process group | xvfb | kasm-mate | kasm-xfce | xrdp-mate | xrdp-xfce | xrdp-icewm |
|---|---|---|---|---|---|---|
| icewm | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.006 |
| s6 / sshd / cron / sudo | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| x11vnc | 0.000 | 0.001 | 0.001 | 0.000 | 0.000 | 0.000 |
| other MATE session | 0.000 | 0.001 | 0.000 | 0.001 | 0.000 | 0.000 |
| Xvnc (KasmVNC) | 0.000 | 0.001 | 0.000 | 0.000 | 0.000 | 0.000 |
| Xorg (xorgxrdp) | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |

| config | n | CPU-seconds until settled | container RAM MiB at end of Gazebo window |
|---|---|---|---|
| xvfb | 3 | 0 (0–0) | 2119 (2077–2121) |
| kasm-mate | 3 | 12 (10–42) | 2358 (2341–2362) |
| kasm-xfce | 3 | 12 (10–12) | 2344 (2293–2350) |
| xrdp-mate | 3 | 8 (8–9) | 2314 (2312–2315) |
| xrdp-xfce | 3 | 8 (7–8) | 2274 (2272–2275) |
| xrdp-icewm | 3 | 2 (2–2) | 2170 (2169–2176) |

**Reading.** A settled desktop with a client connected is free: ≤ 0.003 core for MATE/XFCE on either protocol, 0.007 core for IceWM (its taskbar clock redraws every second). The client side differs more: a connected **Chromium** tab costs 0.05–0.06 core even when nothing changes, **FreeRDP** 0.008 core. The lighter desktops save little where it counts: login work is 12 CPU-seconds for MATE and XFCE alike under KasmVNC (its s6/nginx/kclient start-up included), 8 s for MATE and XFCE under xrdp, 2 s for IceWM; RAM — relative to the bare-Xvfb container (2119 MiB) a MATE session adds ≈ 240 MiB under KasmVNC, 195 MiB under xrdp, XFCE 225/155 MiB, IceWM 51 MiB. With a 16 GiB VM that is irrelevant; it only matters on VMs given ≤ 4 GiB.

### 3.7 Synthetic full-motion stress and key-to-pixel latency (4 CPUs)

| config | n | server total cores | display server + protocol | client total cores | client frames/s changed (of 30) |
|---|---|---|---|---|---|
| xvfb | 3 | 0.45 (0.41–0.47) | 0.000 (0.000–0.000) | n/a | n/a |
| kasm-mate | 3 | 0.85 (0.81–0.97) | 0.390 (0.374–0.446) | 0.43 (0.42–0.52) | 23.4 (22.2–23.9) |
| kasm-xfce | 3 | 0.90 (0.80–1.43) | 0.407 (0.365–0.652) | 0.47 (0.41–0.82) | 23.0 (22.0–23.6) |
| xrdp-mate | 3 | 0.75 (0.68–1.07) | 0.293 (0.269–0.449) | 0.31 (0.29–0.48) | 29.6 (29.5–29.8) |
| xrdp-xfce | 3 | 0.70 (0.69–0.83) | 0.272 (0.259–0.336) | 0.31 (0.29–0.36) | 29.8 (29.5–29.8) |
| xrdp-icewm | 3 | 0.69 (0.65–0.72) | 0.276 (0.254–0.282) | 0.29 (0.28–0.31) | 29.6 (29.6–29.8) |

| config | idle desktop | during Gazebo |
|---|---|---|
| kasm-mate | 181 (174–183) | 156 (147–162) |
| kasm-xfce | 177 (175–180) | 152 (147–164) |
| xrdp-mate | 124 (123–124) | 129 (122–131) |
| xrdp-xfce | 123 (121–125) | 126 (124–132) |
| xrdp-icewm | 123 (122–124) | 127 (121–135) |

**Reading.** With continuous full-motion video (960x640 @ 30 fps, far more pixel change than Gazebo's CPU-rendered viewport can ever produce, see 3.5) **xrdp is the cheaper and smoother protocol**: 0.27–0.29 core for 29.6 of 30 fps (≈ 9.5 millicores per delivered frame) versus KasmVNC 0.39–0.41 core for 23 fps (≈ 17 millicores/fps); client cost 0.30 core (FreeRDP) vs 0.43–0.47 (software-rendered Chromium). KasmVNC 1.5.2 is not a bottleneck on the server (0.4 core of 4), but its frame delivery tops out near 23 fps here. The desktop environment makes no difference to either (MATE/XFCE/IceWM within noise).

Latency (loopback; **33 ms is the measurement floor**, measured with the same probe on a local xterm with no remoting; remote numbers include it): xrdp ≈ 123–129 ms, KasmVNC ≈ 177–181 ms idle and 152–156 ms under Gazebo load, i.e. roughly 90 ms vs 120–145 ms of protocol latency. Both are comfortable for a terminal/IDE session; neither depends on MATE/XFCE/IceWM.

### 3.8 Run hygiene (VM contention)

For every run the pinned CPUs' busy time (VM-wide `/proc/stat`) is compared with the container's own cgroup CPU in the same window ("extra"). The flag is raised above +0.35 core on the server CPUs or +0.25 core on the client CPUs. **Result:** 4-CPU matrix 2 of 18 flagged (both only on the *idle-ish client* CPUs 8–13, +0.32/+0.41 core; server CPUs +0.01/+0.04), 8-CPU matrix 0 of 6, 2-CPU extras 0 of 6, OpenMP extras 0 of 4, server-only extras 0 of 4. No server-CPU contamination in any of these. Medians with the 2 flagged 4-CPU runs removed: kasm-mate 0.299 (n=2), xrdp-xfce 0.284 (n=2); the others are unaffected — no conclusion changes.

**Contended runs.** During the moving-viewport series other programs on the same Docker VM (bursts of 13–18 cores, VM load1 up to 18) contended with the measurements. This contaminated **8 moving-viewport runs** (+0.8…+1.5 cores on the server CPUs, +3…+6 on the client CPUs); they were **discarded** and the harness was changed to wait for a quiet VM before a run and to re-run a cell whose run turns out contended (`--retries`). The nine orbit runs in this report are all unflagged.

Hygiene tables (all reported runs):

**4-CPU matrix**

| config | round | server CPUs | VM busy (srv CPUs) | container | extra | VM busy (client CPUs) | client container | extra | load1 start->end | flag |
|---|---|---|---|---|---|---|---|---|---|---|
| xvfb | 1 | 0-3 | 2.88 | 3.11 | -0.23 | 0.03 | - | - | 2.05->3.52 |  |
| xvfb | 2 | 0-3 | 3.28 | 3.24 | +0.04 | 0.33 | - | - | 3.13->3.55 |  |
| xvfb | 3 | 0-3 | 3.24 | 3.24 | +0.00 | 0.02 | - | - | 3.09->4.68 |  |
| kasm-mate | 1 | 0-3 | 3.21 | 3.21 | -0.00 | 0.07 | 0.07 | +0.01 | 2.32->3.76 |  |
| kasm-mate | 2 | 0-3 | 3.27 | 3.23 | +0.04 | 0.47 | 0.07 | +0.41 | 3.49->4.34 | CONTENDED |
| kasm-mate | 3 | 0-3 | 3.23 | 3.23 | +0.00 | 0.07 | 0.06 | +0.01 | 2.69->4.36 |  |
| kasm-xfce | 1 | 0-3 | 3.29 | 3.28 | +0.00 | 0.08 | 0.07 | +0.01 | 3.11->4.94 |  |
| kasm-xfce | 2 | 0-3 | 3.25 | 3.25 | +0.00 | 0.11 | 0.06 | +0.04 | 2.33->3.75 |  |
| kasm-xfce | 3 | 0-3 | 3.20 | 3.22 | -0.02 | 0.07 | 0.06 | +0.01 | 2.45->3.16 |  |
| xrdp-mate | 1 | 0-3 | 3.30 | 3.30 | +0.00 | 0.10 | 0.10 | +0.00 | 1.93->3.36 |  |
| xrdp-mate | 2 | 0-3 | 3.32 | 3.30 | +0.01 | 0.19 | 0.10 | +0.09 | 2.90->3.82 |  |
| xrdp-mate | 3 | 0-3 | 3.22 | 3.26 | -0.04 | 0.08 | 0.09 | -0.01 | 2.71->3.95 |  |
| xrdp-xfce | 1 | 0-3 | 3.32 | 3.32 | +0.00 | 0.15 | 0.10 | +0.05 | 2.93->4.18 |  |
| xrdp-xfce | 2 | 0-3 | 3.33 | 3.32 | +0.01 | 0.42 | 0.10 | +0.32 | 3.65->4.54 | CONTENDED |
| xrdp-xfce | 3 | 0-3 | 3.32 | 3.32 | -0.00 | 0.09 | 0.10 | -0.01 | 2.24->3.37 |  |
| xrdp-icewm | 1 | 0-3 | 3.31 | 3.30 | +0.01 | 0.20 | 0.10 | +0.09 | 2.02->3.12 |  |
| xrdp-icewm | 2 | 0-3 | 3.33 | 3.31 | +0.02 | 0.27 | 0.10 | +0.17 | 2.35->4.00 |  |
| xrdp-icewm | 3 | 0-3 | 3.29 | 3.28 | +0.00 | 0.09 | 0.10 | -0.01 | 3.53->4.89 |  |

flagged runs: 2 of 18

**8-CPU confirmation**

| config | round | server CPUs | VM busy (srv CPUs) | container | extra | VM busy (client CPUs) | client container | extra | load1 start->end | flag |
|---|---|---|---|---|---|---|---|---|---|---|
| xvfb | 1 | 0-7 | 4.04 | 4.10 | -0.06 | 0.07 | - | - | 2.26->3.29 |  |
| xvfb | 2 | 0-7 | 4.06 | 4.15 | -0.09 | 0.03 | - | - | 2.56->3.29 |  |
| kasm-mate | 1 | 0-7 | 3.59 | 3.92 | -0.33 | 0.09 | 0.08 | +0.01 | 1.52->4.25 |  |
| kasm-mate | 2 | 0-7 | 4.07 | 4.16 | -0.08 | 0.08 | 0.07 | +0.01 | 1.87->2.19 |  |
| xrdp-xfce | 1 | 0-7 | 4.15 | 4.23 | -0.08 | 0.12 | 0.12 | +0.01 | 2.56->3.92 |  |
| xrdp-xfce | 2 | 0-7 | 4.11 | 4.21 | -0.10 | 0.10 | 0.11 | -0.01 | 2.35->2.77 |  |

flagged runs: 0 of 6

**2-CPU extra**

| config | round | server CPUs | VM busy (srv CPUs) | container | extra | VM busy (client CPUs) | client container | extra | load1 start->end | flag |
|---|---|---|---|---|---|---|---|---|---|---|
| xvfb | 1 | 0-1 | 2.00 | 1.99 | +0.00 | 0.31 | - | - | 2.71->3.99 |  |
| xvfb | 2 | 0-1 | 2.00 | 2.00 | +0.00 | 0.19 | - | - | 3.31->4.65 |  |
| kasm-mate | 1 | 0-1 | 2.00 | 2.00 | -0.00 | 0.10 | 0.11 | -0.01 | 3.79->5.10 |  |
| kasm-mate | 2 | 0-1 | 2.00 | 1.99 | +0.00 | 0.16 | 0.11 | +0.05 | 3.02->4.16 |  |
| xrdp-xfce | 1 | 0-1 | 2.00 | 2.00 | +0.00 | 0.07 | 0.07 | +0.00 | 2.79->4.18 |  |
| xrdp-xfce | 2 | 0-1 | 2.00 | 2.00 | +0.00 | 0.10 | 0.07 | +0.03 | 3.91->5.26 |  |

flagged runs: 0 of 6

**moving-viewport runs that are reported**

| config | round | server CPUs | VM busy (srv CPUs) | container | extra | VM busy (client CPUs) | client container | extra | load1 start->end | flag |
|---|---|---|---|---|---|---|---|---|---|---|
| xvfb | 1 | 0-3 | 3.25 | 3.26 | -0.01 | 0.02 | - | - | 2.79->4.47 |  |
| xvfb | 2 | 0-3 | 3.28 | 3.28 | -0.00 | 0.02 | - | - | 3.27->5.35 |  |
| xvfb | 3 | 0-3 | 3.26 | 3.26 | -0.00 | 0.02 | - | - | 2.88->4.16 |  |
| kasm-mate | 1 | 0-3 | 3.33 | 3.32 | +0.00 | 0.27 | 0.35 | -0.08 | 2.99->4.87 |  |
| kasm-mate | 2 | 0-3 | 3.28 | 3.28 | +0.00 | 0.25 | 0.32 | -0.07 | 3.92->4.65 |  |
| kasm-mate | 3 | 0-3 | 3.29 | 3.29 | -0.00 | 0.19 | 0.25 | -0.06 | 3.13->4.79 |  |
| xrdp-xfce | 1 | 0-3 | 3.20 | 3.24 | -0.05 | 0.09 | 0.12 | -0.03 | 3.26->4.39 |  |
| xrdp-xfce | 2 | 0-3 | 3.25 | 3.25 | -0.00 | 0.08 | 0.11 | -0.03 | 2.94->3.66 |  |
| xrdp-xfce | 3 | 0-3 | 3.32 | 3.31 | +0.00 | 0.09 | 0.11 | -0.02 | 2.52->4.89 |  |

flagged runs: 0 of 9

## 4. The xrdp prototype: what was verified

All with FreeRDP 3 (`xfreerdp3`) as the client; **not** tested with `mstsc.exe` or the macOS "Windows App" (no such clients available here).

| Check | Result |
|---|---|
| xrdp 0.9.24 + xorgxrdp 0.9.19 start without the linuxserver `/init` (4-line entrypoint: `xrdp-sesman` + `xrdp --nodaemon`) | works; Xorg runs unprivileged as `me485`, no `xserver-xorg-legacy`/setuid wrapper needed |
| Sessions: MATE, XFCE (compositing off), IceWM (menu from .desktop files, toolbar with terminal/files/VS Code) | all work; Yaru-MATE look is unchanged under xrdp |
| Gazebo GUI (`turtlebot3_house`, waffle) and RViz2 under xorgxrdp | work; `glxinfo`: llvmpipe (LLVM 20.1.2), direct rendering, OpenGL 4.5 core; same window geometry and look as on KasmVNC |
| VS Code (`code --no-sandbox`), Thunar, terminal | work |
| Clipboard, text, both directions | works (xrdp-chansrv + `+clipboard`), no browser permission involved |
| Resize (`/dynamic-resolution`) | 1600x900 → 1280x720 live, no reconnect |
| Disconnect/reconnect | reconnect lands in the same session (display :10); a running xterm survived |
| Security negotiation | client offers NLA ("HYBRID"), xrdp 0.9.24 answers **TLS** with its self-signed snake-oil certificate (so clients show a certificate warning); authentication is PAM user/password (`me485`/`me485`) |
| Codec | RemoteFX (client codec id 3). H.264/GFX needs xrdp ≥ 0.10.2 (not in noble; [xrdp wiki](https://github.com/neutrinolabs/xrdp/wiki/H.264-encoding)) |
| arm64 | `xrdp 0.9.24-4ubuntu0.1`, `xorgxrdp 1:0.9.19-1`, `xfce4`, `icewm` all resolve in noble **arm64** (`apt-cache policy` inside `wsu-ros:jazzy-arm64`); **no arm64 session was started** |
| No linuxserver base | `wsu-rdp-eval:lite` (official ubuntu:24.04 digest + tini + 12-line supervisor loop for sshd/xrdp-sesman/xrdp): XFCE session over RDP, sshd banner, passwordless sudo, all work; image 898 MB on disk with 371 packages |
| RDP *into the existing KasmVNC session* (xrdp `libvnc.so` → the image's x11vnc on :5901) | works (same MATE desktop as the browser sees), but see "offer both" in section 7: fixed screen size ("Resize is administratively prohibited"), and 0.65 cores instead of 0.27 for the stress video at 21 instead of 30 fps |

## 5. Non-performance trade-offs

| | KasmVNC 1.5.2 in a browser (today) | xrdp 0.9.24 + RDP client |
|---|---|---|
| **Client** | Any current browser, nothing to install, no admin rights; the README's first step is just a URL. | Windows: `mstsc.exe` is built in (all editions). macOS: Microsoft **Windows App** from the Mac App Store (free; install needed; Apple ID). Linux: Remmina or FreeRDP. A locked-down lab PC/Chromebook may not allow it. The image already offers a native VNC path (x11vnc, port 5901) for anyone who wants a client app today. |
| **Clipboard** | guest→host works; host→guest needs the browser clipboard permission (Chrome shows "http://localhost:3000 wants to see text and images copied to the clipboard" on first use; I had to pre-grant it by policy for the automated client) and the README needs a 30-line "Clipboard" section with workarounds (`autocutsel`, noVNC panel). | Native RDP clipboard, text both ways, verified; nothing to explain. File copy via drive redirection needs `/dev/fuse` (absent in Docker Desktop; irrelevant because `shared/` is bind-mounted). |
| **Window resize / HiDPI** | The browser viewport is the screen: remote resizes with the window (observed 1598x898), no per-session settings. Retina Macs get CSS-pixel text (a bit soft) with no guest-side scaling. | Dynamic resize works (verified with FreeRDP; Windows App: "Update the session resolution on resize"). Retina: Windows App's "Optimize for Retina displays" sends 2x pixels (Microsoft: "uses four times more bandwidth") and the guest UI then looks tiny; xrdp 0.9.24 has no per-session scale factor, so the guest needs DPI/GDK scaling set by hand [UNVERIFIED on a Mac]. |
| **Latency** (loopback, minus the 33 ms measurement floor) | ≈ 145 ms idle, ≈ 120 ms under Gazebo load | ≈ 90 ms either way |
| **Multi-arch** | Base image has both architectures. | noble has xrdp/xorgxrdp for arm64 (not session-tested). |
| **Security** | `:3000` plain HTTP, no login (`-disableBasicAuth -SecurityTypes None`), `:3001` self-signed TLS; x11vnc on `:5901` (password `me485`); the nginx/kclient/Xvnc binaries come from a base frozen in July 2025 (the 1.3.3 Xvnc crash the other worker found is fixed by the 1.5.2 overlay). | `:3389` TLS with a self-signed certificate (warning once) and a PAM password prompt that accepts `me485`/`me485` on every published interface; no NLA. xrdp is patched through Ubuntu updates (0.9.24-4ubuntu0.1 is an SRU), i.e. through the apt snapshot date. Either way the published `/var/run/docker.sock` is a much bigger exposure; bind the ports to `127.0.0.1`. |
| **Port clashes** | 3000/3001 | 3389 is also the port of Windows' own Remote Desktop server on hosts that enabled it; map `3390:3389`. |
| **Session persistence** | persists | persists (verified) |
| **Look & feel** | MATE, as taught/documented (README says "MATE Terminal"). | any; XFCE is the nearest to MATE in function; IceWM works but looks dated (title bars, Windows-95 taskbar) and its clock shows seconds (0.006 core idle). |
| **Maintenance** | Needs the frozen linuxserver base *and* an overlay for a fixed Xvnc/web client. | Removes the frozen base and the KasmVNC crash exposure; adds our own 12-line supervisor and an old xrdp (0.9.24; no H.264/GFX until a newer Ubuntu). |

## 6. What an xrdp image on the official `ubuntu:24.04` base would change

Proof of concept: `wsu-rdp-eval:lite` (`lite/Dockerfile`, 30 lines) starts XFCE over xrdp, sshd and passwordless sudo on `ubuntu:24.04@sha256:b70dd3c4c01054b2d52f59986b17a9b070612a0a8eee1bc8a8dde885bd120e18` (the index digest from `docs/upgrade-2027/research.md` §4.2). The ROS/Gazebo/TurtleBot3/VS Code/Firefox/PyPI layers of the repo `Dockerfile` do not depend on the base and move unchanged.

### 6.1 Dockerfile (estimate: ~60–80 of 312 lines touched, 2 new small files)

| Area | Change |
|---|---|
| `FROM` / `ARG BASE_IMAGE` / `ENV TITLE` / labels | `FROM ubuntu:24.04@sha256:…` (multi-arch index digest); drop `TITLE`; `wsu.base.image` label keeps working |
| §1 apt snapshot | The official image uses **DEB822** `/etc/apt/sources.list.d/ubuntu.sources` (not `sources.list`) and has **no CA bundle**, while `snapshot.ubuntu.com` redirects to https: first `apt-get install ca-certificates` from the (signed) archive, then rewrite `ubuntu.sources` to the snapshot URL (verified in the PoC). No `docker.list` to set aside. §8 must restore the original `ubuntu.sources` instead of `sources.list` + `docker.list`. |
| §3 packages | remove KasmVNC-specific things (x11vnc if the VNC port is dropped); add `sudo tini locales xrdp xorgxrdp` and the desktop (`xfce4 xfce4-terminal thunar mousepad` or keep the MATE list); `dbus-x11`, `xvfb`, Mesa and the Qt/GTK libs are already in the list. `openssh-server` stays. |
| §6 users/ssh | `me485` created as today, plus `/etc/sudoers.d/me485` (`NOPASSWD:ALL`; the linuxserver base provided passwordless sudo, the README promises it) and a fixed UID (1000 matches a typical Linux host; today me485 is 1002 and the base's `abc` carries PUID 1000); remove `ln -s /config`, the s6 `svc-sshd` service and `COPY root/kclient/…` |
| Entry point | `ENTRYPOINT ["tini","--","/entry.sh"]`; `entry.sh` (≈12 lines, in the PoC) runs and restarts `sshd -D`, `xrdp-sesman`, `xrdp --nodaemon`; `/etc/xrdp/startwm.sh` (≈4 lines) starts `dbus-launch … <desktop>`; the root-level `/defaults/startwm.sh` and the x11vnc block go away |
| Ports/volumes | `EXPOSE 3389 22`; `VOLUME /config` removed |
| Things the linuxserver base gave for free that must be re-added or consciously dropped | zombie reaping (tini), locale (`LANG=en_US.UTF-8`, `locales`), `tzdata`, PUID/PGID remapping (not needed: the desktop already runs as `me485`), `/config`, Docker-in-Docker (`svc-docker`, `START_DOCKER`; the compose file already mounts `docker.sock`), PulseAudio, nginx/basic-auth, `OMP_WAIT_POLICY=PASSIVE`/`GOMP_SPINCOUNT=0` image ENV (unset them in a 4-CPU Xvfb run: RTF 0.294/0.306 with, 0.172/0.308 without, i.e. no consistent effect, but re-run the bench on the new image) |
| `docker-compose.yml` | ports `3000/3001/5901` → `127.0.0.1:3390:3389`; drop `PUID/PGID/SUBFOLDER/TITLE`; `init: true` is unnecessary when tini is baked in; `security_opt: seccomp:unconfined` can probably go (not tested) |
| tests | `tests/*` run with `--entrypoint bash` and are unaffected; `bench_rtf.sh` unchanged |

Effort: about 1–2 working days including two full rebuilds (30–60 min each) and a smoke test on both architectures, **plus** an arm64 xorgxrdp session test, an `mstsc` and a Windows-App-on-macOS test that I could not do here.

### 6.2 What students would notice (README/handouts)

1. Step 3 "open http://localhost:3000" becomes "open an RDP client to `localhost:3390`, user `me485`, password `me485`, accept the certificate"; install instructions for **Windows App** (macOS) and note that `mstsc` is built into Windows; Remmina on Linux. The README intro ("a full Linux desktop in your web browser") and the table row "served to your browser by KasmVNC" change.
2. The 30-line "Clipboard between host and guest (noVNC)" section is replaced by one line (copy/paste just works). The "VNC client on 5901" bullet disappears (or x11vnc is re-pointed at the xrdp display).
3. macOS: set "Update the session resolution on resize" in Windows App; Retina scaling needs a tip (or leave "Optimize for Retina" off).
4. If XFCE/IceWM replaces MATE: "MATE Terminal" → "Terminal", other menu locations, a different look; Ctrl+Shift+C/V behave the same in both terminals.
5. `ssh -p 2222 me485@localhost`, `shared/`, ROS environment, commands in the README: unchanged.

### 6.3 What changes for maintenance

- **Gone:** the frozen `baseimage-kasmvnc` (July 2025) with its nginx/Node/kclient/Xvnc stack, the KasmVNC 1.3.3 crash and the 1.5.2 overlay, s6 service files, x11vnc.
- **Pins:** one base digest (Canonical re-publishes `ubuntu:24.04` regularly; security fixes then come through the snapshot date, as they do today) and the existing apt/ROS snapshots; xrdp/xorgxrdp come from the same Ubuntu snapshot, so they are as reproducible as every other package.
- **New:** our ~25 lines of entrypoint/session scripts, and xrdp 0.9.24 (older, RemoteFX only). Later Ubuntu releases carry newer xrdp (0.10.x has H.264) [UNVERIFIED which release]; the Dockerfile's apt pins make that a one-line move.
- A **KasmVNC-on-official-base** variant is a third route (install the `kasmvncserver` noble `.deb` that the 1.5.2 overlay already uses, on `ubuntu:24.04`): it removes the frozen *base* while keeping the browser experience, but replaces the linuxserver nginx/kclient glue (KasmVNC's own HTTPS web port and login would change the URL students use) [UNVERIFIED, not prototyped].

## 7. Recommendation and options

| Option | CPU / RTF effect (measured) | Student impact | Maintenance | Verdict |
|---|---|---|---|---|
| **A. Keep KasmVNC 1.5.2 + MATE** (today's image + the 1.5.2 overlay) | reference | none | still on the frozen linuxserver base; the 1.5.2 overlay must be carried | **Recommended for Spring 2027.** The measured costs of desktop + protocol are 0.02–0.10 core (≤ 3 % of a 4-CPU container) and no RTF change was detectable at 2, 4 or 8 CPUs. |
| **B. KasmVNC + lighter WM** (XFCE or IceWM) | none: the session processes are already ≈ 0 core; compositing is already off. RAM −15…−145 MiB, login −0…−6 CPU-s | new look, "MATE Terminal" etc. in the docs | small (one `startwm.sh` + package list) | **Skip** — pure cost, no benefit. (Worth it only for VMs given ≤ 4 GiB RAM.) |
| **C. xrdp + XFCE (or IceWM)** on the official `ubuntu:24.04` | none for Gazebo; protocol CPU 0.09 core (static/moving) vs KasmVNC 0.02–0.10; ≈ 30 % cheaper and smoother (29.6 vs 23 fps) under full-motion video; latency −30…−55 ms; client ≈ 3x lighter (moving) to 7x (idle) | install RDP client (Windows App on macOS), connection recipe, cert prompt, Retina tip; native clipboard; no browser-only access | drops the frozen base, nginx/kclient/Xvnc and the KasmVNC crash exposure; adds an old xrdp 0.9.24 and a 12-line supervisor; ≈ 1–2 days + arm64/mstsc/Windows-App tests | **Only as a maintenance project**, scheduled outside a teaching term, with Windows, macOS and arm64 acceptance tests; not as a CPU fix. |
| **D. Offer both** | — | two ways in to maintain/explain | highest | **Not recommended.** (i) xrdp+xorgxrdp next to KasmVNC in the current image is trivial (`xrdp-entry.sh` lines) but gives a **second, independent desktop** (:10 vs :1); (ii) xrdp attached to the KasmVNC display through `libvnc` (verified) shows the **same** session but with a fixed size (resize prohibited) and costs 0.65 core instead of 0.27 for the stress video at 21 fps (x11vnc + Xvnc + xrdp); (iii) two Dockerfile targets/tags (`:kasm`, `:xrdp`) double the test matrix. |

**Why A.** The instructor's mechanism (a lighter WM and RDP freeing CPU) is not what limits the simulation here. 97 % of the container's CPU is Gazebo itself; a desktop+protocol stack costs ≤ 0.10 core against a Gazebo process pair that already cannot use more than ≈ 3.2 cores; at 2 CPUs, where CPU is truly scarce, it is ≤ 3 % of the budget and the RTF is unchanged (0.170 / 0.179 / 0.177). The browser-only entry (no install, no admin rights, one URL) is worth more to a class than 0.05–0.1 core.

**If CPU is what the course needs** (measured levers, largest first):
1. Run the simulation **without the Gazebo window** (`gui:=false`, view in RViz): +13–16 % RTF at 4 CPUs, **+48 % at 2 CPUs**, ≈ 1.0–1.4 cores freed; the server-only RTF is also far more repeatable (±0.001 vs ±0.05).
2. The README's existing advice stands: burger when no camera is needed (≈ 2.4x), `resolution:=half` for the floating camera, more CPUs for Docker Desktop (4 → 8 CPUs: 0.285 → 0.33 with the window).
3. Not measured but suggested by the numbers: a smaller/minimised Gazebo window (the GUI is 1.4 cores for ≈ 4 frames/s of a 570x490 viewport).

**If the maintainers do want xrdp (option C)**, the shortest safe path is: keep A for Spring 2027, build the `:xrdp` image from `lite/Dockerfile` + the repo layers as a *separate tag* over the summer, run the tests in `tests/`, `bench_rtf.sh` (OpenMP env!), an arm64 session test, an `mstsc` and a Windows-App-on-macOS test (Retina), and only then switch the README. A third route that keeps the browser but leaves the frozen base is installing the `kasmvncserver` noble `.deb` (what the 1.5.2 overlay uses) on `ubuntu:24.04` [UNVERIFIED, not prototyped].

**README "Performance notes" can now be corrected**: the sentence "on the real desktop its 3D view also has to be encoded and streamed to your browser, which these measurements do not include" is answered — streaming costs ≈ 0.02 core (stationary) to ≈ 0.10 core (continuously moving view) of the 3–4 cores the simulation uses, i.e. it does not change the RTF numbers.

## 8. Reproduction, artifacts, open items

**What the evaluation used (historical; none of it is in the repo).** The work was done with throw-away files that were not kept:

| Item | Purpose |
|---|---|
| `Dockerfile.server` + session scripts | `wsu-rdp-eval:amd64` = the shipped image with the KasmVNC 1.5.2 overlay + xrdp/xorgxrdp/XFCE/IceWM, and `startwm-{mate,xfce,icewm}.sh` variants of the shipped `startwm.sh` |
| `client/Dockerfile` | `wsu-rdp-eval:client`: Chromium, FreeRDP 3, Xvfb, xdotool, ffmpeg |
| `lite/Dockerfile` | `wsu-rdp-eval:lite`: xrdp + XFCE + sshd on the official `ubuntu:24.04@sha256:b70dd3c4…` (about 30 lines, section 6) |
| `bench.py` and helper probes | the harness (`--configs`, `--rounds`, `--srv-cpus`, `--orbit`, ...): per-process CPU, RTF (same method as `tests/bench_rtf.sh`), key-to-pixel latency, frame rate |
| `results/runs_*.jsonl`, logs, screenshots | the raw per-run records behind every number in this report |

To redo the study, rebuild the arms as described in section 2 (the shipped image is the starting point) and measure as in `tests/bench_rtf.sh`; a full 4-CPU matrix of 3 rounds took about 80 minutes.

**Not done / unverified** (so the recommendation does not depend on them):
- no `mstsc.exe`, no macOS Windows App, no Remmina test; Windows/macOS clients may negotiate other codecs or security options than FreeRDP;
- no arm64 run (neither performance nor an xorgxrdp session; only package availability in noble arm64);
- loopback only: real Docker Desktop port forwarding (host-side proxy CPU/latency) and real network paths are not in the numbers;
- the Chromium client is software-rendered inside the VM; a student's GPU-accelerated browser makes KasmVNC's client cost smaller;
- Retina/HiDPI behaviour of Windows App against xrdp (documented by Microsoft, not tried);
- Gazebo RTF itself scatters ±0.04–0.08 between runs when the window is open (0.14–0.32 at 4 CPUs, both arms): the *absence* of an effect is established only to about that resolution, which is why the CPU accounting (cores per process) is the primary evidence;
- an earlier measurement reported Xvnc at 25–31 % of a core under a waffle/house Gazebo-window load; here it is 0.017–0.024 core with a stationary robot and ≈ 0.09 core with a continuously orbiting camera (section 3.5). The difference is not explained by my data (their client size/zoom, robot motion or build may differ); it does not change the conclusion because even 0.3 core is < 8 % of a 4-CPU container, but it is the number to re-check if KasmVNC stays.
