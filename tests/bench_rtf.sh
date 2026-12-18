#!/usr/bin/env bash
# Real-time-factor (RTF) benchmark of the CPU-only (software-rendered) simulations, run from the host in a
# throw-away container of the wsu-ros image. It produces the numbers of the README "Performance notes" table.
#
#   tests/bench_rtf.sh [--platform linux/amd64|linux/arm64] [--image TAG] [--cpus N] [--rounds N]
#                      [--seconds N] [--warmup N]
#
#   tests/bench_rtf.sh                          # 3 rounds, 30 s per measurement, 8 CPUs (about 25 minutes)
#   tests/bench_rtf.sh --rounds 1 --seconds 10  # quick smoke run (about 6 minutes)
#
#   --platform  default: the host architecture (an emulated run, e.g. arm64 on Intel, is not comparable)
#   --image     default: wsu-ros:jazzy-<arch>, then wsu-ros:jazzy (same selection as run_in_docker.sh)
#   --cpus      CPU limit of the container (default 8, clamped to the CPUs of the Docker VM)
#   --rounds    interleaved rounds of all six scenarios (default 3); the table shows median (min-max)
#   --seconds   length of each RTF measurement window in sim/real seconds (default 30)
#   --warmup    seconds to wait after the simulator is up before measuring (default 25)
#
# Scenarios (all software rendering, no GPU), one after the other, repeated --rounds times:
#   floating_camera headless, resolution:=half and full; TurtleBot3 waffle in turtlebot3_house with the server
#   only, once with nobody subscribed to the camera (it does not render then) and once with a ROS subscriber on
#   /camera/image_raw (camera labs); waffle and burger in turtlebot3_house with the stock launch file (Gazebo
#   window on Xvfb, nobody subscribed to the camera).
# Close other heavy programs first: a busy host lowers the RTF. The shared/ folder is mounted read-only;
# the camera workspace is built from a copy in /tmp inside the container.
#
# Output: progress lines, then a markdown block with the host CPU, `uname -m`, the Docker VM CPUs/memory and
# the table. Ctrl-C stops and removes the container.
set -euo pipefail

if [ "${1:-}" != "--inner" ]; then
# ================================ host side (bash 3.2 compatible) ============================================
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(dirname "$SCRIPT_DIR")"
PLATFORM=""; IMAGE=""; CPUS=8; ROUNDS=3; SECONDS_PER=30; WARMUP=25

usage() { sed -n '2,27p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
isnum() { case "$2" in ''|*[!0-9]*) echo "$1 needs a positive integer, got '$2'" >&2; exit 2 ;; esac; [ "$2" -gt 0 ] || { echo "$1 must be > 0" >&2; exit 2; }; }

while [ $# -gt 0 ]; do
    case "$1" in
        --platform) PLATFORM="${2:?}"; shift 2 ;;
        --image)    IMAGE="${2:?}"; shift 2 ;;
        --cpus)     isnum --cpus "${2:-}"; CPUS="$2"; shift 2 ;;
        --rounds)   isnum --rounds "${2:-}"; ROUNDS="$2"; shift 2 ;;
        --seconds)  isnum --seconds "${2:-}"; SECONDS_PER="$2"; shift 2 ;;
        --warmup)   isnum --warmup "${2:-}"; WARMUP="$2"; shift 2 ;;
        -h|--help)  usage; exit 0 ;;
        *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
    esac
done

case "$(uname -m)" in x86_64|amd64) HOST_ARCH=amd64 ;; arm64|aarch64) HOST_ARCH=arm64 ;; *) HOST_ARCH="$(uname -m)" ;; esac
if [ -n "$PLATFORM" ]; then
    case "$PLATFORM" in
        linux/amd64|linux/arm64) WANT_ARCH="${PLATFORM#linux/}" ;;
        *) echo "unsupported --platform '$PLATFORM' (use linux/amd64 or linux/arm64)" >&2; exit 2 ;;
    esac
else
    WANT_ARCH="$HOST_ARCH"; PLATFORM="linux/$WANT_ARCH"
fi
if [ -z "$IMAGE" ]; then
    for cand in "wsu-ros:jazzy-$WANT_ARCH" "wsu-ros:jazzy"; do
        # (the second form: Docker Desktop's containerd store sometimes rejects the plain inspect of a tag that `docker run` can use)
        if docker image inspect "$cand" >/dev/null 2>&1 \
           || docker image inspect --platform "$PLATFORM" "$cand" >/dev/null 2>&1; then IMAGE="$cand"; break; fi
    done
    if [ -z "$IMAGE" ]; then
        echo "no image found; build one (docker buildx build --platform $PLATFORM --load -t wsu-ros:jazzy-$WANT_ARCH .) or pass --image" >&2
        exit 2
    fi
fi

DOCKER_NCPU="$(docker info --format '{{.NCPU}}' 2>/dev/null || echo 0)"
DOCKER_MEM_B="$(docker info --format '{{.MemTotal}}' 2>/dev/null || echo 0)"
DOCKER_MEM_GIB="$(awk -v b="$DOCKER_MEM_B" 'BEGIN { printf "%.1f", b / 1073741824 }')"
if [ "$DOCKER_NCPU" -gt 0 ] && [ "$CPUS" -gt "$DOCKER_NCPU" ]; then
    echo "[bench_rtf] --cpus $CPUS exceeds the $DOCKER_NCPU CPUs of the Docker VM: using $DOCKER_NCPU" >&2
    CPUS="$DOCKER_NCPU"
fi

host_cpu() {
    if [ "$(uname -s)" = "Darwin" ]; then
        sysctl -n machdep.cpu.brand_string 2>/dev/null || echo unknown
    else
        local m=""
        if [ -r /proc/cpuinfo ]; then
            m="$(grep -m1 -iE '^(model name|hardware|cpu model)' /proc/cpuinfo | cut -d: -f2- | sed 's/^ *//')"
        fi
        if [ -z "$m" ] && command -v lscpu >/dev/null 2>&1; then
            m="$(lscpu | awk -F: '/Model name/ { gsub(/^ +/, "", $2); print $2; exit }')"
        fi
        echo "${m:-unknown}"
    fi
}
host_threads() { if [ "$(uname -s)" = "Darwin" ]; then sysctl -n hw.ncpu 2>/dev/null; else nproc 2>/dev/null; fi; }
host_mem_gib() {
    if [ "$(uname -s)" = "Darwin" ]; then
        awk -v b="$(sysctl -n hw.memsize 2>/dev/null || echo 0)" 'BEGIN { printf "%.0f", b / 1073741824 }'
    else
        awk '/MemTotal/ { printf "%.0f", $2 / 1048576 }' /proc/meminfo 2>/dev/null
    fi
}

CNAME="wsu-bench-rtf-$$"
LOG="$(mktemp "${TMPDIR:-/tmp}/wsu-bench-rtf.XXXXXX")"
cleanup() { docker rm -f "$CNAME" >/dev/null 2>&1 || true; rm -f "$LOG"; }
trap cleanup EXIT
trap 'echo "[bench_rtf] interrupted" >&2; exit 130' INT TERM

NOTE=""
[ "$WANT_ARCH" = "$HOST_ARCH" ] || NOTE="WARNING: $WANT_ARCH image on a $HOST_ARCH host runs under emulation; the numbers are not comparable with native runs."
echo "[bench_rtf] image=$IMAGE platform=$PLATFORM cpus=$CPUS rounds=$ROUNDS seconds=$SECONDS_PER warmup=$WARMUP" >&2
[ -z "$NOTE" ] || echo "[bench_rtf] $NOTE" >&2

set +e
docker run --rm --init --name "$CNAME" --platform "$PLATFORM" --user me485 --cpus "$CPUS" --shm-size=1g \
    -e HOME=/home/me485 -e USER=me485 -e LOGNAME=me485 \
    -e "BENCH_ROUNDS=$ROUNDS" -e "BENCH_SECONDS=$SECONDS_PER" -e "BENCH_WARMUP=$WARMUP" \
    -v "$REPO/shared:/home/me485/shared:ro" \
    -v "$SCRIPT_DIR/bench_rtf.sh:/bench_rtf.sh:ro" \
    -w /home/me485 --entrypoint /bin/bash \
    "$IMAGE" /bench_rtf.sh --inner 2>&1 | tee "$LOG" | grep --line-buffered -v '^TABLE|'
RC="${PIPESTATUS[0]}"
set -e
if [ "$RC" -ne 0 ]; then echo "[bench_rtf] benchmark failed (exit code $RC)" >&2; exit "$RC"; fi

echo
echo "## RTF benchmark ($(date '+%Y-%m-%d %H:%M'))"
echo
echo "- Host CPU: $(host_cpu) ($(host_threads) threads, $(host_mem_gib) GiB RAM), \`uname -m\`: $(uname -m), $(uname -s) $(uname -r)"
echo "- Docker: $DOCKER_NCPU CPUs, $DOCKER_MEM_GIB GiB (Docker VM on macOS/Windows), container limited to $CPUS CPUs"
echo "- Image: $IMAGE ($(docker image inspect "$IMAGE" --format '{{.Id}}' 2>/dev/null | cut -c8-19)), platform $PLATFORM"
echo "- $ROUNDS interleaved rounds, $SECONDS_PER s measurement windows after a $WARMUP s warm-up; Gazebo window rows use Xvfb"
[ -z "$NOTE" ] || echo "- $NOTE"
echo
sed -n 's/^TABLE|//p' "$LOG"
exit 0
fi

# ================================ container side ==============================================================
ROUNDS="${BENCH_ROUNDS:-3}"; SECS="${BENCH_SECONDS:-30}"; WARMUP="${BENCH_WARMUP:-25}"
set +u
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
set -u
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1 PYTHONDONTWRITEBYTECODE=1
export XDG_RUNTIME_DIR="/tmp/runtime-$(id -un)"; mkdir -p "$XDG_RUNTIME_DIR"; chmod 700 "$XDG_RUNTIME_DIR"
OUT=/tmp/bench_results.txt; : > "$OUT"

echo "[bench] arch=$(uname -m) cpus-visible=$(nproc) rounds=$ROUNDS window=${SECS}s warmup=${WARMUP}s"

# colcon builds in a copy: shared/ is mounted read-only
mkdir -p /tmp/bench_ws && cp -a /home/me485/shared/ros2_camera_ws/src /tmp/bench_ws/
echo "[bench] building floating_camera ..."
if ! (cd /tmp/bench_ws && colcon build --packages-select floating_camera >/tmp/bench_colcon.log 2>&1); then
    tail -30 /tmp/bench_colcon.log; echo "[bench] colcon build failed" >&2; exit 3
fi
set +u
# shellcheck disable=SC1091
source /tmp/bench_ws/install/setup.bash
set -u

Xvfb :99 -screen 0 1600x900x24 +extension GLX +render -noreset -nolisten tcp >/tmp/bench_xvfb.log 2>&1 &
XVFB_PID=$!
cleanup() {
    pkill -f "gz sim" 2>/dev/null || true
    pkill -f "ros2 launch" 2>/dev/null || true
    kill "$XVFB_PID" 2>/dev/null || true
    jobs -p | xargs -r kill 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
sleep 2

getstats() {   # prints "sim_seconds real_seconds" from one /stats message (nan nan on failure)
    local t; t=$(timeout 30 gz topic -e -t "$1" -n 1 2>/dev/null || true)
    python3 - "$t" <<'PY'
import re, sys
t = sys.argv[1]
def get(block):
    m = re.search(block + r' \{\s*sec: (\d+)\s*(?:nsec: (\d+))?', t)
    return int(m.group(1)) + int(m.group(2) or 0) * 1e-9 if m else float('nan')
print(get('sim_time'), get('real_time'))
PY
}

measure() {    # name, command... (the command is started in the background and stopped afterwards)
    local name="$1"; shift
    "$@" >"/tmp/bench_$name.log" 2>&1 &
    local pid=$! topic="" i
    for i in $(seq 1 180); do
        topic=$(gz topic -l 2>/dev/null | grep -m1 '/stats$' || true)
        [ -n "$topic" ] && break
        sleep 1
    done
    if [ -z "$topic" ]; then
        echo "RESULT $name nan (no /stats topic within 180 s, see /tmp/bench_$name.log)"
        echo "$name nan" >>"$OUT"
    else
        sleep "$WARMUP"
        local load; load=$(cut -d' ' -f1 /proc/loadavg)
        local s1 r1 s2 r2
        read -r s1 r1 < <(getstats "$topic"); sleep "$SECS"; read -r s2 r2 < <(getstats "$topic")
        python3 - "$name" "$s1" "$r1" "$s2" "$r2" "$load" "$OUT" <<'PY'
import sys
name, s1, r1, s2, r2, load, out = sys.argv[1:]
s1, r1, s2, r2 = map(float, (s1, r1, s2, r2))
rtf = (s2 - s1) / (r2 - r1) if r2 > r1 else float('nan')
print('RESULT %-22s %.3f  (sim %.1f s / real %.1f s, VM load1 %s)' % (name, rtf, s2 - s1, r2 - r1, load), flush=True)
open(out, 'a').write('%s %.4f\n' % (name, rtf))
PY
    fi
    kill -INT "$pid" 2>/dev/null || true
    pkill -f "gz sim" 2>/dev/null || true
    pkill -f parameter_bridge 2>/dev/null || true
    pkill -f bench_cam_sub 2>/dev/null || true
    pkill -f "ros2 launch" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
    sleep 6
}

TW=$(ros2 pkg prefix --share turtlebot3_gazebo)
export GZ_SIM_RESOURCE_PATH="$TW/models"
SERVER_ONLY="gz sim -s -r -v 2 $TW/worlds/turtlebot3_house.world & sleep 8; ros2 launch turtlebot3_gazebo spawn_turtlebot3.launch.py x_pose:=-2.0 y_pose:=-0.5; wait"
# same, plus a ROS subscriber on the camera (what rqt_image_view / a student's camera node does). The camera is
# bridged lazily (docker/patch-tb3-sim.sh), so it renders only while this subscriber exists. raw=True: the
# subscriber itself costs almost nothing (no message deserialisation).
CAM_SUB="import rclpy; from rclpy.node import Node; from sensor_msgs.msg import Image; rclpy.init(); n = Node('bench_cam_sub'); n.create_subscription(Image, '/camera/image_raw', lambda m: None, 10, raw=True); rclpy.spin(n)"
SERVER_CAM="gz sim -s -r -v 2 $TW/worlds/turtlebot3_house.world & sleep 8; python3 -c \"$CAM_SUB\" & ros2 launch turtlebot3_gazebo spawn_turtlebot3.launch.py x_pose:=-2.0 y_pose:=-0.5; wait"

for round in $(seq 1 "$ROUNDS"); do
    echo "== round $round of $ROUNDS"
    ( unset DISPLAY; measure fcam_half ros2 launch floating_camera camera_world.launch.py headless:=true resolution:=half )
    ( unset DISPLAY; measure fcam_full ros2 launch floating_camera camera_world.launch.py headless:=true )
    ( unset DISPLAY; export TURTLEBOT3_MODEL=waffle; measure waffle_house_server bash -c "$SERVER_ONLY" )
    ( unset DISPLAY; export TURTLEBOT3_MODEL=waffle; measure waffle_house_server_cam bash -c "$SERVER_CAM" )
    ( export DISPLAY=:99 TURTLEBOT3_MODEL=waffle; measure waffle_house_gui ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py )
    ( export DISPLAY=:99 TURTLEBOT3_MODEL=burger; measure burger_house_gui ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py )
done

python3 - "$OUT" <<'PY' | sed 's/^/TABLE|/'
import collections, math, statistics, sys
rows = [
    ('fcam_half',          '`floating_camera`, `headless:=true resolution:=half` (960x540)'),
    ('fcam_full',          '`floating_camera`, `headless:=true` (1920x1080)'),
    ('waffle_house_server', 'TurtleBot3 **waffle**, `turtlebot3_house`, no Gazebo window (server only), nobody subscribed to the camera'),
    ('waffle_house_server_cam', 'TurtleBot3 **waffle**, `turtlebot3_house`, server only, a ROS node subscribed to `/camera/image_raw` (camera labs)'),
    ('waffle_house_gui',   'TurtleBot3 **waffle**, `turtlebot3_house`, with the Gazebo window, nobody subscribed to the camera'),
    ('burger_house_gui',   'TurtleBot3 **burger**, `turtlebot3_house`, with the Gazebo window'),
]
data = collections.defaultdict(list)
for line in open(sys.argv[1]):
    name, v = line.split()
    v = float(v)
    if not math.isnan(v):
        data[name].append(v)
print('| Simulation | RTF median (min–max) | runs |')
print('|---|---|---|')
for key, label in rows:
    v = data.get(key, [])
    if v:
        print('| %s | %.2f (%.2f–%.2f) | %d |' % (label, statistics.median(v), min(v), max(v), len(v)))
    else:
        print('| %s | n/a (no valid measurement) | 0 |' % label)
PY
