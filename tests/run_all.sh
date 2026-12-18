#!/usr/bin/env bash
# Run the whole test suite INSIDE the wsu-ros container (as user me485).
#
#   tests/run_all.sh [pytest args...]          e.g.  -m "not slow"   -k camera   tests/camera
#
# What it does
#   1. sources /opt/ros/jazzy/setup.bash
#   2. starts a virtual X display (Xvfb + Mesa llvmpipe software GL) and exports the
#      rendering environment, so gz sim camera / gpu_lidar sensors render headless
#   3. colcon-builds shared/ros2_camera_ws with build/install/log under /tmp
#      (nothing is written into the bind-mounted shared/), sources that install
#   4. python3 -m pytest [tests/ unless you passed a path] -v --junitxml=...
#
# Environment knobs (all optional)
#   WSU_SKIP_BUILD=1       skip step 3 (platform/unit tests only)
#   WSU_COLCON_ARGS="..."  extra arguments for `colcon build` (e.g. --packages-select foo)
#   WSU_COLCON_BASE=DIR    build/install/log root (default /tmp/wsu_colcon)
#   WSU_RESULTS_DIR=DIR    junit.xml + logs (default /tmp/wsu_results)
#   WSU_XVFB=0             do not start Xvfb (use the DISPLAY you already have)
#   WSU_TIMEOUT_SCALE=N    multiply all pytest timeouts by N (QEMU runs: 4)
# Exit status: pytest's, or 3 if the workspace build failed.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$SCRIPT_DIR")"                 # /home/me485 in the container
WS="${WSU_WORKSPACE:-$ROOT/shared/ros2_camera_ws}"
COLCON_BASE="${WSU_COLCON_BASE:-/tmp/wsu_colcon}"
RESULTS="${WSU_RESULTS_DIR:-/tmp/wsu_results}"
mkdir -p "$RESULTS" "$COLCON_BASE"

log() { printf '\n==== [run_all] %s\n' "$*"; }

# ---- 1. ROS ------------------------------------------------------------------
# (ROS' setup.bash is not safe with `set -u`)
set +u
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
set -u
log "arch=$(uname -m) ROS_DISTRO=${ROS_DISTRO} python=$(python3 --version 2>&1)"

# ---- 2. headless display + software rendering ---------------------------------
# Mechanism (documented in tests/README_TESTS.md):
#   * Xvfb with GLX+render gives `gz sim` (ogre2) and Qt an X11 display, no GPU needed
#   * LIBGL_ALWAYS_SOFTWARE=1 + GALLIUM_DRIVER=llvmpipe: Mesa's CPU rasteriser
#   * GZ_IP=127.0.0.1 keeps gz-transport discovery on loopback; every test also gets its
#     own ROS_DOMAIN_ID and GZ_PARTITION (tests/conftest.py)
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
export QT_X11_NO_MITSHM=1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP="${GZ_IP:-127.0.0.1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-88}"     # fallback only; the pytest fixture sets one per test
export PYTHONDONTWRITEBYTECODE=1
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/runtime-$(id -un)}"
mkdir -p "$XDG_RUNTIME_DIR" && chmod 700 "$XDG_RUNTIME_DIR"

XVFB_PID=""
cleanup() {
    [ -n "$XVFB_PID" ] && kill "$XVFB_PID" 2>/dev/null
    jobs -p | xargs -r kill 2>/dev/null
    return 0
}
trap cleanup EXIT

if [ "${WSU_XVFB:-1}" != "0" ]; then
    if [ -n "${DISPLAY:-}" ] && xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; then
        log "using existing X display $DISPLAY"
    else
        DISPLAY_FILE="$(mktemp)"
        Xvfb -displayfd 5 -screen 0 1280x1024x24 +extension GLX +extension RANDR +render -noreset \
            -nolisten tcp 5>"$DISPLAY_FILE" >"$RESULTS/xvfb.log" 2>&1 &
        XVFB_PID=$!
        for _ in $(seq 1 100); do [ -s "$DISPLAY_FILE" ] && break; sleep 0.1; done
        if [ ! -s "$DISPLAY_FILE" ]; then
            echo "run_all: Xvfb failed to start, see $RESULTS/xvfb.log" >&2
            cat "$RESULTS/xvfb.log" >&2
            exit 4
        fi
        export DISPLAY=":$(tr -d '[:space:]' <"$DISPLAY_FILE")"
        rm -f "$DISPLAY_FILE"
        log "Xvfb started on $DISPLAY ($(glxinfo -B 2>/dev/null | grep -m1 'OpenGL renderer' || echo 'glxinfo n/a'))"
    fi
fi

# ---- 3. colcon build of the camera workspace (outside shared/) -----------------
if [ "${WSU_SKIP_BUILD:-0}" != "1" ] && [ -d "$WS/src" ]; then
    log "colcon build $WS -> $COLCON_BASE (build/install/log)"
    # shellcheck disable=SC2086
    if ! colcon --log-base "$COLCON_BASE/log" build \
            --base-paths "$WS/src" \
            --build-base "$COLCON_BASE/build" \
            --install-base "$COLCON_BASE/install" \
            --event-handlers console_cohesion+ \
            ${WSU_COLCON_ARGS:-}; then
        echo "run_all: colcon build FAILED (set WSU_SKIP_BUILD=1 to run tests without it)" >&2
        exit 3
    fi
    set +u
    # shellcheck disable=SC1091
    source "$COLCON_BASE/install/setup.bash"
    set -u
elif [ "${WSU_SKIP_BUILD:-0}" = "1" ]; then
    log "WSU_SKIP_BUILD=1: not building $WS"
else
    log "no workspace at $WS: nothing to build"
fi

# ---- 4. pytest ------------------------------------------------------------------
cd "$ROOT"
ARGS=("$@")
HAVE_PATH=0
for a in "${ARGS[@]}"; do
    case "$a" in -*) continue ;; esac
    [ -e "${a%%::*}" ] && HAVE_PATH=1
done
[ "$HAVE_PATH" = "1" ] || ARGS+=("tests/")

log "pytest ${ARGS[*]}"
python3 -m pytest -v --junitxml="$RESULTS/junit.xml" "${ARGS[@]}"
RC=$?
log "pytest exit code $RC; junit: $RESULTS/junit.xml"
exit "$RC"
