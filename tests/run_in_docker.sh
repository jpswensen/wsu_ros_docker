#!/usr/bin/env bash
# Run tests/run_all.sh in a throw-away container of the wsu-ros image, as user me485,
# without starting the desktop.
#
#   tests/run_in_docker.sh [--platform linux/amd64|linux/arm64] [--image TAG]
#                          [--results DIR] [--network MODE] [--shell] [-- PYTEST_ARGS...]
#
#   tests/run_in_docker.sh                                  # native arch, all tests
#   tests/run_in_docker.sh -- -m "not slow" -k camera
#   tests/run_in_docker.sh --platform linux/arm64 -- tests/platform
#   tests/run_in_docker.sh --network none -- -m sim         # prove offline operation
#
# Mounts (same places docker-compose uses for shared/):
#   <repo>/shared      -> /home/me485/shared           (read-write, like compose)
#   <repo>/tests       -> /home/me485/tests            (read-only)
#   <repo>/pytest.ini  -> /home/me485/pytest.ini       (read-only)
#   <results dir>      -> /results                     (junit.xml, xvfb.log)
# The linuxserver /init entrypoint (s6, KasmVNC, nginx, ...) is bypassed on purpose:
# the container starts bash -> tests/run_all.sh directly, so a run takes seconds to start
# and needs neither ports nor the desktop.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(dirname "$SCRIPT_DIR")"
PLATFORM=""
IMAGE=""
RESULTS=""
NETWORK=""
SHELL_MODE=0
PYTEST_ARGS=()

usage() { sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --platform) PLATFORM="$2"; shift 2 ;;
        --image)    IMAGE="$2"; shift 2 ;;
        --results)  RESULTS="$2"; shift 2 ;;
        --network)  NETWORK="$2"; shift 2 ;;
        --shell)    SHELL_MODE=1; shift ;;
        -h|--help)  usage; exit 0 ;;
        --)         shift; PYTEST_ARGS=(${1+"$@"}); break ;;
        *)          PYTEST_ARGS+=("$1"); shift ;;     # tolerate pytest args without `--`
    esac
done

host_arch() {
    case "$(uname -m)" in
        x86_64|amd64) echo amd64 ;;
        arm64|aarch64) echo arm64 ;;
        *) uname -m ;;
    esac
}
HOST_ARCH="$(host_arch)"

if [ -n "$PLATFORM" ]; then
    case "$PLATFORM" in
        linux/amd64|linux/arm64) WANT_ARCH="${PLATFORM#linux/}" ;;
        *) echo "unsupported --platform '$PLATFORM' (use linux/amd64 or linux/arm64)" >&2; exit 2 ;;
    esac
else
    WANT_ARCH="$HOST_ARCH"
    PLATFORM="linux/$WANT_ARCH"
fi

if [ -z "$IMAGE" ]; then
    # per-architecture dev tags first, then the compose tag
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

if [ -z "$RESULTS" ]; then
    RESULTS="$(mktemp -d "${TMPDIR:-/tmp}/wsu-test-results.XXXXXX")"
fi
mkdir -p "$RESULTS"
RESULTS="$(cd "$RESULTS" && pwd)"

# emulated runs (e.g. arm64 image on an Intel Mac) are several times slower
SCALE="${WSU_TIMEOUT_SCALE:-}"
if [ -z "$SCALE" ]; then
    if [ "$WANT_ARCH" = "$HOST_ARCH" ]; then SCALE=1; else SCALE=4; fi
fi

DOCKER_ARGS=(run --rm --init --platform "$PLATFORM" --user me485
    --shm-size=1g
    -e HOME=/home/me485 -e USER=me485 -e LOGNAME=me485
    -e "WSU_EXPECT_ARCH=$WANT_ARCH"
    -e "WSU_TIMEOUT_SCALE=$SCALE"
    -e WSU_RESULTS_DIR=/results
    -e WSU_SKIP_BUILD -e WSU_COLCON_ARGS -e WSU_XVFB -e WSU_COLCON_BASE
    -v "$REPO/shared:/home/me485/shared"
    -v "$REPO/tests:/home/me485/tests:ro"
    -v "$REPO/pytest.ini:/home/me485/pytest.ini:ro"
    -v "$RESULTS:/results"
    -w /home/me485
    --entrypoint /bin/bash)
[ -n "$NETWORK" ] && DOCKER_ARGS+=(--network "$NETWORK")
[ -t 1 ] && DOCKER_ARGS+=(-t)
[ -t 0 ] && DOCKER_ARGS+=(-i)

echo "[run_in_docker] image=$IMAGE platform=$PLATFORM timeout-scale=$SCALE results=$RESULTS" >&2

if [ "$SHELL_MODE" = "1" ]; then
    exec docker "${DOCKER_ARGS[@]}" "$IMAGE" -l
fi

set +e
docker "${DOCKER_ARGS[@]}" "$IMAGE" /home/me485/tests/run_all.sh ${PYTEST_ARGS[@]+"${PYTEST_ARGS[@]}"}
RC=$?
set -e
echo "[run_in_docker] exit code $RC (junit: $RESULTS/junit.xml)" >&2
exit "$RC"
