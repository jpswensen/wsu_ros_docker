#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PROJECT_ROOT=$(cd "$SCRIPT_DIR/.." && pwd)

ROS_SETUP=${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash}
ROS_OVERLAY_SETUP=${ROS_OVERLAY_SETUP:-}
# Default to the installed TurtleBot3 packages (looked up after ROS is sourced).
TB3_WORLD_DIR=${TB3_WORLD_DIR:-}
NAV2_PARAMS=${NAV2_PARAMS:-}

WORLD=turtlebot3_house
DURATION=600
OUTPUT_DIR="$PROJECT_ROOT/datasets"
ENTITY_NAME=waffle
POSE_MODEL=waffle
X_POSE=-2.0
Y_POSE=1.25
Z_POSE=0.01
GUI=false
RVIZ=false
RGB_TOPIC=/intel_realsense_r200_rgb/image_raw
DEPTH_TOPIC=/intel_realsense_r200_depth/depth/image_raw
RGB_INFO_TOPIC=/intel_realsense_r200_rgb/camera_info
DEPTH_INFO_TOPIC=/intel_realsense_r200_depth/depth/camera_info
MAP_TOPIC=/map
SCAN_TOPIC=/scan
CMD_VEL_TOPIC=/cmd_vel
GROUND_TRUTH_TOPIC=/ground_truth/pose
NAVIGATE_ACTION=/navigate_to_pose
CAPTURE_PERIOD=1.0
MIN_TRANSLATION=0.08
MIN_YAW_DEG=8.0
MAX_SAMPLES=0
MIN_FRONTIER_CELLS=12
MIN_GOAL_DISTANCE=1.0
GOAL_TIMEOUT=120
REPLAN_SCORE_GAIN=3.0
TOPIC_TIMEOUT=30
WAIT_FOR_TOPICS=true
STOP_WHEN_NO_FRONTIERS=false
CLUSTER_METHOD=components
KMEANS_K=4
SELECTION_MODE=score
NEAREST_THROWAWAY=1.0
PATROL_MODE=true
PATROL_ENTRY_DELAY=10.0
PATROL_MIN_DISTANCE=1.5
PATROL_MAX_DISTANCE=0.0

source_ros_setup() {
  local setup_file=$1
  set +u
  # shellcheck disable=SC1090
  source "$setup_file"
  set -u
}

validate_spawn_model_file() {
  local model_file=$1
  if [[ ! -s "$model_file" ]]; then
    echo "Generated model file is missing or empty: $model_file" >&2
    exit 1
  fi
}

collect_descendants() {
  local parent_pid=$1
  local child_pid
  pgrep -P "$parent_pid" 2>/dev/null | while IFS= read -r child_pid; do
    collect_descendants "$child_pid"
    printf '%s\n' "$child_pid"
  done
}

current_launch_pids() {
  {
    if [[ -n "${LAUNCH_PID:-}" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
      collect_descendants "$LAUNCH_PID"
      printf '%s\n' "$LAUNCH_PID"
    fi
    if [[ "${LAUNCH_HAS_OWN_SESSION:-false}" == true && -n "${LAUNCH_PGID:-}" ]]; then
      pgrep -g "$LAUNCH_PGID" 2>/dev/null || true
    fi
  } | sort -u
}

signal_launch_processes() {
  local signal_name=$1
  local pid
  if [[ "${LAUNCH_HAS_OWN_SESSION:-false}" == true && -n "${LAUNCH_PGID:-}" ]]; then
    kill "-$signal_name" "-$LAUNCH_PGID" 2>/dev/null || true
  fi
  while IFS= read -r pid; do
    [[ -n "$pid" ]] || continue
    kill "-$signal_name" "$pid" 2>/dev/null || true
  done < <(current_launch_pids)
}

wait_for_launch_exit() {
  local max_attempts=$1
  local attempt_index
  for attempt_index in $(seq 1 "$max_attempts"); do
    if [[ -z "$(current_launch_pids)" ]]; then
      return 0
    fi
    sleep 1
  done
  return 1
}

usage() {
  cat <<'USAGE'
Usage: run_frontier_collection.sh [options]

Launch Gazebo (gz sim), SLAM Toolbox, Nav2, and a clustered frontier explorer that
saves RGBD frames with exact Gazebo poses.

Options:
  --world VALUE              Stock world name or path to a .world/.sdf file.
                             Default: turtlebot3_house
  --duration SECONDS         Collection duration. Default: 600
  --output-dir PATH          Parent directory for timestamped run folders.
  --entity-name NAME         Gazebo entity name to spawn. Default: waffle
  --pose-model NAME          Entity name in the ground-truth pose topic. Default: waffle
  --x VALUE                  Initial x pose. Default: -2.0
  --y VALUE                  Initial y pose. Default: 1.25
  --z VALUE                  Initial z pose. Default: 0.01
  --gui                      Show the Gazebo window as well (needs a display).
  --headless                 No Gazebo window. Default.
  --rviz                     Launch RViz for live scan/map inspection (needs a display).
  --nav2-params PATH         Nav2 params YAML. Default: turtlebot3_navigation2 waffle.yaml
  --rgb-topic TOPIC          RGB image topic. Default: /intel_realsense_r200_rgb/image_raw
  --depth-topic TOPIC        Depth image topic. Default: /intel_realsense_r200_depth/depth/image_raw
  --map-topic TOPIC          OccupancyGrid topic. Default: /map
  --scan-topic TOPIC         LaserScan topic. Default: /scan
  --cmd-vel-topic TOPIC      Velocity command topic (geometry_msgs/TwistStamped). Default: /cmd_vel
  --ground-truth-topic TOPIC Exact robot pose (tf2_msgs/TFMessage). Default: /ground_truth/pose
  --capture-period SECONDS   Minimum time between saved samples. Default: 1.0
  --min-translation METERS   Minimum translation between saved samples. Default: 0.08
  --min-yaw-deg DEGREES      Minimum yaw change between saved samples. Default: 8.0
  --max-samples COUNT        Stop after COUNT samples. 0 means unlimited.
  --min-frontier-cells COUNT Minimum clustered frontier size. Default: 12
  --min-goal-distance METERS Ignore frontiers closer than this. Default: 1.0
  --goal-timeout SECONDS     Cancel a Nav2 goal after this many seconds. Default: 120
  --replan-score-gain VALUE   Preempt current goal when a better frontier scores this
                             much higher (0 disables). Default: 3.0
  --topic-timeout SECONDS    Topic/action wait timeout. Default: 30
  --stop-when-no-frontiers   Stop early after sustained no-frontier detection.
  --cluster-method MODE      components|kmeans. Default: components
  --kmeans-k COUNT           Cluster count when --cluster-method kmeans. Default: 4
  --selection-mode MODE      score|nearest. Default: score
  --nearest-throwaway METERS Skip frontiers nearer than this in nearest mode. Default: 1.0
  --no-patrol                Disable patrol after the map is complete.
  --patrol-entry-delay SECS  Seconds with zero frontiers before patrol begins. Default: 10
  --patrol-min-distance METERS  Min patrol goal distance. Default: 1.5
  --patrol-max-distance METERS  Max patrol goal distance. 0 means unlimited.
  --no-topic-wait            Start collector without waiting for topics first.
  -h, --help                 Show this help.

Environment:
  ROS_SETUP                  ROS setup file. Default: /opt/ros/$ROS_DISTRO/setup.bash
  ROS_OVERLAY_SETUP          Optional overlay setup file to source after ROS_SETUP.
  TB3_WORLD_DIR              Stock TurtleBot3 world directory (default: installed turtlebot3_gazebo).
  NAV2_PARAMS                Default Nav2 params file override.
  GZ_SIM_RESOURCE_PATH       Extra Gazebo model lookup paths for custom worlds.
USAGE
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --world) WORLD="$2"; shift 2 ;;
    --duration) DURATION="$2"; shift 2 ;;
    --output-dir) OUTPUT_DIR="$2"; shift 2 ;;
    --entity-name) ENTITY_NAME="$2"; shift 2 ;;
    --pose-model) POSE_MODEL="$2"; shift 2 ;;
    --x) X_POSE="$2"; shift 2 ;;
    --y) Y_POSE="$2"; shift 2 ;;
    --z) Z_POSE="$2"; shift 2 ;;
    --gui) GUI=true; shift ;;
    --headless) GUI=false; shift ;;
    --rviz) RVIZ=true; shift ;;
    --nav2-params) NAV2_PARAMS="$2"; shift 2 ;;
    --rgb-topic) RGB_TOPIC="$2"; shift 2 ;;
    --depth-topic) DEPTH_TOPIC="$2"; shift 2 ;;
    --rgb-info-topic) RGB_INFO_TOPIC="$2"; shift 2 ;;
    --depth-info-topic) DEPTH_INFO_TOPIC="$2"; shift 2 ;;
    --map-topic) MAP_TOPIC="$2"; shift 2 ;;
    --scan-topic) SCAN_TOPIC="$2"; shift 2 ;;
    --cmd-vel-topic) CMD_VEL_TOPIC="$2"; shift 2 ;;
    --ground-truth-topic) GROUND_TRUTH_TOPIC="$2"; shift 2 ;;
    --navigate-action) NAVIGATE_ACTION="$2"; shift 2 ;;
    --capture-period) CAPTURE_PERIOD="$2"; shift 2 ;;
    --min-translation) MIN_TRANSLATION="$2"; shift 2 ;;
    --min-yaw-deg) MIN_YAW_DEG="$2"; shift 2 ;;
    --max-samples) MAX_SAMPLES="$2"; shift 2 ;;
    --min-frontier-cells) MIN_FRONTIER_CELLS="$2"; shift 2 ;;
    --min-goal-distance) MIN_GOAL_DISTANCE="$2"; shift 2 ;;
    --goal-timeout) GOAL_TIMEOUT="$2"; shift 2 ;;
    --replan-score-gain) REPLAN_SCORE_GAIN="$2"; shift 2 ;;
    --topic-timeout) TOPIC_TIMEOUT="$2"; shift 2 ;;
    --stop-when-no-frontiers) STOP_WHEN_NO_FRONTIERS=true; shift ;;
    --cluster-method) CLUSTER_METHOD="$2"; shift 2 ;;
    --kmeans-k) KMEANS_K="$2"; shift 2 ;;
    --selection-mode) SELECTION_MODE="$2"; shift 2 ;;
    --nearest-throwaway) NEAREST_THROWAWAY="$2"; shift 2 ;;
    --no-patrol) PATROL_MODE=false; shift ;;
    --patrol-entry-delay) PATROL_ENTRY_DELAY="$2"; shift 2 ;;
    --patrol-min-distance) PATROL_MIN_DISTANCE="$2"; shift 2 ;;
    --patrol-max-distance) PATROL_MAX_DISTANCE="$2"; shift 2 ;;
    --no-topic-wait) WAIT_FOR_TOPICS=false; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS setup file not found: $ROS_SETUP" >&2
  exit 1
fi

source_ros_setup "$ROS_SETUP"

if [[ -n "$ROS_OVERLAY_SETUP" ]]; then
  if [[ ! -f "$ROS_OVERLAY_SETUP" ]]; then
    echo "ROS overlay setup file not found: $ROS_OVERLAY_SETUP" >&2
    exit 1
  fi
  source_ros_setup "$ROS_OVERLAY_SETUP"
fi

TB3_WORLD_DIR=${TB3_WORLD_DIR:-$(ros2 pkg prefix --share turtlebot3_gazebo)/worlds}
NAV2_PARAMS=${NAV2_PARAMS:-$(ros2 pkg prefix --share turtlebot3_navigation2)/param/waffle.yaml}

if [[ ! -f "$NAV2_PARAMS" ]]; then
  echo "Nav2 params file not found: $NAV2_PARAMS" >&2
  exit 1
fi

if [[ "$GUI" == true || "$RVIZ" == true ]] && [[ -z "${DISPLAY:-}" ]]; then
  echo "--gui/--rviz need a display, but DISPLAY is not set." >&2
  exit 1
fi

resolve_world_path() {
  local requested_world=$1
  if [[ -f "$requested_world" ]]; then
    readlink -f "$requested_world"
    return 0
  fi

  if [[ ( "$requested_world" == *.world || "$requested_world" == *.sdf ) && -f "$TB3_WORLD_DIR/$requested_world" ]]; then
    readlink -f "$TB3_WORLD_DIR/$requested_world"
    return 0
  fi

  if [[ -f "$TB3_WORLD_DIR/${requested_world}.world" ]]; then
    readlink -f "$TB3_WORLD_DIR/${requested_world}.world"
    return 0
  fi

  echo "Could not resolve world '$requested_world'. Try an absolute .world path or run bash/list_worlds.sh." >&2
  return 1
}

wait_for_topic() {
  local topic_name=$1
  local timeout_seconds=$2
  local fatal=${3:-true}
  local start_seconds
  start_seconds=$(date +%s)

  echo "Waiting for topic: $topic_name (timeout ${timeout_seconds}s, fatal=${fatal})"
  while true; do
    if ros2 topic list 2>/dev/null | grep -Fxq "$topic_name"; then
      return 0
    fi

    if [[ -n "${LAUNCH_PID:-}" ]] && ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
      echo "Launch exited before $topic_name appeared. Last launch log lines:" >&2
      tail -120 "$RUN_OUTPUT/logs/slam_nav2_launch.log" >&2 || true
      return 1
    fi

    local now_seconds
    now_seconds=$(date +%s)
    if (( now_seconds - start_seconds >= timeout_seconds )); then
      if [[ "$fatal" == true ]]; then
        echo "Timed out waiting for $topic_name after ${timeout_seconds}s." >&2
      else
        echo "WARNING: $topic_name did not appear after ${timeout_seconds}s; continuing anyway." >&2
      fi
      echo "Currently visible topics:" >&2
      ros2 topic list >&2 || true
      [[ "$fatal" == true ]] && return 1 || return 0
    fi
    sleep 1
  done
}

wait_for_action() {
  local action_name=$1
  local timeout_seconds=$2
  local start_seconds
  start_seconds=$(date +%s)

  echo "Waiting for action server: $action_name"
  while true; do
    if ros2 action list 2>/dev/null | grep -Fxq "$action_name"; then
      return 0
    fi

    if [[ -n "${LAUNCH_PID:-}" ]] && ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
      echo "Launch exited before $action_name appeared. Last launch log lines:" >&2
      tail -120 "$RUN_OUTPUT/logs/slam_nav2_launch.log" >&2 || true
      return 1
    fi

    local now_seconds
    now_seconds=$(date +%s)
    if (( now_seconds - start_seconds >= timeout_seconds )); then
      echo "Timed out waiting for action $action_name after ${timeout_seconds}s." >&2
      echo "Currently visible actions:" >&2
      ros2 action list >&2 || true
      return 1
    fi
    sleep 1
  done
}

WORLD_PATH=$(resolve_world_path "$WORLD")
WORLD_BASE=$(basename "$WORLD_PATH")
WORLD_BASE=${WORLD_BASE%.world}
WORLD_BASE=${WORLD_BASE%.sdf}
RUN_STAMP=$(date +%Y%m%d_%H%M%S)
RUN_OUTPUT="$OUTPUT_DIR/${RUN_STAMP}_${WORLD_BASE}_${ENTITY_NAME}_frontier"
MODEL_DIR="$PROJECT_ROOT/generated_models/turtlebot3_waffle_rgbd"
MODEL_FILE="$MODEL_DIR/model.sdf"

mkdir -p "$RUN_OUTPUT/logs"

python3 "$PROJECT_ROOT/scripts/make_rgbd_waffle_model.py" --output-dir "$MODEL_DIR"
validate_spawn_model_file "$MODEL_FILE"

export TURTLEBOT3_MODEL=waffle
# The launch file adds the TurtleBot3 models; add ours and whatever the user already set.
export GZ_SIM_RESOURCE_PATH="${PROJECT_ROOT}/generated_models:${GZ_SIM_RESOURCE_PATH:-}"

echo "World:        $WORLD_PATH"
echo "Model:        $MODEL_FILE"
echo "Run output:   $RUN_OUTPUT"
echo "Nav2 params:  $NAV2_PARAMS"
echo "GUI:          $GUI"
echo "Duration:     $DURATION seconds"

launch_command=(
  ros2 launch "$PROJECT_ROOT/launch/turtlebot3_rgbd_slam_nav2.launch.py"
  world:="$WORLD_PATH"
  model_file:="$MODEL_FILE"
  entity_name:="$ENTITY_NAME"
  x_pose:="$X_POSE"
  y_pose:="$Y_POSE"
  z_pose:="$Z_POSE"
  gui:="$GUI"
  rviz:="$RVIZ"
  params_file:="$NAV2_PARAMS"
)

if command -v setsid >/dev/null 2>&1; then
  setsid "${launch_command[@]}" > "$RUN_OUTPUT/logs/slam_nav2_launch.log" 2>&1 &
  LAUNCH_HAS_OWN_SESSION=true
  LAUNCH_PGID=$!
else
  "${launch_command[@]}" > "$RUN_OUTPUT/logs/slam_nav2_launch.log" 2>&1 &
  LAUNCH_HAS_OWN_SESSION=false
  LAUNCH_PGID=
fi
LAUNCH_PID=$!

cleanup() {
  local exit_code=$?
  trap - EXIT INT TERM
  set +e
  ros2 action cancel "$NAVIGATE_ACTION" --all >/dev/null 2>&1
  ros2 topic pub --once "$CMD_VEL_TOPIC" geometry_msgs/msg/TwistStamped "{}" >/dev/null 2>&1
  if [[ -n "${LAUNCH_PID:-}" ]]; then
    signal_launch_processes INT
    wait_for_launch_exit 10 || {
      signal_launch_processes TERM
      wait_for_launch_exit 5 || signal_launch_processes KILL
    }
  fi
  exit "$exit_code"
}
trap cleanup EXIT INT TERM

if [[ "$WAIT_FOR_TOPICS" == true ]]; then
  wait_for_topic /clock "$TOPIC_TIMEOUT" true
  wait_for_topic "$SCAN_TOPIC" "$TOPIC_TIMEOUT" true
  wait_for_topic "$GROUND_TRUTH_TOPIC" "$TOPIC_TIMEOUT" true
  wait_for_topic "$RGB_TOPIC" "$TOPIC_TIMEOUT" false
  wait_for_topic "$DEPTH_TOPIC" "$TOPIC_TIMEOUT" false
  wait_for_topic "$MAP_TOPIC" "$TOPIC_TIMEOUT" true
  wait_for_action "$NAVIGATE_ACTION" "$TOPIC_TIMEOUT"
fi

collector_args=(
  python3 "$PROJECT_ROOT/scripts/frontier_nav2_collect_rgbd.py"
  --output-dir "$RUN_OUTPUT"
  --duration "$DURATION"
  --world-label "$WORLD_BASE"
  --rgb-topic "$RGB_TOPIC"
  --depth-topic "$DEPTH_TOPIC"
  --rgb-info-topic "$RGB_INFO_TOPIC"
  --depth-info-topic "$DEPTH_INFO_TOPIC"
  --map-topic "$MAP_TOPIC"
  --cmd-vel-topic "$CMD_VEL_TOPIC"
  --ground-truth-topic "$GROUND_TRUTH_TOPIC"
  --navigate-action "$NAVIGATE_ACTION"
  --pose-model "$POSE_MODEL"
  --capture-period "$CAPTURE_PERIOD"
  --min-translation "$MIN_TRANSLATION"
  --min-yaw-deg "$MIN_YAW_DEG"
  --max-samples "$MAX_SAMPLES"
  --min-frontier-cells "$MIN_FRONTIER_CELLS"
  --min-goal-distance "$MIN_GOAL_DISTANCE"
  --goal-timeout "$GOAL_TIMEOUT"
  --replan-score-gain "$REPLAN_SCORE_GAIN"
  --cluster-method "$CLUSTER_METHOD"
  --kmeans-k "$KMEANS_K"
  --selection-mode "$SELECTION_MODE"
  --nearest-throwaway-distance "$NEAREST_THROWAWAY"
  --patrol-entry-delay "$PATROL_ENTRY_DELAY"
  --patrol-min-distance "$PATROL_MIN_DISTANCE"
  --patrol-max-distance "$PATROL_MAX_DISTANCE"
)

if [[ "$PATROL_MODE" == true ]]; then
  collector_args+=(--patrol-mode)
else
  collector_args+=(--no-patrol-mode)
fi

if [[ "$STOP_WHEN_NO_FRONTIERS" == true ]]; then
  collector_args+=(--stop-when-no-frontiers)
fi

"${collector_args[@]}"
