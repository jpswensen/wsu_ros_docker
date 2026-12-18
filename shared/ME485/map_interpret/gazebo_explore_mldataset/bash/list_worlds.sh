#!/usr/bin/env bash
set -Eeuo pipefail

ROS_SETUP=${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash}

source_ros_setup() {
  local setup_file=$1
  set +u
  # shellcheck disable=SC1090
  source "$setup_file"
  set -u
}

if [[ -f "$ROS_SETUP" ]]; then
  source_ros_setup "$ROS_SETUP"
fi

TB3_WORLD_DIR=${TB3_WORLD_DIR:-$(ros2 pkg prefix --share turtlebot3_gazebo 2>/dev/null || echo /nonexistent)/worlds}

echo "TurtleBot3 Gazebo worlds:"
if [[ -d "$TB3_WORLD_DIR" ]]; then
  find "$TB3_WORLD_DIR" -maxdepth 1 -type f -name '*.world' -printf '  %f\n' | sort
else
  echo "  Missing: $TB3_WORLD_DIR"
fi

if [[ -n "${GZ_SIM_RESOURCE_PATH:-}" ]]; then
  echo
  echo "Additional .world files from GZ_SIM_RESOURCE_PATH:"
  IFS=':' read -r -a resource_paths <<< "$GZ_SIM_RESOURCE_PATH"
  found_any=false
  for resource_path in "${resource_paths[@]}"; do
    [[ -d "$resource_path" ]] || continue
    while IFS= read -r world_file; do
      found_any=true
      printf '  %s\n' "$world_file"
    done < <(find "$resource_path" -maxdepth 3 -type f -name '*.world' 2>/dev/null | sort)
  done
  if [[ "$found_any" == false ]]; then
    echo "  None found."
  fi
fi
