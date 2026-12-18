# WSU course environment: ROS 2 Jazzy + TurtleBot3 defaults.
#
# Sourced by
#   * login shells            (/etc/profile -> profile.d: ssh sessions, `bash -l`)
#   * every interactive bash  (appended to /etc/bash.bashrc: desktop terminals)
#   * ~me485/.bashrc, ABOVE the interactive guard (so `ssh host 'ros2 ...'` works)
# Re-sourcing inside one shell is a no-op (the guard variable is deliberately NOT
# exported, so sub-shells re-source and keep tab completion).

[ -n "${BASH_VERSION-}" ] || return 0 2>/dev/null || exit 0

if [ -z "${WSU_ROS_ENV_LOADED-}" ]; then
    WSU_ROS_ENV_LOADED=1
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"   # TURTLEBOT3
    export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-waffle}"
    if [ -f /opt/ros/jazzy/setup.bash ]; then
        # shellcheck disable=SC1091
        . /opt/ros/jazzy/setup.bash
    fi
    if [[ $- == *i* ]] && [ -f /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash ]; then
        # shellcheck disable=SC1091
        . /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash
    fi
fi
