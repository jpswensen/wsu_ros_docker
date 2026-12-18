#!/bin/bash
# Pre-download Gazebo Fuel models into the CURRENT user's Fuel cache so that the
# simulations start without internet access. Run at image build time as me485
# (see Dockerfile step 7); can also be run by hand:   wsu-prewarm-fuel
#
# Every model that the course worlds <include> from Fuel is listed here:
#   Ground Plane, Sun   turtlebot3_gazebo/worlds/*.world (empty_world,
#                       turtlebot3_world, turtlebot3_house, turtlebot3_dqn_stage1-4)
#   Construction Cone,  HW6 (spawn script) - must work offline
#   Fire Hydrant
# Versions are pinned in the URL (".../<Model Name>/<version>") so a rebuild always
# fetches the same revision; worlds that <include> the unversioned URI resolve to
# the newest CACHED version when offline. To add a model: append its URL here and
# look up the current version with
#   curl -s "https://fuel.gazebosim.org/1.0/OpenRobotics/models/<Model%20Name>" | jq .version
set -euo pipefail

# ROS' setup.bash is not `set -u` safe
set +u
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
set -u

MODELS=(
  "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Ground Plane/5"
  "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Sun/3"
  "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Construction Cone/3"
  "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Fire Hydrant/3"
)

for url in "${MODELS[@]}"; do
  echo "[prewarm-fuel] ${url}"
  gz fuel download -u "${url}"
done

echo "[prewarm-fuel] cache: ${HOME}/.gz/fuel"
find "${HOME}/.gz/fuel" -maxdepth 4 -type d | head -20
