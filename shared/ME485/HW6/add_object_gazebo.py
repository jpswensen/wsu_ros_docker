#!/usr/bin/env python3
"""Spawn an object (by default a traffic cone) into the running Gazebo (gz sim) world.

Use this with the Turtlebot3 simulator, e.g. in the empty world:

    ros2 launch turtlebot3_gazebo empty_world.launch.py        # terminal 1
    python3 add_object_gazebo.py                               # terminal 2

The cone is downloaded from Gazebo Fuel the first time it is used and is then
kept in ~/.gz/fuel, so it keeps working without internet access afterwards.
(The ME485 Docker image already contains a copy.)

More examples:

    python3 add_object_gazebo.py --x 1.5 --y -0.5            # put the cone somewhere else
    python3 add_object_gazebo.py --name cone_2 --x 2.0       # add a second cone
    python3 add_object_gazebo.py --model "Fire Hydrant" --name fire_hydrant --x 1.0
    python3 add_object_gazebo.py --box 2.0 0.1 1.0 --name wall_1 --x 1.5 --y 1.0 --yaw 30   # a 2 m x 0.1 m x 1 m wall
    python3 add_object_gazebo.py --remove traffic_cone       # delete it again

Positions are in the Gazebo world frame (meters, yaw in degrees).  The robot's
/odom frame starts where the robot was spawned, so if you launched the robot
with x_pose/y_pose, remember that the world and /odom frames differ by that offset.
"""

import argparse
import re
import subprocess
import sys
import time

FUEL_URL = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/'


def gz_service(service, reqtype, reptype, request, timeout_ms=10000):
    """Call a Gazebo transport service through the `gz service` command line tool."""
    cmd = ['gz', 'service', '-s', service,
           '--reqtype', reqtype, '--reptype', reptype,
           '--timeout', str(timeout_ms), '--req', request]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_ms / 1000 + 5)
    except FileNotFoundError:
        sys.exit("The 'gz' command was not found. Source ROS first: source /opt/ros/jazzy/setup.bash")
    except subprocess.TimeoutExpired:
        sys.exit(f'Timed out calling {service}')
    return result.returncode == 0 and 'data: true' in result.stdout, result.stdout + result.stderr


def find_world_name():
    """Return the name of the running Gazebo world (the one that offers a /world/<name>/create service)."""
    try:
        listing = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True, timeout=15).stdout
    except FileNotFoundError:
        sys.exit("The 'gz' command was not found. Source ROS first: source /opt/ros/jazzy/setup.bash")
    except subprocess.TimeoutExpired:
        sys.exit('Timed out asking Gazebo for its services. Is the simulator running?')
    match = re.search(r'^/world/([^/\s]+)/create\s*$', listing, re.MULTILINE)
    if match is None:
        sys.exit('No running Gazebo world found. Start the simulator first, e.g.\n'
                 '    ros2 launch turtlebot3_gazebo empty_world.launch.py')
    return match.group(1)


def list_models():
    """Names of the models currently in the world (`gz model --list`)."""
    try:
        result = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True, timeout=30)
    except subprocess.TimeoutExpired:
        sys.exit('Timed out listing the models of the Gazebo world')
    return re.findall(r'^\s*-\s*(.+?)\s*$', result.stdout, re.MULTILINE)


def wait_until(condition, timeout):
    """Poll `condition()` until it is true or `timeout` seconds passed (Gazebo creates entities asynchronously)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.5)
    return condition()


def escape(text):
    """Escape a string for use inside a protobuf text-format string literal."""
    return text.replace('\\', '\\\\').replace('"', '\\"')


def spawn(world, model, name, x, y, z, yaw_deg, box=None):
    if name in list_models():
        print(f"There is already an object named '{name}'. Use --name something_else, or --remove {name}.",
              file=sys.stderr)
        return False
    yaw = yaw_deg * 3.141592653589793 / 180.0
    if box is not None:
        # A fixed rectangular obstacle (e.g. a wall) of the given size, standing on the ground at (x, y).
        sx, sy, sz = box
        geometry = f"<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
        sdf = (f"<sdf version='1.9'><model name='{name}'><static>true</static>"
               f"<pose>{x} {y} {z + sz / 2.0} 0 0 {yaw}</pose><link name='link'>"
               f"<visual name='visual'>{geometry}<material><ambient>0.7 0.7 0.7 1</ambient>"
               f"<diffuse>0.7 0.7 0.7 1</diffuse></material></visual>"
               f"<collision name='collision'>{geometry}</collision></link></model></sdf>")
    else:
        # An <include> of the Fuel model: Gazebo reuses the copy in ~/.gz/fuel when it
        # is already there and only downloads it when it is not.
        uri = model if model.startswith(('http://', 'https://', 'model://', '/')) else FUEL_URL + model
        sdf = (f"<sdf version='1.9'><include><uri>{uri}</uri><name>{name}</name>"
               f"<pose>{x} {y} {z} 0 0 {yaw}</pose></include></sdf>")
    ok, output = gz_service(f'/world/{world}/create', 'gz.msgs.EntityFactory', 'gz.msgs.Boolean',
                            f'sdf: "{escape(sdf)}"', timeout_ms=60000)  # first use may download the model
    if ok:
        ok = wait_until(lambda: name in list_models(), 60)
    if ok:
        print(f"Spawned '{name}' ({model}) at x={x}, y={y}, z={z}, yaw={yaw_deg} deg in world '{world}'")
    else:
        print(f"Could not spawn '{name}' (is the model name right, and does the computer have internet access "
              f"the first time a model is used?).\n{output.strip()}", file=sys.stderr)
    return ok


def remove(world, name):
    if name not in list_models():
        print(f"There is no object named '{name}' in world '{world}'.", file=sys.stderr)
        return False
    ok, output = gz_service(f'/world/{world}/remove', 'gz.msgs.Entity', 'gz.msgs.Boolean',
                            f'name: "{escape(name)}" type: MODEL')
    if ok:
        ok = wait_until(lambda: name not in list_models(), 60)
    if ok:
        print(f"Removed '{name}' from world '{world}'")
    else:
        print(f"Could not remove '{name}'.\n{output.strip()}", file=sys.stderr)
    return ok


def main():
    parser = argparse.ArgumentParser(description='Spawn an object into the running Gazebo world.')
    parser.add_argument('--model', default='Construction Cone',
                        help="Fuel model name (default: 'Construction Cone', i.e. a traffic cone) or a full model URI")
    parser.add_argument('--box', type=float, nargs=3, metavar=('LENGTH', 'WIDTH', 'HEIGHT'),
                        help='spawn a fixed rectangular obstacle of this size [m] (e.g. a wall) instead of a model; '
                             'its length is along x before --yaw is applied')
    parser.add_argument('--name', help='name of the new entity in the world (default: traffic_cone, or wall for --box)')
    parser.add_argument('--x', type=float, default=1.0, help='x position [m] (default: 1.0)')
    parser.add_argument('--y', type=float, default=0.0, help='y position [m] (default: 0.0)')
    parser.add_argument('--z', type=float, default=0.0, help='z position [m] (default: 0.0)')
    parser.add_argument('--yaw', type=float, default=0.0, help='yaw [deg] (default: 0)')
    parser.add_argument('--remove', metavar='NAME', help='remove the named entity instead of spawning one')
    parser.add_argument('--world', help='Gazebo world name (default: detect the running world)')
    args = parser.parse_args()

    world = args.world or find_world_name()
    if args.remove:
        ok = remove(world, args.remove)
    else:
        name = args.name or ('wall' if args.box else 'traffic_cone')
        ok = spawn(world, args.model, name, args.x, args.y, args.z, args.yaw, args.box)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
