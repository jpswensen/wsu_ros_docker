ME485 helpers for the TurtleBot3 simulation (ROS 2 Jazzy, Gazebo "gz sim")

Nothing in here modifies files under /opt/ros: you do NOT need sudo or to copy anything into the ROS install.

1. Close the doorway of the Gazebo House (Midterm Project)
   The stock House world has an open doorway. turtlebot3_house_closed.world is the stock world plus one extra wall
   that fills the doorway, so the robot cannot wander out of the house into empty space. Start it exactly like
   turtlebot3_house.launch.py (same x_pose / y_pose arguments):

       ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_closed.launch.py x_pose:=-2.0 y_pose:=1.25

   Add gui:=false to run without the Gazebo window (faster, and works over ssh).

2. SLAM + Nav2 + RViz in one command (Midterm Project, in the closed House)

       # Phase 1: build the map while Nav2 drives the robot. Save it with
       #     ros2 run nav2_map_server map_saver_cli -f ~/my_map
       ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py

       # Phase 2: navigate on the saved map (start the robot where it was when you started mapping)
       ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py slam:=False map:=$HOME/my_map.yaml

   Arguments: slam, map, x_pose, y_pose, gui, rviz, params_file, use_sim_time, bond_timeout.
   bond_timeout (default 20): Nav2 shuts itself down ("CRITICAL FAILURE: SERVER ... IS DOWN") when one of its servers
   misses its heartbeat for this many seconds (Nav2's own default is 4). A slow, software-rendered simulation on a busy
   computer can cause that; the launch file therefore waits longer. bond_timeout:=0 switches the check off.
   To change planner/costmap parameters (inflation_radius, cost_scaling_factor, update frequencies ...) copy the
   TurtleBot3 parameters and pass your copy (see ../other/nav2_params.orig for what to change):

       cp ~/shared/ME485/other/nav2_params.orig ~/nav2_params.yaml
       ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py params_file:=$HOME/nav2_params.yaml

3. What used to be here (ROS 2 Humble, Gazebo Classic) and is no longer needed
   - The patched nav2_bringup/bringup_launch.py that delayed SLAM by 5 s: on Jazzy the "phantom obstacle at startup"
     does not occur (Gazebo's lidar publishes valid scans from the first message on), so the stock Nav2
     bringup_launch.py is used as it is.
   - The replacement TurtleBot3 House model.sdf: replaced by the closed world above.
