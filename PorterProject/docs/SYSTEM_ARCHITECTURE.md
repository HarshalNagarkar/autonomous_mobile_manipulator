# Simulation architecture


The Xacro defines the four driven wheels, chassis, mast, three revolute joints
and two prismatic fingers. scene.py converts the URDF to Gazebo Harmonic SDF
and adds the world, simulated sensors and controllers. It uses local shapes
and needs no online model assets. stack.py starts the ROS 2 Jazzy nodes and
the ROS–Gazebo bridge. The controller runs in mission_node.py.

Gazebo's model odometry provides ideal simulation odometry, avoiding wheel slip
errors on the four-wheel skid steer. The IMU publishes /imu for monitoring.
The base masks its own LiDAR returns and sends /clean_scan to SLAM Toolbox.
SLAM Toolbox estimates map to odom and publishes /map. Nav2 planner_server
computes A* paths with NavFn on a costmap with a static map layer, live laser
obstacles and inflation. A custom velocity controller follows the path, requests
new plans and brakes for nearby returns. This uses the Nav2 ComputePathToPose
action with a custom follower. The named station coordinates are known. The
planner has no list of the obstacle positions.

MoveIt 2 plans arm joint paths using OMPL after analytic inverse kinematics.
The controller samples the timed trajectories and sends setpoints to Gazebo
joint position controllers. MoveIt uses the robot self-collision geometry.
Table clearance comes from the approach poses. Grasping uses a simulated
fixed joint gated by proximity and measured finger closure in grasp.cc.
The cube's Gazebo pose is used to verify the lift and delivery. This is an
assisted grasp model, with a simulated latch.

## Evidence and diagnostics

After a run, look in ~/PorterProject/run. The files are reused on the next run.

* events.txt records phases in simulation time. trajectory.csv is sampled
  odometry. detection.ppm is the RGB image at pickup.
* map.pgm and map.yaml contain the final SLAM occupancy grid.
* lab.sdf and porter.urdf contain the generated world and model.
* Each process has a log. If launch fails, check the terminal and gazebo.log
  first. The MoveIt planning service works without an octomap or a trajectory
  execution manager. The separate controller executes its plans.
* To inspect ROS topics from another terminal, run
  `source /opt/ros/jazzy/setup.bash`, then
  `export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`,
  then `ros2 topic list`. Useful topics include /map, /plan, /scan, /imu,
  /rgbd/image, /grasp_state, /joint_states and /mission_status.

