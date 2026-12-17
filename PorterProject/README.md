# Porter autonomous mobile manipulator

Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic

Save PorterProject.zip to Downloads and run the following from a desktop terminal.

    python3 ~/Downloads/PorterProject.zip

The first run extracts the editable project to ~/PorterProject and installs missing
dependencies using sudo. Repeating the command keeps your edits. The older
~/PorterSim project is separate. Run only one simulation at a time.

If you unpacked the project yourself, open a terminal inside the folder containing
start.sh and run `bash start.sh`. Use `bash start.sh --headless` for a test without
the desktop windows. Exit with Ctrl+C. The project launcher builds the gripper
plugin and reads the workspace sources directly, so no manual build is needed.

## Mission

Start on the blue pad, go around the obstacles, pick up the red cube on the
tan table, deliver it to the green table, and return home. A, B and C appear
on the live map only. The Gazebo floor has no station lettering.

## Workspace

Each directory under ros2_ws/src is an ament_cmake package.

| Package | Purpose |
| --- | --- |
| robot_bringup | Launch entry point and process supervision |
| robot_control | Gazebo gripper attachment plugin |
| robot_description | Xacro assembly and five geometry components |
| robot_mission | Mission state transitions, goal coordinates and arm poses |
| robot_moveit_config | Semantic description of the planning groups |
| robot_navigation | Nav2 costmap and planner settings, live map viewer |
| robot_perception | Red cube detection using RGB and depth |
| robot_simulation | Warehouse, cube model, sensor bridge and world assembly |

See docs/SYSTEM_ARCHITECTURE.md for the data flow and logs. Generated files
are written to run/. Keep the launch script and the workspace together.

## Optional ROS 2 launch

After first setup, developers with colcon installed can run the following
from the project root in a fresh terminal. Keep the source tree in place
because the launch file calls the same start.sh as the ZIP.

    source /opt/ros/jazzy/setup.bash
    cd ros2_ws
    colcon build --executor sequential
    source install/setup.bash
    ros2 launch robot_bringup autonomous_mission.launch.py
