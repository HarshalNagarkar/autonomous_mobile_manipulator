# Mechanical design

The differential-drive chassis has four wheels with 111 mm radius and a
516 mm track. The vertical mast supports the shoulder 540 mm above ground.
The upper arm and forearm measure 460 mm and 440 mm. Shoulder, elbow and
wrist rotate about parallel axes. The base turns to align the gripper with
the object. Two prismatic joints close the opposing fingers.

The warehouse and the cube are separate SDF files. The base targets in metres
are A (0, 0), B (3.8, 0) and C (0, 3.8). Table centres are (4.6, 0) and
(0, 4.6). The station targets are in robot_mission/config/layout.py.
The world geometry comes from robot_simulation/worlds/warehouse.sdf.
