# Robot Assets

This directory contains source assets retained from the ROS 1 Elfin-S package
for the ROS 2 migration.

`elfin_description/` contains the S05, S10, S20, and S30 URDF/Xacro geometry,
STL meshes, materials, and Gazebo visual properties. These upstream assets are retained separately from the product ROS 2
package in `src/elfin_description`. ROS 1 launch files, Catkin metadata, transmissions, controllers,
EtherCAT drivers, and MoveIt 1 configuration were removed from the Humble
workspace.

`suction_panel/` preserves the two original I002 V1.31 gripper archives.
Together they contain all 101 files of the former unpacked vendor model.
The simulation uses the approved attachment geometry in `luggage_description`.
