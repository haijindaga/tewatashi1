# isaac_ros_graspgenx_interfaces (vendored)

Copied from NVIDIA Isaac ROS Grasping, release-5.1
(https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_grasping/tree/release-5.1/isaac_ros_graspgenx_interfaces),
Apache-2.0 (see LICENSE).

Why: Isaac ROS Grasping is NVIDIA's ROS 2 integration of GraspGenX, but it is
built for ROS 2 Lyrical on Jetson. This project runs ROS 2 Humble on an x86
PC, so it reuses the same message/action definitions (identical field names
and types) and implements the nodes itself on top of the official GraspGenX
ZMQ server.

Changes (2026-12-11):
- CMakeLists.txt: removed the isaac_ros_common version-info step
  (ament_index_get_resource / generate_version_info).
- package.xml: removed `<build_depend>isaac_ros_common</build_depend>`.
The .msg and .action files are unchanged.
