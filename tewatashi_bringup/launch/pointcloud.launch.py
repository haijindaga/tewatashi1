"""Coloured point cloud from the wrist D435.

Standard ROS 2 pipeline (image_pipeline): depth_image_proc's
PointCloudXyzrgbNode combines the depth image registered to the colour camera
(realsense2_camera with align_depth) and the colour image into a
sensor_msgs/PointCloud2 in camera_color_optical_frame. TF (URDF camera mount =
hand-eye result) places it in base_link.

The same nodes are used for the live camera (bringup.launch.py with
use_camera:=true) and for rosbag replay (replay.launch.py). The node only
computes while something subscribes to the cloud (e.g. the RViz PointCloud2
display), so it costs nothing when the display is off.

Input:  /camera/camera/color/image_raw, /camera/camera/color/camera_info,
        /camera/camera/aligned_depth_to_color/image_raw
Output: /camera/camera/depth_registered/points (best-effort QoS)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

CAMERA = "/camera/camera"


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    point_cloud = ComposableNode(
        package="depth_image_proc",
        plugin="depth_image_proc::PointCloudXyzrgbNode",
        name="point_cloud_xyzrgb",
        remappings=[
            ("rgb/camera_info", f"{CAMERA}/color/camera_info"),
            ("rgb/image_rect_color", f"{CAMERA}/color/image_raw"),
            ("depth_registered/image_rect", f"{CAMERA}/aligned_depth_to_color/image_raw"),
            ("points", f"{CAMERA}/depth_registered/points"),
        ],
        parameters=[{"use_sim_time": use_sim_time, "queue_size": 10}],
    )

    container = ComposableNodeContainer(
        name="pointcloud_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[point_cloud],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="true when replaying a rosbag with --clock"),
        container,
    ])
