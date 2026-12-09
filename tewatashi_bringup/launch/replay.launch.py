"""Replay a recorded scene: robot pose, camera images and point cloud in RViz.

No robot, no driver, no MoveIt. Standard rosbag replay setup:
  - ros2 bag play --clock publishes the recorded time; every node here uses
    use_sim_time, so TF and images line up with the recorded time.
  - Only /joint_states and the camera topics are played. The recorded /tf and
    /tf_static are NOT played: robot_state_publisher recomputes TF from the
    CURRENT URDF (latest hand-eye result, table), so an old recording is shown
    with the current calibration.
  - The point cloud comes from pointcloud.launch.py (depth_image_proc).

Usage:
  ros2 launch tewatashi_bringup replay.launch.py bag:=$HOME/bags/desk_scene_02
  optional: rate:=0.5  kinematics_params_file:=<lab_calibration.yaml>
"""
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CAMERA = "/camera/camera"
PLAYED_TOPICS = [
    "/joint_states",
    f"{CAMERA}/color/image_raw",
    f"{CAMERA}/color/camera_info",
    f"{CAMERA}/aligned_depth_to_color/image_raw",
    f"{CAMERA}/aligned_depth_to_color/camera_info",
]


def bag_player(context):
    bag = os.path.expanduser(LaunchConfiguration("bag").perform(context))
    if not os.path.isdir(bag):
        raise RuntimeError(
            f"bag folder not found: {bag} "
            "(give the folder that holds metadata.yaml and the .db3 file)")
    rate = LaunchConfiguration("rate").perform(context)
    return [ExecuteProcess(
        cmd=["ros2", "bag", "play", bag, "--clock", "--loop", "--rate", rate,
             "--topics", *PLAYED_TOPICS],
        output="screen",
    )]


def generate_launch_description():
    description_file = PathJoinSubstitution(
        [FindPackageShare("tewatashi_description"), "urdf", "tewatashi_cell.urdf.xacro"])
    robot_description = ParameterValue(
        Command(["xacro ", description_file, " ur_type:=ur7e",
                 " kinematics_parameters_file:=", LaunchConfiguration("kinematics_params_file")]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    pointcloud = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("tewatashi_bringup"), "launch", "pointcloud.launch.py"])),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", PathJoinSubstitution(
            [FindPackageShare("tewatashi_bringup"), "rviz", "replay.rviz"])],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("bag", description="rosbag folder (holds metadata.yaml)"),
        DeclareLaunchArgument("rate", default_value="1.0", description="playback speed"),
        DeclareLaunchArgument(
            "kinematics_params_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur_description"), "config", "ur7e", "default_kinematics.yaml"]),
            description="robot calibration (lab_calibration.yaml for mm accuracy)"),
        robot_state_publisher,
        pointcloud,
        rviz,
        OpaqueFunction(function=bag_player),
    ])
