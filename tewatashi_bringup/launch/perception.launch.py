"""Perception nodes: SAM3, object point cloud, GraspGenX grasp candidates.

Included by bringup.launch.py (use_perception) and replay.launch.py
(perception:=true).

  sam3_server          SAM3 segmentation service (perception venv)
  masked_point_cloud   depth + mask -> /graspgenx/segmented_object_cloud
                       (as Isaac ROS PointCloudXYZMaskedNode)
  graspgenx_server     the official GraspGenX ZMQ server
                       (client-server/graspgenx_server.py) in GraspGenX's own
                       environment, bound to 127.0.0.1
  graspgenx_node       /graspgenx/generate_grasps action (as Isaac ROS
                       GenerateGraspNode), client of that server (perception venv)

If the GraspGenX checkout is missing, the GraspGenX parts are skipped with a
message and the rest still starts.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    python = os.path.expanduser(LaunchConfiguration("perception_python").perform(context))
    root = os.path.expanduser(LaunchConfiguration("graspgenx_root").perform(context))
    port = LaunchConfiguration("graspgenx_port").perform(context)
    config = os.path.join(get_package_share_directory("tewatashi_perception"), "config")
    sim = {"use_sim_time": use_sim_time}

    actions = [
        Node(
            package="tewatashi_perception", executable="sam3_server", name="sam3_server",
            output="screen", prefix=[python],
            parameters=[os.path.join(config, "sam3.yaml"), sim],
        ),
        Node(
            package="tewatashi_perception", executable="masked_point_cloud",
            name="masked_point_cloud", output="screen",
            parameters=[os.path.join(config, "masked_point_cloud.yaml"), sim],
        ),
    ]

    graspgenx_python = os.path.join(root, ".venv", "bin", "python")
    server_script = os.path.join(root, "client-server", "graspgenx_server.py")
    checkpoints = os.path.join(root, "ext", "graspgenx_checkpoints", "release")
    missing = [p for p in (graspgenx_python, server_script, checkpoints) if not os.path.exists(p)]
    if missing:
        actions.append(LogInfo(msg=(
            "GraspGenX not found, grasp candidates disabled. Missing: " + ", ".join(missing)
            + " (set graspgenx_root:=<GraspGenX checkout>)")))
        return actions

    if LaunchConfiguration("start_graspgenx_server").perform(context).lower() == "true":
        # Same arguments as jikkenn1's managed server, plus --host 127.0.0.1
        # (the server's default is 0.0.0.0) and the 2F-85 as default gripper.
        actions.append(ExecuteProcess(
            name="graspgenx_server",
            cmd=[graspgenx_python, server_script,
                 "--config", checkpoints,
                 "--assets_dir", os.path.join(root, "assets"),
                 "--default_gripper", "robotiq_2f_85",
                 "--host", "127.0.0.1", "--port", port],
            cwd=root, output="screen",
        ))
    actions.append(Node(
        package="tewatashi_perception", executable="graspgenx_node",
        name="graspgenx_generate_grasp_node", output="screen", prefix=[python],
        parameters=[os.path.join(config, "graspgenx.yaml"), sim, {
            "graspgenx_root": root,
            "graspgenx_python": graspgenx_python,
            "server_port": int(port),
        }],
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "perception_python",
            default_value="~/projects/handover_ws/venv_perception/bin/python",
            description="python of the perception venv (SAM3, GraspGenX client)"),
        DeclareLaunchArgument("graspgenx_root", default_value="~/GraspGenX",
                              description="official GraspGenX checkout (uv venv in .venv)"),
        DeclareLaunchArgument("graspgenx_port", default_value="5556"),
        DeclareLaunchArgument("start_graspgenx_server", default_value="true",
                              description="false if you run the server yourself"),
        OpaqueFunction(function=nodes),
    ])
