"""GraspGenX grasp candidates as a ROS 2 action (client of the official server).

ROS interface = Isaac ROS GenerateGraspNode (isaac_ros_grasping release-5.1,
NVIDIA's ROS 2 integration of GraspGenX, which runs only on ROS 2 Lyrical /
Jetson); same interfaces (vendored isaac_ros_graspgenx_interfaces), topic
names and parameter names:

  subscribes  /graspgenx/segmented_object_cloud  sensor_msgs/PointCloud2
  action      /graspgenx/generate_grasps         GenerateGrasps
  publishes   /graspgenx/grasp_candidates        geometry_msgs/PoseArray (transient local)
  parameters  origin_frame, default_gripper_name, min_object_points,
              tf_timeout_sec, inference_timeout_sec, grasp_pose_tool

Inference = the official GraspGenX standalone ZMQ server
(client-server/graspgenx_server.py, run in GraspGenX's own environment), the
documented x86/dGPU path, called with the documented wire protocol (msgpack +
msgpack-numpy over ZMQ REQ/REP), action "infer_object" (segmented object
point cloud + sweep-volume params, planner graspmoe), as in jikkenn1. The
sweep-volume params come from GraspGenX's own SweepVolumeParams.from_gripper_config,
run once in GraspGenX's Python.

Poses: GraspGenX gripper frame (+Z approach, +X closing direction), moved to
origin_frame with TF, then multiplied by grasp_pose_tool. Candidates are NOT
checked for reachability or collision (MoveIt does that), as in Isaac ROS.
Also publishes /graspgenx/grasp_markers (MarkerArray) for RViz: the best
viz_top_k candidates, in one colour (viz_color), or red (lowest shown) to
green (highest) with viz_color_by_score.
"""

import json
import os
import subprocess
import threading
import time

import msgpack
import msgpack_numpy
import numpy as np
import rclpy
import zmq
from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from isaac_ros_graspgenx_interfaces.action import GenerateGrasps
from isaac_ros_graspgenx_interfaces.msg import GraspCandidate

from tewatashi_perception.grasp_utils import (
    gripper_lines, matrix_to_pose7, pose7_to_matrix, score_color, threshold_topk,
    to_origin_frame,
)

msgpack_numpy.patch()  # same as graspgenx/serving/zmq_client.py

PARAMS_SNIPPET = (
    "import json; from graspgenx.serving.types import SweepVolumeParams as S; "
    "d = S.from_gripper_config({name!r}).to_dict(); "
    "print(json.dumps({{k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in d.items()}}))"
)


def transform_to_matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return pose7_to_matrix([t.x, t.y, t.z, q.x, q.y, q.z, q.w])


class GraspGenXNode(Node):
    def __init__(self):
        super().__init__("graspgenx_generate_grasp_node")
        p = self.declare_parameter
        self.origin_frame = p("origin_frame", "base_link").value
        self.default_gripper = p("default_gripper_name", "robotiq_2f_85").value
        self.min_points = int(p("min_object_points", 100).value)
        self.tf_timeout = float(p("tf_timeout_sec", 2.0).value)
        self.inference_timeout = float(p("inference_timeout_sec", 60.0).value)
        tool = list(p("grasp_pose_tool", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]).value)
        if len(tool) != 7:
            raise ValueError("grasp_pose_tool must contain [x,y,z,qx,qy,qz,qw]")
        self.t_grasp_tool = pose7_to_matrix(tool)
        self.planner = p("planner", "graspmoe").value
        self.cloud_wait = float(p("cloud_wait_sec", 5.0).value)
        self.viz_top_k = int(p("viz_top_k", 20).value)
        # RViz colour: one colour (default green), or red->green by score.
        self.viz_color_by_score = bool(p("viz_color_by_score", False).value)
        self.viz_color = [float(c) for c in p("viz_color", [0.1, 0.8, 0.2]).value]
        self.server = (p("server_host", "127.0.0.1").value, int(p("server_port", 5556).value))
        self.graspgenx_python = os.path.expanduser(
            p("graspgenx_python", "~/GraspGenX/.venv/bin/python").value)
        self.graspgenx_root = os.path.expanduser(p("graspgenx_root", "~/GraspGenX").value)

        self._sweep_params = {}  # gripper name -> wire dict
        self._lock = threading.Lock()
        self._latest_cloud = None
        self._cloud_event = threading.Event()
        self._zmq = zmq.Context.instance()

        group = ReentrantCallbackGroup()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(
            PointCloud2, "/graspgenx/segmented_object_cloud", self._on_cloud, 10,
            callback_group=group)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pose_pub = self.create_publisher(PoseArray, "/graspgenx/grasp_candidates", latched)
        self.marker_pub = self.create_publisher(MarkerArray, "/graspgenx/grasp_markers", latched)
        self._action = ActionServer(
            self, GenerateGrasps, "/graspgenx/generate_grasps",
            execute_callback=self._execute, goal_callback=self._on_goal,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT, callback_group=group)
        self.get_logger().info(
            f"GraspGenX server tcp://{self.server[0]}:{self.server[1]}, "
            f"default gripper {self.default_gripper}, origin {self.origin_frame}")

    # ------------------------------------------------------------- inputs
    def _on_cloud(self, msg):
        with self._lock:
            self._latest_cloud = msg
        self._cloud_event.set()

    def _wait_for_cloud(self, header, handle):
        """Latest cloud; if the goal names a stamp, wait for the cloud with it."""
        want = (header.stamp.sec, header.stamp.nanosec)
        deadline = time.monotonic() + self.cloud_wait
        while True:
            with self._lock:
                cloud = self._latest_cloud
            if cloud is not None and (want == (0, 0) or
                                      (cloud.header.stamp.sec, cloud.header.stamp.nanosec) == want):
                return cloud
            if handle.is_cancel_requested or time.monotonic() > deadline:
                return None
            self._cloud_event.wait(0.1)
            self._cloud_event.clear()

    @staticmethod
    def _cloud_points(cloud):
        pts = point_cloud2.read_points(cloud, field_names=("x", "y", "z"), skip_nans=True)
        if hasattr(pts, "dtype") and pts.dtype.names:
            return np.column_stack([pts["x"], pts["y"], pts["z"]]).astype(np.float32)
        return np.asarray(list(pts), dtype=np.float32).reshape(-1, 3)

    # ------------------------------------------------------------- server
    def _sweep_params_for(self, gripper):
        if gripper not in self._sweep_params:
            out = subprocess.run(
                [self.graspgenx_python, "-c", PARAMS_SNIPPET.format(name=gripper)],
                cwd=self.graspgenx_root, capture_output=True, text=True, timeout=120)
            if out.returncode != 0:
                raise RuntimeError(
                    f"could not read sweep-volume params for {gripper!r} with "
                    f"{self.graspgenx_python}: {out.stderr.strip()[-300:]}")
            wire = json.loads(out.stdout.strip().splitlines()[-1])
            self._sweep_params[gripper] = {
                k: (np.asarray(v, dtype=np.float32) if isinstance(v, list) else v)
                for k, v in wire.items()}
            self.get_logger().info(f"sweep-volume params for {gripper}: {wire}")
        return self._sweep_params[gripper]

    def _request(self, payload):
        sock = self._zmq.socket(zmq.REQ)
        timeout_ms = int(self.inference_timeout * 1000)
        sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
        sock.setsockopt(zmq.SNDTIMEO, timeout_ms)
        sock.setsockopt(zmq.LINGER, 0)
        sock.connect(f"tcp://{self.server[0]}:{self.server[1]}")
        try:
            sock.send(msgpack.packb(payload, use_bin_type=True))
            response = msgpack.unpackb(sock.recv(), raw=False)
        except zmq.error.Again as exc:
            raise TimeoutError(
                f"GraspGenX server did not answer within {self.inference_timeout:.0f} s "
                "(is it running? first request also loads the model)") from exc
        finally:
            sock.close(linger=0)
        if isinstance(response, dict) and "error" in response:
            raise RuntimeError(f"GraspGenX server error: {response['error']}")
        return response

    # ------------------------------------------------------------- action
    def _on_goal(self, goal):
        if goal.num_grasps < 0 or not np.isfinite(goal.grasp_confidence_threshold):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, handle):
        goal = handle.request
        started = time.monotonic()
        result = GenerateGrasps.Result()
        result.object_result.object_id = goal.object.object_id

        def finish(message, ok=False):
            result.object_result.success = ok
            result.message = message
            result.processing_time_sec = time.monotonic() - started
            # One call site per severity (rclpy rejects mixed severities).
            if ok:
                self.get_logger().info(message)
            else:
                self.get_logger().warn(message)
            if handle.is_cancel_requested:
                handle.canceled()
            elif ok:
                handle.succeed()
            else:
                handle.abort()
            return result

        feedback = GenerateGrasps.Feedback(status="waiting for object cloud", progress=0.0)
        handle.publish_feedback(feedback)
        cloud = self._wait_for_cloud(goal.object.header, handle)
        if cloud is None:
            return finish("no object cloud with the requested stamp "
                          f"(waited {self.cloud_wait:.0f} s)")
        points = self._cloud_points(cloud)
        if len(points) < self.min_points:
            return finish(f"object cloud has {len(points)} points (< {self.min_points})")

        gripper = goal.gripper_name or self.default_gripper
        try:
            params = self._sweep_params_for(gripper)
            handle.publish_feedback(GenerateGrasps.Feedback(status="inference", progress=0.3))
            payload = {
                "action": "infer_object",
                "point_cloud": points,
                "sweep_volume_params": params,
                "num_grasps": int(goal.num_grasps) if goal.num_grasps > 0 else 100,
                "planner": self.planner,
            }
            response = self._request(payload)
        except (RuntimeError, TimeoutError, subprocess.TimeoutExpired, ValueError) as exc:
            return finish(str(exc))

        grasps, scores, tags = threshold_topk(
            response["grasps"], response["confidences"], response.get("branch_tags", []),
            float(goal.grasp_confidence_threshold), int(goal.top_k_grasps))
        try:
            tf = self.tf_buffer.lookup_transform(
                self.origin_frame, cloud.header.frame_id, Time.from_msg(cloud.header.stamp),
                timeout=Duration(seconds=self.tf_timeout))
        except TransformException:
            # The arm is still while perceiving, so the latest transform is the
            # same pose (needed for looping rosbag replay, where TF resets).
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.origin_frame, cloud.header.frame_id, Time(),
                    timeout=Duration(seconds=self.tf_timeout))
            except TransformException as exc:
                return finish(f"TF {cloud.header.frame_id} -> {self.origin_frame}: {exc}")
        poses = to_origin_frame(grasps, transform_to_matrix(tf), self.t_grasp_tool)

        stamp = cloud.header.stamp
        result.object_result.candidates = [
            self._candidate(m, float(s), str(t), stamp) for m, s, t in zip(poses, scores, tags)]
        self._publish(poses, scores, stamp, params)
        best = f", best {scores[0]:.2f}" if len(scores) else ""
        infer_ms = response.get("timing", {}).get("infer_ms", float("nan"))
        return finish(
            f"{len(scores)} candidates for {len(points)} points ({gripper}, {self.planner}"
            f"{best}, inference {infer_ms:.0f} ms)", ok=len(scores) > 0)

    def _candidate(self, matrix, score, tag, stamp):
        c = GraspCandidate()
        c.pose = PoseStamped()
        c.pose.header.frame_id = self.origin_frame
        c.pose.header.stamp = stamp
        c.pose.pose = self._pose(matrix)
        c.confidence = score
        c.source = tag
        return c

    @staticmethod
    def _pose(matrix):
        x, y, z, qx, qy, qz, qw = matrix_to_pose7(matrix)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x, pose.orientation.y = qx, qy
        pose.orientation.z, pose.orientation.w = qz, qw
        return pose

    def _publish(self, poses, scores, stamp, params):
        array = PoseArray()
        array.header.frame_id = self.origin_frame
        array.header.stamp = stamp
        array.poses = [self._pose(m) for m in poses]
        self.pose_pub.publish(array)

        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        n = min(self.viz_top_k, len(scores))
        if n:
            low, high = float(scores[n - 1]), float(scores[0])
            depth = float(params.get("fingertip_depth", 0.14) or 0.14)
            lines = gripper_lines(depth)
            for i in range(n):
                m = Marker()
                m.header.frame_id = self.origin_frame
                m.header.stamp = stamp
                m.ns = "graspgenx"
                m.id = i
                m.type = Marker.LINE_LIST
                m.action = Marker.ADD
                m.pose = self._pose(poses[i] @ np.linalg.inv(self.t_grasp_tool))
                m.scale.x = 0.003
                if self.viz_color_by_score:
                    r, g, b = score_color(float(scores[i]), low, high)
                else:
                    r, g, b = self.viz_color
                m.color = ColorRGBA(r=r, g=g, b=b, a=1.0)
                for a, b2 in lines:
                    m.points.append(Point(x=a[0], y=a[1], z=a[2]))
                    m.points.append(Point(x=b2[0], y=b2[1], z=b2[2]))
                markers.markers.append(m)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = GraspGenXNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
