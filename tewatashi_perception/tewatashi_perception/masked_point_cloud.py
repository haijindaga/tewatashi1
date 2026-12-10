"""Segmented object point cloud from registered depth + mask.

Mirrors Isaac ROS's PointCloudXYZMaskedNode (isaac_ros_depth_image_proc), as
used by NVIDIA's GraspGenX quickstart (isaac_ros_grasping release-5.1), which
runs only on ROS 2 Lyrical / Jetson. Same inputs, parameters and behaviour:

  depth_topic              sensor_msgs/Image  registered depth, 16UC1 [mm] or 32FC1 [m]
  camera_info_topic        sensor_msgs/CameraInfo of that depth image
  segmentation_mask_topic  sensor_msgs/Image  mono8, nonzero pixels = object
  output_topic             sensor_msgs/PointCloud2 (x, y, z float32) in the
                           depth image's optical frame

Depth, camera info and mask must have the same size and frame; they are
matched with an approximate-time synchronizer (sync_slop_sec). Points outside
[min_depth_m, max_depth_m] are dropped. The minimum point count is checked by
the grasp node (min_object_points), as in Isaac ROS.

In this project the task node publishes a snapshot (the depth image captured
together with the colour image, its camera info, and the SAM3 mask with the
same header), so the three always match exactly.
"""

import message_filters
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2

from tewatashi_perception.grasp_utils import depth_to_meters, masked_points


class MaskedPointCloud(Node):
    def __init__(self):
        super().__init__("masked_point_cloud")
        p = self.declare_parameter
        depth_topic = p("depth_topic", "/tewatashi/snapshot/depth").value
        info_topic = p("camera_info_topic", "/tewatashi/snapshot/camera_info").value
        mask_topic = p("segmentation_mask_topic", "/tewatashi/snapshot/mask").value
        output_topic = p("output_topic", "/graspgenx/segmented_object_cloud").value
        input_qos = p("input_qos", "DEFAULT").value
        self._min_depth = float(p("min_depth_m", 0.05).value)
        self._max_depth = float(p("max_depth_m", 2.0).value)
        slop = float(p("sync_slop_sec", 0.5).value)

        qos = QoSProfile(depth=5)
        if input_qos.upper() == "SENSOR_DATA":
            qos.reliability = ReliabilityPolicy.BEST_EFFORT
        subs = [
            message_filters.Subscriber(self, Image, depth_topic, qos_profile=qos),
            message_filters.Subscriber(self, CameraInfo, info_topic, qos_profile=qos),
            message_filters.Subscriber(self, Image, mask_topic, qos_profile=qos),
        ]
        self._sync = message_filters.ApproximateTimeSynchronizer(subs, queue_size=10, slop=slop)
        self._sync.registerCallback(self._on_inputs)
        # Transient local: the last object cloud stays visible in RViz after a
        # reset (e.g. rosbag loop); volatile subscribers still receive it.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(PointCloud2, output_topic, latched)
        self.get_logger().info(
            f"{depth_topic} + {mask_topic} -> {output_topic} "
            f"(depth {self._min_depth}-{self._max_depth} m, slop {slop} s)")

    def _on_inputs(self, depth, info, mask):
        if (depth.height, depth.width) != (mask.height, mask.width):
            self.get_logger().error(
                f"depth {depth.width}x{depth.height} and mask {mask.width}x{mask.height} differ")
            return
        if mask.encoding != "mono8":
            self.get_logger().error(f"mask must be mono8, got {mask.encoding}")
            return
        if mask.header.frame_id and mask.header.frame_id != depth.header.frame_id:
            self.get_logger().error(
                f"mask frame {mask.header.frame_id!r} != depth frame {depth.header.frame_id!r}")
            return
        try:
            depth_m = depth_to_meters(depth.data, depth.encoding, depth.height, depth.width, depth.step)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return
        mask_arr = np.frombuffer(mask.data, dtype=np.uint8).reshape(mask.height, mask.step)
        mask_arr = mask_arr[:, :mask.width]
        points = masked_points(depth_m, mask_arr, info.k, self._min_depth, self._max_depth)
        self._pub.publish(point_cloud2.create_cloud_xyz32(depth.header, points))
        self.get_logger().info(f"object cloud: {len(points)} points ({depth.header.frame_id})")


def main():
    rclpy.init()
    node = MaskedPointCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
