"""Pure helpers for the masked point cloud and GraspGenX nodes (no ROS imports).

Kept separate so they can be tested without a ROS installation.
"""

import numpy as np


# ------------------------------------------------------------------ depth
def depth_to_meters(data, encoding, height, width, step=None):
    """sensor_msgs/Image depth -> (H, W) float32 meters (0 = invalid)."""
    if encoding in ("16UC1", "mono16"):
        row = (step // 2) if step else width
        depth = np.frombuffer(data, dtype=np.uint16).reshape(height, row)[:, :width]
        return depth.astype(np.float32) / 1000.0
    if encoding == "32FC1":
        row = (step // 4) if step else width
        depth = np.frombuffer(data, dtype=np.float32).reshape(height, row)[:, :width].copy()
        depth[~np.isfinite(depth)] = 0.0
        return depth
    raise ValueError(f"unsupported depth encoding {encoding!r} (16UC1 mm or 32FC1 m)")


def masked_points(depth_m, mask, k, min_depth_m, max_depth_m):
    """Back-project the masked depth pixels (pinhole K) -> (N, 3) float32.

    Same convention as GraspGenX's real-world scene loader and Isaac ROS's
    PointCloudXYZMaskedNode: nonzero mask pixels select the object; points are
    in the depth image's optical frame (x right, y down, z forward).
    """
    if depth_m.shape != mask.shape:
        raise ValueError(f"depth {depth_m.shape} and mask {mask.shape} differ in size")
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    select = (mask != 0) & (depth_m > min_depth_m) & (depth_m < max_depth_m)
    v, u = np.nonzero(select)
    z = depth_m[v, u]
    x = (u.astype(np.float32) - cx) * z / fx
    y = (v.astype(np.float32) - cy) * z / fy
    return np.stack([x, y, z], axis=1).astype(np.float32)


# ------------------------------------------------------------------ grasps
def threshold_topk(grasps, scores, tags, threshold, top_k):
    """Client-side selection, same rules as the official GraspGenX client
    (graspgenx/serving/zmq_client.py: _apply_threshold_topk): threshold <= 0
    disables the score filter, top_k <= 0 keeps everything; sorted by score."""
    grasps = np.asarray(grasps, dtype=np.float32).reshape(-1, 4, 4)
    scores = np.asarray(scores, dtype=np.float32).reshape(-1)
    tags = list(tags) if tags is not None else []
    if threshold > 0.0:
        keep = scores >= threshold
        grasps, scores = grasps[keep], scores[keep]
        tags = [t for t, k in zip(tags, keep) if k]
    order = np.argsort(-scores)
    if top_k > 0:
        order = order[:top_k]
    grasps, scores = grasps[order], scores[order]
    tags = [tags[i] for i in order] if tags else [""] * len(order)
    return grasps, scores, tags


def pose7_to_matrix(pose7):
    """[x, y, z, qx, qy, qz, qw] -> 4x4."""
    x, y, z, qx, qy, qz, qw = [float(v) for v in pose7]
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-9:
        raise ValueError("zero quaternion")
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    m = np.eye(4)
    m[:3, :3] = [
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ]
    m[:3, 3] = [x, y, z]
    return m


def matrix_to_pose7(m):
    """4x4 -> [x, y, z, qx, qy, qz, qw] (Shepperd's method)."""
    r = np.asarray(m, dtype=np.float64)[:3, :3]
    t = np.asarray(m, dtype=np.float64)[:3, 3]
    tr = np.trace(r)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        qw, qx, qy, qz = 0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        qw, qx, qy, qz = (r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        qw, qx, qy, qz = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        qw, qx, qy, qz = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s
    q = np.array([qx, qy, qz, qw])
    q /= np.linalg.norm(q)
    if q[3] < 0:
        q = -q
    return [float(t[0]), float(t[1]), float(t[2]), *[float(v) for v in q]]


def to_origin_frame(grasps_cloud, t_origin_cloud, t_grasp_tool):
    """Grasps in the cloud frame -> origin frame, then the tool offset:
    T_origin_tool = T_origin_cloud @ T_cloud_grasp @ T_grasp_tool
    (the same order as Isaac ROS GenerateGraspNode's grasp_pose_tool)."""
    return np.einsum("ij,njk,kl->nil", t_origin_cloud, grasps_cloud, t_grasp_tool)


def score_color(score, low, high):
    """Red (lowest shown) -> green (highest shown), like the Isaac ROS viewer."""
    a = 0.0 if high - low < 1e-9 else (score - low) / (high - low)
    a = float(min(max(a, 0.0), 1.0))
    return (1.0 - a, a, 0.0)


def gripper_lines(fingertip_depth, width=0.085, finger_length=0.045):
    """Line segments of a simple two-finger gripper in the GraspGenX gripper
    frame (+Z approach, +X closing direction), as pairs of 3D points."""
    d = float(fingertip_depth)
    palm = max(d - finger_length, 0.0)
    w = width / 2.0
    return [
        ((0.0, 0.0, 0.0), (0.0, 0.0, palm)),     # wrist -> palm
        ((-w, 0.0, palm), (w, 0.0, palm)),       # palm bar
        ((-w, 0.0, palm), (-w, 0.0, d)),         # finger
        ((w, 0.0, palm), (w, 0.0, d)),           # finger
    ]
