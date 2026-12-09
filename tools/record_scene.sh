#!/usr/bin/env bash
# Record a short, compressed scene for offline development (rosbag2).
#
#   tools/record_scene.sh mug_h000            -> ~/bagstest/mug_h000 (3 s)
#   tools/record_scene.sh mug_h000 5          -> 5 s
#   BAG_DIR=~/bags tools/record_scene.sh x    -> another folder
#
# - zstd file compression (rosbag2 built-in, lossless): about 1/4 of the raw
#   size (desk_scene_02: 317 MB -> 84 MB). ros2 bag play decompresses by itself.
# - Stops by itself with SIGINT (same as Ctrl+C, so the bag is closed cleanly).
# - Topics: colour, depth aligned to colour, their camera_info, joint_states and
#   tf_static (kept for reference: the camera's factory frames; replay.launch.py
#   does not play it).
set -euo pipefail
name="${1:?usage: record_scene.sh NAME [SECONDS]}"
seconds="${2:-3}"
dir="${BAG_DIR:-$HOME/bagstest}"
mkdir -p "$dir"
if [ -e "$dir/$name" ]; then
  echo "already exists: $dir/$name (choose another name)" >&2
  exit 1
fi
# +1 s: ros2 bag record needs about a second to discover the topics.
timeout -s INT "$((seconds + 1))" ros2 bag record -o "$dir/$name" \
  --compression-mode file --compression-format zstd \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw /camera/camera/aligned_depth_to_color/camera_info \
  /joint_states /tf_static || true
echo "saved: $dir/$name"
du -sh "$dir/$name"
