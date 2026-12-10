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
#   ros2 bag record needs a few seconds to find the topics before it records
#   anything, so the process runs SECONDS + 5 s; a recording stopped too early
#   is empty (seen on 2026-12-10). The message counts are checked at the end.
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
echo "recording $dir/$name: keep still for about $((seconds + 5)) s ..."
timeout -s INT "$((seconds + 5))" ros2 bag record -o "$dir/$name" \
  --compression-mode file --compression-format zstd \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw /camera/camera/aligned_depth_to_color/camera_info \
  /joint_states /tf_static || true
echo "saved: $dir/$name ($(du -sh "$dir/$name" | cut -f1))"
# Check that images and joint states were recorded.
info="$(ros2 bag info "$dir/$name")"
count() { echo "$info" | grep -E "Topic: $1 " | sed -E 's/.*Count: ([0-9]+).*/\1/' | head -1; }
color="$(count /camera/camera/color/image_raw)"; color="${color:-0}"
depth="$(count /camera/camera/aligned_depth_to_color/image_raw)"; depth="${depth:-0}"
joints="$(count /joint_states)"; joints="${joints:-0}"
echo "colour images: $color, depth images: $depth, joint_states: $joints"
if [ "$color" -lt 20 ] || [ "$depth" -lt 20 ] || [ "$joints" -lt 1 ]; then
  echo "WARNING: too few messages. Is bringup running with use_camera:=true?" >&2
  echo "         Record again with another name (or a longer time: $0 $name 5)." >&2
  exit 2
fi
echo "OK"
