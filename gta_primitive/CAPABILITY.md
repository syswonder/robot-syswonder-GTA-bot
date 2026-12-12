---
description: GTA V story-mode player exposed as a planar robot over ROS 2.
---

# GTA primitive

Bridges the local JSONL link (TCP 127.0.0.1:55900, spoken by GtaRobonix.asi or
`bridge/robot_sim.py`) to ROS 2:

- `robonix/primitive/chassis/odom` — `nav_msgs/Odometry` in `gta_odom` with
  child `gta_base_link`; the same pose is broadcast as TF.
- `robonix/primitive/lidar/lidar` — `sensor_msgs/LaserScan` (360°,
  `gta_laser` frame, `inf` for completed misses and values below `range_min`
  for unavailable rays). Static TF
  `gta_base_link -> gta_laser` is published at init. The six-layer plugin
  publishes 48 native rays per batch on a 192-slot grid starting at `-pi`
  with a 1.875° increment. Phases A/B/C/D select slots 0/2/1/3 modulo 4.
  Visible pedestrian returns may fill additional slots. Unobserved slots
  are zero and must never clear the map.
- `robonix/primitive/lidar/lidar3d` — hits-only `sensor_msgs/PointCloud2` on
  `/gta/lidar/points` (default). Five pitched layers (-7°, +10°, +22°, +36°,
  +52°) contribute `x/y/z` in `gta_laser` plus a `ring` field. Misses and
  unavailable rays are omitted; the planar scan remains the clearing source.
- `robonix/primitive/chassis/twist_in` — `geometry_msgs/Twist` subscribed on
  `/gta/cmd_vel` and forwarded with a bounded TTL while armed. The default
  command timeout is 500 ms. A disconnect or stale game state disarms motion.
- `robonix/primitive/camera/depth` — optional `sensor_msgs/Image` on
  `/gta/camera/depth`, `32FC1` little-endian metres (`step = 4 * width`).
  Missing/over-range pixels are `NaN`. Enabled only by manifest
  `depth_enabled: true`.
- `robonix/primitive/camera/intrinsics` — optional latched
  `sensor_msgs/CameraInfo` on `/gta/camera/camera_info` with the same stamp and
  frame as each depth image.

GPU mode uses 320 × 200 depth and broadcasts a dynamic transform from
`gta_odom` to `gta_camera_optical_frame` at capture time. Ray mode uses a
static transform from `gta_base_link` with `camera_forward_m` and
`camera_height_m` matching the ASI. Both modes require a fresh, ready
state in the same session.

Set `floor_height_m` to the measured elevation of the flat test scene in the
plugin's pose coordinates. The primitive subtracts it from the published `z`.
Set `laser_height_m` to the plugin's `scan_height_m` above the base,
0.60 m in the outdoor profile. With `ground_relative=1` the ASI sets the base
Z from street elevation and keeps the original entity coordinates for RTK.
The plugin reports its actual `scan_height_m` in state/hello frames; on a
mismatch with `laser_height_m` the driver logs it and drops scan and point
clouds so wrong geometry never reaches the map.

The map provider owns `map -> gta_odom`; this primitive never publishes it.
