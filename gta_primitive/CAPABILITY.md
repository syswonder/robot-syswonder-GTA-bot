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
  publishes interleaved A/B horizontal phases (`angle_min` at `-pi` or
  `-pi + 3.75°`, `angle_increment` 7.5°) with the batch sampling time.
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
  frame as each depth image. `camera_forward_m` (default `0.20`) and
  `camera_height_m` (default `1.0`) must match the ASI depth origin; test
  deployments use `floor_height_m: 0.0`.

When depth is enabled the primitive also broadcasts static TF
`gta_base_link -> gta_camera_optical_frame` (optical axes x right, y down,
z forward) and verifies the full `gta_odom -> camera` chain at capture time.
Depth frames require a fresh, ready state from the same session. Depth defaults
off; without it no depth publishers, camera static TF, or TF listener are
created.

Set `floor_height_m` to the measured elevation of the flat test scene in the
plugin's pose coordinates. The primitive subtracts it from the published `z`.
Set `laser_height_m` to the plugin's `scan_height_m` above the player origin,
0.60 m for the six-layer ASI. Both default to zero for the planar test fixture.
The plugin reports its actual `scan_height_m` in state/hello frames; on a
mismatch with `laser_height_m` the driver logs it and drops scan and point
clouds so wrong geometry never reaches the map.

The map provider owns `map -> gta_odom`; this primitive never publishes it.
