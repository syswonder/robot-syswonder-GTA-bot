# GTA static map

Publishes `robonix/service/map/occupancy_grid` with reliable, transient-local QoS and provides the fixed transform from `map` to `gta_odom`.

In the deployment manifest, configure `map_yaml` with the path to a Nav2 trinary map YAML. Relative paths resolve from the deployment manifest directory. The map image must be 8-bit grayscale. The `map_topic` defaults to `/gta/map`. The optional `map_to_odom` holds `[x_m, y_m, yaw_rad]` and defaults to `[0, 0, 0]`.
