#!/usr/bin/env python3
"""Capture /gta/scan, /gta/lidar/points and 8092 state for six-layer evidence."""
import argparse
import json
import math
import struct
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--scans", type=int, default=6)
    ap.add_argument("--clouds", type=int, default=6)
    ap.add_argument("--seconds", type=float, default=12.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("sixlayer_probe")
    scans, clouds = [], []
    node.create_subscription(LaserScan, "/gta/scan", scans.append, qos_profile_sensor_data)
    node.create_subscription(PointCloud2, "/gta/lidar/points", clouds.append, qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < args.seconds and (len(scans) < args.scans or len(clouds) < args.clouds):
        rclpy.spin_once(node, timeout_sec=0.2)

    report = {"scan": [], "cloud": [], "pose": None, "health": None}
    for m in scans[: args.scans]:
        report["scan"].append({
            "stamp": m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            "frame": m.header.frame_id,
            "angle_min": m.angle_min,
            "angle_increment": m.angle_increment,
            "ranges": [round(r, 4) if math.isfinite(r) else ("inf" if math.isinf(r) else None)
                       for r in m.ranges],
        })
    for c in clouds[: args.clouds]:
        pts = []
        for i in range(c.width * c.height):
            x, y, z, ring = struct.unpack_from("<fffH2x", c.data, i * c.point_step)
            pts.append([round(x, 4), round(y, 4), round(z, 4), ring])
        report["cloud"].append({
            "stamp": c.header.stamp.sec + c.header.stamp.nanosec * 1e-9,
            "frame": c.header.frame_id, "points": pts,
        })
    try:
        with urllib.request.urlopen("http://127.0.0.1:8092/api/state", timeout=3) as r:
            state = json.load(r)
        report["pose"] = state.get("robot")
        report["health"] = state.get("health", {}).get("counters")
    except Exception as exc:  # noqa: BLE001
        report["state_error"] = str(exc)
    with open(args.out, "w") as f:
        json.dump(report, f, indent=1)
    print(json.dumps({"scans": len(report["scan"]), "clouds": len(report["cloud"]),
                      "pose": report["pose"], "counters": report["health"]}, ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
