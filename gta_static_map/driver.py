"""Robonix provider for a deployment-owned, calibrated static map."""

from __future__ import annotations

import math
import os
from pathlib import Path
from threading import Lock

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.context import Context
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from robonix_api import Err, Ok, Service
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


CONTRACT = "robonix/service/map/occupancy_grid"
MAP_FRAME = "map"
ODOM_FRAME = "gta_odom"
PROVIDER_ID = os.getenv("ROBONIX_CAPABILITY_ID") or os.getenv("RBNX_INSTANCE_NAME", "gta_static_map")
service = Service(id=PROVIDER_ID, namespace="robonix/service/map")
runtime_lock = Lock()
runtime: tuple[Context, Node] | None = None


def planar_pose(values: list) -> tuple[float, float, float]:
    x, y, yaw = map(float, values)
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError("planar pose must contain three finite values")
    return x, y, yaw


def load_map(path: Path) -> OccupancyGrid:
    with path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or config.get("mode", "trinary") != "trinary":
        raise ValueError("map YAML must describe a trinary occupancy grid")

    resolution = float(config["resolution"])
    free = float(config["free_thresh"])
    occupied = float(config["occupied_thresh"])
    negate = config.get("negate", 0)
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("map resolution must be finite and positive")
    if not 0 <= free < occupied <= 1 or negate not in (0, 1):
        raise ValueError("map occupancy thresholds or negate are invalid")
    origin_x, origin_y, origin_yaw = planar_pose(config["origin"])

    with Image.open(path.parent / config["image"]) as image:
        if image.mode != "L":
            raise ValueError("map image must be 8-bit grayscale")
        width, height = image.size
        pixels = image.transpose(Image.Transpose.FLIP_TOP_BOTTOM).tobytes()

    grid = OccupancyGrid()
    grid.header.frame_id = MAP_FRAME
    grid.info.width = width
    grid.info.height = height
    grid.info.resolution = resolution
    grid.info.origin.position.x = origin_x
    grid.info.origin.position.y = origin_y
    grid.info.origin.orientation.z = math.sin(origin_yaw / 2)
    grid.info.origin.orientation.w = math.cos(origin_yaw / 2)

    cells = []
    for pixel in pixels:
        probability = (pixel if negate else 255 - pixel) / 255
        if probability > occupied:
            cells.append(100)
        elif probability < free:
            cells.append(0)
        else:
            cells.append(-1)
    grid.data = cells
    return grid


@service.on_init
def init(config: dict):
    global runtime
    with runtime_lock:
        if runtime is not None:
            return Ok()

        context = Context()
        node = None
        try:
            deployment_dir = Path(os.getenv("RBNX_INVOCATION_CWD", Path.cwd()))
            map_path = deployment_dir / config["map_yaml"]
            grid = load_map(map_path)
            x, y, yaw = planar_pose(config.get("map_to_odom", [0, 0, 0]))
            topic = config.get("map_topic", "/gta/map")
            rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("gta_static_map", context=context)
            publisher = node.create_publisher(
                OccupancyGrid,
                topic,
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )

            stamp = node.get_clock().now().to_msg()
            grid.header.stamp = stamp
            grid.info.map_load_time = stamp
            transform = TransformStamped()
            transform.header = grid.header
            transform.child_frame_id = ODOM_FRAME
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.z = math.sin(yaw / 2)
            transform.transform.rotation.w = math.cos(yaw / 2)

            StaticTransformBroadcaster(node).sendTransform(transform)
            publisher.publish(grid)
            service.declare_ros2_topic(CONTRACT, topic, qos="transient_local")
        except Exception as exc:
            if node is not None:
                node.destroy_node()
            if context.ok():
                rclpy.shutdown(context=context)
            return Err(f"static map initialization failed: {exc}")

        runtime = context, node
        print(f"Published {grid.info.width}×{grid.info.height} static map from {map_path} on {topic}")
        return Ok()


@service.on_shutdown
def shutdown():
    global runtime
    with runtime_lock:
        if runtime is not None:
            context, node = runtime
            node.destroy_node()
            rclpy.shutdown(context=context)
            runtime = None
    return Ok()


if __name__ == "__main__":
    service.run()
