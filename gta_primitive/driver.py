"""GTA Robonix primitive: JSONL game link <-> ROS 2 robot contracts.

Owns:
  robonix/primitive/chassis/odom      nav_msgs/Odometry + TF gta_odom -> gta_base_link
  robonix/primitive/lidar/lidar       sensor_msgs/LaserScan in gta_laser
  robonix/primitive/chassis/twist_in  geometry_msgs/Twist consumed from /gta/cmd_vel

The static map provider owns map -> gta_odom; this driver never publishes it.
"""
from __future__ import annotations

import json
import math
import os
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path

from robonix_api import Err, Ok, Primitive
from robonix_api.ros import RosBackend

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "bridge"))

import bridge_core  # noqa: E402

gta_primitive = Primitive(id="gta_primitive", namespace="robonix/primitive")

_lock = threading.Lock()
_runtime: dict = {}


def _log(msg):
    print(f"[gta_primitive] {msg}", flush=True)


def _clock_now_ns():
    node = _runtime.get("node")
    if node is None:
        return time.time_ns()
    return int(node.get_clock().now().nanoseconds)


def _on_state(state):
    with _lock:
        previous = _runtime.get("state")
        twist = (0.0, 0.0)
        if (previous is not None and previous["ready"] and state["ready"]
                and previous.get("session") == state.get("session")):
            elapsed = state["t_game"] - previous["t_game"]
            if 0.001 <= elapsed <= 0.5:
                dx = state["pos"][0] - previous["pos"][0]
                dy = state["pos"][1] - previous["pos"][1]
                yaw = previous["yaw"]
                dyaw = math.remainder(state["yaw"] - yaw, math.tau)
                twist = ((dx * math.cos(yaw) + dy * math.sin(yaw)) / elapsed, dyaw / elapsed)
        _runtime["twist"] = twist
        _runtime["state"] = state
        _runtime["state_received"] = time.monotonic()
        laser_height = _runtime.get("laser_height")
        reported = state.get("scan_height_m")
        mismatch = None
        if reported is not None and laser_height is not None:
            mismatch = abs(float(reported) - float(laser_height)) > 0.03
            _runtime["scan_height_reported_m"] = float(reported)
        previous_mismatch = _runtime.get("height_mismatch")
        if mismatch is not None and bool(mismatch) != bool(previous_mismatch):
            _runtime["height_mismatch"] = bool(mismatch)
            _log(f"scan height {'MISMATCH' if mismatch else 'ok'} "
                 f"plugin={float(reported):.3f} tf={float(laser_height):.3f}")
        if math.isfinite(state["t_game"]):
            offset = _clock_now_ns() - int(state["t_game"] * 1e9)
            samples = _runtime.setdefault("clock_samples", deque(maxlen=64))
            last = _runtime.get("clock_offset_ns")
            if last is not None and abs(offset - last) > 2_000_000_000:
                samples.clear()
            mono = time.monotonic()
            samples.append((mono, offset))
            cutoff = mono - 5.0
            while samples and samples[0][0] < cutoff:
                samples.popleft()
            if samples:
                # Packet latency only inflates this estimate, so the minimum
                # over a short window tracks the game/ROS clock offset.
                _runtime["clock_offset_ns"] = min(off for _, off in samples)
        if not state["ready"] and _runtime.get("armed", False):
            _runtime["armed"] = False
            _runtime["bridge"].send_stop(state.get("reason", "not_ready"))


def _on_scan(scan):
    with _lock:
        _runtime["scan"] = scan


def _on_points(frame):
    with _lock:
        _runtime["points"] = frame


def _depth_drop(reason, detail=""):
    with _lock:
        drops = _runtime.setdefault("depth_drops", {})
        drops[reason] = drops.get(reason, 0) + 1
    _log(f"depth drop {reason} {detail}".rstrip())


def _beam_drop(kind, reason):
    now = time.monotonic()
    with _lock:
        drops = _runtime.setdefault("beam_drops", {})
        key = (kind, reason)
        drops[key] = drops.get(key, 0) + 1
        log_key = ("beam_log", kind, reason)
        if now - _runtime.get(log_key, 0.0) < 1.0:
            return
        _runtime[log_key] = now
    _log(f"{kind} drop {reason}")


def _rendered_optical_quat(pitch, roll, yaw):
    """GTA rotation order Z-X-Y, with optical axes X right, Y down, Z forward."""
    pitch_minus = (pitch - math.pi / 2.0) / 2.0
    pitch_plus = (pitch + math.pi / 2.0) / 2.0
    sr, cr = math.sin(roll / 2.0), math.cos(roll / 2.0)
    sy, cy = _yaw_quat(yaw)
    x, w = math.sin(pitch_minus) * cr, math.cos(pitch_minus) * cr
    y, z = math.cos(pitch_plus) * sr, math.sin(pitch_plus) * sr
    return cy * x - sy * y, cy * y + sy * x, cy * z + sy * w, cy * w - sy * z


def _on_depth(frame):
    with _lock:
        depth_pub = _runtime.get("depth_pub")
        info_pub = _runtime.get("camera_info_pub")
        tf_buffer = _runtime.get("tf_buffer")
        odom_frame = _runtime.get("odom_frame")
        camera_frame = _runtime.get("camera_frame")
        depth_source = _runtime.get("depth_source")
        tf_broadcaster = _runtime.get("tf_broadcaster")
        floor_height = _runtime.get("floor_height", 0.0)
        offset_ns = _runtime.get("clock_offset_ns")
        max_age_s = _runtime.get("depth_max_age_s", 2.5)
        last_stamp_ns = _runtime.get("last_depth_stamp_ns")
        state = _runtime.get("state")
        state_received = _runtime.get("state_received", 0.0)
        state_fresh_s = _runtime.get("state_fresh_s", 0.5)
    if depth_pub is None or info_pub is None or tf_buffer is None:
        _depth_drop("publisher_unavailable")
        return
    camera = frame.get("rendered_camera")
    if (depth_source == "gpu") != (camera is not None):
        _depth_drop("source_mismatch")
        return
    if (state is None or not state["ready"]
            or state.get("session") != frame.get("session")
            or time.monotonic() - state_received > state_fresh_s):
        _depth_drop("state_unusable")
        return
    if offset_ns is None:
        _depth_drop("no_clock_sample")
        return

    width, height = frame["width"], frame["height"]
    fx, fy, cx, cy = frame["fx"], frame["fy"], frame["cx"], frame["cy"]
    range_min, range_max = frame["range_min"], frame["range_max"]
    values = frame["depth_m"]
    if (len(values) != width * height
            or not all(math.isfinite(v) and v > 0.0 for v in (fx, fy))
            or not all(math.isfinite(v) for v in (cx, cy))
            or not (0.0 < range_min < range_max)):
        _depth_drop("bad_geometry")
        return
    if any(v is not None and (not math.isfinite(v) or not range_min <= v <= range_max)
           for v in values):
        _depth_drop("bad_depth")
        return

    stamp_ns = int(offset_ns + int(frame["t_game"] * 1e9))
    now_ns = _clock_now_ns()
    age_s = (now_ns - stamp_ns) / 1e9
    if age_s < -0.1:
        _depth_drop("future_stamp", f"{-age_s:.3f}s")
        return
    if age_s > max_age_s:
        _depth_drop("stale", f"{age_s:.3f}s")
        return
    if last_stamp_ns is not None and stamp_ns <= last_stamp_ns:
        _depth_drop("non_monotonic", f"{stamp_ns}<= {last_stamp_ns}")
        return

    from rclpy.duration import Duration
    from rclpy.time import Time
    capture_time = Time(nanoseconds=stamp_ns)
    stamp = capture_time.to_msg()
    if camera is not None:
        from geometry_msgs.msg import TransformStamped
        x, y, z, pitch, roll, yaw = camera
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = odom_frame
        transform.child_frame_id = camera_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z - floor_height
        q = transform.transform.rotation
        q.x, q.y, q.z, q.w = _rendered_optical_quat(pitch, roll, yaw)
        tf_broadcaster.sendTransform(transform)
    try:
        tf_buffer.lookup_transform(
            odom_frame, camera_frame, capture_time,
            timeout=Duration(seconds=0.05),
        )
    except Exception as exc:  # noqa: BLE001
        _depth_drop("no_tf", type(exc).__name__)
        return

    payload = bytearray(4 * width * height)
    for i, value in enumerate(values):
        struct.pack_into("<f", payload, i * 4,
                         float("nan") if value is None else float(value))

    from sensor_msgs.msg import CameraInfo, Image
    image = Image()
    image.header.stamp = stamp
    image.header.frame_id = camera_frame
    image.height = height
    image.width = width
    image.encoding = "32FC1"
    image.is_bigendian = 0
    image.step = 4 * width
    image.data = bytes(payload)

    info = CameraInfo()
    info.header.stamp = stamp
    info.header.frame_id = camera_frame
    info.width = width
    info.height = height
    info.distortion_model = "plumb_bob"
    info.d = [0.0] * 5
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]

    info_pub.publish(info)
    depth_pub.publish(image)
    valid = sum(1 for value in values if value is not None)
    with _lock:
        _runtime["last_depth_stamp_ns"] = stamp_ns
        frames = _runtime.get("depth_frames", 0) + 1
        _runtime["depth_frames"] = frames
        now = time.monotonic()
        do_log = now - _runtime.get("last_depth_log", 0.0) >= 1.0
        if do_log:
            _runtime["last_depth_log"] = now
    if do_log:
        _log(f"depth source={depth_source} {width}x{height} frames={frames} seq={frame['seq']} "
             f"age_ms={age_s * 1000:.0f} span_ms={frame['capture_span_s'] * 1000:.0f} "
             f"valid={valid}/{width * height}")


def _on_connection(connected, reason):
    with _lock:
        _runtime.update(armed=False, state=None, scan=None, points=None,
                        last_cmd_t=0.0, last_nonzero_t=0.0,
                        scan_seq_seen=-1, points_seq_seen=-1,
                        last_depth_stamp_ns=None, last_scan_stamp_ns=None,
                        last_points_stamp_ns=None, height_mismatch=None)
        samples = _runtime.get("clock_samples")
        if samples is not None:
            samples.clear()
        _runtime["clock_offset_ns"] = None
    _log(f"game link {'up' if connected else 'down'} ({reason})")


def _yaw_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


@gta_primitive.on_init
def init(cfg):
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.duration import Duration
    from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener

    host = str(cfg.get("host", "127.0.0.1"))
    port = int(cfg.get("port", 55900))
    odom_topic = str(cfg.get("odom_topic", "/gta/odom"))
    scan_topic = str(cfg.get("scan_topic", "/gta/scan"))
    points_topic = str(cfg.get("points_topic", "/gta/lidar/points"))
    cmd_topic = str(cfg.get("cmd_vel_topic", "/gta/cmd_vel"))
    depth_topic = str(cfg.get("depth_topic", "/gta/camera/depth"))
    camera_info_topic = str(cfg.get("camera_info_topic", "/gta/camera/camera_info"))
    odom_frame = str(cfg.get("odom_frame", "gta_odom"))
    base_frame = str(cfg.get("base_frame", "gta_base_link"))
    laser_frame = str(cfg.get("laser_frame", "gta_laser"))
    camera_frame = str(cfg.get("camera_frame", "gta_camera_optical_frame"))
    raw_depth_enabled = cfg.get("depth_enabled", False)
    depth_enabled = (raw_depth_enabled if isinstance(raw_depth_enabled, bool)
                     else str(raw_depth_enabled).strip().lower() in ("1", "true", "yes", "on"))
    depth_source = cfg.get("depth_source", "ray")
    if depth_source not in ("ray", "gpu"):
        return Err("depth_source must be ray or gpu")
    floor_height = float(cfg.get("floor_height_m", 0.0))
    laser_height = float(cfg.get("laser_height_m", 0.0))
    camera_forward = float(cfg.get("camera_forward_m", 0.20))
    camera_height = float(cfg.get("camera_height_m", 1.0))
    depth_max_age_s = float(cfg.get("depth_max_age_s", 2.5))
    if (not math.isfinite(floor_height) or not math.isfinite(laser_height)
            or laser_height < 0):
        return Err("floor_height_m and laser_height_m must be finite, "
                   "with laser_height_m nonnegative")
    if depth_enabled and (not math.isfinite(camera_forward)
                          or not math.isfinite(camera_height) or camera_height < 0
                          or not math.isfinite(depth_max_age_s) or depth_max_age_s <= 0):
        return Err("camera_forward_m finite, camera_height_m nonnegative, "
                   "depth_max_age_s positive")
    publish_hz = float(cfg.get("publish_hz", 20.0))
    cmd_ttl_ms = int(cfg.get("cmd_ttl_ms", 500))
    stale_s = float(cfg.get("stale_s", 2.0))
    command_fresh_s = min(stale_s, cmd_ttl_ms / 1000.0)
    max_lin = float(cfg.get("max_linear_mps", 1.0))
    max_ang = float(cfg.get("max_angular_rps", 1.5))
    rtk_enabled = cfg.get("rtk_enabled", False)
    rtk_yaw_offset = math.radians(float(cfg.get("rtk_yaw_offset_deg", 0.0)))
    if not isinstance(rtk_enabled, bool) or not math.isfinite(rtk_yaw_offset):
        return Err("rtk_enabled must be boolean and rtk_yaw_offset_deg finite")

    node = RosBackend.get().node
    if rtk_enabled:
        rtk_fix_pub = node.create_publisher(PoseWithCovarianceStamped, "/gta/gnss/rtk_fix", 10)
        rtk_status_pub = node.create_publisher(String, "/gta/gnss/rtk_status", 10)
    next_rtk_update = 0.0
    last_rtk_sample = None

    odom_pub = gta_primitive.create_publisher(
        "robonix/primitive/chassis/odom",
        topic=odom_topic, msg_type=Odometry, qos="reliable",
    )
    scan_pub = gta_primitive.create_publisher(
        "robonix/primitive/lidar/lidar",
        topic=scan_topic, msg_type=LaserScan, qos="best_effort",
    )
    points_pub = gta_primitive.create_publisher(
        "robonix/primitive/lidar/lidar3d",
        topic=points_topic, msg_type=PointCloud2, qos="best_effort",
    )
    depth_pub = None
    camera_info_pub = None
    if depth_enabled:
        depth_pub = gta_primitive.create_publisher(
            "robonix/primitive/camera/depth",
            topic=depth_topic, msg_type=Image, qos="best_effort",
        )
        camera_info_pub = gta_primitive.create_publisher(
            "robonix/primitive/camera/intrinsics",
            topic=camera_info_topic, msg_type=CameraInfo, qos="latched",
        )

    tf_broadcaster = TransformBroadcaster(node)
    static_tf = StaticTransformBroadcaster(node)

    from geometry_msgs.msg import TransformStamped
    base_to_laser = TransformStamped()
    base_to_laser.header.frame_id = base_frame
    base_to_laser.child_frame_id = laser_frame
    base_to_laser.transform.translation.z = laser_height
    base_to_laser.transform.rotation.w = 1.0
    static_tf.sendTransform(base_to_laser)

    base_to_camera = TransformStamped()
    base_to_camera.header.frame_id = base_frame
    base_to_camera.child_frame_id = camera_frame
    base_to_camera.transform.translation.x = camera_forward
    base_to_camera.transform.translation.z = camera_height
    # Optical axes: x right, y down, z forward in the base frame.
    base_to_camera.transform.rotation.x = -0.5
    base_to_camera.transform.rotation.y = 0.5
    base_to_camera.transform.rotation.z = -0.5
    base_to_camera.transform.rotation.w = 0.5
    # The TF listener is needed for stamped scan/points as well as depth: it
    # verifies that the odom -> laser chain exists at each sampling time.
    tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
    tf_listener = TransformListener(tf_buffer, node)
    if depth_enabled and depth_source == "ray":
        static_tf.sendTransform(base_to_camera)

    with _lock:
        _runtime.clear()

    bridge = bridge_core.BridgeServer(
        host=host, port=port,
        on_state=_on_state, on_scan=_on_scan, on_connection=_on_connection,
        log=lambda tag, detail: _log(f"bridge {tag} {detail}"),
        on_depth=_on_depth if depth_enabled else None,
        on_points=_on_points,
    )
    with _lock:
        _runtime.update(
            bridge=bridge, armed=False, node=node,
            depth_pub=depth_pub, camera_info_pub=camera_info_pub,
            scan_pub=scan_pub, points_pub=points_pub,
            tf_buffer=tf_buffer, tf_listener=tf_listener,
            base_frame=base_frame, odom_frame=odom_frame, laser_frame=laser_frame,
            camera_frame=camera_frame, laser_height=laser_height,
            depth_source=depth_source, tf_broadcaster=tf_broadcaster, floor_height=floor_height,
            depth_max_age_s=depth_max_age_s, state_fresh_s=command_fresh_s,
            last_depth_stamp_ns=None, last_scan_stamp_ns=None,
            last_points_stamp_ns=None, height_mismatch=None,
            depth_frames=0, depth_drops={},
        )
    try:
        bridge.start()
    except OSError as exc:
        return Err(f"bridge bind {host}:{port} failed: {exc}")

    def game_ready(now):
        state = _runtime.get("state")
        return (bridge.connected and state is not None and state["ready"]
                and now - _runtime["state_received"] <= command_fresh_s)

    def waiting_for_zero(now):
        return not _runtime["armed"] and now - _runtime.get("last_nonzero_t", 0.0) < command_fresh_s

    def on_motion_status(request, response):
        del request
        with _lock:
            now = time.monotonic()
            state = _runtime.get("state")
            ready = game_ready(now)
            waiting = waiting_for_zero(now)
            if not bridge.connected:
                reason = "disconnected"
            elif state is None or now - _runtime["state_received"] > command_fresh_s:
                reason = "stale"
            elif not ready:
                reason = state.get("reason", "not_ready")
            else:
                reason = "active_velocity" if waiting else "ok"
            response.message = json.dumps({
                "armed": bool(ready and _runtime["armed"]),
                "can_arm": bool(ready and not waiting),
                "reason": reason,
            })
        response.success = True
        return response

    def on_arm(request, response):
        del request
        with _lock:
            now = time.monotonic()
            if not game_ready(now):
                response.message = "Game link has no fresh controllable pose"
            elif waiting_for_zero(now):
                response.message = "Cancel the previous navigation run and wait for zero velocity"
            else:
                _runtime["armed"] = True
                response.success = True
                response.message = "Armed for a new navigation run"
        return response

    def on_disarm(request, response):
        del request
        with _lock:
            _runtime["armed"] = False
            bridge.send_stop("disarmed")
        response.success = True
        response.message = "Disarmed"
        return response

    arm_service = node.create_service(Trigger, "/gta/arm", on_arm)
    disarm_service = node.create_service(Trigger, "/gta/disarm", on_disarm)
    motion_status_service = node.create_service(Trigger, "/gta/motion_status", on_motion_status)

    def on_collision_status(request, response):
        del request
        wire = bridge_core.P
        response.message = json.dumps({
            "categories": wire.COLLISION_CATEGORIES,
            "default_flags": wire.COLLISION_DEFAULT,
            **bridge.collision_status(),
        })
        response.success = True
        return response

    def on_collision_config(request, response):
        params = request.parameters
        if (len(params) != 1 or params[0].name != "collision_flags"
                or params[0].value.type != ParameterType.PARAMETER_INTEGER):
            response.result.reason = "invalid_flags"
            return response
        try:
            reason = bridge.request_collision_flags(params[0].value.integer_value)
        except bridge_core.P.ProtocolError:
            reason = "invalid_flags"
        response.result.successful = reason == "ok"
        response.result.reason = reason
        return response

    collision_status_service = node.create_service(Trigger, "/gta/collision_status", on_collision_status)
    collision_config_service = node.create_service(
        SetParametersAtomically, "/gta/collision_config", on_collision_config,
    )

    def on_twist(msg):
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            return
        v = max(-max_lin, min(max_lin, v))
        w = max(-max_ang, min(max_ang, w))
        with _lock:
            now = time.monotonic()
            if v != 0.0 or w != 0.0:
                _runtime["last_nonzero_t"] = now
            if not _runtime.get("armed", False) or not game_ready(now):
                return
            _runtime["last_cmd_t"] = now
            _runtime["stop_sent"] = False
            bridge.send_cmd(v, w, ttl_ms=cmd_ttl_ms)

    gta_primitive.create_subscription(
        "robonix/primitive/chassis/twist_in",
        topic=cmd_topic, msg_type=Twist, callback=on_twist,
        qos="reliable", declare=False,
    )
    gta_primitive.declare_ros2_topic(
        "robonix/primitive/chassis/twist_in", cmd_topic, qos="reliable")

    def beam_stamp(t_game, last_key, max_age_s):
        """Map game time to ROS time and prove the laser TF exists there."""
        with _lock:
            offset_ns = _runtime.get("clock_offset_ns")
            last_ns = _runtime.get(last_key)
            tf_buffer = _runtime.get("tf_buffer")
            odom_frame = _runtime.get("odom_frame")
            laser_frame = _runtime.get("laser_frame")
        if offset_ns is None:
            return None, None, "no_clock_sample"
        stamp_ns = int(offset_ns + int(float(t_game) * 1e9))
        now_ns = _clock_now_ns()
        age_s = (now_ns - stamp_ns) / 1e9
        if age_s < -0.1:
            return None, None, f"future {-age_s:.3f}s"
        if age_s > max_age_s:
            return None, None, f"stale {age_s:.3f}s"
        if last_ns is not None and stamp_ns <= last_ns:
            return None, None, "non_monotonic"
        try:
            from rclpy.duration import Duration
            from rclpy.time import Time
            tf_buffer.lookup_transform(
                odom_frame, laser_frame, Time(nanoseconds=stamp_ns),
                timeout=Duration(seconds=0.05),
            )
        except Exception as exc:  # noqa: BLE001
            return None, None, f"no_tf {type(exc).__name__}"
        from rclpy.time import Time
        with _lock:
            _runtime[last_key] = stamp_ns
        return Time(nanoseconds=stamp_ns).to_msg(), age_s, None

    def publish_cloud(frame, stamp):
        count = int(frame["count"])
        xyz = frame["xyz"]
        ring = int(frame["ring"]) & 0xFFFF
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = laser_frame
        cloud.height = 1
        cloud.width = count
        cloud.fields = [
            PointField(name="x", offset=0, datatype=7, count=1),
            PointField(name="y", offset=4, datatype=7, count=1),
            PointField(name="z", offset=8, datatype=7, count=1),
            PointField(name="ring", offset=12, datatype=4, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 16
        cloud.row_step = 16 * count
        cloud.is_dense = True
        payload = bytearray(16 * count)
        for i in range(count):
            struct.pack_into("<fffH2x", payload, i * 16,
                             xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2], ring)
        cloud.data = bytes(payload)
        points_pub.publish(cloud)

    def tick():
        nonlocal next_rtk_update, last_rtk_sample
        now = node.get_clock().now().to_msg()
        monotonic_now = time.monotonic()
        age = bridge.state_age()
        with _lock:
            ready = game_ready(monotonic_now)
            rtk_state = _runtime.get("state") if ready and rtk_enabled else None
            if _runtime.get("armed", False) and not ready:
                _runtime["armed"] = False
                bridge.send_stop("state_timeout")


        if age is not None and age <= stale_s:
            with _lock:
                st = _runtime.get("state")
                vx, wz = _runtime.get("twist", (0.0, 0.0))
                last_cmd_t = _runtime.get("last_cmd_t", 0.0)
                stop_sent = _runtime.get("stop_sent", False)
            if st is not None:
                yaw = st["yaw"]
                qz, qw = _yaw_quat(yaw)
                z = st["pos"][2] - floor_height

                tf = TransformStamped()
                tf.header.stamp = now
                tf.header.frame_id = odom_frame
                tf.child_frame_id = base_frame
                tf.transform.translation.x = st["pos"][0]
                tf.transform.translation.y = st["pos"][1]
                tf.transform.translation.z = z
                tf.transform.rotation.z = qz
                tf.transform.rotation.w = qw
                tf_broadcaster.sendTransform(tf)

                odom = Odometry()
                odom.header.stamp = now
                odom.header.frame_id = odom_frame
                odom.child_frame_id = base_frame
                odom.pose.pose.position.x = st["pos"][0]
                odom.pose.pose.position.y = st["pos"][1]
                odom.pose.pose.position.z = z
                odom.pose.pose.orientation.z = qz
                odom.pose.pose.orientation.w = qw
                odom.twist.twist.linear.x = vx
                odom.twist.twist.angular.z = wz
                odom.pose.covariance[0] = 0.02
                odom.pose.covariance[7] = 0.02
                odom.pose.covariance[35] = 0.05
                odom.twist.covariance[0] = 0.05
                odom.twist.covariance[35] = 0.10
                odom_pub.publish(odom)

                with _lock:
                    if (bridge.connected and last_cmd_t and not stop_sent
                            and time.monotonic() - last_cmd_t > command_fresh_s):
                        bridge.send_stop("cmd_timeout")
                        _runtime["stop_sent"] = True

        with _lock:
            sc = _runtime.get("scan")
            seen = _runtime.get("scan_seq_seen", -1)
            mismatch = _runtime.get("height_mismatch")
        if sc is not None and sc["seq"] != seen:
            with _lock:
                _runtime["scan_seq_seen"] = sc["seq"]
            if mismatch:
                _beam_drop("scan", "scan_height_mismatch")
            else:
                stamp = None
                age_s = 0.0
                if sc.get("t_game") is not None:
                    stamp, age_s, why = beam_stamp(sc["t_game"], "last_scan_stamp_ns", 2.0)
                    if stamp is None:
                        _beam_drop("scan", why)
                else:
                    stamp = now   # legacy simulator frames have no t_game
                if stamp is not None:
                    scan = LaserScan()
                    scan.header.stamp = stamp
                    scan.header.frame_id = laser_frame
                    scan.angle_min = float(sc["angle_min"])
                    scan.angle_max = float(sc["angle_max"])
                    scan.angle_increment = float(sc["angle_increment"])
                    scan.range_min = float(sc["range_min"])
                    scan.range_max = float(sc["range_max"])
                    scan.ranges = [float(r) for r in sc["ranges"]]
                    scan_pub.publish(scan)
                    with _lock:
                        if time.monotonic() - _runtime.get("last_scan_log", 0.0) >= 1.0:
                            _runtime["last_scan_log"] = time.monotonic()
                            do_log = True
                        else:
                            do_log = False
                    if do_log:
                        _log(f"scan phase={sc.get('phase', '?')} bins={len(sc['ranges'])} "
                             f"seq={sc['seq']} age_ms={age_s * 1000:.0f} "
                             f"span_ms={sc.get('capture_span_s', 0.0) * 1000:.0f}")

        with _lock:
            pf = _runtime.get("points")
            pseen = _runtime.get("points_seq_seen", -1)
            mismatch = _runtime.get("height_mismatch")
        if pf is not None and pf["seq"] != pseen:
            with _lock:
                _runtime["points_seq_seen"] = pf["seq"]
            if mismatch:
                _beam_drop("points", "scan_height_mismatch")
            else:
                stamp, age_s, why = beam_stamp(pf["t_game"], "last_points_stamp_ns", 3.5)
                if stamp is None:
                    _beam_drop("points", why)
                else:
                    publish_cloud(pf, stamp)
                    with _lock:
                        if time.monotonic() - _runtime.get("last_points_log", 0.0) >= 1.0:
                            _runtime["last_points_log"] = time.monotonic()
                            do_log = True
                        else:
                            do_log = False
                    if do_log:
                        _log(f"points ring={pf['ring']} elev={pf['elevation_deg']:.1f} "
                             f"count={pf['count']} seq={pf['seq']} "
                             f"age_ms={age_s * 1000:.0f} "
                             f"span_ms={pf['capture_span_s'] * 1000:.0f}")

        # The fix and its quality status share a ROS stamp and session ID.
        if rtk_enabled and monotonic_now >= next_rtk_update:
            next_rtk_update = monotonic_now + 0.2
            valid = rtk_state is not None and "game_pos" in rtk_state
            sample = (rtk_state["session"], rtk_state["seq"]) if valid else None
            if not valid or sample != last_rtk_sample:
                last_rtk_sample = sample
                stamp_ns = now.sec * 1_000_000_000 + now.nanosec
                sigma_xy = 0.05
                rtk_status_pub.publish(String(data=json.dumps({
                    "stamp_ns": stamp_ns, "valid": valid,
                    "fix_type": "RTK_FIXED" if valid else "NO_FIX",
                    "sigma_xy": sigma_xy if valid else None,
                    "session": sample[0] if valid else "",
                    "source": "gta_simulated",
                })))
                if valid:
                    fix = PoseWithCovarianceStamped()
                    fix.header.stamp = now
                    fix.header.frame_id = "campus_rtk"
                    position = fix.pose.pose.position
                    position.x, position.y, position.z = rtk_state["game_pos"]
                    orientation = fix.pose.pose.orientation
                    orientation.z, orientation.w = _yaw_quat(rtk_state["yaw"] + rtk_yaw_offset)
                    for axis in (0, 7, 14, 35):
                        fix.pose.covariance[axis] = sigma_xy ** 2
                    rtk_fix_pub.publish(fix)

    timer = node.create_timer(1.0 / publish_hz, tick)

    with _lock:
        _runtime.update({
            "bridge": bridge, "timer": timer, "cmd_ttl_ms": cmd_ttl_ms,
            "services": (arm_service, disarm_service, motion_status_service,
                         collision_status_service, collision_config_service),
        })
    _log(f"listening on {host}:{port}; odom={odom_topic} scan={scan_topic} "
         f"points={points_topic} cmd={cmd_topic} depth={'on' if depth_enabled else 'off'} "
         f"topic={depth_topic} camera_info={camera_info_topic} "
         f"laser_height={laser_height:.3f}")
    return Ok()


@gta_primitive.on_shutdown
def shutdown():
    with _lock:
        bridge = _runtime.get("bridge")
        timer = _runtime.get("timer")
    if bridge is not None:
        bridge.send_stop("shutdown")
        bridge.close()
    if timer is not None:
        try:
            timer.cancel()
        except Exception:  # noqa: BLE001
            pass
    with _lock:
        _runtime.clear()
    return Ok()


if __name__ == "__main__":
    gta_primitive.run()
