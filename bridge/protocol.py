"""JSON Lines v1 protocol for the GTA <-> Robonix bridge.

Pure (no ROS, no sockets) so it is unit-testable in isolation.

Wire format: one JSON object per line, UTF-8, LF terminated.
Every message carries integer ``v`` (protocol version) and string ``type``.

Direction summary
-----------------
game/plugin -> bridge : hello, state, scan, points, depth, ack, error
bridge -> game/plugin : hello_ack, cmd, stop, collision_config, error

Invariants enforced here and by the endpoints:
  * ``v`` must equal PROTO_VERSION (else rejected, no motion).
  * line length <= MAX_LINE bytes.
  * all floats finite (no NaN / +-inf); reject otherwise.
  * per-session ``seq`` strictly increasing; stale/duplicate cmds ignored.
  * cmd velocities bounded by MAX_LINEAR / MAX_ANGULAR.
  * cmd TTL bounded by [TTL_MIN_MS, TTL_MAX_MS].
"""
from __future__ import annotations

import base64
import binascii
import json
import math
import struct

PROTO_VERSION = 1
MAX_LINE = 192 * 1024  # 320x200 packed depth is 170,668 base64 characters
TTL_DEFAULT_MS = 500
TTL_MIN_MS = 50
TTL_MAX_MS = 2000
MAX_LINEAR = 1.0     # m/s, walking-scale cap for the GTA robot
MAX_ANGULAR = 1.5    # rad/s
STATE_HZ = 20
SCAN_HZ = 10
SCAN_BINS = 72
SCAN_RANGE_MIN = 0.20
SCAN_RANGE_MAX = 12.0
DEPTH_MAX_WIDTH = 64
DEPTH_MAX_HEIGHT = 48
DEPTH_MAX_PIXELS = 4096
GPU_DEPTH_MAX_WIDTH = 320
GPU_DEPTH_MAX_HEIGHT = 200
DEPTH_MAX_SPAN_S = 5.0
DEPTH_RANGE_MIN = 0.20
DEPTH_RANGE_MAX = 12.0
SCAN_MAX_SPAN_S = 5.0
SCAN_HEIGHT_MAX_M = 5.0
POINTS_MAX = 64
POINTS_MAX_SPAN_S = 3.0
POINTS_COORD_MAX_M = 20.0
COLLISION_CATEGORIES = {
    "world": 0x01,
    "objects": 0x10,
    "vehicles": 0x02,
    "pedestrians": 0x04,
    "ragdolls": 0x08,
    "foliage": 0x100,
    "glass": 0x40,
    "pickups": 0x20,
}
COLLISION_DEFAULT = sum(COLLISION_CATEGORIES[key]
                        for key in ("world", "objects", "vehicles", "pedestrians"))
COLLISION_ALLOWED = sum(COLLISION_CATEGORIES.values())

GAME_TYPES = {"hello", "state", "scan", "points", "depth", "ack", "error"}
BRIDGE_TYPES = {"hello_ack", "cmd", "stop", "collision_config", "error"}


class ProtocolError(Exception):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code = code
        self.detail = detail


def encode(obj: dict) -> bytes:
    return (json.dumps(obj, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")


def _finite(x, name):
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        raise ProtocolError("bad_type", f"{name} not a number")
    if not math.isfinite(float(x)):
        raise ProtocolError("non_finite", name)
    return float(x)


def _require(msg, key):
    if key not in msg:
        raise ProtocolError("missing_field", key)
    return msg[key]


def _check_version(msg):
    v = msg.get("v")
    if v != PROTO_VERSION:
        raise ProtocolError("bad_version", str(v))
    return v


class LineFramer:
    """Incremental newline splitter with a hard per-line cap."""

    def __init__(self, max_line: int = MAX_LINE):
        self.max_line = max_line
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[dict]:
        out = []
        self._buf.extend(data)
        if len(self._buf) > self.max_line and b"\n" not in self._buf:
            # No terminator within cap: oversize frame.
            self._buf.clear()
            raise ProtocolError("oversize", f">{self.max_line}")
        while True:
            idx = self._buf.find(b"\n")
            if idx < 0:
                break
            raw = bytes(self._buf[:idx])
            del self._buf[: idx + 1]
            if not raw.strip():
                continue
            if len(raw) > self.max_line:
                raise ProtocolError("oversize", str(len(raw)))
            try:
                obj = json.loads(raw.decode("utf-8"))
            except Exception as e:  # noqa
                raise ProtocolError("bad_json", str(e))
            if not isinstance(obj, dict):
                raise ProtocolError("bad_json", "not an object")
            out.append(obj)
        return out


# ---------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------

def validate_hello(msg: dict) -> dict:
    _check_version(msg)
    if msg.get("type") != "hello":
        raise ProtocolError("bad_type", msg.get("type"))
    session = _require(msg, "session")
    if not isinstance(session, str) or not session:
        raise ProtocolError("bad_session", str(session))
    return msg


def validate_collision_flags(flags: int) -> int:
    if type(flags) is not int or flags <= 0 or flags & ~COLLISION_ALLOWED:
        raise ProtocolError("bad_collision_flags", str(flags))
    return flags


def validate_state(msg: dict) -> dict:
    _check_version(msg)
    if msg.get("type") != "state":
        raise ProtocolError("bad_type", msg.get("type"))
    pos = _require(msg, "pos")
    if not isinstance(pos, (list, tuple)) or len(pos) != 3:
        raise ProtocolError("bad_pos", str(pos))
    pos = [_finite(p, "pos") for p in pos]
    yaw = _finite(_require(msg, "yaw"), "yaw")
    seq = _require(msg, "seq")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        raise ProtocolError("bad_seq", str(seq))
    t_game = _finite(_require(msg, "t_game"), "t_game")
    out = dict(msg)
    out["pos"] = pos
    if "game_pos" in msg:
        game_pos = msg["game_pos"]
        if not isinstance(game_pos, (list, tuple)) or len(game_pos) != 3:
            raise ProtocolError("bad_pos", "game_pos")
        out["game_pos"] = [_finite(component, "game_pos") for component in game_pos]
    out["yaw"] = yaw
    out["t_game"] = t_game
    out["ready"] = bool(msg.get("ready", False))
    out["walking"] = bool(msg.get("walking", False))
    out["speed"] = _finite(msg.get("speed", 0.0), "speed")
    if "collision_flags" in msg:
        out["collision_flags"] = validate_collision_flags(msg["collision_flags"])
    if "scan_height_m" in msg:
        height = _finite(msg["scan_height_m"], "scan_height_m")
        if height < 0.0 or height > SCAN_HEIGHT_MAX_M:
            raise ProtocolError("bad_scan_height", str(height))
        out["scan_height_m"] = height
    return out


def validate_scan(msg: dict) -> dict:
    _check_version(msg)
    if msg.get("type") != "scan":
        raise ProtocolError("bad_type", msg.get("type"))
    ranges = _require(msg, "ranges")
    if not isinstance(ranges, list) or not ranges:
        raise ProtocolError("bad_ranges", "empty")
    if len(ranges) > 2048:
        raise ProtocolError("bad_ranges", "too many")
    norm = []
    for i, r in enumerate(ranges):
        if isinstance(r, str) and r in ("inf", "+inf", "Infinity"):
            norm.append(math.inf)
            continue
        fr = _finite(r, f"ranges[{i}]")
        if fr < 0:
            raise ProtocolError("bad_range", f"negative {fr}")
        norm.append(fr)
    out = dict(msg)
    out["ranges"] = norm
    out["angle_min"] = _finite(_require(msg, "angle_min"), "angle_min")
    out["angle_max"] = _finite(_require(msg, "angle_max"), "angle_max")
    out["angle_increment"] = _finite(_require(msg, "angle_increment"), "angle_increment")
    out["range_min"] = _finite(msg.get("range_min", SCAN_RANGE_MIN), "range_min")
    out["range_max"] = _finite(msg.get("range_max", SCAN_RANGE_MAX), "range_max")
    seq = _require(msg, "seq")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        raise ProtocolError("bad_seq", str(seq))
    # Optional six-layer metadata. Legacy 72-bin simulator frames omit it.
    if "bins" in msg:
        bins = msg["bins"]
        if not isinstance(bins, int) or isinstance(bins, bool) or bins < 1:
            raise ProtocolError("bad_bins", str(bins))
        if bins != len(norm):
            raise ProtocolError("bad_bins", f"{bins} != {len(norm)}")
        out["bins"] = bins
    if "t_game" in msg:
        out["t_game"] = _finite(msg["t_game"], "t_game")
    if "capture_span_s" in msg:
        span = _finite(msg["capture_span_s"], "capture_span_s")
        if span < 0.0 or span > SCAN_MAX_SPAN_S:
            raise ProtocolError("bad_span", str(span))
        out["capture_span_s"] = span
    if "scan_height_m" in msg:
        height = _finite(msg["scan_height_m"], "scan_height_m")
        if height < 0.0 or height > SCAN_HEIGHT_MAX_M:
            raise ProtocolError("bad_scan_height", str(height))
        out["scan_height_m"] = height
    if "phase" in msg:
        if msg["phase"] not in ("A", "B", "C", "D"):
            raise ProtocolError("bad_phase", str(msg["phase"]))
        out["phase"] = msg["phase"]
    return out


def validate_points(msg: dict) -> dict:
    """Validate a hits-only point batch from one auxiliary pitch layer.

    Points are already expressed in the batch's laser frame; the wire carries
    a flat x,y,z list (no inf/NaN, no miss markers)."""
    _check_version(msg)
    if msg.get("type") != "points":
        raise ProtocolError("bad_type", msg.get("type"))
    session = _require(msg, "session")
    if not isinstance(session, str) or not session:
        raise ProtocolError("bad_session", str(session))
    seq = _require(msg, "seq")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        raise ProtocolError("bad_seq", str(seq))
    t_game = _finite(_require(msg, "t_game"), "t_game")
    span = _finite(_require(msg, "capture_span_s"), "capture_span_s")
    if span < 0.0 or span > POINTS_MAX_SPAN_S:
        raise ProtocolError("bad_span", str(span))
    height = _finite(msg.get("scan_height_m", 0.0), "scan_height_m")
    if height < 0.0 or height > SCAN_HEIGHT_MAX_M:
        raise ProtocolError("bad_scan_height", str(height))
    ring = _require(msg, "ring")
    if not isinstance(ring, int) or isinstance(ring, bool) or not 0 <= ring <= 15:
        raise ProtocolError("bad_ring", str(ring))
    elevation = _finite(_require(msg, "elevation_deg"), "elevation_deg")
    if not -90.0 <= elevation <= 90.0:
        raise ProtocolError("bad_elevation", str(elevation))
    count = _require(msg, "count")
    if not isinstance(count, int) or isinstance(count, bool) or not 0 <= count <= POINTS_MAX:
        raise ProtocolError("bad_count", str(count))
    raw = _require(msg, "xyz")
    if not isinstance(raw, list) or len(raw) != count * 3:
        raise ProtocolError("bad_xyz", f"expected {count * 3} values")
    xyz = []
    for i, value in enumerate(raw):
        v = _finite(value, f"xyz[{i}]")
        if abs(v) > POINTS_COORD_MAX_M:
            raise ProtocolError("bad_xyz", f"xyz[{i}]={v} out of bounds")
        xyz.append(v)
    out = dict(msg)
    out.update({"t_game": t_game, "capture_span_s": span, "scan_height_m": height,
                "ring": ring, "elevation_deg": elevation, "count": count, "xyz": xyz})
    return out


def validate_depth(msg: dict) -> dict:
    """Validate one depth frame and normalize ``depth_m`` to floats/None.

    None means no hit, out of range, or an invalid/expired pixel. Endpoints
    must use null rather than NaN so the wire stays strict JSON.
    """
    _check_version(msg)
    if msg.get("type") != "depth":
        raise ProtocolError("bad_type", msg.get("type"))
    session = _require(msg, "session")
    if not isinstance(session, str) or not session:
        raise ProtocolError("bad_session", str(session))
    seq = _require(msg, "seq")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        raise ProtocolError("bad_seq", str(seq))
    t_game = _finite(_require(msg, "t_game"), "t_game")
    span = _finite(_require(msg, "capture_span_s"), "capture_span_s")
    if span < 0.0 or span > DEPTH_MAX_SPAN_S:
        raise ProtocolError("bad_span", str(span))

    gpu = "depth_mm_le_base64" in msg or "rendered_camera" in msg
    width = _require(msg, "width")
    height = _require(msg, "height")
    if (not isinstance(width, int) or isinstance(width, bool) or width < 1
            or not isinstance(height, int) or isinstance(height, bool) or height < 1):
        raise ProtocolError("bad_size", f"{width}x{height}")
    max_width, max_height = ((GPU_DEPTH_MAX_WIDTH, GPU_DEPTH_MAX_HEIGHT)
                             if gpu else (DEPTH_MAX_WIDTH, DEPTH_MAX_HEIGHT))
    if width > max_width or height > max_height or (not gpu and width * height > DEPTH_MAX_PIXELS):
        raise ProtocolError("bad_size", f"{width}x{height} exceeds limits")

    fx = _finite(_require(msg, "fx"), "fx")
    fy = _finite(_require(msg, "fy"), "fy")
    cx = _finite(_require(msg, "cx"), "cx")
    cy = _finite(_require(msg, "cy"), "cy")
    if fx <= 0.0 or fy <= 0.0:
        raise ProtocolError("bad_intrinsics", "focal length must be positive")
    if not 0.0 <= cx <= width - 1.0 or not 0.0 <= cy <= height - 1.0:
        raise ProtocolError("bad_intrinsics", "principal point outside image")

    range_min = _finite(msg.get("range_min", DEPTH_RANGE_MIN), "range_min")
    range_max = _finite(msg.get("range_max", DEPTH_RANGE_MAX), "range_max")
    if not 0.0 < range_min < range_max <= 100.0:
        raise ProtocolError("bad_range", f"{range_min}..{range_max}")

    if gpu:
        encoded = _require(msg, "depth_mm_le_base64")
        byte_count = 2 * width * height
        if ("depth_m" in msg or not isinstance(encoded, str)
                or len(encoded) != 4 * ((byte_count + 2) // 3)):
            raise ProtocolError("bad_depth", "incorrect packed depth length")
        try:
            data = base64.b64decode(encoded, validate=True)
        except (ValueError, binascii.Error) as exc:
            raise ProtocolError("bad_depth", "invalid packed depth encoding") from exc
        if len(data) != byte_count:
            raise ProtocolError("bad_depth", f"expected {byte_count} packed bytes")
        # Packed uint16 samples are finite by construction. Keep this on the
        # fast path: the same socket thread must also process odometry.
        depth = [mm / 1000.0 if mm else None for (mm,) in struct.iter_unpack("<H", data)]
        if any(d is not None and not range_min <= d <= range_max for d in depth):
            raise ProtocolError("bad_depth", "packed sample outside range")
        camera = _require(msg, "rendered_camera")
        if not isinstance(camera, list) or len(camera) != 6:
            raise ProtocolError("bad_camera", "expected camera xyz and pitch, roll, yaw")
        camera = [_finite(value, f"rendered_camera[{i}]") for i, value in enumerate(camera)]
        if any(abs(value) > math.tau for value in camera[3:]):
            raise ProtocolError("bad_camera", "camera angles are in radians")
    else:
        raw = _require(msg, "depth_m")
        if not isinstance(raw, list) or len(raw) != width * height:
            raise ProtocolError("bad_depth", f"expected {width * height} values")
        depth = []
        for i, value in enumerate(raw):
            if value is None:
                depth.append(None)
                continue
            d = _finite(value, f"depth_m[{i}]")
            if d < range_min or d > range_max:
                raise ProtocolError("bad_depth", f"depth_m[{i}]={d} outside range")
            depth.append(d)

    out = dict(msg)
    if gpu:
        out.pop("depth_mm_le_base64")
        out["rendered_camera"] = camera
    out.update({"t_game": t_game, "capture_span_s": span, "width": width,
                "height": height, "fx": fx, "fy": fy, "cx": cx, "cy": cy,
                "range_min": range_min, "range_max": range_max, "depth_m": depth})
    return out


def validate_cmd(msg: dict) -> dict:
    """Validate an inbound velocity command. Raises ProtocolError on any
    illegal field so the receiver can keep its previous motion state."""
    _check_version(msg)
    if msg.get("type") != "cmd":
        raise ProtocolError("bad_type", msg.get("type"))
    seq = _require(msg, "seq")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        raise ProtocolError("bad_seq", str(seq))
    lin = _finite(_require(msg, "linear"), "linear")
    ang = _finite(_require(msg, "angular"), "angular")
    if abs(lin) > MAX_LINEAR + 1e-9:
        raise ProtocolError("overspeed_linear", f"{lin}>{MAX_LINEAR}")
    if abs(ang) > MAX_ANGULAR + 1e-9:
        raise ProtocolError("overspeed_angular", f"{ang}>{MAX_ANGULAR}")
    ttl = msg.get("ttl_ms", TTL_DEFAULT_MS)
    if not isinstance(ttl, int) or isinstance(ttl, bool):
        raise ProtocolError("bad_ttl", str(ttl))
    if ttl < TTL_MIN_MS or ttl > TTL_MAX_MS:
        raise ProtocolError("ttl_out_of_range", str(ttl))
    return {"type": "cmd", "seq": seq, "linear": lin, "angular": ang, "ttl_ms": ttl,
            "session": msg.get("session")}


def validate_stop(msg: dict) -> dict:
    _check_version(msg)
    if msg.get("type") != "stop":
        raise ProtocolError("bad_type", msg.get("type"))
    seq = _require(msg, "seq")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        raise ProtocolError("bad_seq", str(seq))
    return {"type": "stop", "seq": seq, "reason": str(msg.get("reason", "")),
            "session": msg.get("session")}


def error_msg(code: str, detail: str = "") -> dict:
    return {"v": PROTO_VERSION, "type": "error", "code": code, "detail": detail}


class CommandGate:
    """Receiver-side command state machine shared by the simulator and plugin.

    Enforces: TTL expiry against a local monotonic clock, strictly increasing
    sequence, and "illegal message never changes motion state". A ``stop`` or a
    disconnect always zeroes output immediately.
    """

    def __init__(self, clock=None):
        import time as _t
        self.clock = clock or _t.monotonic
        self.active = False
        self.lin = 0.0
        self.ang = 0.0
        self.ttl_s = TTL_DEFAULT_MS / 1000.0
        self.recv_t = 0.0
        self.last_seq = -1
        self.last_reject = None

    def _is_newer(self, seq: int) -> bool:
        return seq > self.last_seq

    def on_cmd(self, msg: dict) -> tuple[bool, str]:
        try:
            cmd = validate_cmd(msg)
        except ProtocolError as e:
            self.last_reject = e.code
            return False, e.code
        if not self._is_newer(cmd["seq"]):
            self.last_reject = "stale_seq"
            return False, "stale_seq"
        self.active = True
        self.lin = cmd["linear"]
        self.ang = cmd["angular"]
        self.ttl_s = cmd["ttl_ms"] / 1000.0
        self.recv_t = self.clock()
        self.last_seq = cmd["seq"]
        self.last_reject = None
        return True, "applied"

    def on_stop(self, msg: dict) -> tuple[bool, str]:
        try:
            st = validate_stop(msg)
        except ProtocolError as e:
            self.last_reject = e.code
            return False, e.code
        if not self._is_newer(st["seq"]):
            self.last_reject = "stale_seq"
            return False, "stale_seq"
        self.last_seq = st["seq"]
        self.zero("stop")
        return True, "stopped"

    def zero(self, reason: str = "release"):
        self.active = False
        self.lin = 0.0
        self.ang = 0.0

    def velocities(self) -> tuple[float, float, str]:
        if not self.active:
            return 0.0, 0.0, "inactive"
        if self.clock() - self.recv_t > self.ttl_s:
            self.active = False
            self.lin = 0.0
            self.ang = 0.0
            return 0.0, 0.0, "ttl_expired"
        return self.lin, self.ang, "active"
