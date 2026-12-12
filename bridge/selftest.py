"""T2: protocol + simulator fault-injection and loopback tests (no ROS needed).

Run:  python3 bridge/selftest.py -v
Exits non-zero on failure; prints a compact PASS/FAIL summary.
"""
from __future__ import annotations

import base64
import json
import math
import os
import socket
import struct
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import protocol as P
from robot_sim import Scene, Unicycle, SimClient
from bridge_core import BridgeServer


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(cond, timeout=3.0, poll=0.01):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        time.sleep(poll)
    return False


def depth_msg(session="s1", seq=1, width=2, height=2, depth=None):
    values = [1.0, None, 3.0, 12.0] if depth is None else depth
    return {
        "v": P.PROTO_VERSION, "type": "depth", "session": session, "seq": seq,
        "t_game": 12.5, "capture_span_s": 0.12, "width": width, "height": height,
        "fx": 2.0, "fy": 2.0, "cx": 0.5, "cy": 0.5,
        "range_min": 0.2, "range_max": 12.0, "depth_m": values,
    }


def points_msg(session="s1", seq=1, count=2, xyz=None, ring=1):
    values = [1.0, 0.0, 0.0, 2.0, 1.0, 0.5] if xyz is None else xyz
    return {
        "v": P.PROTO_VERSION, "type": "points", "session": session, "seq": seq,
        "t_game": 12.5, "capture_span_s": 0.4, "scan_height_m": 0.6,
        "ring": ring, "elevation_deg": 10.0, "count": count, "xyz": values,
    }


def scan_msg(phase="A", bins=48):
    offset = 0.0 if phase == "A" else math.radians(3.75)
    ranges = [1.0] * bins
    return {
        "v": P.PROTO_VERSION, "type": "scan", "session": "s1", "seq": 1,
        "t_game": 12.5, "capture_span_s": 0.22, "scan_height_m": 0.6,
        "phase": phase, "bins": bins,
        "angle_min": -math.pi + offset, "angle_max": -math.pi + offset
        + 2 * math.pi / 48 * (bins - 1), "angle_increment": 2 * math.pi / 48,
        "range_min": 0.2, "range_max": 12.0, "ranges": ranges,
    }


class TestFraming(unittest.TestCase):
    def test_fragmentation_and_coalescing(self):
        f = P.LineFramer()
        self.assertEqual(f.feed(b'{"v":1,"type":"hello","session":"a"}'), [])
        # the leading newline completes hello; a partial state stays buffered
        self.assertEqual([m["type"] for m in f.feed(b'\n{"v":1,"type":"st')], ["hello"])
        out = f.feed(b'ate","session":"a","seq":1}\n{"v":1,"type":"stop","session":"a","seq":2}\n')
        self.assertEqual([m["type"] for m in out], ["state", "stop"])

    def test_oversize(self):
        f = P.LineFramer(max_line=32)
        with self.assertRaises(P.ProtocolError) as cm:
            f.feed(b"x" * 64)
        self.assertEqual(cm.exception.code, "oversize")

    def test_bad_json(self):
        f = P.LineFramer()
        with self.assertRaises(P.ProtocolError) as cm:
            f.feed(b"not json\n")
        self.assertEqual(cm.exception.code, "bad_json")


class TestCollisionLoopback(unittest.TestCase):
    def test_state_confirms_requested_collision_flags(self):
        port = free_port()
        server = BridgeServer(port=port).start()
        self.addCleanup(server.close)
        with socket.create_connection(("127.0.0.1", port), timeout=2) as client:
            client.sendall(P.encode({"v": 1, "type": "hello", "session": "collision"}))
            with client.makefile("rb") as received:
                self.assertEqual(json.loads(received.readline())["type"], "hello_ack")
                state = {"v": 1, "type": "state", "session": "collision", "seq": 1,
                         "t_game": 1.0, "pos": [0, 0, 0], "yaw": 0.0}
                client.sendall(P.encode(state))
                self.assertTrue(wait_for(lambda: server.collision_status()["reason"] == "unsupported"))
                self.assertEqual(server.request_collision_flags(19), "unsupported")

                state["seq"] = 2
                self.assertEqual(P.COLLISION_DEFAULT, 23)
                state["collision_flags"] = P.COLLISION_DEFAULT
                client.sendall(P.encode(state))
                self.assertTrue(wait_for(lambda: server.collision_status()["flags"] == 23))
                for bad in (0, True, 0x80):
                    with self.assertRaises(P.ProtocolError):
                        server.request_collision_flags(bad)
                self.assertEqual(server.request_collision_flags(19), "ok")
                self.assertEqual(json.loads(received.readline()), {
                    "v": 1, "type": "collision_config", "session": "collision", "flags": 19,
                })
                self.assertEqual(server.collision_status()["pending_flags"], 19)
                self.assertEqual(server.request_collision_flags(17), "pending")
                state.update(seq=3, collision_flags=19)
                client.sendall(P.encode(state))
                self.assertTrue(wait_for(lambda: server.collision_status()["flags"] == 19))
                self.assertIsNone(server.collision_status()["pending_flags"])


class TestRaycast(unittest.TestCase):
    def test_hits_a_wall_segment_but_not_its_extension(self):
        wall = Scene(walls=[(2.0, 1.0, 2.0, 3.0)])
        self.assertAlmostEqual(wall.raycast(0.0, 2.0, 0.0, 10.0), 2.0)
        self.assertTrue(math.isinf(wall.raycast(0.0, 0.0, 0.0, 10.0)))

    def test_returns_nearest_scene_obstacle(self):
        scene = Scene()
        self.assertAlmostEqual(scene.raycast(2.0, 0.5, math.pi, 12.0), 1.25)
        self.assertAlmostEqual(scene.raycast(2.0, 0.5, 0.0, 12.0), 2.0)


class TestValidation(unittest.TestCase):
    def test_optional_game_position_is_finite(self):
        frame = {"v": P.PROTO_VERSION, "type": "state", "seq": 1, "t_game": 1.0,
                 "pos": [0, 0, 0], "yaw": 0.0}
        self.assertNotIn("game_pos", P.validate_state(frame))
        self.assertEqual(P.validate_state({**frame, "game_pos": [2, 3, 4]})["game_pos"], [2, 3, 4])
        with self.assertRaises(P.ProtocolError):
            P.validate_state({**frame, "game_pos": [0, float("nan"), 0]})

    def test_version_mismatch(self):
        with self.assertRaises(P.ProtocolError) as cm:
            P.validate_cmd({"v": 2, "type": "cmd", "seq": 1, "linear": 0.1, "angular": 0.0})
        self.assertEqual(cm.exception.code, "bad_version")

    def test_nan_rejected(self):
        with self.assertRaises(P.ProtocolError) as cm:
            P.validate_cmd({"v": 1, "type": "cmd", "seq": 1, "linear": float("nan"), "angular": 0.0})
        self.assertEqual(cm.exception.code, "non_finite")

    def test_overspeed_rejected(self):
        with self.assertRaises(P.ProtocolError) as cm:
            P.validate_cmd({"v": 1, "type": "cmd", "seq": 1, "linear": 99.0, "angular": 0.0})
        self.assertEqual(cm.exception.code, "overspeed_linear")

    def test_ttl_bounds(self):
        for ttl, ok in ((10, False), (50, True), (500, True), (5000, False)):
            m = {"v": 1, "type": "cmd", "seq": 1, "linear": 0.1, "angular": 0.0, "ttl_ms": ttl}
            try:
                P.validate_cmd(m)
                self.assertTrue(ok, f"ttl {ttl} should fail")
            except P.ProtocolError:
                self.assertFalse(ok, f"ttl {ttl} should pass")

    def test_scan_inf_and_bad_range(self):
        base = {"v": 1, "type": "scan", "seq": 1, "angle_min": -3.14, "angle_max": 3.14,
                "angle_increment": 0.1, "ranges": [1.0, "inf", 2.0]}
        out = P.validate_scan(base)
        self.assertTrue(math.isinf(out["ranges"][1]))
        bad = dict(base, ranges=[1.0, -1.0])
        with self.assertRaises(P.ProtocolError):
            P.validate_scan(bad)

    def test_depth_good_and_null(self):
        out = P.validate_depth(depth_msg())
        self.assertEqual(out["depth_m"], [1.0, None, 3.0, 12.0])
        self.assertEqual(out["width"], 2)
        self.assertEqual(out["height"], 2)

    def test_gpu_depth_full_frame_and_rejections(self):
        for width, height in ((160, 100), (320, 200)):
            with self.subTest(width=width):
                self.check_gpu_frame(width, height)

    def check_gpu_frame(self, width, height):
        millimetres = [0, 200, 1234, 12000] * (width * height // 4)
        packed = base64.b64encode(struct.pack(f"<{len(millimetres)}H", *millimetres)).decode()
        msg = depth_msg(width=width, height=height)
        del msg["depth_m"]
        msg.update(rendered_camera=[42.0, -1000.0, 30.0, 0.1, 0.0, 1.57],
                   depth_mm_le_base64=packed, capture_span_s=0)
        wire = P.encode(msg)
        self.assertLess(len(wire), P.MAX_LINE)
        framer = P.LineFramer()
        messages = []
        for start in range(0, len(wire), 8192):
            messages.extend(framer.feed(wire[start:start + 8192]))
        self.assertEqual(len(messages), 1)
        result = P.validate_depth(messages[0])
        self.assertEqual(result["depth_m"][:4], [None, 0.2, 1.234, 12.0])
        self.assertEqual(result["rendered_camera"], msg["rendered_camera"])
        for invalid in (
            dict(msg, width=321),
            dict(msg, height=201),
            dict(msg, range_min=0.3),
            dict(msg, depth_mm_le_base64=packed[:-1]),
            dict(msg, depth_mm_le_base64="!" + packed[1:]),
            dict(msg, rendered_camera=msg["rendered_camera"][:-1]),
            dict(msg, rendered_camera=[0, 0, 0, 90, 0, 0]),
            dict(msg, depth_m=[1]),
        ):
            with self.assertRaises(P.ProtocolError):
                P.validate_depth(invalid)

    def test_depth_rejections(self):
        cases = [
            dict(depth_msg(), v=2),
            dict(depth_msg(), type="state"),
            dict(depth_msg(session="")),
            dict(depth_msg(seq=-1)),
            dict(depth_msg(width=65, height=1, depth=[1.0] * 65)),
            dict(depth_msg(depth=[1.0, None, 3.0])),
            dict(depth_msg(depth=[1.0, None, 3.0, 99.0])),
            dict(depth_msg(depth=[1.0, None, 3.0, float("nan")])),
            dict(depth_msg(), fx=0.0),
            dict(depth_msg(), capture_span_s=6.0),
        ]
        for bad in cases:
            with self.assertRaises(P.ProtocolError):
                P.validate_depth(bad)

    def test_scan_phase_and_height_metadata(self):
        for phase in ("A", "B"):
            out = P.validate_scan(scan_msg(phase))
            self.assertEqual(out["phase"], phase)
            self.assertEqual(out["bins"], 48)
            self.assertAlmostEqual(out["scan_height_m"], 0.6)
            self.assertEqual(len(out["ranges"]), 48)
        for phase, slot in zip("ABCD", [0, 2, 1, 3]):
            msg = scan_msg(phase, bins=192)
            msg.update(angle_min=-math.pi, angle_increment=math.tau / 192,
                       angle_max=math.pi - math.tau / 192, ranges=[0.] * 192)
            msg["ranges"][slot::4] = ["inf"] * 48
            ranges = P.validate_scan(msg)["ranges"]
            self.assertEqual(sum(math.isinf(r) for r in ranges), 48)
            self.assertEqual(ranges.count(0.), 144)
        for bad in (
            dict(scan_msg(), phase="E"),
            dict(scan_msg(), bins=47),
            dict(scan_msg(), scan_height_m=-0.1),
            dict(scan_msg(), capture_span_s=6.0),
            dict(scan_msg(), t_game=float("nan")),
        ):
            with self.assertRaises(P.ProtocolError):
                P.validate_scan(bad)
        state = {"v": 1, "type": "state", "seq": 1, "t_game": 1.0,
                 "pos": [0, 0, 0], "yaw": 0.0, "scan_height_m": 0.6}
        self.assertAlmostEqual(P.validate_state(state)["scan_height_m"], 0.6)
        with self.assertRaises(P.ProtocolError):
            P.validate_state(dict(state, scan_height_m=9.0))

    def test_points_good_and_rejections(self):
        out = P.validate_points(points_msg())
        self.assertEqual(out["count"], 2)
        self.assertEqual(len(out["xyz"]), 6)
        self.assertEqual(out["ring"], 1)
        self.assertAlmostEqual(out["elevation_deg"], 10.0)
        for bad in (
            dict(points_msg(), v=2),
            dict(points_msg(session="")),
            dict(points_msg(seq=-1)),
            dict(points_msg(count=3)),
            dict(points_msg(xyz=[1.0, 0.0, 0.0, 2.0, float("nan"), 0.5])),
            dict(points_msg(xyz=[1.0, 0.0, 0.0, 2.0, 99.0, 0.5])),
            dict(points_msg(ring=16)),
            dict(points_msg(), elevation_deg=91.0),
            dict(points_msg(), capture_span_s=4.0),
            dict(points_msg(), scan_height_m=6.0),
        ):
            with self.assertRaises(P.ProtocolError):
                P.validate_points(bad)


class TestCommandGate(unittest.TestCase):
    def setUp(self):
        self.t = 1000.0
        self.g = P.CommandGate(clock=lambda: self.t)

    def _cmd(self, seq, lin, ang=0.0, ttl=500, v=1):
        return {"v": v, "type": "cmd", "seq": seq, "linear": lin, "angular": ang, "ttl_ms": ttl}

    def test_invalid_never_changes_state(self):
        # valid baseline
        self.assertTrue(self.g.on_cmd(self._cmd(1, 0.4))[0])
        v, w, _ = self.g.velocities()
        self.assertAlmostEqual(v, 0.4)
        # overspeed, NaN, bad version all rejected leaving motion intact
        for bad in (self._cmd(2, 99.0), self._cmd(2, float("nan")), self._cmd(2, 0.2, v=2)):
            ok, why = self.g.on_cmd(bad)
            self.assertFalse(ok)
        v, w, _ = self.g.velocities()
        self.assertAlmostEqual(v, 0.4, msg="illegal cmd must not alter motion")

    def test_stale_seq_ignored(self):
        self.assertTrue(self.g.on_cmd(self._cmd(5, 0.3))[0])
        ok, why = self.g.on_cmd(self._cmd(4, 0.9))
        self.assertFalse(ok)
        self.assertEqual(why, "stale_seq")
        self.assertAlmostEqual(self.g.velocities()[0], 0.3)

    def test_ttl_expiry_boundary(self):
        self.g.on_cmd(self._cmd(1, 0.5, ttl=500))
        self.t += 0.499
        self.assertAlmostEqual(self.g.velocities()[0], 0.5)
        self.t += 0.002
        self.assertEqual(self.g.velocities()[0], 0.0)

    def test_stop_immediate(self):
        self.g.on_cmd(self._cmd(1, 0.6))
        ok, _ = self.g.on_stop({"v": 1, "type": "stop", "seq": 2, "reason": "test"})
        self.assertTrue(ok)
        self.assertEqual(self.g.velocities()[0], 0.0)

    def test_disconnect_zero(self):
        self.g.on_cmd(self._cmd(1, 0.6))
        self.g.zero("disconnect")
        self.assertEqual(self.g.velocities()[0], 0.0)


class TestLoopback(unittest.TestCase):
    def setUp(self):
        self.port = free_port()
        self.bridge = BridgeServer(port=self.port).start()
        self.sim = None

    def tearDown(self):
        if self.sim:
            self.sim.stop_self()
        self.bridge.close()
        time.sleep(0.05)

    def _spawn(self, session="s1"):
        self.sim = SimClient(port=self.port, session=session)
        self.sim.start()
        self.assertTrue(wait_for(lambda: self.bridge.connected), "sim did not connect")
        self.assertTrue(wait_for(lambda: self.bridge.latest_state is not None), "no state")
        self.assertTrue(wait_for(lambda: self.bridge.latest_scan is not None), "no scan")

    def test_move_stop_displacement(self):
        self._spawn()
        x0, y0 = self.sim.robot.x, self.sim.robot.y
        t_end = time.monotonic() + 0.8
        while time.monotonic() < t_end:
            self.bridge.send_cmd(0.4, 0.0, ttl_ms=300)
            time.sleep(0.05)
        moved = math.hypot(self.sim.robot.x - x0, self.sim.robot.y - y0)
        self.assertGreater(moved, 0.15, f"expected displacement, got {moved:.3f}")

        self.bridge.send_stop("test")
        self.assertTrue(wait_for(lambda: self.sim.gate.velocities()[0] == 0.0, timeout=1.0))
        p0 = (self.sim.robot.x, self.sim.robot.y)
        time.sleep(0.35)
        drift = math.hypot(self.sim.robot.x - p0[0], self.sim.robot.y - p0[1])
        self.assertLess(drift, 0.03, f"should be stopped, drifted {drift:.3f}")

    def test_ttl_stops_automatically(self):
        self._spawn()
        self.bridge.send_cmd(0.5, 0.0, ttl_ms=250)
        time.sleep(0.05)
        self.assertGreater(self.sim.gate.velocities()[0], 0.0)
        # stop refreshing; TTL + margin should release with no explicit stop
        self.assertTrue(wait_for(lambda: self.sim.gate.velocities()[0] == 0.0, timeout=1.0))
        p0 = (self.sim.robot.x, self.sim.robot.y)
        time.sleep(0.3)
        drift = math.hypot(self.sim.robot.x - p0[0], self.sim.robot.y - p0[1])
        self.assertLess(drift, 0.03)

    def test_reconnect_new_session(self):
        self._spawn("s1")
        old_session = self.bridge.session
        self.sim.stop_self()
        self.assertTrue(wait_for(lambda: not self.bridge.connected, timeout=2.0))
        # new session connects and is accepted
        self._spawn("s2")
        self.assertNotEqual(self.bridge.session, old_session)
        self.assertEqual(self.bridge.session, "s2")


class TestDepthLoopback(unittest.TestCase):
    def setUp(self):
        self.port = free_port()
        self.received = []
        self.bridge = BridgeServer(port=self.port, on_depth=self.received.append).start()
        self.sock = None

    def tearDown(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.bridge.close()
        time.sleep(0.05)

    def connect(self, session="s1"):
        self.sock = socket.create_connection(("127.0.0.1", self.port), timeout=2.0)
        self.sock.sendall(P.encode({"v": 1, "type": "hello", "session": session}))
        self.assertTrue(wait_for(lambda: self.bridge.connected), "hello not accepted")

    def send(self, msg):
        self.sock.sendall(P.encode(msg))

    def test_depth_flow_and_session_cleanup(self):
        self.connect("s1")
        self.send(depth_msg("s1", 1))
        self.assertTrue(wait_for(lambda: self.bridge.latest_depth is not None))
        self.assertEqual(self.received[-1]["depth_m"], [1.0, None, 3.0, 12.0])
        self.assertIsNotNone(self.bridge.depth_age())

        # duplicate seq and a stale session must not overwrite the slot
        self.send(depth_msg("s1", 1, depth=[7.0, 7.0, 7.0, 7.0]))
        self.send(depth_msg("old-session", 2, depth=[8.0, 8.0, 8.0, 8.0]))
        time.sleep(0.1)
        self.assertEqual(self.bridge.latest_depth["depth_m"], [1.0, None, 3.0, 12.0])
        self.assertEqual(len(self.received), 1)

        # a new hello clears the old session's depth immediately
        self.send({"v": 1, "type": "hello", "session": "s2"})
        self.assertTrue(wait_for(lambda: self.bridge.session == "s2"))
        self.assertIsNone(self.bridge.latest_depth)
        self.assertIsNone(self.bridge.depth_age())

        self.send(depth_msg("s2", 1, depth=[2.0, 2.0, 2.0, 2.0]))
        self.assertTrue(wait_for(lambda: len(self.received) == 2))
        self.assertEqual(self.bridge.latest_depth["depth_m"], [2.0, 2.0, 2.0, 2.0])

        self.sock.close()
        self.sock = None
        self.assertTrue(wait_for(lambda: not self.bridge.connected))
        self.assertIsNone(self.bridge.latest_depth)
        self.assertIsNone(self.bridge.depth_age())

    def test_depth_slot_requires_current_conn_session_and_seq(self):
        bridge = BridgeServer(port=free_port(), on_depth=self.received.append)

        class FakeConn:
            def __init__(self):
                self.sent = []

            def sendall(self, data):
                self.sent.append(data)

        bridge.session = "s1"
        bridge.connected = True
        current = FakeConn()
        stale = FakeConn()
        bridge._client = current

        bridge._handle(depth_msg("s1", 1), stale)
        self.assertIsNone(bridge.latest_depth, "stale connection must not write depth")
        bridge._handle(depth_msg("s1", 1), current)
        self.assertIsNotNone(bridge.latest_depth)
        bridge._handle(depth_msg("wrong", 2), current)
        self.assertEqual(bridge.latest_depth["session"], "s1")
        bridge._handle(depth_msg("s1", 1, depth=[5.0, 5.0, 5.0, 5.0]), current)
        self.assertEqual(bridge.latest_depth["depth_m"], [1.0, None, 3.0, 12.0])


class TestPointsLoopback(unittest.TestCase):
    def setUp(self):
        self.port = free_port()
        self.received = []
        self.bridge = BridgeServer(port=self.port, on_points=self.received.append).start()
        self.sock = None

    def tearDown(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.bridge.close()
        time.sleep(0.05)

    def connect(self, session="s1"):
        self.sock = socket.create_connection(("127.0.0.1", self.port), timeout=2.0)
        self.sock.sendall(P.encode({"v": 1, "type": "hello", "session": session,
                                    "scan_height_m": 0.6}))
        self.assertTrue(wait_for(lambda: self.bridge.connected), "hello not accepted")

    def send(self, msg):
        self.sock.sendall(P.encode(msg))

    def test_points_flow_session_and_seq(self):
        self.connect("s1")
        self.send(points_msg("s1", 1))
        self.assertTrue(wait_for(lambda: self.bridge.latest_points is not None))
        self.assertEqual(self.received[-1]["xyz"], [1.0, 0.0, 0.0, 2.0, 1.0, 0.5])
        self.assertIsNotNone(self.bridge.points_age())

        # duplicate seq, stale session and a different ring must not overwrite
        self.send(points_msg("s1", 1, xyz=[9.0, 9.0, 9.0, 9.0, 9.0, 9.0]))
        self.send(points_msg("old", 2, xyz=[8.0, 8.0, 8.0, 8.0, 8.0, 8.0]))
        time.sleep(0.1)
        self.assertEqual(self.bridge.latest_points["xyz"], [1.0, 0.0, 0.0, 2.0, 1.0, 0.5])
        self.assertEqual(len(self.received), 1)

        self.send(points_msg("s1", 2, xyz=[3.0, 0.0, -0.4, 4.0, 0.0, -0.5], ring=2))
        self.assertTrue(wait_for(lambda: len(self.received) == 2))
        self.assertEqual(self.bridge.latest_points["ring"], 2)

        self.send({"v": 1, "type": "hello", "session": "s2"})
        self.assertTrue(wait_for(lambda: self.bridge.session == "s2"))
        self.assertIsNone(self.bridge.latest_points)
        self.assertIsNone(self.bridge.points_age())


if __name__ == "__main__":
    unittest.main(verbosity=2)
