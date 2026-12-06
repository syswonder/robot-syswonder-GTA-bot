"""Simulated GTA-side backend for the JSONL bridge.

Drives a 2D unicycle from bridge `cmd` frames with the same TTL / stop /
disconnect semantics as the in-game ASI, and emits `state` + `scan` frames
(72-bit planar scan raycast against a known scene). Lets the ROS/Robonix/Nav2
stack be exercised end-to-end without the game.

Scene coordinates are ROS ENU meters (x=east, y=north, yaw CCW from +X).
"""
from __future__ import annotations

import json
import math
import socket
import threading
import time

import protocol as P


# ---------------------------------------------------------------------------
# Scene + raycasting
# ---------------------------------------------------------------------------
class Scene:
    def __init__(self, walls=None, name="room"):
        # Each wall is an axis-aligned segment (x1,y1,x2,y2).
        self.name = name
        self.walls = walls or self._default_room()

    @staticmethod
    def _default_room():
        # 8 x 6 m room centered near origin, with a box obstacle that leaves a
        # bypass corridor (so a straight goal through it needs a detour).
        w = 8.0
        h = 6.0
        x0, y0 = -4.0, -3.0
        x1, y1 = x0 + w, y0 + h
        walls = [
            (x0, y0, x1, y0),  # south
            (x1, y0, x1, y1),  # east
            (x1, y1, x0, y1),  # north
            (x0, y1, x0, y0),  # west
        ]
        # internal obstacle: axis-aligned box 1.5 x 1.5 centered at (0, 0.5)
        bx, by, half = 0.0, 0.5, 0.75
        walls += [
            (bx - half, by - half, bx + half, by - half),
            (bx + half, by - half, bx + half, by + half),
            (bx + half, by + half, bx - half, by + half),
            (bx - half, by + half, bx - half, by - half),
        ]
        return walls

    def raycast(self, x, y, angle, max_range):
        dx, dy = math.cos(angle), math.sin(angle)
        best = math.inf
        for (x1, y1, x2, y2) in self.walls:
            # Solve p = o + t*d, q = a + u*(b-a), 0<=u<=1, t>=0.
            ex, ey = x2 - x1, y2 - y1
            denom = dx * (-ey) - dy * (-ex)
            if abs(denom) < 1e-12:
                continue
            t = ((x1 - x) * (-ey) - (y1 - y) * (-ex)) / denom
            u = (dx * (y1 - y) - dy * (x1 - x)) / denom
            if t >= 0 and 0.0 <= u <= 1.0 and t < best:
                best = t
        if best > max_range:
            return math.inf
        return best

    def scan(self, x, y, yaw, bins=P.SCAN_BINS, range_max=P.SCAN_RANGE_MAX):
        inc = 2.0 * math.pi / bins
        ranges = []
        for i in range(bins):
            a = yaw + (-math.pi + inc * i)
            r = self.raycast(x, y, a, range_max)
            ranges.append(r)
        return ranges, -math.pi, inc


# ---------------------------------------------------------------------------
# Unicycle model
# ---------------------------------------------------------------------------
class Unicycle:
    def __init__(self, x=0.0, y=-2.0, yaw=math.pi / 2, z=0.0):
        self.x, self.y, self.yaw = x, y, yaw
        self.z = z
        self.last_v = 0.0
        self.last_w = 0.0

    def step(self, v, w, dt):
        self.last_v, self.last_w = v, w
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))

    def state_frame(self, session, seq, ready=True, reason="ok"):
        return {
            "v": P.PROTO_VERSION, "type": "state", "session": session, "seq": seq,
            "t_game": time.monotonic(), "pos": [self.x, self.y, self.z], "yaw": self.yaw,
            "game_pos": [self.x, self.y, self.z],
            "ready": ready, "reason": reason,
            "walking": abs(self.last_v) > 1e-3, "speed": abs(self.last_v),
        }

    def scan_frame(self, scene, session, seq):
        ranges, amin, ainc = scene.scan(self.x, self.y, self.yaw)
        # Encode +inf as the protocol's "inf" string token.
        enc = [("inf" if math.isinf(r) else round(r, 3)) for r in ranges]
        return {
            "v": P.PROTO_VERSION, "type": "scan", "session": session, "seq": seq,
            "t_game": time.monotonic(), "bins": len(ranges),
            "angle_min": amin, "angle_max": amin + ainc * (len(ranges) - 1),
            "angle_increment": ainc, "range_min": P.SCAN_RANGE_MIN,
            "range_max": P.SCAN_RANGE_MAX, "ranges": enc,
        }


# ---------------------------------------------------------------------------
# TCP client that speaks the game side of the protocol
# ---------------------------------------------------------------------------
class SimClient(threading.Thread):
    def __init__(self, host="127.0.0.1", port=55900, session="sim",
                 scene=None, unicycle=None, rate_hz=50.0, state_hz=20.0, scan_hz=10.0,
                 name="gta-sim"):
        super().__init__(daemon=True, name=name)
        self.host, self.port, self.session = host, port, session
        self.scene = scene or Scene()
        self.robot = unicycle or Unicycle()
        self.gate = P.CommandGate()
        self.dt = 1.0 / rate_hz
        self.state_period = 1.0 / state_hz
        self.scan_period = 1.0 / scan_hz
        self.sock = None
        self._stop = threading.Event()
        self._framer = P.LineFramer()
        self._seq = 0
        self.connected = False
        self.release_log = []  # (t, reason) for stop-time measurements

    # -- helpers for tests --
    def next_seq(self):
        self._seq += 1
        return self._seq

    def _send(self, obj):
        if self.sock is not None:
            try:
                self.sock.sendall(P.encode(obj))
            except OSError:
                pass

    def _connect(self):
        s = socket.create_connection((self.host, self.port), timeout=2.0)
        s.setblocking(False)
        self.sock = s
        self.connected = True
        self._framer = P.LineFramer()
        self._send({"v": P.PROTO_VERSION, "type": "hello", "session": self.session,
                    "role": "plugin", "game": "gta5-sim", "exe_version": "sim",
                    "caps": ["state", "scan"]})

    def _pump_inbound(self):
        try:
            data = self.sock.recv(8192)
        except BlockingIOError:
            return
        except OSError:
            self._disconnect("recv_error")
            return
        if not data:
            self._disconnect("eof")
            return
        for msg in self._framer.feed(data):
            t = msg.get("type")
            if t == "cmd":
                ok, why = self.gate.on_cmd(msg)
                if not ok:
                    pass
            elif t == "stop":
                ok, why = self.gate.on_stop(msg)
                if ok:
                    self.release_log.append((time.monotonic(), "stop"))
            elif t in ("hello_ack", "error"):
                pass

    def _disconnect(self, reason):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self.connected = False
        self.gate.zero(reason)
        self.release_log.append((time.monotonic(), reason))

    def run(self):
        while not self._stop.is_set():
            if self.sock is None:
                try:
                    self._connect()
                except OSError:
                    time.sleep(0.5)
                    continue
            self._pump_inbound()
            v, w, why = self.gate.velocities()
            self.robot.step(v, w, self.dt)
            now = time.monotonic()
            if now - getattr(self, "_last_state", 0) >= self.state_period:
                self._last_state = now
                self._send(self.robot.state_frame(self.session, self.next_seq()))
            if now - getattr(self, "_last_scan", 0) >= self.scan_period:
                self._last_scan = now
                self._send(self.robot.scan_frame(self.scene, self.session, self.next_seq()))
            time.sleep(self.dt)

    def stop_self(self):
        self._stop.set()
        self._disconnect("shutdown")
