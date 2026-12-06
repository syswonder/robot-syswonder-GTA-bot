"""TCP bridge core: JSONL v1 server that fronts the game/sim plugin.

Transport-agnostic glue used by both the ROS2 node and the headless runner:
  * accepts one game/sim client (TCP), speaks the protocol in protocol.py
  * keeps the latest validated `state` and `scan` (with monotonic timestamps)
  * sends bounded-TTL `cmd` frames and `stop`, tracking its own command seq
  * reports connection changes and validates every inbound frame
"""
from __future__ import annotations

import socket
import threading
import time

import protocol as P


class BridgeServer:
    def __init__(self, host="127.0.0.1", port=55900, on_state=None,
                 on_scan=None, on_connection=None, log=None, *, on_depth=None,
                 on_points=None):
        self.host, self.port = host, port
        self.on_state = on_state
        self.on_scan = on_scan
        self.on_depth = on_depth
        self.on_points = on_points
        self.on_connection = on_connection
        self.log = log or (lambda *a: None)

        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self.latest_state = None
        self.latest_scan = None
        self.latest_depth = None
        self.latest_points = None
        self.state_t = 0.0
        self.scan_t = 0.0
        self.depth_t = 0.0
        self.points_t = 0.0
        self.session = None
        self.connected = False

        self._client = None
        self._cmd_seq = 0
        self._recv_state_seq = -1
        self._recv_scan_seq = -1
        self._recv_depth_seq = -1
        self._recv_points_seq = -1
        self._collision_pending = None

        self._stop = threading.Event()
        self._srv = None
        self._thread = None

    # -- lifecycle --
    def start(self):
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind((self.host, self.port))
        self._srv.listen(1)
        self._srv.settimeout(0.5)
        self._thread = threading.Thread(target=self._accept_loop, daemon=True, name="bridge-accept")
        self._thread.start()
        self.log("bridge_listen", f"{self.host}:{self.port}")
        return self

    def close(self):
        self._stop.set()
        self._close_client("shutdown")
        try:
            if self._srv:
                self._srv.close()
        except OSError:
            pass

    def _close_client(self, reason):
        c = self._client
        self._client = None
        if self.connected:
            with self._lock:
                self.latest_depth = None
                self.depth_t = 0.0
                self._recv_depth_seq = -1
                self.latest_points = None
                self.points_t = 0.0
                self._recv_points_seq = -1
            self.connected = False
            if self.on_connection:
                self.on_connection(False, reason)
        if c is not None:
            try:
                c.close()
            except OSError:
                pass

    # -- accept + read loop --
    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                conn, addr = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with self._lock:
                if self.connected:
                    # One game backend at a time; reject the newcomer.
                    try:
                        conn.sendall(P.encode(P.error_msg("busy", "already connected")))
                    finally:
                        conn.close()
                    continue
                self._client = conn
            threading.Thread(target=self._client_loop, args=(conn, addr),
                             daemon=True, name="bridge-client").start()

    def _client_loop(self, conn, addr):
        conn.settimeout(0.5)
        framer = P.LineFramer()
        self.log("client_connect", str(addr))
        while not self._stop.is_set():
            try:
                data = conn.recv(8192)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            try:
                msgs = framer.feed(data)
            except P.ProtocolError as e:
                self.log("protocol_error", f"{e.code} {e.detail}")
                try:
                    self._send_to(conn, P.error_msg(e.code, e.detail))
                except OSError:
                    pass
                continue
            for msg in msgs:
                self._handle(msg, conn)
        self._on_disconnect(conn)

    def _handle(self, msg, conn):
        t = msg.get("type")
        if t == "hello":
            try:
                P.validate_hello(msg)
            except P.ProtocolError as e:
                self._err(conn, e)
                return
            with self._lock:
                if conn is not self._client:
                    return
                new_session = msg.get("session")
                if new_session != self.session:
                    self.session = new_session
                    self._recv_state_seq = -1
                    self._recv_scan_seq = -1
                    self._recv_depth_seq = -1
                    self._recv_points_seq = -1
                    self.latest_depth = None
                    self.depth_t = 0.0
                    self.latest_points = None
                    self.points_t = 0.0
                self.latest_state = None
                self._collision_pending = None
                self.connected = True
            self._send_to(conn, {"v": P.PROTO_VERSION, "type": "hello_ack",
                                "session": new_session, "server": "gta_bridge",
                                "ttl_ms": P.TTL_DEFAULT_MS})
            if self.on_connection:
                self.on_connection(True, "hello")
            self.log("hello", str(self.session))
        elif t == "state":
            try:
                st = P.validate_state(msg)
            except P.ProtocolError as e:
                self._err(conn, e)
                return
            with self._lock:
                if conn is not self._client or st["seq"] <= self._recv_state_seq:
                    return
                self._recv_state_seq = st["seq"]
                self.latest_state = st
                self.state_t = time.monotonic()
            if self.on_state:
                self.on_state(st)
        elif t == "scan":
            try:
                sc = P.validate_scan(msg)
            except P.ProtocolError as e:
                self._err(conn, e)
                return
            with self._lock:
                if sc["seq"] <= self._recv_scan_seq:
                    return
                self._recv_scan_seq = sc["seq"]
                self.latest_scan = sc
                self.scan_t = time.monotonic()
            if self.on_scan:
                self.on_scan(sc)
        elif t == "points":
            try:
                pts = P.validate_points(msg)
            except P.ProtocolError as e:
                self._err(conn, e)
                return
            with self._lock:
                if conn is not self._client:
                    return
                if pts["session"] != self.session:
                    err = P.ProtocolError("bad_session", "stale points session")
                elif pts["seq"] <= self._recv_points_seq:
                    return
                else:
                    err = None
                    self._recv_points_seq = pts["seq"]
                    self.latest_points = pts
                    self.points_t = time.monotonic()
            if err is not None:
                self._err(conn, err)
                return
            if self.on_points:
                self.on_points(pts)
        elif t == "depth":
            try:
                dp = P.validate_depth(msg)
            except P.ProtocolError as e:
                self._err(conn, e)
                return
            with self._lock:
                if conn is not self._client:
                    return
                if dp["session"] != self.session:
                    err = P.ProtocolError("bad_session", "stale depth session")
                elif dp["seq"] <= self._recv_depth_seq:
                    return
                else:
                    err = None
                    self._recv_depth_seq = dp["seq"]
                    self.latest_depth = dp
                    self.depth_t = time.monotonic()
            if err is not None:
                self._err(conn, err)
                return
            if self.on_depth:
                self.on_depth(dp)
        elif t == "ack":
            pass
        elif t == "error":
            self.log("client_error", str(msg.get("code")))
        else:
            self._err(conn, P.ProtocolError("bad_type", str(t)))

    def _err(self, conn, e):
        self.log("protocol_error", f"{e.code} {e.detail}")
        self._send_to(conn, P.error_msg(e.code, e.detail))

    def _on_disconnect(self, conn):
        with self._lock:
            if conn is self._client:
                self._client = None
                self.connected = False
                self.session = None
                self.latest_depth = None
                self.depth_t = 0.0
                self._recv_depth_seq = -1
                self.latest_points = None
                self.points_t = 0.0
                self._recv_points_seq = -1
                self._collision_pending = None
        try:
            conn.close()
        except OSError:
            pass
        if self.on_connection:
            self.on_connection(False, "disconnect")
        self.log("client_disconnect", "")

    # -- outbound commands --
    def _send(self, obj) -> bool:
        with self._lock:
            c = self._client
        if c is None:
            return False
        return self._send_to(c, obj)

    def _send_to(self, conn, obj) -> bool:
        try:
            with self._send_lock:
                conn.sendall(P.encode(obj))
            return True
        except OSError:
            return False

    def _collision_flags_locked(self, now):
        state = self.latest_state
        if self._client is None or not self.connected or state is None or now - self.state_t > 2.0:
            return None, "disconnected"
        flags = state.get("collision_flags")
        if flags is None:
            return None, "unsupported"
        if self._collision_pending is not None:
            requested, deadline = self._collision_pending
            if flags == requested or now >= deadline:
                self._collision_pending = None
        return flags, "ok"

    def collision_status(self):
        with self._lock:
            flags, reason = self._collision_flags_locked(time.monotonic())
            pending = self._collision_pending
            return {"flags": flags, "reason": reason,
                    "pending_flags": pending[0] if flags is not None and pending else None}

    def request_collision_flags(self, flags):
        P.validate_collision_flags(flags)
        with self._lock:
            now = time.monotonic()
            current, reason = self._collision_flags_locked(now)
            if current is None:
                return reason
            if self._collision_pending is not None:
                return "pending"
            if current == flags:
                return "ok"
            conn = self._client
            pending = (flags, now + 4.0)
            self._collision_pending = pending
            message = {"v": P.PROTO_VERSION, "type": "collision_config",
                       "session": self.session, "flags": flags}
        if self._send_to(conn, message):
            return "ok"
        with self._lock:
            if self._collision_pending is pending:
                self._collision_pending = None
        return "disconnected"

    def send_cmd(self, linear: float, angular: float, ttl_ms: int = P.TTL_DEFAULT_MS) -> bool:
        with self._lock:
            self._cmd_seq += 1
            seq = self._cmd_seq
            session = self.session
        return self._send({"v": P.PROTO_VERSION, "type": "cmd", "session": session,
                           "seq": seq, "linear": float(linear), "angular": float(angular),
                           "ttl_ms": int(ttl_ms)})

    def send_stop(self, reason="bridge") -> bool:
        with self._lock:
            self._cmd_seq += 1
            seq = self._cmd_seq
            session = self.session
        return self._send({"v": P.PROTO_VERSION, "type": "stop", "session": session,
                           "seq": seq, "reason": str(reason)})

    # -- freshness --
    def state_age(self):
        with self._lock:
            return time.monotonic() - self.state_t if self.latest_state else None

    def scan_age(self):
        with self._lock:
            return time.monotonic() - self.scan_t if self.latest_scan else None

    def depth_age(self):
        with self._lock:
            return time.monotonic() - self.depth_t if self.latest_depth else None

    def points_age(self):
        with self._lock:
            return time.monotonic() - self.points_t if self.latest_points else None
