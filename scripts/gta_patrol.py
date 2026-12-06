"""Run a named POI itinerary through the GTA campus navigation service."""
from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from urllib.request import Request, urlopen


BASE_URL = "http://127.0.0.1:8093"
TERMINAL = {"SUCCEEDED", "FAILED", "CANCELED"}


def request(path, data=None):
    body = None if data is None else json.dumps(data).encode()
    query = Request(BASE_URL + path, data=body, headers={"Content-Type": "application/json"})
    with urlopen(query, timeout=8) as response:
        return json.load(response)


class MotionGate:
    def __init__(self):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from std_srvs.srv import Trigger

        self.ros = rclpy
        self.request_type = Trigger.Request
        self.ros.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = self.ros.create_node("gta_outdoor_patrol")
        self.clients = {
            action: self.node.create_client(Trigger, f"/gta/{action}")
            for action in ("arm", "disarm")
        }

    def apply(self, action):
        client = self.clients[action]
        if not client.wait_for_service(timeout_sec=4.0):
            raise RuntimeError(f"GTA service /gta/{action} unavailable")
        future = client.call_async(self.request_type())
        self.ros.spin_until_future_complete(self.node, future, timeout_sec=4.0)
        if not future.done():
            raise RuntimeError(f"GTA service /gta/{action} timed out")
        reply = future.result()
        if not reply.success:
            raise RuntimeError(reply.message)

    def close(self):
        self.node.destroy_node()
        self.ros.shutdown()


def check_route_state(state, active_map):
    if (state["active_file"], state["map"]) != active_map:
        raise RuntimeError("The active route map changed")
    if state["survey"]["recorder"]["active"] or not state["survey"]["rtk_fix"]:
        raise RuntimeError("Patrol requires a fresh RTK fix and a stopped survey")


def run_patrol(points, timeout):
    state = request("/api/state")
    active_map = state["active_file"], state["map"]
    check_route_state(state, active_map)
    if not state["map"]["edges"]:
        raise RuntimeError("Record at least one road before starting a patrol")
    labels = [p["name"] for p in state["map"]["pois"] if p["node_id"]]
    for point in points:
        if labels.count(point) != 1:
            raise RuntimeError(f"Expected one mapped POI named {point!r}")
    if state["navigation"]["state"] == "RUNNING":
        raise ValueError("A campus navigation run is active. Cancel it before starting patrol.")
    run_id = ""
    gate = MotionGate()
    try:
        if not gate.clients["disarm"].wait_for_service(timeout_sec=4.0):
            raise RuntimeError("GTA disarm service unavailable")
        gate.apply("arm")
        for number, point in enumerate(points, 1):
            state = request("/api/state")
            check_route_state(state, active_map)
            if state["navigation"]["state"] == "RUNNING":
                raise RuntimeError("Another campus navigation run started")
            reply = request("/api/navigate", {"place": point, "timeout_s": timeout})
            if not reply.get("accepted") or not reply.get("run_id"):
                raise RuntimeError(reply.get("detail") or f"Navigation rejected {point}")
            run_id = reply["run_id"]
            print(f"[{number}/{len(points)}] {point} · {run_id}", flush=True)
            deadline = time.monotonic() + timeout + 2
            while time.monotonic() < deadline:
                state = request("/api/state")
                check_route_state(state, active_map)
                status = state["navigation"]
                if status["run_id"] != run_id:
                    raise RuntimeError(f"Navigation run {run_id} was replaced")
                if status["state"] in TERMINAL:
                    run_id = ""
                    if status["state"] != "SUCCEEDED":
                        raise RuntimeError(f"{point}: {status['detail']}")
                    print(f"Arrived at {point}", flush=True)
                    break
                time.sleep(0.25)
            else:
                raise RuntimeError(f"Timed out approaching {point}")
    finally:
        try:
            gate.apply("disarm")
        finally:
            try:
                if run_id:
                    request("/api/navigate/cancel", {"run_id": run_id})
            finally:
                gate.close()


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("points", metavar="POI", nargs="+")
    parser.add_argument("--timeout", default=75.0, type=float, help="seconds per station")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be a positive finite number")
    signal.signal(signal.SIGTERM, interrupt)
    try:
        run_patrol(args.points, args.timeout)
    except KeyboardInterrupt:
        print("Patrol stopped", file=sys.stderr)
        return 130
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"Patrol failed: {exc}", file=sys.stderr)
        return 1
    print("Patrol completed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
