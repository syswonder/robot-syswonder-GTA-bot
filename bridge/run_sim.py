#!/usr/bin/env python3
"""Run the simulated GTA backend standalone against a bridge server.

The bridge server lives inside gta_primitive (or BridgeServer in tests).
This process connects as the game side and logs its pose so end-to-end runs
can verify displacement and goal arrival without the game.

  python3 bridge/run_sim.py --port 55900 --log artifacts/e2e/.../sim_pose.jsonl
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_sim import SimClient, Unicycle  # noqa: E402

_stop = threading.Event()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=55900)
    ap.add_argument("--session", default="gta-sim-e2e")
    ap.add_argument("--log", default=None, help="pose JSONL output path")
    ap.add_argument("--pose-hz", type=float, default=10.0)
    ap.add_argument("--x", type=float, default=0.0)
    ap.add_argument("--y", type=float, default=-2.0)
    ap.add_argument("--z", type=float, default=0.0)
    ap.add_argument("--yaw", type=float, default=1.5707963267948966)
    args = ap.parse_args()

    def on_term(*_):
        _stop.set()

    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGINT, on_term)

    sim = SimClient(host=args.host, port=args.port, session=args.session,
                    unicycle=Unicycle(args.x, args.y, args.yaw, args.z))
    sim.start()

    log = open(args.log, "w", buffering=1) if args.log else None
    t0 = time.monotonic()
    period = 1.0 / args.pose_hz
    try:
        while not _stop.is_set():
            v, w, _ = sim.gate.velocities()
            rec = {
                "t": round(time.monotonic() - t0, 3),
                "x": round(sim.robot.x, 4),
                "y": round(sim.robot.y, 4),
                "yaw": round(sim.robot.yaw, 4),
                "cmd_v": round(v, 4),
                "cmd_w": round(w, 4),
                "connected": bool(sim.connected),
            }
            if log:
                log.write(json.dumps(rec) + "\n")
            time.sleep(period)
    finally:
        sim.stop_self()
        try:
            sim.join(timeout=1.5)
        except RuntimeError:
            pass
        if log:
            log.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
