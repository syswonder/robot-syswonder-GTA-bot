#!/usr/bin/env python3
"""Exercise the configured GTA mapper without ROS. Optionally replay the old fixed-pose recording."""
import argparse
import json
import math
from gta_paths import services_dir
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = yaml.safe_load((ROOT / "outdoor/robonix_manifest.yaml").read_text())
SERVICE = next(s for s in MANIFEST["service"] if s["name"] == "local_mapping")
MAPPER = services_dir() / Path(SERVICE["path"]).name
sys.path.insert(0, str(MAPPER / "src"))
from local_mapping_rbnx import grid, params, sensors  # noqa: E402

CONFIG = params.from_config(SERVICE["config"], MAPPER)
HEIGHT = MANIFEST["primitive"][0]["config"]["laser_height_m"]


def check_grid():
    g = grid.RollingGrid(CONFIG)
    origin = (0., 0.)
    hit = np.array([[5.05, 0., HEIGHT]])
    miss = np.array([[12., 0., HEIGHT]])
    empty = np.empty((0, 3))

    def occupied():
        window = g.window(origin)
        col = math.floor((hit[0, 0] - window.origin_x) / window.resolution)
        row = math.floor(-window.origin_y / window.resolution)
        return window.cost[row, col], window.occupancy[row, col]

    for i in range(20):
        g.integrate_lidar(origin, empty, i, 0., clear_endpoints=miss)
    g.integrate_lidar(origin, hit, 20., 0.)
    g.decay(20.1, 0.1)
    assert occupied() == (100, 100), "first hit lost in a previously clear cell"
    # A single bearing returns after four batches. Allow 300 ms per batch
    # (the pre-change median was 221 ms) and no intermediate observations.
    g.decay(21.2, 1.1)
    assert occupied()[0] == 100, "obstacle disappeared during the four-phase cycle"
    g.integrate_lidar(origin, empty, 21.2, 0., clear_endpoints=miss)
    assert occupied()[0] != 100, "departed obstacle still blocks the corridor"
    for i in range(20):
        g.integrate_lidar(origin, hit, 22 + i * 0.2, 0.)
    g.decay(30., 4.)
    assert occupied()[0] != 100, "old unobserved obstacle persists"

    for height, expected in ((0.0, False), (0.12, False), (0.25, True), (0.5, True)):
        g.reset()
        face = np.array([[5.05, 0., z] for z in np.linspace(0, height, 10)])
        g.integrate_depth(face, 1., 0.)
        assert (occupied()[0] == 100) == expected, f"depth face {height} m"

    nav = yaml.safe_load((ROOT / "outdoor/nav2_params.yaml").read_text())
    layer = nav["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]
    for settings in (layer, layer["scan"]):
        assert settings["min_obstacle_height"] <= -1.25
        assert settings["max_obstacle_height"] >= 200.
    print("PASS: first hit, clearing, decay, curb/box separation and Nav2 height bands")


def replay(directory):
    # This legacy recording predates A/B interleaving. Null is a completed
    # miss, zero is invalid. Bins 10..20 are the changing sector, not labels.
    pose = json.loads((directory / "state_hit01.json").read_text())["robot"]
    xy = (pose["x"], pose["y"])
    old = params.from_config(dict(SERVICE["config"], log_odds_min=-5., log_odds_max=5.,
                                  log_odds_free=0.4, log_odds_occupied=0.85,
                                  decay_seconds=10., step_height_m=0.55), MAPPER)
    grids = [grid.RollingGrid(cfg) for cfg in (old, CONFIG)]
    for g in grids:
        g.set_robot(*xy)
    counts = [0, 0]
    total = 0
    last = None
    with (directory / "scans.jsonl").open() as stream:
        for line in stream:
            scan = json.loads(line)
            stamp = scan["stamp"]
            ranges = [math.inf if r is None else r for r in scan["ranges"]]
            assert len(ranges) == 48
            args = (ranges, pose["yaw"] - 3.14159, 0.13090)
            hits = sensors.scan_endpoints(*args, 0.2, 12.) + [*xy, HEIGHT]
            free = sensors.scan_clear_endpoints(*args, 12.) + [*xy, HEIGHT]
            sector = [10 <= i <= 20 for i, r in enumerate(ranges) if 0.2 <= r <= 12.]
            total += sum(sector)
            for i, g in enumerate(grids):
                if last is not None:
                    g.decay(stamp, stamp - last)
                g.integrate_lidar(xy, hits, stamp, 0., clear_endpoints=free)
                if any(sector):
                    w = g.window(xy)
                    cols = np.floor((hits[sector, 0] - w.origin_x) / w.resolution).astype(int)
                    rows = np.floor((hits[sector, 1] - w.origin_y) / w.resolution).astype(int)
                    counts[i] += int(np.count_nonzero(w.cost[rows, cols] == 100))
            last = stamp
    print(f"Legacy scan hits in lethal cells: baseline {counts[0]}/{total}, current {counts[1]}/{total}")
    assert counts[1] > counts[0] and counts[1] >= 0.95 * total


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, metavar="REC_DIR")
    args = parser.parse_args()
    check_grid()
    if args.replay:
        replay(args.replay)
