#!/usr/bin/env python3
"""Headless checks for the six-layer LiDAR geometry and PointCloud2 path.

Mirrors the ASI scheduler (A/B phases, 24-beam auxiliary halves) and the
driver's PointCloud2 layout, then decodes the payload with the local mapper's
own pointcloud_xyz reader. Run from the repo root:

    python3 scripts/lidar3d_check.py
"""
from __future__ import annotations

import math
from gta_paths import services_dir
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "bridge"))
sys.path.insert(0, str(services_dir() / "service-local-mapping-rbnx" / "src"))

import protocol as P  # noqa: E402
from local_mapping_rbnx import sensors  # noqa: E402

BINS = 48
INC = 2.0 * math.pi / BINS
PHASE = math.radians(3.75)
ELEV_DEG = (-7.0, 0.0, 10.0, 22.0, 36.0, 52.0)
# Aux rings 1..5 must cover the pitched layers, skipping the horizontal one.
AUX_ELEV_DEG = (-7.0, 10.0, 22.0, 36.0, 52.0)
HEIGHT_M = 0.60


def beam_azimuth(bin_index: int, phase_offset: float = 0.0) -> float:
    return -math.pi + INC * bin_index + phase_offset


def direction(elev: float, az: float) -> tuple[float, float, float]:
    return (math.cos(elev) * math.cos(az),
            math.cos(elev) * math.sin(az),
            math.sin(elev))


def check_phases() -> list[str]:
    problems = []
    union = set()
    for offset in (0.0, PHASE):
        for i in range(BINS):
            union.add(round((beam_azimuth(i, offset) + math.pi) % (2 * math.pi), 9))
    expected = {round(i * math.pi / 48.0, 9) for i in range(96)}
    if union != expected:
        problems.append(f"A/B union has {len(union)} azimuths, expected 96 at 3.75 deg")
    if abs((beam_azimuth(0, PHASE) - beam_azimuth(0, 0.0)) - PHASE) > 1e-9:
        problems.append("B phase does not start 3.75 deg after A")
    return problems


def check_aux_layers() -> list[str]:
    problems = []
    if len(AUX_ELEV_DEG) != 5 or sorted(AUX_ELEV_DEG) != sorted(
            d for d in ELEV_DEG if d != 0.0):
        problems.append(f"aux elevations {AUX_ELEV_DEG} do not cover the pitched layers")
    if 0.0 in AUX_ELEV_DEG:
        problems.append("aux rings duplicate the horizontal 0 degree layer")
    if AUX_ELEV_DEG[0] >= 0:
        problems.append("aux ring 1 is not the -7 degree down-looking layer")
    return problems


def check_aux_schedule() -> list[str]:
    problems = []
    coverage = {ring: set() for ring in range(1, 6)}
    for n in range(10):
        ring = 1 + (n // 2) % 5
        parity = n % 2
        for slot in range(BINS // 2):
            coverage[ring].add((parity + 2 * slot) % BINS)
    for ring, bins in coverage.items():
        if len(bins) != BINS:
            problems.append(f"aux ring {ring} covers {len(bins)}/48 bins in 10 batches")
    # Batch pairs complete one layer every 400 ms, five layers per 2 s.
    if [1 + (n // 2) % 5 for n in range(10)] != [1, 1, 2, 2, 3, 3, 4, 4, 5, 5]:
        problems.append("aux layer order is not two batches per layer")
    return problems


def check_directions() -> list[str]:
    problems = []
    if len(ELEV_DEG) != 6:
        problems.append("expected six pitch layers")
    for deg in ELEV_DEG:
        e = math.radians(deg)
        for bin_index in range(0, BINS, 7):
            az = beam_azimuth(bin_index)
            x, y, z = direction(e, az)
            norm = math.sqrt(x * x + y * y + z * z)
            if abs(norm - 1.0) > 1e-9:
                problems.append(f"direction not unit length at {deg} deg")
            if abs(math.degrees(math.asin(max(-1.0, min(1.0, z)))) - deg) > 1e-6:
                problems.append(f"elevation mismatch at {deg} deg")
            if abs(math.degrees(math.atan2(y, x)) - math.degrees(az)) > 1e-6:
                problems.append(f"azimuth mismatch at {deg} deg")
    if direction(math.radians(-7.0), 0.0)[2] >= 0:
        problems.append("-7 deg layer is not down-looking")
    if direction(math.radians(52.0), 0.0)[2] <= 0:
        problems.append("+52 deg layer is not up-looking")
    # A 0.60 m laser meets flat ground (z = -0.60 in gta_laser) at ~4.92 m.
    ground_range = HEIGHT_M / math.sin(math.radians(7.0))
    if not 4.8 < ground_range < 5.1:
        problems.append(f"ground contact range {ground_range:.2f} m unexpected")
    return problems


def check_pointcloud_roundtrip() -> list[str]:
    problems = []
    points = []
    for ring, deg in enumerate(AUX_ELEV_DEG, start=1):
        e = math.radians(deg)
        for bin_index in (0, 17, 24, 41):
            az = beam_azimuth(bin_index)
            r = 3.0 + 0.1 * ring
            x, y, z = (r * c for c in direction(e, az))
            points.append((ring, x, y, z))

    payload = bytearray(16 * len(points))
    for i, (ring, x, y, z) in enumerate(points):
        struct.pack_into("<fffH2x", payload, i * 16, x, y, z, ring)

    class Field:
        def __init__(self, name, offset, datatype):
            self.name = name
            self.offset = offset
            self.datatype = datatype

    fields = [Field("x", 0, 7), Field("y", 4, 7), Field("z", 8, 7),
              Field("ring", 12, 4)]
    decoded = sensors.pointcloud_xyz(bytes(payload), 16, len(points), 1,
                                     16 * len(points), fields, False)
    if decoded.shape != (len(points), 3):
        return [f"decoded shape {decoded.shape} != {(len(points), 3)}"]
    for (ring, x, y, z), row in zip(points, decoded):
        if max(abs(row[0] - x), abs(row[1] - y), abs(row[2] - z)) > 1e-6:
            problems.append(f"point round-trip mismatch in ring {ring}")
            break
    # The wire payload must also pass protocol validation.
    msg = {"v": P.PROTO_VERSION, "type": "points", "session": "geo", "seq": 1,
           "t_game": 1.0, "capture_span_s": 0.4, "scan_height_m": HEIGHT_M,
           "ring": 1, "elevation_deg": AUX_ELEV_DEG[0], "count": len(points),
           "xyz": [v for _, x, y, z in points for v in (x, y, z)]}
    try:
        P.validate_points(msg)
    except P.ProtocolError as exc:
        problems.append(f"points wire payload rejected: {exc}")
    return problems


def main() -> int:
    problems = []
    problems += check_phases()
    problems += check_aux_layers()
    problems += check_aux_schedule()
    problems += check_directions()
    problems += check_pointcloud_roundtrip()
    if problems:
        for problem in problems:
            print(f"FAIL: {problem}")
        return 1
    print("PASS: 96 A/B azimuths, 5 aux layers x 48 bins in 10 batches, "
          "aux rings -7/+10/+22/+36/+52 deg, 0.60 m ground contact, "
          "PointCloud2 round-trip")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
