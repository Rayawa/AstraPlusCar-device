"""Build the localization reference from RGB-D geometry and surveyed lidar hits.

Run with python -m maps.build_lidar_reference from the device Python directory.
The reference can extend past the displayed map. It never changes the authored
navigation polygon or the real-time clearance checks.
"""
import argparse
import gzip
import json
import math
from pathlib import Path

import numpy as np

from lidar_localization import ScanMatcher
from lidar_probe import ScanPoint, ScanSweep
from maps.build_room_map import build, read_vertices
from navigation import GridMap


def build_reference(ply, scan_path, anchor):
    value = build(read_vertices(ply), obstacle_height_range=(0.08, 0.25))
    rows = np.array([list(row) for row in value['rows']])
    # The north-facing lidar sees returns beyond the camera map. Keep the
    # original coordinate origin and leave the extra unobserved cells unknown.
    rows = np.pad(rows, ((0, 75), (0, 0)), constant_values='?')
    grid = GridMap(value['mapId'], value['origin'], value['resolution'], rows, clearance=0)
    matcher = ScanMatcher(grid)
    with gzip.open(scan_path, 'rt', encoding='utf-8') as stream:
        records = json.load(stream)['sweeps']
    # Reserve the final rotations for independent replay validation. The early
    # rotations are sampled separately and only recurring hit cells are added.
    sweeps = records[:min(24, len(records) - 12):2]
    if len(sweeps) < 6:
        raise ValueError('At least six calibration rotations and twelve holdout rotations are required')
    x, y, yaw_deg = anchor
    yaw = math.radians(yaw_deg)
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    hit_counts = np.zeros(rows.shape, np.uint16)
    for record in sweeps:
        sweep = ScanSweep(tuple(ScanPoint(*p) for p in record['points']), record['started_at'], record['stamp'])
        points = matcher._matching_points(sweep, sector_degrees=1)
        distance = np.linalg.norm(points, axis=1)
        points = points[(distance >= 0.35) & (distance <= 5.0)]
        world = np.einsum('ij,kj->ik', points, rotation) + (x, y)
        cells = np.floor((world - grid.origin) / grid.resolution).astype(int)
        valid = ((cells[:, 0] >= 0) & (cells[:, 0] < grid.width) &
                 (cells[:, 1] >= 0) & (cells[:, 1] < grid.height))
        hits = np.unique(cells[valid], axis=0)
        hit_counts[hits[:, 1], hits[:, 0]] += 1
    confirmed = hit_counts >= max(2, len(sweeps) // 4)
    rows[confirmed] = '#'
    value.update(rows=[''.join(row) for row in rows], fieldValidated=False,
                 localizationOnly=True, lidarCalibration={
                     'source': scan_path.name, 'approximateAnchor': list(anchor),
                     'anchorBasis': 'operator-confirmed position and last continuous pose estimate',
                     'usedRotations': len(sweeps), 'maximumRangeM': 5.0,
                     'recurringHitCells': int(confirmed.sum()), 'northExtensionM': 3.75})
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ply', type=Path, required=True)
    parser.add_argument('--scans', type=Path, required=True)
    parser.add_argument('--anchor', nargs=3, type=float, required=True, metavar=('X', 'Y', 'YAW_DEG'))
    parser.add_argument('--output', type=Path, default=Path(__file__).with_name('704sdi-lidar-reference.json'))
    args = parser.parse_args()
    value = build_reference(args.ply, args.scans, args.anchor)
    args.output.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(value['lidarCalibration'])


if __name__ == '__main__':
    main()
