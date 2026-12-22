"""Generate a candidate occupancy map from the archived Final PLY vertices.

The Final asset includes reconstructed surfaces. This product is intended for
simulation and subsequent field calibration; unknown floor stays unknown.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


ORIGIN = (-1.05, -0.05)
RESOLUTION = 0.05
WIDTH, HEIGHT = 194, 138


def read_vertices(path):
    # The final point asset has a malformed face section, but its complete
    # ASCII vertex section is usable. Stop at the declared vertex count.
    with open(path, 'rb') as stream:
        count = None
        for line in stream:
            if line.startswith(b'format ') and b'ascii' not in line:
                raise ValueError('Expected the archived ASCII Final PLY')
            if line.startswith(b'element vertex '):
                count = int(line.split()[-1])
            if line.strip() == b'end_header':
                break
        if not count:
            raise ValueError('PLY vertex count missing')
        points = np.loadtxt(stream, usecols=(0, 1, 2), max_rows=count)
        if len(points) != count or not np.isfinite(points).all():
            raise ValueError('PLY vertex data incomplete')
        return points


def build(points, obstacle_height_range=(0.08, 0.65)):
    xy = np.floor((points[:, :2] - ORIGIN) / RESOLUTION).astype(int)
    valid = (xy[:, 0] >= 0) & (xy[:, 0] < WIDTH) & (xy[:, 1] >= 0) & (xy[:, 1] < HEIGHT)
    xy, height = xy[valid], points[valid, 2]
    floor = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
    obstacles = np.zeros_like(floor)
    ground = (height >= -0.04) & (height <= 0.04)
    barrier = (height >= obstacle_height_range[0]) & (height <= obstacle_height_range[1])
    floor[xy[ground, 1], xy[ground, 0]] = 1
    obstacles[xy[barrier, 1], xy[barrier, 0]] = 1
    # Close sampling holes no wider than a single grid interval. Obstacle
    # evidence always takes precedence over a floor point in the same cell.
    floor = cv2.morphologyEx(floor, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT)
    rows = np.full(floor.shape, '?')
    rows[floor != 0] = '.'
    rows[obstacles != 0] = '#'
    return {'mapId': '704sdi-final-v1', 'origin': list(ORIGIN), 'resolution': RESOLUTION,
            'source': 'diagnostics/astra-room-final/room-points.ply', 'fieldValidated': False,
            'floorHeightRange': [-0.04, 0.04], 'obstacleHeightRange': list(obstacle_height_range),
            'rows': [''.join(row) for row in rows]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ply', type=Path)
    parser.add_argument('--output', type=Path, default=Path(__file__).with_name('704sdi-final-v1.json'))
    args = parser.parse_args()
    value = build(read_vertices(args.ply))
    args.output.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print('Grid:', WIDTH, '×', HEIGHT, 'cells at', RESOLUTION, 'm')


if __name__ == '__main__':
    main()
