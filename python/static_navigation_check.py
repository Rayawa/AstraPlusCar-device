"""Run the real lidar, localization and planner without initializing the chassis."""
import argparse
from collections import deque
from contextlib import ExitStack
import gzip
import json
import math
from pathlib import Path
from threading import Lock
import time

import numpy as np

from lidar_probe import DEFAULT_PORT, DEFAULT_SDK, LidarService
from live_navigation import live_navigator
from navigation import NavigationError


GOALS = ((1.7, 5.85), (2.3, 5), (4.3, 5.2), (2.6, 4.2), (3.9, 3.9), (2.6, 2.8),
         (6.4, 2.2), (1.45, 2), (0.65, 1.5), (3.95, 0.7), (7.55, 0.75), (1.5, 6.45))


class RecordingLidar(LidarService):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.record_lock = Lock()
        self.sweeps = deque(maxlen=48)
        self.count = 0

    def publish_scan(self, scan):
        super().publish_scan(scan)
        with self.record_lock:
            self.sweeps.append(scan)
            self.count += 1


def plan_goals(grid, start):
    results = []
    for goal in GOALS:
        began = time.monotonic()
        try:
            path = grid.smooth_path(start, grid.plan(start, goal))
            result = {'goal': goal, 'reachable': True, 'path': path,
                      'length_m': sum(math.dist(a, b) for a, b in zip([start] + path, path))}
        except NavigationError as exc:
            result = {'goal': goal, 'reachable': False, 'code': exc.code, 'message': exc.message}
        result['planning_ms'] = round((time.monotonic() - began) * 1000, 2)
        results.append(result)
    return results


def run(args):
    samples = []
    with ExitStack() as cleanup:
        lidar = RecordingLidar(DEFAULT_SDK, DEFAULT_PORT, 115200, report=lambda _: None)
        cleanup.callback(lidar.close)
        lidar.start()
        navigator = live_navigator(args.config, lidar, None, cleanup, lambda line: print(line, flush=True))
        localization = navigator.pose_source.__self__
        started, cpu_started = time.monotonic(), time.process_time()
        next_report = 0
        while time.monotonic() - started < args.seconds:
            now = time.monotonic()
            pose = navigator.pose()
            samples.append({'elapsed_s': round(now - started, 3),
                            'pose': pose.status(time.monotonic()) if pose else None,
                            'stamp': pose.stamp if pose else None})
            if now - started >= next_report:
                print(json.dumps({'seconds': round(now - started, 1), 'pose': samples[-1]['pose'],
                                  'lidar_sweeps': lidar.count}, ensure_ascii=False), flush=True)
                next_report += 10
            time.sleep(0.05)
        elapsed = time.monotonic() - started
        cpu_pct = 100 * (time.process_time() - cpu_started) / elapsed
        pose, sweep = navigator.pose(), lidar.scan()
        result = {'elapsed_s': elapsed, 'cpu_percent_one_core': cpu_pct, 'lidar_sweeps': lidar.count,
                  'samples': samples, 'lidar_status': lidar.status()}
        if pose is not None and sweep is not None:
            result['current_pose'] = pose.status(time.monotonic())
            points = localization.safety_points(sweep)
            result['safety'] = {'raw_nearest_mm': min(p.distance_mm for p in sweep.points),
                                'filtered_nearest_mm': float(np.linalg.norm(points, axis=1).min() * 1000) if len(points) else None,
                                'rotation_clear': localization.rotation_clear(pose, 40),
                                'forward_clear_by_speed': {str(speed): localization.obstacle_clear(pose, 0, speed)
                                                           for speed in (20, 40, 60, 100)}}
            try:
                grid = navigator.current_grid()
                result['dynamic_cells'] = int(grid.traversable.sum())
                result['dynamic_rows'] = [''.join(row) for row in grid.cells]
                result['current_plans'] = plan_goals(grid, (pose.x, pose.y))
            except NavigationError as exc:
                result['planning_error'] = exc.code
        else:
            result['current_pose'] = None
        result['base_plans'] = plan_goals(navigator.grid, (6.3, 2.4))
    sweeps = list(lidar.sweeps)
    result['sweeps'] = [{'started_at': s.started_at, 'stamp': s.stamp,
                         'points': [[p.angle_degrees, p.distance_mm, p.quality] for p in s.points]} for s in sweeps]
    unique = {sample['stamp']: sample for sample in samples if sample['pose'] is not None}
    valid = list(unique.values())
    result['valid_fraction'] = sum(sample['pose'] is not None for sample in samples) / len(samples)
    result['unique_poses'] = len(valid)
    result['first_fix_seconds'] = valid[0]['elapsed_s'] if valid else None
    if valid:
        values = np.asarray([(sample['pose']['x'], sample['pose']['y'], sample['pose']['yaw']) for sample in valid])
        values[:, 2] = np.degrees(np.unwrap(values[:, 2]))
        result['pose_std_x_y_yaw_deg'] = values.std(axis=0).tolist()
        result['pose_span_x_y_yaw_deg'] = np.ptp(values, axis=0).tolist()
        result['pose_age_p95_ms'] = float(np.percentile([sample['pose']['age_ms'] for sample in valid], 95))
        result['update_hz'] = (len(valid) - 1) / max(0.001, valid[-1]['stamp'] - valid[0]['stamp'])
    matcher = localization.matcher
    timings = []
    recent = sweeps[-12:]
    for before, after in zip(recent, recent[1:]):
        began = time.perf_counter()
        delta = matcher.relative_motion(before, after)
        timings.append({'ms': (time.perf_counter() - began) * 1000, 'delta': delta})
    result['odometry_benchmark'] = timings
    with gzip.open(args.output, 'wt', encoding='utf-8') as stream:
        json.dump(result, stream, ensure_ascii=False)
    print(json.dumps({key: value for key, value in result.items()
                      if key not in ('samples', 'sweeps', 'dynamic_rows', 'base_plans', 'current_plans', 'odometry_benchmark')},
                     ensure_ascii=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 5 <= args.seconds <= 180:
        parser.error('seconds must be between 5 and 180')
    run(args)


if __name__ == '__main__':
    main()
