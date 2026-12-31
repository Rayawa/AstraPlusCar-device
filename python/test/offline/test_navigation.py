"""Exercise the actual planner, autonomy control and scan matching without hardware."""
from concurrent.futures import Future, ProcessPoolExecutor
from contextlib import ExitStack
import json
import math
from pathlib import Path
from multiprocessing import get_context
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

from lidar_localization import ConfirmedObstacleHits, LiveLocalization, PlanningObstacleMemory, ScanMatcher
from lidar_probe import ScanPoint, ScanSweep, SweepAssembler
from live_navigation import live_navigator
from motion_control import Command, CommandInbox, MotionArbiter
from navigation import GridMap, Navigator, NavigationError, Pose, Velocity
from navigation_cli import navigate
from phone_mode import PhoneControl, PhoneError
from phone_simulation import SimulatedChassis, SimulatedDetector
from patrol_detection import DetectionWorker
from power_monitor import PowerMonitor


class Clock:
    now = 100.0

    def __call__(self):
        return self.now


class NavigationTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.grid = GridMap.load()
        self.chassis = SimulatedChassis(self.grid, clock=self.clock)
        self.detector = SimulatedDetector(clock=self.clock)
        self.navigator = Navigator(self.grid, self.chassis.pose, self.chassis.obstacle_clear,
                                   clock=self.clock, max_speed_mm_s=350,
                                   patrol_points=((5.8, 2.5), (5.4, 2.1)), detector=self.detector,
                                   dynamic_map=self.chassis.obstacle_map)
        self.phone = PhoneControl(CommandInbox(), self.navigator)
        self.phone.autonomy.clock = self.clock
        self.arbiter = MotionArbiter(self.chassis, lambda: None, clock=self.clock)

    def request(self, verb, identifier='nav', **values):
        return self.phone._process('autonomy_' + verb,
                                   {'bootId': self.phone.boot_id, 'operationId': identifier,
                                    'controlEpoch': self.phone.autonomy.control_epoch, **values}, self.arbiter)

    def start(self, identifier='nav', goal=(5.4, 2.1), speed=100):
        return self.request('start', identifier, kind='navigation', mapId=self.grid.map_id,
                            goal={'x': goal[0], 'y': goal[1]}, speed=speed)

    def advance(self, seconds, identifier='nav', speed=None, renew=True):
        extra = {} if speed is None else {'speed': speed}
        for index in range(round(seconds / 0.02)):
            self.clock.now += 0.02
            if renew and index % 20 == 0 and self.phone.autonomy.busy:
                self.request('renew', identifier, **extra)
            self.phone.tick(self.arbiter)
            if not self.phone.autonomy.busy:
                break

    def test_localization_reset_stops_and_rejects_old_control_epoch(self):
        self.navigator.pose_source = self.chassis.localized_pose
        self.navigator.reset_localization = self.chassis.reset_localization
        self.assertTrue(self.phone.status()['map']['localizationResetAvailable'])
        self.start(speed=0)
        identity = {'bootId': self.phone.boot_id, 'controlEpoch': 0}
        result = self.phone._process('localization_reset', identity, self.arbiter)
        self.assertEqual(result, {'reset': True, 'controlEpoch': 1})
        current = self.phone.status()
        self.assertIsNone(current['map']['pose'])
        self.assertFalse(current['moving'])
        self.assertFalse(current['controlBusy'])
        self.assertEqual(current['autonomy']['state'], 'stopped')
        with self.assertRaises(PhoneError):
            self.phone._process('localization_reset', identity, self.arbiter)
        with self.assertRaises(PhoneError):
            self.phone.open_session({'controlEpoch': 0})
        self.clock.now += 2.1
        self.assertIsNotNone(self.phone.status()['map']['pose'])

    def test_localization_reset_accepts_position_without_heading(self):
        with patch.object(self.navigator, 'reset_localization') as reset:
            identity = {'bootId': self.phone.boot_id, 'controlEpoch': 0}
            for hint in ({'x': 5.5}, {'x': float('nan'), 'y': 2.5}, {'x': -100, 'y': 2.5}):
                with self.assertRaises(PhoneError):
                    self.phone._process('localization_reset', {**identity, 'positionHint': hint}, self.arbiter)
            reset.assert_not_called()
            self.phone._process('localization_reset', {**identity, 'positionHint': {'x': 5.5, 'y': 2.5}}, self.arbiter)
            reset.assert_called_once_with((5.5, 2.5))

    def test_theoretical_activity_map_reaches_every_marked_region(self):
        grid = GridMap.load_theoretical(clearance=0.25)
        self.assertFalse(grid.field_validated)
        start = (5.5, 2.5)
        for goal in ((1.7, 5.85), (2.3, 5), (4.3, 5.2), (2.6, 4.2), (3.9, 3.9),
                     (2.6, 2.8), (6.4, 2.2), (1.45, 2), (0.65, 1.5), (3.95, 0.7), (7.55, 0.75), (1.5, 6.45)):
            with self.subTest(goal=goal):
                path = [start] + grid.plan(start, goal)
                self.assertTrue(all(grid.segment_free(a, b) for a, b in zip(path, path[1:])))
                smooth = [start] + grid.smooth_path(start, path[1:])
                self.assertTrue(all(grid.segment_free(a, b) for a, b in zip(smooth, smooth[1:])))
        for goal in ((7, 4), (4.4, 3.8), (3.7, 2.45), (8.2, 0.35)):
            with self.assertRaises(NavigationError):
                grid.plan(start, goal)

    def test_measured_rectangular_footprint_crosses_narrow_straight_passage(self):
        rows = np.full((60, 60), '#')
        rows[10:50, 3:21] = '.'
        rows[10:50, 39:57] = '.'
        rows[26:33, 20:40] = '.'
        mask = rows == '.'
        grid = GridMap('door', (0, 0), .05, rows, clearance=.225,
                       center_mask=mask, footprint=(.175, .140))
        start, goal = (.65, 1.475), (2.35, 1.475)
        with self.assertRaises(NavigationError):
            grid._plan_circular(start, goal)
        path = grid.smooth_path(start, grid.plan(start, goal, yaw=0))
        self.assertLess(math.dist(path[-1], goal), .05)
        self.assertTrue(all(grid.motion_segment_free(a, b) for a, b in zip([start] + path, path)))
        self.assertFalse(grid.free(grid.cell(1.5, 1.475)))
        self.assertTrue(grid.footprint_clear((1.5, 1.475), 0))
        self.assertFalse(grid.footprint_clear((1.5, 1.475), math.pi / 2))
        blocked = grid.with_obstacle_cells([(30, y) for y in range(26, 33)])
        with self.assertRaises(NavigationError):
            blocked.plan(start, goal, yaw=0)
        # A blocked doorway still allows approaching it nose-first through
        # the narrow corridor, even where the circular approximation fails.
        approach = (1.075, 1.475)
        frontier = Navigator.plan_navigation_route(blocked, approach, goal, 0, ())
        self.assertGreater(frontier[-1][0], approach[0] + .15)
        self.assertLess(frontier[-1][0], 1.525)
        self.assertTrue(all(blocked.motion_segment_free(a, b) for a, b in zip([approach] + frontier, frontier)))

    def test_forward_tracking_arrives_at_all_activity_regions(self):
        grid = GridMap.load_theoretical(clearance=0.25)
        start = (6.3, 2.4, 0)
        goals = ((1.7, 5.85), (2.3, 5), (4.3, 5.2), (2.6, 4.2), (3.9, 3.9), (2.6, 2.8),
                 (6.4, 2.2), (1.45, 2), (0.65, 1.5), (3.95, 0.7), (7.55, 0.75), (1.5, 6.45))
        for goal in goals:
            with self.subTest(goal=goal):
                clock = Clock()
                chassis = SimulatedChassis(grid, initial=start, clock=clock)
                navigator = Navigator(grid, chassis.pose, chassis.obstacle_clear, clock=clock,
                                      max_speed_mm_s=350, arrival_tolerance_m=0.12,
                                      dynamic_map=chassis.obstacle_map)
                arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
                navigator.prepare('navigation', goal)
                for _ in range(6000):
                    clock.now += 0.02
                    state, _ = navigator.step(arbiter, 100)
                    if state == 'arrived':
                        break
                self.assertEqual(state, 'arrived')
                pose = chassis.pose()
                self.assertLess(math.dist((pose.x, pose.y), goal), 0.13)
                self.assertEqual(chassis.velocity, (0, 0, 0))

    def test_dynamic_s_curve_and_u_trap_replan_without_network(self):
        class SimulatedExecutor:
            def submit(self, fn, *args):
                result = Future()
                try:
                    result.set_result(fn(*args))
                except Exception as exc:
                    result.set_exception(exc)
                return result
        rows = np.full((90, 90), '.')
        grid = GridMap('obstacle-course', (0, 0), .05, rows, .205,
                       center_mask=rows == '.', footprint=(.155, .12))
        scenarios = (
            ('S', (.6, 2., 0.), (4., 2.), [(1.5, y) for y in np.arange(.05, 3.15, .05)] +
             [(2.65, y) for y in np.arange(1.35, 4.45, .05)]),
            ('U', (2., 2.3, 0.), (4., 2.3), [(3.1, y) for y in np.arange(1.25, 3.35, .05)] +
             [(x, 1.25) for x in np.arange(1.4, 3.1, .05)] + [(x, 3.35) for x in np.arange(1.4, 3.1, .05)]),
        )
        for name, start, goal, obstacles in scenarios:
            with self.subTest(course=name):
                clock = Clock()
                chassis = SimulatedChassis(grid, initial=start, clock=clock)
                nav = Navigator(grid, chassis.pose, chassis.obstacle_clear, clock=clock, max_speed_mm_s=200,
                                arrival_tolerance_m=.12, dynamic_map=chassis.obstacle_map,
                                motion_clear=chassis.motion_clear, planner_executor=SimulatedExecutor())
                arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
                phone = PhoneControl(CommandInbox(), nav)
                phone.autonomy.clock = clock
                start_request = {'bootId': phone.boot_id, 'operationId': name, 'kind': 'navigation',
                                 'mapId': grid.map_id, 'goal': {'x': goal[0], 'y': goal[1]}, 'speed': 80}
                phone._process('autonomy_start', start_request, arbiter)
                # New obstacles appear after the task starts. No renew/HTTP traffic follows.
                for tick in range(2400):
                    clock.now += .05
                    if tick == 20:
                        chassis.set_obstacles(obstacles)
                    phone.tick(arbiter)
                    if not phone.autonomy.busy:
                        break
                self.assertEqual(phone.status()['autonomy']['state'], 'arrived')
                self.assertEqual(chassis.velocity, (0, 0, 0))
                pose = chassis.pose()
                self.assertLessEqual(math.dist((pose.x, pose.y), goal), .12)

    def test_navigation_keeps_detour_with_rear_blind_sector_and_approaches_closed_door(self):
        class Planner:
            def submit(self, fn, *args):
                result = Future()
                try:
                    result.set_result(fn(*args))
                except Exception as exc:
                    result.set_exception(exc)
                return result

        cases = (
            ('detour', (90, 120), (2., 1.), (2., 3.5), 2.25, 4.25),
            ('closed-door', (120, 60), (1.5, .5), (1.5, 5.5), 3., 3.),
        )
        for name, shape, start, goal, wall_y, wall_end in cases:
            with self.subTest(course=name):
                grid = GridMap(name, (0, 0), .05, np.full(shape, '.'), .15)
                clock = Clock()
                chassis = SimulatedChassis(grid, initial=(*start, math.pi / 2), clock=clock)
                wall = np.array([(x, wall_y) for x in np.arange(.025, wall_end, .025)])
                chassis.set_obstacles(wall)
                memory = PlanningObstacleMemory(grid, (0., 0.))
                cached_grid = grid
                last_scan = -math.inf

                def dynamic_map():
                    nonlocal cached_grid, last_scan
                    pose = chassis.pose()
                    if clock.now - last_scan < .12:
                        return cached_grid
                    last_scan = clock.now
                    cosine, sine = math.cos(pose.yaw), math.sin(pose.yaw)
                    body = (wall - (pose.x, pose.y)) @ np.array([[cosine, -sine], [sine, cosine]])
                    visible = np.abs(np.arctan2(body[:, 1], body[:, 0])) < math.radians(100)
                    hits = memory.update(body[visible], pose, persist=True)
                    iy, ix = np.nonzero(hits)
                    cached_grid = grid.with_obstacle_cells(np.column_stack((ix, iy)))
                    return cached_grid

                def observed_obstacles():
                    iy, ix = np.nonzero(clock.now - memory.observed <= 1.5)
                    return (np.column_stack((ix, iy)) + .5) * grid.resolution + grid.origin

                nav = Navigator(grid, chassis.pose, chassis.obstacle_clear, clock=clock,
                                max_speed_mm_s=250, arrival_tolerance_m=.12, dynamic_map=dynamic_map,
                                observed_obstacles=observed_obstacles, planner_executor=Planner())
                arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
                phone = PhoneControl(CommandInbox(), nav)
                phone.autonomy.clock = clock
                phone._process('autonomy_start', {'bootId': phone.boot_id, 'operationId': name,
                               'kind': 'navigation', 'mapId': grid.map_id,
                               'goal': {'x': goal[0], 'y': goal[1]}, 'speed': 80}, arbiter)
                trajectory = []
                for tick in range(4500):
                    clock.now += .05
                    phone.tick(arbiter)
                    pose = chassis.pose()
                    trajectory.append((pose.x, pose.y))
                    if chassis.velocity[0] > 0:
                        self.assertIn(chassis.velocity[1], (90, 270))
                    if not phone.autonomy.busy:
                        break
                status = phone.status()['autonomy']
                trace = np.asarray(trajectory)
                if name == 'detour':
                    self.assertEqual(status['state'], 'arrived')
                    before_wall = trace[trace[:, 1] < wall_y]
                    self.assertGreater(before_wall[:, 0].max(), wall_end)
                    self.assertGreaterEqual(before_wall[:, 0].min(), start[0] - .1)
                else:
                    self.assertEqual(status['state'], 'failed')
                    self.assertEqual(status['code'], 'path_blocked')
                    self.assertGreaterEqual(clock.now - 100., 30.)
                    self.assertGreater(trace[:, 1].max(), wall_y - .6)
                    self.assertLess(trace[:, 1].max(), wall_y)
                self.assertEqual(chassis.velocity, (0, 0, 0))

    def test_planning_memory_confirms_local_hits_retains_blind_obstacles_and_clears_open_door(self):
        grid = GridMap('memory', (0, 0), .05, np.full((160, 160), '.'), .15)
        memory = PlanningObstacleMemory(grid, (0, 0))
        near, middle, far = (1.02, 0.), (3.02, 0.), (5.2, 0.)
        nx, ny = grid.cell(2.02, 1.02)
        mx, my = grid.cell(4.02, 1.02)
        fx, fy = grid.cell(6.20, 1.02)
        points = np.array([near, middle, far])
        self.assertFalse(memory.update(points, Pose(1., 1.02, 0., 1.), True).any())
        hits = memory.update(points, Pose(1., 1.02, 0., 1.2), True)
        self.assertTrue(hits[ny, nx])
        self.assertTrue(hits[my, mx])
        self.assertFalse(hits[fy, fx])
        self.assertFalse(memory.planning_hits(hits, Pose(7.8, 1.02, 0., 2.))[ny, nx])
        hits = memory.update(np.empty((0, 2)), Pose(2., 1.02, math.pi / 2, 12.), True)
        self.assertTrue(hits[ny, nx])
        for index in range(4):
            hits = memory.update(np.array([[1.4, 0.]]), Pose(1., 1.02, 0., 13. + index * .2), True)
        self.assertFalse(hits[ny, nx])
        # A close hit at 0.10 m (< 0.15 m) is retained in blind sectors and
        # ray-cleared after 4 unobstructed sweeps passing beyond it.
        cx, cy = grid.cell(1.10, 1.02)
        close = np.array([[0.10, 0.]])
        self.assertFalse(memory.update(close, Pose(1., 1.02, 0., 15.), True)[cy, cx])
        self.assertTrue(memory.update(close, Pose(1., 1.02, 0., 15.2), True)[cy, cx])
        self.assertTrue(memory.update(np.empty((0, 2)), Pose(1., 1.02, math.pi / 2, 16.), True)[cy, cx])
        for index in range(4):
            hits = memory.update(np.array([[1.0, 0.]]), Pose(1., 1.02, 0., 17. + index * .2), True)
        self.assertFalse(hits[cy, cx])

    def test_obstacle_overlay_retains_full_range_and_original_expiry(self):
        grid = GridMap('overlay', (0, 0), .05, np.full((160, 160), '.'), .15)
        overlay = ConfirmedObstacleHits(grid)
        memory = PlanningObstacleMemory(grid, (0, 0))
        points = np.array([[1.02, 0.], [6.02, 0.]])
        near = grid.cell(2.02, 1.02)
        far = grid.cell(7.02, 1.02)
        for stamp in (1., 1.2):
            pose = Pose(1., 1.02, 0., stamp)
            display = overlay.update(points, pose, stamp)
            planning = memory.update(points, pose, persist=True)
        self.assertTrue(display[near[1], near[0]])
        self.assertTrue(display[far[1], far[0]])
        self.assertTrue(planning[near[1], near[0]])
        self.assertFalse(planning[far[1], far[0]])
        later = Pose(1., 1.02, math.pi / 2, 3.)
        empty = np.empty((0, 2))
        self.assertFalse(overlay.update(empty, later, later.stamp).any())
        self.assertTrue(memory.update(empty, later, persist=True)[near[1], near[0]])

    def test_radar_ring_yellow_speed_and_red_direction_priority(self):
        grid = GridMap('radar', (0, 0), .05, np.full((100, 100), '.'), .15)
        cases = (
            ('yellow', 1000, 350, 480, 90, 140., 0),
            ('extended-yellow', 1200, 2000, 2000, 90, 160., 0),
            ('planning-range-only', 3200, 2000, 2000, 90, 200., 0),
            ('left-red', 1000, 200, 1000, 90, 120., 1),
            ('right-red', 1000, 1000, 200, 90, 120., -1),
            ('front-red', 200, 1000, 1000, 90, 120., None),
            ('two-red', 200, 200, 1000, 270, 100., 0),
            ('both-sides-red', 1000, 200, 200, 270, 100., 0),
            ('three-red', 200, 200, 200, 270, 100., 0),
        )
        for name, front, left, right, direction, speed, turn_sign in cases:
            with self.subTest(name=name):
                clock = Clock()
                chassis = SimulatedChassis(grid, (2., 2., 0.), clock=clock)
                radar = {'front_nearest_mm': front, 'sector_270_mm': left, 'sector_90_mm': right}
                nav = Navigator(grid, chassis.pose, chassis.obstacle_clear, clock=clock, max_speed_mm_s=250,
                                radar_sectors=lambda: radar, rotation_clear=lambda *_: True)
                arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
                nav.prepare('navigation', (4., 2.))
                clock.now += .05
                state, moving = nav.step(arbiter, 80)
                self.assertEqual((state, moving), ('running', True))
                actual_speed, actual_direction, angular = chassis.velocity
                self.assertAlmostEqual(actual_speed, speed, places=1)
                self.assertEqual(actual_direction, direction)
                if turn_sign is None:
                    self.assertNotEqual(angular, 0)
                elif turn_sign:
                    self.assertGreater(angular * turn_sign, 0)
                else:
                    self.assertEqual(angular, 0)

    def test_radar_ring_falls_back_to_turn_then_pure_side_motion_and_respects_reverse_clearance(self):
        grid = GridMap('radar', (0, 0), .05, np.full((100, 100), '.'), .15)
        clock = Clock()
        chassis = SimulatedChassis(grid, (2., 2., 0.), clock=clock)
        radar = {'front_nearest_mm': 200, 'sector_270_mm': 1000, 'sector_90_mm': 1000}
        nav = Navigator(grid, chassis.pose, lambda _p, b, _s: abs(b) >= math.radians(15),
                        clock=clock, max_speed_mm_s=250, radar_sectors=lambda: radar, rotation_clear=lambda *_: True)
        arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
        nav.prepare('navigation', (4., 2.))
        self.assertEqual(nav.step(arbiter, 80), ('running', True))
        self.assertEqual(chassis.velocity[0], 0)
        self.assertEqual(chassis.velocity[1], 90)
        self.assertNotEqual(chassis.velocity[2], 0)
        radar['sector_270_mm'] = 200
        nav.obstacle_clear = lambda _p, b, _s: abs(b) < 2.5
        mode, bearing = nav._choose_escape(grid, chassis.pose(), 0)
        self.assertEqual(mode, 'turn')
        self.assertLess(bearing, -math.radians(30))
        nav.rotation_clear = lambda *_: False
        nav.obstacle_clear = lambda _p, b, _s: math.isclose(b, -math.pi / 2)
        self.assertEqual(nav._choose_escape(grid, chassis.pose(), 0), ('strafe', -math.pi / 2))
        radar['sector_90_mm'] = 200
        self.assertIsNone(nav._choose_escape(grid, chassis.pose(), 0))

    def test_red_range_inflated_halo_curve_strafe_fallback_and_post_turn_exit(self):
        # Inflated-halo side obstacle at 0.15 m (inside footprint halo) still curves away.
        rows = np.full((80, 80), '.')
        grid = GridMap('halo', (0, 0), .05, rows, .195,
                       center_mask=rows == '.', footprint=(.155, .12))
        ox, oy = grid.cell(2.0, 2.15)
        obstructed = grid.with_obstacle_cells(np.array([[ox, oy]]))
        clock = Clock()
        chassis = SimulatedChassis(grid, (2.0, 2.0, 0.0), clock=clock)
        radar = {'front_nearest_mm': 1000, 'sector_270_mm': 150, 'sector_90_mm': 1000}
        nav = Navigator(grid, chassis.pose, lambda _p, b, _s: b < math.radians(60),
                        clock=clock, max_speed_mm_s=200, dynamic_map=lambda: obstructed,
                        radar_sectors=lambda: radar, rotation_clear=lambda *_: True)
        arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
        nav.prepare('navigation', (3.5, 2.0))
        self.assertFalse(obstructed.footprint_clear((2.0, 2.0), 0.0))
        clock.now += .05
        state, moving = nav.step(arbiter, 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertGreater(chassis.velocity[0], 0)
        self.assertEqual(chassis.velocity[1], 90)
        self.assertGreater(chassis.velocity[2], 0)
        # Post-turn replan_required=True with side red obstacle drives out via curve
        # instead of spinning in wait_for_route('Replanning').
        nav.replan_required = True
        nav.pending_plan = None
        clock.now += .05
        state, moving = nav.step(arbiter, 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertGreater(chassis.velocity[0], 0)
        self.assertEqual(chassis.velocity[1], 90)
        self.assertGreater(chassis.velocity[2], 0)
        self.assertIsNone(nav.escape_mode)
        # len(red) == 1, can_turn == True, _escape_turn returns None, can_back == False
        # must fall back to pure +/-90 deg strafe instead of returning None.
        radar_front = {'front_nearest_mm': 150, 'sector_270_mm': 1000, 'sector_90_mm': 1000}
        nav.radar_sectors = lambda: radar_front
        nav.rotation_clear = lambda *_: True
        nav.obstacle_clear = lambda _p, b, _s: math.isclose(b, -math.pi / 2)
        nav._escape_turn = lambda *args, **kwargs: None
        self.assertEqual(nav._choose_escape(obstructed, chassis.pose(), 0), ('strafe', -math.pi / 2))

    def test_lidar_scan_freshness_uses_completion_stamp_and_small_recovery_reuses_clear_path(self):
        from lidar_probe import LidarService
        service = LidarService('unused', 'unused', 115200, lambda _: None)
        now = time.monotonic()
        points = tuple(ScanPoint(float(a), 1000.0, 10) for a in range(0, 360, 5))
        # Sweep started 0.70 s ago but finished 0.50 s ago must stay valid.
        fresh_sweep = ScanSweep(points, now - 0.70, now - 0.50)
        service.publish_scan(fresh_sweep)
        self.assertIs(service.scan(), fresh_sweep)
        # Sweep finished > 0.85 s ago must expire.
        stale_sweep = ScanSweep(points, now - 1.05, now - 0.85)
        service.publish_scan(stale_sweep)
        self.assertIsNone(service.scan())
        # Small continuous recovery (0.15 m) along a still-clear path resumes driving directly.
        grid = GridMap('recover', (0, 0), .05, np.full((80, 80), '.'), .15)
        clock = Clock()
        current = [Pose(1.0, 2.0, 0.0, clock.now)]
        nav = Navigator(grid, lambda: current[0], lambda *_: True, clock=clock,
                        max_speed_mm_s=200, rotation_clear=lambda *_: True)
        chassis = SimulatedChassis(grid, (1.0, 2.0, 0.0), clock=clock)
        arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
        nav.prepare('navigation', (3.0, 2.0))
        clock.now += 0.05
        current[0] = None
        self.assertEqual(nav.step(arbiter, 80), ('running', False))
        self.assertIsNotNone(nav.localization_lost_since)
        clock.now += 0.15
        current[0] = Pose(1.15, 2.0, 0.0, clock.now)
        state, moving = nav.step(arbiter, 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertIsNone(nav.localization_lost_since)
        self.assertFalse(nav.replan_required)
        self.assertGreater(chassis.velocity[0], 0)

    def test_halo_escape_segment_and_repeated_identical_replan_break_deadlock(self):
        rows = np.full((80, 80), '.')
        grid = GridMap('halo-exit', (0, 0), .05, rows, .195,
                       center_mask=rows == '.', footprint=(.155, .12))
        ox, oy = grid.cell(2.0, 2.15)
        obstructed = grid.with_obstacle_cells(np.array([[ox, oy]]))
        clock = Clock()
        chassis = SimulatedChassis(grid, (2.0, 2.0, 0.0), clock=clock)
        nav = Navigator(grid, chassis.pose, lambda *_: True, clock=clock,
                        max_speed_mm_s=200, dynamic_map=lambda: obstructed,
                        rotation_clear=lambda *_: True)
        arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
        nav.prepare('navigation', (3.5, 2.0))
        nav.path = [(2.2, 1.8), (3.5, 2.0)]
        self.assertFalse(obstructed.footprint_clear((2.0, 2.0), 0.0))
        clock.now += 0.05
        state, moving = nav.step(arbiter, 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertNotEqual(chassis.velocity[2], 0)
        self.assertIsNone(nav.escape_mode)
        self.assertNotEqual(nav.status_message, '前方遇障，等待通行')
        # Repeated identical blocked replans escalate to _choose_escape().
        nav.path = [(2.2, 1.8), (3.5, 2.0)]
        nav.replan_required = False
        nav.pending_plan = None
        same_path = list(nav.path)
        nav._route_planner = lambda: (lambda *_args: same_path)
        nav.obstacle_clear = lambda _p, b, _s: b < -0.5 or abs(b) < 0.1
        nav.next_replan = 0.0
        nav.wait_for_route(arbiter, obstructed, (2.0, 2.0), 'Planned path blocked', speed=80)
        self.assertEqual(nav.repeated_blocked_replans, 1)
        clock.now += 0.5
        nav.wait_for_route(arbiter, obstructed, (2.0, 2.0), 'Planned path blocked', speed=80)
        self.assertEqual(nav.repeated_blocked_replans, 2)
        clock.now += 0.5
        state, moving = nav.wait_for_route(arbiter, obstructed, (2.0, 2.0), 'Planned path blocked', speed=80)
        self.assertEqual((state, moving), ('running', True))
        self.assertIsNotNone(nav.escape_mode)

    def test_linger_watchdog_warns_at_15s_interrupts_at_30s_and_ignores_pause(self):
        grid = GridMap('linger', (0, 0), .05, np.full((100, 100), '.'), .15)
        clock = Clock()
        current = [Pose(1.0, 2.0, 0.0, clock.now)]
        chassis = SimulatedChassis(grid, (1.0, 2.0, 0.0), clock=clock)
        arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
        nav = Navigator(grid, lambda: current[0], lambda *_: False, clock=clock,
                        max_speed_mm_s=200, rotation_clear=lambda *_: False)
        nav.prepare('navigation', (4.0, 2.0))
        # Deliberate speed=0 pause for 35 s must never trigger linger abort.
        for _ in range(35):
            clock.now += 1.0
            current[0] = Pose(1.0, 2.0, 0.0, clock.now)
            self.assertEqual(nav.step(arbiter, 0), ('running', False))
        # Active hovering warns at >= 15 s.
        clock.now += 15.1
        current[0] = Pose(1.1, 2.0, 0.0, clock.now)
        nav.step(arbiter, 80)
        self.assertEqual(nav.status_message, '局部受阻，正在持续尝试绕行脱困')
        # Detour travel >= 0.65 m (in continuous pose steps) resets the 30 s timer.
        clock.now += 2.5
        current[0] = Pose(1.0, 2.40, 0.0, clock.now)
        nav.step(arbiter, 80)
        clock.now += 2.5
        current[0] = Pose(1.0, 2.75, 0.0, clock.now)
        nav.step(arbiter, 80)
        self.assertNotEqual(nav.status_message, '局部受阻，正在持续尝试绕行脱困')
        # Staying in place with no mapped obstacles raises navigation_stuck after 30 s.
        clock.now += 15.1
        current[0] = Pose(1.0, 2.75, 0.0, clock.now)
        nav.step(arbiter, 80)
        self.assertEqual(nav.status_message, '局部受阻，正在持续尝试绕行脱困')
        clock.now += 15.1
        current[0] = Pose(1.0, 2.75, 0.0, clock.now)
        with self.assertRaises(NavigationError) as ctx:
            nav.step(arbiter, 80)
        self.assertEqual(ctx.exception.code, 'navigation_stuck')
        # With nearby observed obstacle, raises path_blocked after 30 s.
        nav.prepare('navigation', (4.0, 2.0))
        nav.observed_obstacles = lambda: np.array([[1.4, 2.75]])
        clock.now += 30.2
        current[0] = Pose(1.0, 2.75, 0.0, clock.now)
        with self.assertRaises(NavigationError) as ctx:
            nav.step(arbiter, 80)
        self.assertEqual(ctx.exception.code, 'path_blocked')

    def test_real_map_planner_and_arrival(self):
        self.assertEqual(self.grid.map_id, '704sdi-final-v1')
        self.assertFalse(self.grid.field_validated)
        path = [(5.5, 2.5)] + self.grid.plan((5.5, 2.5), (7, 2))
        self.assertTrue(all(self.grid.segment_free(a, b) for a, b in zip(path, path[1:])))
        started = self.start(goal=(7, 2))
        self.assertEqual(started['state'], 'running')
        self.assertEqual(started['goal'], {'x': 7.0, 'y': 2.0})
        self.assertGreaterEqual(len(started['path']), 2)
        # Persistent navigation proceeds to arrival even with zero renew calls (WLAN drop).
        self.advance(15, renew=False)
        status = self.phone.status()
        self.assertEqual(status['autonomy']['state'], 'arrived')
        self.assertFalse(status['moving'])
        self.assertIn('obstacles', status['map'])
        self.assertLess(math.dist((self.chassis.pose().x, self.chassis.pose().y), (7, 2)), 0.04)

    def test_pause_resume_and_persistent_patrol_with_speed_control(self):
        self.start(speed=0)
        self.advance(0.8, speed=0, renew=False)
        self.assertFalse(self.phone.status()['moving'])
        self.advance(0.4, speed=100)
        self.assertTrue(self.phone.status()['moving'])
        # Navigation does not expire when renewals stop; explicit force stop halts it.
        self.advance(2, renew=False)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        forced = self.phone._process('autonomy_stop', {'bootId': '*', 'operationId': '*', 'force': True}, self.arbiter)
        self.assertEqual(forced['state'], 'stopped')
        self.assertEqual(self.chassis.velocity, (0, 0, 0))
        with self.assertRaises(NavigationError):
            self.start()
        # Patrol also runs persistently across WLAN drops and obeys slider speed.
        started = self.request('start', 'patrol-persist', kind='patrol', mapId=self.grid.map_id, speed=0)
        self.assertEqual(started['state'], 'running')
        self.assertEqual(started['targetSpeed'], 0)
        self.advance(0.4, identifier='patrol-persist', renew=False)
        self.assertFalse(self.phone.status()['moving'])
        self.request('renew', 'patrol-persist', speed=80, seq=1)
        self.advance(2, identifier='patrol-persist', renew=False)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertEqual(self.phone.status()['autonomy']['targetSpeed'], 80)
        self.assertTrue(self.phone.status()['moving'])
        stopped = self.request('stop', 'patrol-persist')
        self.assertEqual(stopped['state'], 'stopped')
        self.assertEqual(self.chassis.velocity, (0, 0, 0))

    def test_patrol_loops_continuously_and_skips_persistently_blocked_waypoint(self):
        first, second = self.navigator.patrol_points
        started = self.request('start', 'patrol-loop', kind='patrol', mapId=self.grid.map_id, speed=100)
        self.assertEqual(started['state'], 'running')
        # Vehicle at (5.5, 2.5) is already near edge first->second, so it heads forward to second, then loops.
        self.assertEqual(started['goal'], {'x': second[0], 'y': second[1]})
        self.advance(8, identifier='patrol-loop', renew=False)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertEqual(self.phone.status()['autonomy']['goal'], {'x': first[0], 'y': first[1]})
        self.advance(8, identifier='patrol-loop', renew=False)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertEqual(self.phone.status()['autonomy']['goal'], {'x': second[0], 'y': second[1]})
        # If the next waypoint is blocked for >30 s, patrol skips to the following waypoint.
        self.chassis.set_obstacles([(second[0] + dx, second[1] + dy)
                                    for dx in (-0.1, 0.0, 0.1) for dy in (-0.1, 0.0, 0.1)])
        self.advance(32, identifier='patrol-loop', renew=False)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertEqual(self.phone.status()['autonomy']['goal'], {'x': first[0], 'y': first[1]})

    def test_patrol_runs_persistently_while_first_leg_plans_in_background(self):
        first = self.navigator.patrol_points[0]
        self.chassis.set_obstacles([(5.65, 2.5)])
        future = Future()
        self.navigator.planner_executor = Mock()
        self.navigator.planner_executor.submit.return_value = future
        started = self.request('start', 'patrol-planning', kind='patrol', mapId=self.grid.map_id, speed=80)
        self.assertEqual(started['state'], 'running')
        self.assertEqual(started['path'], [])
        self.advance(1.6, identifier='patrol-planning', renew=False)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertFalse(self.phone.status()['moving'])
        self.navigator.planner_executor.submit.assert_called_once()
        self.chassis.set_obstacles([])
        future.set_result([first])
        self.advance(.2, identifier='patrol-planning', renew=False)
        self.assertTrue(self.phone.status()['moving'])

    def test_voice_navigation_is_persistent_and_respects_explicit_stop(self):
        result = self.request('start', 'voice', kind='navigation', mapId=self.grid.map_id,
                              goal={'x': 7.0, 'y': 2.0}, speed=100, voiceNavigation=True)
        self.assertTrue(result['voiceNavigation'])
        self.assertTrue(self.phone.status()['voiceNavigationLease'])
        self.advance(.6, identifier='voice', renew=False)
        self.advance(2, identifier='voice', renew=False)
        status = self.phone.status()
        self.assertEqual(status['autonomy']['state'], 'running')
        self.assertTrue(status['moving'])
        stopped = self.request('stop', 'voice')
        self.assertEqual(stopped['state'], 'stopped')
        self.assertFalse(self.phone.status()['moving'])
        with self.assertRaises(NavigationError):
            self.request('start', 'voice', kind='navigation', mapId=self.grid.map_id,
                         goal={'x': 7.0, 'y': 2.0}, voiceNavigation=True)

    def test_default_patrol_route_is_valid_and_connected_on_activity_map(self):
        from navigation import DEFAULT_PATROL_POINTS
        grid = GridMap.load_theoretical(clearance=0.195, footprint=(0.155, 0.12))
        for point in DEFAULT_PATROL_POINTS:
            self.assertTrue(grid.free(grid.cell(*point)), f'Default patrol point blocked: {point}')
            self.assertGreaterEqual(grid.activity.margin(point), 0.25)
        for index, start in enumerate(DEFAULT_PATROL_POINTS):
            goal = DEFAULT_PATROL_POINTS[(index + 1) % len(DEFAULT_PATROL_POINTS)]
            self.assertTrue(grid.preferred_segment(start, goal), f'Leg {index} not preferred: {start}->{goal}')
            self.assertTrue(grid.motion_segment_free(start, goal), f'Leg {index} not clear: {start}->{goal}')
        # From an off-route pose (home), patrol navigates to the nearest loop entry and follows forward smoothly.
        now = [100.0]
        clock = lambda: now[0]
        chassis = SimulatedChassis(grid, initial=(3.72, 0.72, math.pi / 2), clock=clock)
        nav = Navigator(grid, chassis.pose, chassis.obstacle_clear, clock=clock, max_speed_mm_s=200,
                        patrol_points=DEFAULT_PATROL_POINTS, dynamic_map=chassis.obstacle_map, arrival_tolerance_m=0.12)
        arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
        nav.prepare('patrol', None)
        self.assertTrue(nav.patrol_joining)
        visited = []
        for _ in range(5000):
            now[0] += 0.05
            nav.step(arbiter, 80)
            vel, direction, _ = chassis.velocity
            if vel > 0:
                self.assertEqual(direction, 90)
            if not visited or visited[-1] != nav.patrol_index:
                visited.append(nav.patrol_index)
            if len(visited) >= len(DEFAULT_PATROL_POINTS) + 1:
                break
        self.assertGreaterEqual(len(visited), len(DEFAULT_PATROL_POINTS) + 1)

    def test_stop_before_start_queued_and_manual_exclusion(self):
        start, stop = Future(), Future()
        base = {'bootId': self.phone.boot_id, 'operationId': 'late'}
        self.phone.queue.put(('autonomy_start', {**base, 'kind': 'navigation', 'mapId': self.grid.map_id,
                                                'goal': {'x': 5.4, 'y': 2.1}}, start, time.monotonic()))
        self.phone.urgent.put(('autonomy_stop', base, stop, time.monotonic()))
        self.phone.tick(self.arbiter)
        self.assertEqual(stop.result()['state'], 'stopped')
        with self.assertRaises(NavigationError):
            start.result()
        session = self.phone.open_session()['sessionId']
        self.start()
        with self.assertRaises(PhoneError):
            self.phone.open_session()
        with self.assertRaises(PhoneError):
            self.phone._process('command', {'sessionId': session, 'seq': 1, 'commandId': 'manual', 'key': 'w'}, self.arbiter)
        self.request('stop', 'late')
        self.assertTrue(self.phone.autonomy.busy)
        self.phone.handle_external(Command('space', 'voice'), self.arbiter)
        self.assertFalse(self.phone.autonomy.busy)
        self.assertEqual(self.chassis.velocity, (0, 0, 0))

    def test_force_stop_fences_queued_starts_and_is_idempotent(self):
        base = {'bootId': self.phone.boot_id, 'operationId': 'late', 'controlEpoch': 0,
                'kind': 'navigation', 'mapId': self.grid.map_id, 'goal': {'x': 5.4, 'y': 2.1}}
        start, stop = Future(), Future()
        self.phone.queue.put(('autonomy_start', base, start, time.monotonic()))
        force = {'bootId': '*', 'operationId': '*', 'force': True, 'stopId': 'emergency-one'}
        self.phone.urgent.put(('autonomy_stop', force, stop, time.monotonic()))
        self.phone.tick(self.arbiter)
        self.assertEqual(stop.result()['controlEpoch'], 1)
        self.assertEqual(self.chassis.velocity, (0, 0, 0))
        with self.assertRaises((PhoneError, NavigationError)):
            start.result()
        with self.assertRaises(NavigationError):
            self.phone._process('autonomy_start', base, self.arbiter)
        with self.assertRaises(PhoneError):
            self.phone.open_session({'controlEpoch': 0})
        current = self.start('fresh')
        self.assertEqual(current['state'], 'running')
        self.assertEqual(self.phone._process('autonomy_stop', force, self.arbiter)['controlEpoch'], 1)
        self.assertTrue(self.phone.autonomy.busy)
        self.request('renew', 'fresh', speed=0, seq=2)
        self.request('renew', 'fresh', speed=100, seq=1)
        self.assertEqual(self.phone.autonomy.speed, 0)
        self.assertEqual(self.chassis.velocity, (0, 0, 0))

    def test_force_stop_without_autonomy_stops_manual_chassis(self):
        self.arbiter.clock = time.monotonic
        session = self.phone.open_session()['sessionId']
        self.phone._process('command', {'sessionId': session, 'seq': 1, 'commandId': 'go', 'key': 'w'}, self.arbiter)
        self.assertNotEqual(self.chassis.velocity, (0, 0, 0))
        self.phone._process('autonomy_stop', {'force': True, 'stopId': 'stop'}, self.arbiter)
        self.assertEqual(self.chassis.velocity, (0, 0, 0))
        self.assertFalse(self.phone.status()['moving'])
        with self.assertRaises(PhoneError):
            self.phone._process('command', {'sessionId': session, 'seq': 2, 'commandId': 'late', 'key': 'w'}, self.arbiter)

    def test_power_low_limits_navigation_and_critical_stops_persistent_task(self):
        power = {'state': 'low', 'percent': 12}
        self.navigator.power_source = lambda: power
        self.start()
        self.assertLessEqual(self.chassis.velocity[0], 140)
        power.update(state='critical', percent=4)
        self.advance(.1, renew=False)
        self.assertEqual(self.phone.status()['autonomy']['code'], 'battery_critical')
        self.assertEqual(self.chassis.velocity, (0, 0, 0))

    def test_configured_power_source_reports_missing_and_critical(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'capacity'
            monitor = PowerMonitor(path, clock=self.clock)
            monitor.sample()
            self.assertEqual(monitor.status()['state'], 'unavailable')
            path.write_text('13')
            monitor.sample()
            self.assertEqual(monitor.status()['state'], 'low')
            path.write_text('4')
            monitor.sample()
            self.assertEqual(monitor.status()['state'], 'critical')

    def test_bad_goal_and_obstacle_waits_for_persistent_navigation(self):
        for goal in ((1e300, 2), (math.nan, 2), (4, 2)):
            with self.assertRaises(NavigationError):
                self.start(goal=goal)
        self.start()
        self.advance(0.25)
        self.assertTrue(self.phone.status()['moving'])
        self.chassis.blocked = True
        self.phone.tick(self.arbiter)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertEqual(self.chassis.velocity, (0, 0, 0))
        self.advance(6.2, renew=False)
        # Persistent navigation stays safely stopped waiting instead of aborting.
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertEqual(self.chassis.velocity, (0, 0, 0))
        self.chassis.blocked = False
        self.advance(15, renew=False)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'arrived')

    def test_navigation_turns_before_driving_and_resumes_after_temporary_block(self):
        self.start(goal=(5.5, 2.0))
        self.advance(0.2)
        velocity, direction, angular = self.chassis.velocity
        self.assertEqual(velocity, 0)
        self.assertEqual(direction, 90)
        self.assertGreater(angular, 0)
        self.chassis.blocked = True
        self.phone.tick(self.arbiter)
        self.assertEqual(self.chassis.velocity, (0, 0, 0))
        self.advance(0.5)
        self.chassis.blocked = False
        self.advance(15)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'arrived')

    def test_pose_loss_and_model_loss_never_stop_patrol_motion(self):
        self.start()
        self.advance(0.25)
        self.navigator.pose_source = lambda: None
        self.phone.tick(self.arbiter)
        self.assertFalse(self.phone.status()['moving'])
        self.assertIsNone(self.phone.status()['map']['pose'])
        self.navigator.pose_source = self.chassis.pose
        self.advance(0.2)
        self.assertTrue(self.phone.autonomy.busy)
        self.request('stop')
        self.request('start', 'patrol', kind='patrol', mapId=self.grid.map_id, speed=80)
        self.advance(0.6, identifier='patrol', renew=False)
        status = self.phone.status()
        self.assertEqual(status['detection']['operationId'], 'patrol')
        event = status['detection']['eventId']
        self.advance(0.1, identifier='patrol', renew=False)
        self.assertEqual(self.phone.status()['detection']['eventId'], event)
        # Losing detector readiness does not interrupt patrol movement.
        self.detector.ready = lambda: False
        self.phone.tick(self.arbiter)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertTrue(self.phone.status()['moving'])
        self.request('stop', 'patrol')
        # Patrol can also start with no detector configured at all.
        self.navigator.detector = None
        started = self.request('start', 'patrol-no-model', kind='patrol', mapId=self.grid.map_id, speed=60)
        self.assertEqual(started['state'], 'running')
        self.advance(0.2, identifier='patrol-no-model', renew=False)
        self.assertTrue(self.phone.status()['moving'])

    def test_localization_recovery_is_unified_for_navigation_and_patrol(self):
        self.start()
        self.advance(0.25)
        self.navigator.pose_source = lambda: None
        self.phone.tick(self.arbiter)
        self.assertEqual(self.chassis.velocity, (0, 0, 0))
        self.advance(0.5, renew=False)
        # Recovering at a valid pose triggers replan and resumes.
        self.navigator.pose_source = lambda: Pose(6.2, 2.2, 0, self.clock())
        self.phone.tick(self.arbiter)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.request('stop')
        # Patrol uses the exact same localization recovery and jump-rejection policy.
        self.request('start', 'patrol-jump', kind='patrol', mapId=self.grid.map_id, speed=60)
        self.advance(0.2, identifier='patrol-jump', renew=False)
        self.navigator.pose_source = lambda: None
        self.phone.tick(self.arbiter)
        self.advance(0.5, identifier='patrol-jump', renew=False)
        # A discontinuous jump holds safely waiting for localization recovery instead of aborting.
        self.navigator.pose_source = lambda: Pose(7.0, 2.0, 0, self.clock())
        self.phone.tick(self.arbiter)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'running')
        self.assertEqual(self.chassis.velocity, (0, 0, 0))

    def test_background_replan_keeps_lease_and_chassis_stopped(self):
        pending = Future()
        class Planner:
            def submit(self, *_):
                return pending
        self.navigator.planner_executor = Planner()
        self.start()
        self.advance(0.25)
        self.chassis.blocked = True
        self.phone.tick(self.arbiter)
        self.assertIs(self.navigator.pending_plan, pending)
        self.advance(2.0)
        self.assertTrue(self.phone.autonomy.busy)
        self.assertEqual(self.chassis.velocity, (0, 0, 0))
        pose = self.chassis.pose()
        pending.set_result(self.navigator.plan_route(self.grid, (pose.x, pose.y), self.navigator.destination))
        self.chassis.blocked = False
        self.advance(15)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'arrived')

    def test_planner_process_returns_route_and_navigation_error(self):
        with ProcessPoolExecutor(max_workers=1, mp_context=get_context('spawn')) as planner:
            result = planner.submit(Navigator.plan_route, self.grid, (5.5, 2.5), (6.0, 2.5), 0)
            self.assertEqual(result.result(timeout=5)[-1], (6.0, 2.5))
            preferred = ((5.7, 2.5), (6.0, 2.5))
            detour = planner.submit(Navigator.plan_navigation_route, self.grid, (5.5, 2.5), (6.0, 2.5), 0, preferred)
            self.assertEqual(detour.result(timeout=5), list(preferred))
            invalid = planner.submit(Navigator.plan_route, self.grid, (5.5, 2.5), (20, 20), 0)
            with self.assertRaises(NavigationError) as context:
                invalid.result(timeout=5)
            self.assertEqual(context.exception.code, 'goal_unreachable')

    def test_new_obstacle_replans_around_it(self):
        rows = ['#' * 60] + ['#' + '.' * 58 + '#'] * 58 + ['#' * 60]
        self.grid = GridMap('test', (0, 0), 0.05, rows, clearance=0.15)
        self.chassis = SimulatedChassis(self.grid, initial=(1, 1, 0), clock=self.clock)
        self.navigator = Navigator(self.grid, self.chassis.pose, self.chassis.obstacle_clear,
                                   clock=self.clock, max_speed_mm_s=350, dynamic_map=self.chassis.obstacle_map)
        self.phone = PhoneControl(CommandInbox(), self.navigator)
        self.phone.autonomy.clock = self.clock
        self.arbiter = MotionArbiter(self.chassis, lambda: None, clock=self.clock)
        self.start(goal=(2, 1))
        self.advance(0.4)
        self.chassis.set_obstacles([(1.5, y) for y in np.arange(0.8, 1.25, 0.04)])
        self.assertFalse(self.chassis.obstacle_map().segment_free((1, 1), (2, 1)))
        self.advance(45)
        self.assertEqual(self.phone.status()['autonomy']['state'], 'arrived')
        self.assertLess(math.dist((self.chassis.pose().x, self.chassis.pose().y), (2, 1)), 0.04)

    def test_unknown_and_corner_cells_are_not_traversable(self):
        grid = GridMap('test', (0, 0), 1, ['.#', '#.'], clearance=0)
        with self.assertRaises(NavigationError):
            grid.plan((0.5, 0.5), (1.5, 1.5))
        grid = GridMap('test', (0, 0), 1, ['.?.'], clearance=0)
        with self.assertRaises(NavigationError):
            grid.plan((0.5, 0.5), (2.5, 0.5))

    def test_candidate_map_blocks_real_motion_until_calibrated(self):
        self.navigator.motion_ready = lambda: self.grid.field_validated
        with self.assertRaisesRegex(NavigationError, 'calibration'):
            self.start()
        self.assertEqual(self.chassis.velocity, (0, 0, 0))

    def test_field_bounds_remain_restricted_after_obstacle_overlay(self):
        full = GridMap('test', (0, 0), 0.05, ['.' * 80] * 80, clearance=0.20)
        field = full.restrict((1, 1, 3, 3))
        self.assertTrue(field.free(field.cell(2, 2)))
        self.assertFalse(field.free(field.cell(3.3, 2)))
        self.assertFalse(field.free(field.cell(1.05, 2)))
        overlay = field.with_obstacles([(2.5, 2.5)])
        self.assertFalse(overlay.free(overlay.cell(3.3, 2)))
        self.assertFalse(overlay.free(overlay.cell(2.5, 2.5)))

    def test_activity_polygon_inflates_actual_hits_without_reinflating_boundary(self):
        grid = GridMap.load_theoretical(clearance=0.25)
        self.assertTrue(grid.free(grid.cell(1.7, 5.85)))
        overlay = grid.with_obstacles([(6.5, 2.1)])
        self.assertFalse(overlay.free(overlay.cell(6.5, 2.3)))
        self.assertTrue(overlay.free(overlay.cell(1.7, 5.85)))
        self.assertFalse(overlay.segment_free((6.0, 2.1), (7.0, 2.1)))

    def test_cruise_speed_tracks_requested_speed(self):
        grid = GridMap('test', (0, 0), 0.05, ['.' * 100] * 100, clearance=0.1)
        chassis = SimulatedChassis(grid, initial=(1, 1, 0), clock=self.clock)
        navigator = Navigator(grid, chassis.pose, chassis.obstacle_clear, clock=self.clock, max_speed_mm_s=100)
        arbiter = MotionArbiter(chassis, lambda: None, clock=self.clock)
        navigator.prepare('navigation', (3, 1))
        for speed in (25, 60, 100):
            navigator.step(arbiter, speed)
            self.assertEqual(chassis.velocity[0], speed)
            self.assertEqual(chassis.velocity[1], 90)
        navigator.step(arbiter, 0)
        self.assertEqual(chassis.velocity, (0, 0, 0))


class NavigationReconnectTest(unittest.TestCase):
    def test_lost_start_and_renew_responses_keep_same_operation(self):
        operation = {}
        calls = []
        def api(_base, route, payload=None):
            calls.append(route)
            if route == 'status':
                return {'bootId': 'boot', 'map': {'mapId': 'map', 'pose': {'x': 1, 'y': 1}},
                        'moving': operation.get('state') == 'running',
                        'controlBusy': operation.get('state') in ('armed', 'running'),
                        'autonomy': dict(operation)}
            if route == 'autonomy/start':
                operation.update(operationId=payload['operationId'], state='armed')
                raise OSError('lost start response')
            self.assertEqual(payload['operationId'], operation['operationId'])
            if route == 'autonomy/renew' and operation['state'] == 'armed':
                operation['state'] = 'running'
                raise OSError('lost renew response')
            operation['state'] = 'arrived'
            return dict(operation)
        with patch('navigation_cli.request', side_effect=api), patch('navigation_cli.time.sleep'):
            self.assertEqual(navigate('http://test', (2, 1), 60, 5), 0)
        self.assertEqual(calls.count('autonomy/start'), 1)
        self.assertNotIn('autonomy/stop', calls)

    def test_reconnect_after_lease_expiry_reports_stopped_without_rearming(self):
        operation = {}
        calls = []
        def api(_base, route, payload=None):
            calls.append(route)
            if route == 'status':
                return {'bootId': 'boot', 'map': {'mapId': 'map', 'pose': {'x': 1, 'y': 1}},
                        'moving': False, 'controlBusy': False, 'autonomy': dict(operation)}
            if route == 'autonomy/start':
                operation.update(operationId=payload['operationId'], state='armed')
                return dict(operation)
            if route == 'autonomy/renew':
                operation.update(state='failed', code='lease_expired')
                raise OSError('connection lost')
            self.fail('Expired operation was unexpectedly retried')
        with patch('navigation_cli.request', side_effect=api), patch('navigation_cli.time.sleep'):
            self.assertEqual(navigate('http://test', (2, 1), 60, 5), 1)
        self.assertEqual(calls.count('autonomy/start'), 1)
        self.assertEqual(calls.count('autonomy/renew'), 1)


class LocalizationTest(unittest.TestCase):
    def test_odometry_bridge_requires_recent_absolute_fix(self):
        matcher = ScanMatcher(GridMap.load(clearance=0))
        matcher.relative_motion = lambda *_: (0.02, 0, 0)
        matcher.match = lambda *_, **__: None
        previous = Pose(6.0, 2.0, 0, 100)
        previous_sweep = ScanSweep((), 99.9, 100)
        sweep = ScanSweep((), 100, 100.2)
        pose, absolute = matcher.track_quality(sweep, previous, previous_sweep, previous)
        self.assertFalse(absolute)
        self.assertAlmostEqual(pose.x, 6.02)
        self.assertEqual(pose.stamp, sweep.stamp)
        self.assertEqual(matcher.track_quality(sweep, previous, previous_sweep,
                                               Pose(6.0, 2.0, 0, 99.5)), (None, False))
        self.assertEqual(matcher.track_quality(sweep, previous, previous_sweep), (None, False))

    def test_sweep_drops_partial_and_publishes_full_rotation(self):
        assembler = SweepAssembler()
        self.assertIsNone(assembler.add(ScanPoint(355, 500, 10), 1.0))
        for i in range(36):
            self.assertIsNone(assembler.add(ScanPoint(i * 10, 500, 10), 1.1 + i / 360))
        sweep = assembler.add(ScanPoint(0, 600, 10), 1.25)
        self.assertEqual(len(sweep.points), 36)
        self.assertEqual(sweep.started_at, 1.1)
        self.assertEqual(sweep.stamp, 1.25)

    def test_global_and_local_pose_from_synthetic_scan_on_room_map(self):
        grid = GridMap.load()
        truth = Pose(5.8, 2.5, 0.3, 100)
        bearings = np.arange(0, 360, 4)
        distances = grid.raycast(truth, -np.radians(bearings))
        sweep = ScanSweep(tuple(ScanPoint(float(a), float(d * 1000), 10) for a, d in zip(bearings, distances)), 99.9, 100)
        matcher = ScanMatcher(grid)
        for prior in (None, Pose(5.85, 2.45, 0.25, 99.8)):
            result = matcher.match(sweep, prior)
            self.assertIsNotNone(result)
            self.assertLess(math.dist((result.x, result.y), (truth.x, truth.y)), 0.12)
            self.assertLess(abs(result.yaw - truth.yaw), 0.15)
            self.assertEqual(result.stamp, sweep.stamp)

    def test_scan_odometry_recovers_subcell_translation_and_heading(self):
        grid = GridMap.load(clearance=0)
        matcher = ScanMatcher(grid)
        bearings = np.arange(0, 360, 2)

        def sweep(pose):
            distances = grid.raycast(pose, -np.radians(bearings))
            return ScanSweep(tuple(ScanPoint(float(a), float(d * 1000), 10)
                                   for a, d in zip(bearings, distances)), pose.stamp - 0.1, pose.stamp)

        initial = Pose(6.0, 2.0, 0.0, 100)
        moved = Pose(6.08, 2.02, 0.06, 100.2)
        delta = matcher.relative_motion(sweep(initial), sweep(moved))
        self.assertIsNotNone(delta)
        self.assertLess(math.dist(delta[:2], (0.08, 0.02)), 0.035)
        self.assertLess(abs(delta[2] - 0.06), 0.035)

    def test_clearance_rejects_close_hits_and_missing_sweep(self):
        class Lidar:
            latest = None

            def scan(self):
                return self.latest

        lidar = Lidar()
        matcher = ScanMatcher(GridMap.load())
        localization = LiveLocalization(lidar, matcher, 0.2, 100, 0.1)
        pose = Pose(5.8, 2.5, 0, time.monotonic())
        self.assertFalse(localization.obstacle_clear(pose, 0, 40))
        clear = tuple(ScanPoint(angle, 1000, 10) for angle in range(0, 360, 5))
        lidar.latest = ScanSweep(clear, pose.stamp - 0.1, pose.stamp)
        self.assertTrue(localization.obstacle_clear(pose, 0, 40))
        lidar.latest = ScanSweep((ScanPoint(0, 40, 10), *clear[1:]), pose.stamp - 0.1, pose.stamp)
        self.assertFalse(localization.obstacle_clear(pose, 0, 40))

    def test_confirmed_self_echo_does_not_hide_other_close_obstacles(self):
        class Lidar:
            latest = None

            def scan(self):
                return self.latest

        lidar = Lidar()
        matcher = ScanMatcher(GridMap.load())
        localization = LiveLocalization(lidar, matcher, 0.20, 100, 0.15,
                                        self_echoes=((203, 225, 95, 135),))
        pose = Pose(5.8, 2.5, 0, time.monotonic())
        clear = tuple(ScanPoint(angle, 1000, 10) for angle in range(0, 360, 5))
        self_echo = ScanPoint(210, 120, 10)
        lidar.latest = ScanSweep((*clear, self_echo), pose.stamp - 0.1, pose.stamp)
        self.assertTrue(localization.obstacle_clear(pose, 0, 100))
        lidar.latest = ScanSweep((*clear, self_echo, ScanPoint(0, 150, 10)), pose.stamp - 0.1, pose.stamp)
        self.assertFalse(localization.obstacle_clear(pose, 0, 100))

    def test_localization_only_accepts_seed_and_blocks_autonomy(self):
        grid = GridMap.load(clearance=0)
        truth = Pose(5.8, 2.5, 0.3, time.monotonic())
        bearings = np.arange(0, 360, 4)
        distances = grid.raycast(truth, -np.radians(bearings))
        points = tuple(ScanPoint(float(a), float(d * 1000), 10) for a, d in zip(bearings, distances))

        class Lidar:
            def scan(self):
                stamp = time.monotonic()
                return ScanSweep(points, stamp - 0.1, stamp)

        with TemporaryDirectory() as directory, ExitStack() as cleanup:
            path = Path(directory) / 'navigation.json'
            path.write_text(json.dumps({'localization': {
                'lidar_x_m': 0, 'lidar_y_m': 0, 'lidar_yaw_deg': 0,
                'initial_pose': {'x': 5.85, 'y': 2.45, 'yaw_deg': 15}
            }}))
            navigator = live_navigator(path, Lidar(), None, cleanup, lambda _: None)
            deadline = time.monotonic() + 2
            while navigator.pose() is None and time.monotonic() < deadline:
                time.sleep(0.02)
            pose = navigator.pose()
            self.assertIsNotNone(pose)
            self.assertLess(math.dist((pose.x, pose.y), (truth.x, truth.y)), 0.12)
            self.assertFalse(navigator.obstacle_clear(pose, 0, 40))
            with self.assertRaisesRegex(NavigationError, 'calibration'):
                navigator.prepare('navigation', (5.4, 2.1))

    def test_full_activity_field_configuration_enables_full_cruise_range(self):
        class Lidar:
            def scan(self):
                return None

        config = Path(__file__).resolve().parents[3] / 'deploy' / 'navigation-field-test.example.json'
        with ExitStack() as cleanup:
            navigator = live_navigator(config, Lidar(), None, cleanup, lambda _: None)
            self.assertTrue(navigator.motion_ready())
            self.assertFalse(navigator.grid.field_validated)
            self.assertEqual(navigator.max_speed, 200)
            for point in ((6.3, 2.4), (1.7, 5.85), (0.65, 1.5), (3.95, 0.7)):
                self.assertTrue(navigator.grid.free(navigator.grid.cell(*point)))
            matcher = navigator.pose_source.__self__.matcher
            self.assertGreater(matcher.grid.height, navigator.grid.height)
            self.assertTrue(np.array_equal(matcher.position_mask[:navigator.grid.height],
                                           navigator.grid.center_mask))
            self.assertFalse(matcher.position_mask[navigator.grid.height:].any())

    def test_extract_obstacles_returns_metric_boxes_inside_roi(self):
        class Lidar:
            def scan(self):
                return None

        grid = GridMap.load_theoretical(clearance=0.225, footprint=(0.175, 0.140))
        matcher = ScanMatcher(grid)
        localization = LiveLocalization(Lidar(), matcher, 0.20, 200, 0.12, navigation_grid=grid)
        active = np.zeros(grid.cells.shape, dtype=bool)
        cx, cy = grid.cell(5.8, 2.2)
        active[cy, cx] = True
        active[cy, cx + 1] = True
        boxes = localization._extract_obstacles(active, Pose(5.5, 2.2, 0.0, time.monotonic()))
        self.assertEqual(len(boxes), 1)
        box = boxes[0]
        self.assertLessEqual(box['minX'], 5.8)
        self.assertGreaterEqual(box['maxX'], 5.85)
        self.assertGreaterEqual(box['maxX'] - box['minX'], 0.12)
        self.assertGreaterEqual(box['maxY'] - box['minY'], 0.12)

    def test_cold_localization_requires_confirmed_global_seed_and_fresh_scan(self):
        grid = GridMap.load(clearance=0)
        bearings = np.arange(0, 360, 4)

        class Lidar:
            latest = None

            def scan(self):
                return self.latest

        def scan_at(x, y, yaw):
            stamp = time.monotonic()
            distances = grid.raycast(Pose(x, y, yaw, stamp), -np.radians(bearings))
            points = tuple(ScanPoint(float(a), float(d * 1000), 10) for a, d in zip(bearings, distances))
            return ScanSweep(points, stamp - 0.1, stamp)

        lidar = Lidar()
        localization = LiveLocalization(lidar, ScanMatcher(grid))
        self.addCleanup(localization.close)
        localization.start()
        for _ in range(7):
            lidar.latest = scan_at(5.8, 2.5, 0.3)
            time.sleep(0.15)
            self.assertIsNone(localization.pose())
        lidar.latest = scan_at(5.8, 2.5, 0.3)
        deadline = time.monotonic() + 0.5
        while localization.pose() is None and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertIsNotNone(localization.pose())

        # A new unseeded reset must discard the previously confirmed pose and
        # acquire another global hypothesis from fresh scans at the new site.
        localization.reset()
        self.assertIsNone(localization.pose())
        self.assertIsNone(localization.obstacle_map())
        deadline = time.monotonic() + 4
        while localization.pose() is None and time.monotonic() < deadline:
            lidar.latest = scan_at(5.4, 2.1, 0.3)
            time.sleep(0.15)
        pose = localization.pose()
        self.assertIsNotNone(pose)
        self.assertLess(math.dist((pose.x, pose.y), (5.4, 2.1)), 0.15)

        # With only a rough map point, search all headings and still confirm
        # the scan-matched position rather than publishing the selected point.
        localization.reset((5.4, 2.2))
        self.assertIsNone(localization.pose())
        for _ in range(3):
            lidar.latest = scan_at(5.8, 2.5, -2.1)
            time.sleep(0.15)
            self.assertIsNone(localization.pose())
        deadline = time.monotonic() + 4
        while localization.pose() is None and time.monotonic() < deadline:
            lidar.latest = scan_at(5.8, 2.5, -2.1)
            time.sleep(0.15)
        pose = localization.pose()
        self.assertIsNotNone(pose)
        self.assertLess(math.dist((pose.x, pose.y), (5.8, 2.5)), 0.15)
        self.assertLess(abs(math.atan2(math.sin(pose.yaw + 2.1), math.cos(pose.yaw + 2.1))), 0.15)

    def test_navigation_inertial_bridge_survives_heavy_obstacle_occlusion_without_teleport(self):
        grid = GridMap.load(clearance=0)
        matcher = ScanMatcher(grid)
        now = time.monotonic()
        last_abs = Pose(5.8, 2.5, 0.0, now - 2.0)
        previous = Pose(6.25, 2.5, 0.0, now - 0.1)
        prev_sweep = ScanSweep((), now - 0.2, now - 0.1)
        sweep = ScanSweep((), now - 0.1, now)
        matcher.relative_motion = lambda *_: (0.05, 0.0, 0.0)
        matcher.match = lambda *_, **__: None
        # Default (non-navigation) drops after 0.65 s / 0.28 m.
        dropped, abs_flag = matcher.track_quality(sweep, previous, prev_sweep, last_abs)
        self.assertIsNone(dropped)
        self.assertFalse(abs_flag)
        # Active navigation keeps bridging via ICP across heavy occlusion.
        bridged, abs_flag = matcher.track_quality(
            sweep, previous, prev_sweep, last_abs,
            nav_active=True, nav_moving=True, inertial_distance=0.45)
        self.assertIsNotNone(bridged)
        self.assertFalse(abs_flag)
        self.assertAlmostEqual(bridged.x, 6.30, places=3)
        self.assertAlmostEqual(bridged.y, 2.50, places=3)

        # LiveLocalization must never invoke global search while nav_active=True.
        bearings = np.arange(0, 360, 4)

        def scan_at(x, y, yaw):
            stamp = time.monotonic()
            distances = grid.raycast(Pose(x, y, yaw, stamp), -np.radians(bearings))
            points = tuple(ScanPoint(float(a), float(d * 1000), 10) for a, d in zip(bearings, distances))
            return ScanSweep(points, stamp - 0.1, stamp)

        class Lidar:
            latest = None

            def scan(self):
                return self.latest

        live_matcher = ScanMatcher(grid)
        global_calls = []
        original_match = live_matcher.match

        def spy_match(s, prior=None, allow_global=True, **kwargs):
            if prior is None or allow_global:
                global_calls.append((prior, allow_global))
            return original_match(s, prior=prior, allow_global=allow_global, **kwargs)

        live_matcher.match = spy_match
        lidar = Lidar()
        localization = LiveLocalization(lidar, live_matcher, initial_pose=(5.8, 2.5, 0.0))
        localization.set_navigation_state(True, True)
        self.addCleanup(localization.close)
        localization.start()
        for _ in range(4):
            lidar.latest = scan_at(5.8, 2.5, 0.0)
            time.sleep(0.08)
        # Feed occluded / bogus scans for >0.5 s while navigation is active.
        for _ in range(6):
            stamp = time.monotonic()
            lidar.latest = ScanSweep(tuple(ScanPoint(float(a), 300.0, 10) for a in range(0, 360, 4)),
                                     stamp - 0.1, stamp)
            time.sleep(0.08)
        self.assertEqual(global_calls, [])

    def test_navigation_inertial_bridge_stops_beyond_drift_bound(self):
        grid = GridMap.load(clearance=0)
        matcher = ScanMatcher(grid)
        now = time.monotonic()
        previous = Pose(5.8, 2.5, 0.0, now - 0.1)
        prev_sweep = ScanSweep((), now - 0.2, now - 0.1)
        sweep = ScanSweep((), now - 0.1, now)
        matcher.relative_motion = lambda *_: (0.10, 0.0, 0.0)
        matcher.match = lambda *_, **__: None
        # Exceeding 2.5 m cumulative inertial drift stops propagation.
        last_abs_recent = Pose(3.4, 2.5, 0.0, now - 3.0)
        pose, abs_flag = matcher.track_quality(
            sweep, previous, prev_sweep, last_abs_recent,
            nav_active=True, nav_moving=True, inertial_distance=2.45)
        self.assertIsNone(pose)
        self.assertFalse(abs_flag)
        # Exceeding 12.0 s since last absolute fix stops propagation.
        last_abs_stale = Pose(5.5, 2.5, 0.0, now - 12.5)
        pose, abs_flag = matcher.track_quality(
            sweep, previous, prev_sweep, last_abs_stale,
            nav_active=True, nav_moving=True, inertial_distance=0.3)
        self.assertIsNone(pose)
        self.assertFalse(abs_flag)

    def test_navigator_rejects_teleported_pose_during_navigation(self):
        grid = GridMap('test', (0, 0), 0.1, ['.' * 40 for _ in range(40)], clearance=0.1)
        current_pose = [Pose(1.0, 1.0, 0.0, 10.0)]
        now = [10.0]
        stopped = []

        class Ctrl:
            def execute(self, action):
                pass

        class Arbiter:
            ctrl = Ctrl()

            def stop(self):
                stopped.append(now[0])

        nav = Navigator(grid, lambda: current_pose[0], lambda *_: True,
                        clock=lambda: now[0], max_speed_mm_s=100)
        nav.prepare('navigation', (3.0, 1.0))
        # Sudden teleport while continuously publishing a pose.
        now[0] = 10.1
        current_pose[0] = Pose(2.5, 2.8, 0.0, 10.1)
        state, moving = nav.step(Arbiter(), 60)
        self.assertEqual((state, moving), ('running', False))
        self.assertEqual(nav.status_message, '定位异常，已暂停')
        self.assertAlmostEqual(nav.last_pose.x, 1.0, places=3)
        self.assertTrue(stopped)
        # Sudden teleport after localization loss is also rejected.
        now[0] = 10.2
        current_pose[0] = None
        state, moving = nav.step(Arbiter(), 60)
        self.assertEqual((state, moving), ('running', False))
        self.assertEqual(nav.status_message, '定位恢复中')
        now[0] = 10.4
        current_pose[0] = Pose(2.5, 2.8, 0.0, 10.4)
        state, moving = nav.step(Arbiter(), 60)
        self.assertEqual((state, moving), ('running', False))
        self.assertEqual(nav.status_message, '定位恢复中')
        self.assertIsNotNone(nav.localization_lost_since)
        self.assertAlmostEqual(nav.last_pose.x, 1.0, places=3)

    def test_aggressive_012m_directional_clearance_allows_moving_away_from_one_sided_obstacle(self):
        class Lidar:
            latest = None

            def scan(self):
                return self.latest

        lidar = Lidar()
        matcher = ScanMatcher(GridMap.load())
        localization = LiveLocalization(lidar, matcher, 0.19, 200, 0.06)
        pose = Pose(5.8, 2.5, 0, time.monotonic())
        clear = tuple(ScanPoint(angle, 1000, 10) for angle in range(0, 360, 5))
        # Obstacle at 0.14 m on robot LEFT (lidar 270 deg -> robot +y = +pi/2).
        lidar.latest = ScanSweep((*clear, ScanPoint(270, 140, 10)), pose.stamp - 0.1, pose.stamp)
        sectors = localization.radar_sectors()
        self.assertEqual(sectors['sector_270_mm'], 140)
        self.assertEqual(sectors['front_nearest_mm'], 1000)
        self.assertEqual(sectors['sector_90_mm'], 1000)
        self.assertFalse(localization.obstacle_clear(pose, math.pi / 2, 50))
        self.assertTrue(localization.obstacle_clear(pose, -math.pi / 2, 50))
        self.assertTrue(localization.obstacle_clear(pose, math.pi, 50))
        self.assertTrue(localization.obstacle_clear(pose, 0.0, 50))
        # Obstacle dead ahead at 0.11 m blocks forward and rotation, but allows backing up.
        lidar.latest = ScanSweep((*clear, ScanPoint(0, 110, 10)), pose.stamp - 0.1, pose.stamp)
        self.assertFalse(localization.obstacle_clear(pose, 0.0, 0))
        self.assertTrue(localization.obstacle_clear(pose, math.pi, 50))
        self.assertFalse(localization.rotation_clear(pose, 40))
        # Obstacle dead ahead at 0.14 m allows in-place rotation (> 0.12 m).
        lidar.latest = ScanSweep((*clear, ScanPoint(0, 140, 10)), pose.stamp - 0.1, pose.stamp)
        self.assertTrue(localization.rotation_clear(pose, 40))
        profile = localization.direction_clearances(pose)
        self.assertAlmostEqual(profile[0], 0.14, places=2)
        self.assertAlmostEqual(profile[-90], 1.0, places=2)
        self.assertAlmostEqual(profile[180], 1.0, places=2)
        # Calibrated self-echoes inside 270 deg +/- 30 deg are filtered out of radar_sectors().
        filtered = LiveLocalization(lidar, matcher, 0.19, 200, 0.06, self_echoes=((265, 275, 80, 180),))
        lidar.latest = ScanSweep((*clear, ScanPoint(270, 140, 10)), pose.stamp - 0.1, pose.stamp)
        self.assertEqual(filtered.radar_sectors()['sector_270_mm'], 1000)

    def test_one_sided_obstacle_prefers_rotation_over_strafe(self):
        grid = GridMap('test', (0, 0), 0.1, ['.' * 40 for _ in range(40)], clearance=0.1)
        now = [10.0]
        pose = Pose(1.5, 2.0, 0.0, 10.0)
        commands = []

        class Ctrl:
            def execute(self, action):
                commands.append(action.generate_speed_setting())

        class Arbiter:
            ctrl = Ctrl()

            def stop(self):
                commands.append((0, 0, 0))

        def obstacle_clear(_p, bearing, _speed):
            return bearing < -0.1 or abs(bearing) > 2.5

        nav = Navigator(
            grid,
            lambda: Pose(pose.x, pose.y, pose.yaw, now[0]),
            obstacle_clear,
            clock=lambda: now[0],
            max_speed_mm_s=200,
            rotation_clear=lambda *_: True,
            clearance_profile=lambda _: {-90: 1.2, -60: 0.9, -30: 0.9, 0: 0.11, 90: 0.16},
        )
        nav.prepare('navigation', (3.0, 2.0))
        now[0] = 10.05
        state, moving = nav.step(Arbiter(), 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertTrue(commands)
        speed, direction, angular = commands[-1]
        self.assertEqual(speed, 0)
        self.assertEqual(direction, 90)
        self.assertGreater(angular, 0)
        self.assertEqual(nav.escape_mode, 'turn')
        # When rotation and reverse are both unavailable, pure side motion
        # remains the last available escape. No diagonal command is selected.
        nav.rotation_clear = lambda *_: False
        nav.obstacle_clear = lambda _p, bearing, _speed: math.isclose(bearing, math.pi / 2)
        self.assertEqual(nav._choose_escape(grid, pose, 0), ('strafe', math.pi / 2))

    def test_front_wall_triggers_backoff_then_turn_retry(self):
        grid = GridMap('test', (0, 0), 0.1, ['.' * 40 for _ in range(40)], clearance=0.1)
        now = [10.0]
        current = [Pose(2.0, 2.0, 0.0, 10.0)]
        commands = []

        class Ctrl:
            def execute(self, action):
                commands.append(action.generate_speed_setting())

        class Arbiter:
            ctrl = Ctrl()

            def stop(self):
                commands.append((0, 0, 0))

        def rear_only(p, bearing, _speed):
            return abs(bearing) > 2.5 or (p.x < 1.8 and math.isclose(bearing, math.radians(60)))

        nav = Navigator(
            grid,
            lambda: Pose(current[0].x, current[0].y, current[0].yaw, now[0]),
            rear_only,
            clock=lambda: now[0],
            max_speed_mm_s=200,
            rotation_clear=lambda *_: True,
        )
        nav.prepare('navigation', (3.0, 2.0))
        # First step sees front & sides blocked, rear clear -> backoff escape.
        now[0] = 10.05
        state, moving = nav.step(Arbiter(), 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertEqual(nav.escape_mode, 'backoff')
        self.assertGreater(commands[-1][0], 0)
        self.assertEqual(commands[-1][1], 270)
        # Move back 0.26 m -> chains directly into in-place turn escape.
        now[0] = 10.6
        current[0] = Pose(1.74, 2.0, 0.0, now[0])
        state, moving = nav.step(Arbiter(), 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertEqual(nav.escape_mode, 'turn')
        self.assertEqual(commands[-1][0], 0)
        self.assertNotEqual(commands[-1][2], 0)
        # Turn follows the newly available 60-degree direction after reversing.
        self.assertAlmostEqual(nav.escape_target_yaw, math.radians(60))
        now[0] = 11.4
        current[0] = Pose(1.74, 2.0, math.radians(60), now[0])
        state, moving = nav.step(Arbiter(), 80)
        self.assertEqual((state, moving), ('running', False))
        self.assertIsNone(nav.escape_mode)
        self.assertTrue(nav.replan_required)

    def test_stuck_watchdog_breaks_deadlock_with_escape(self):
        grid = GridMap('test', (0, 0), 0.1, ['.' * 40 for _ in range(40)], clearance=0.1)
        now = [10.0]
        pose = Pose(1.5, 2.0, 0.0, 10.0)
        commands = []

        class Ctrl:
            def execute(self, action):
                commands.append(action.generate_speed_setting())

        class Arbiter:
            ctrl = Ctrl()

            def stop(self):
                commands.append((0, 0, 0))

        nav = Navigator(
            grid,
            lambda: Pose(pose.x, pose.y, pose.yaw, now[0]),
            lambda *_: True,
            clock=lambda: now[0],
            max_speed_mm_s=200,
            rotation_clear=lambda *_: True,
        )
        nav.prepare('navigation', (3.0, 2.0))
        # speed == 0 must never trigger escape or watchdog.
        now[0] = 15.0
        state, moving = nav.step(Arbiter(), 0)
        self.assertEqual((state, moving), ('running', False))
        self.assertIsNone(nav.escape_mode)
        # Time deliberately paused must not count toward a stuck condition.
        now[0] = 15.1
        state, moving = nav.step(Arbiter(), 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertIsNone(nav.escape_mode)
        now[0] = 18.2
        state, moving = nav.step(Arbiter(), 80)
        self.assertEqual((state, moving), ('running', True))
        self.assertIsNotNone(nav.escape_mode)

    def test_open_space_navigation_never_triggers_false_escape(self):
        grid = GridMap('test', (0, 0), 0.05, ['.' * 80 for _ in range(80)], clearance=0.15)
        clock = Clock()
        chassis = SimulatedChassis(grid, initial=(1.0, 2.0, 0.0), clock=clock)
        nav = Navigator(grid, chassis.pose, lambda *_: True, clock=clock,
                        max_speed_mm_s=200, dynamic_map=chassis.obstacle_map,
                        rotation_clear=lambda *_: True)
        arbiter = MotionArbiter(chassis, lambda: None, clock=clock)
        nav.prepare('navigation', (3.0, 2.0))
        # Slow cruise in open space must not trigger false escape.
        for i in range(80):
            clock.now += 0.05
            if i == 20:
                nav.pose_source = lambda: None
            elif i == 26:
                nav.pose_source = chassis.pose
            state, _ = nav.step(arbiter, 25)
            self.assertIsNone(nav.escape_mode)
            if state == 'arrived':
                break
        # Blocked map segment with clear live forward lidar should replan, not escape.
        nav.prepare('navigation', (3.0, 2.0))
        chassis.set_obstacles([(chassis.pose().x + 0.25, chassis.pose().y)])
        clock.now += 0.05
        nav.step(arbiter, 60)
        self.assertIsNone(nav.escape_mode)


class DetectorTest(unittest.TestCase):
    def test_detector_readiness_reset_and_duplicate_suppression(self):
        class Camera:
            def read(self):
                return np.zeros((16, 16, 3), np.uint8), time.monotonic()

            def check_fresh(self):
                pass

        fail = False

        def infer(_frame):
            if fail:
                raise RuntimeError('model unavailable')
            return [('test_target', 'test message')]

        worker = DetectionWorker(Camera(), infer, lambda _: None)
        self.addCleanup(worker.close)
        worker.start()

        def wait_until(condition):
            deadline = time.monotonic() + 2
            while not condition() and time.monotonic() < deadline:
                time.sleep(0.02)

        wait_until(worker.ready)
        self.assertTrue(worker.ready())
        self.assertEqual(worker.poll(), ('test_target', 'test message'))
        time.sleep(0.15)
        self.assertIsNone(worker.poll())
        worker.reset()
        wait_until(lambda: bool(worker.events))
        self.assertEqual(worker.poll(), ('test_target', 'test message'))
        fail = True
        wait_until(lambda: not worker.ready())
        self.assertFalse(worker.ready())

    def test_detector_snapshot_contains_latest_boxes(self):
        class Camera:
            def read(self):
                return np.zeros((16, 16, 3), np.uint8), time.monotonic()

            def check_fresh(self):
                pass

        def infer(_frame):
            infer.last_detections = [{'label': 'person', 'confidence': 0.9,
                                      'box': [0.1, 0.2, 0.3, 0.4]}]
            return [('person', 'found')]

        worker = DetectionWorker(Camera(), infer, lambda _: None)
        self.addCleanup(worker.close)
        worker.start()
        deadline = time.monotonic() + 2
        while not worker.ready() and time.monotonic() < deadline:
            time.sleep(0.02)
        snapshot = worker.snapshot()
        self.assertTrue(snapshot['available'])
        self.assertTrue(snapshot['ready'])
        self.assertIsNotNone(snapshot['age_ms'])
        self.assertEqual(snapshot['boxes'], [{'label': 'person', 'confidence': 0.9,
                                              'box': [0.1, 0.2, 0.3, 0.4]}])
        self.assertEqual(snapshot['messages'], {'person': 'found'})


if __name__ == '__main__':
    unittest.main()
