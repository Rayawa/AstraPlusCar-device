"""Metric occupancy map, A* planner and pose-based navigation for phone mode."""
from dataclasses import dataclass
from heapq import heappop, heappush
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np


MAP_ID = '704sdi-final-v1'
DEFAULT_MAP = Path(__file__).resolve().parent / 'maps' / (MAP_ID + '.json')
ACTIVITY_MAP = DEFAULT_MAP.with_name('room_activity.json')


class NavigationError(Exception):
    def __init__(self, status, code, message):
        self.status, self.code, self.message = status, code, message
        super().__init__(message)

    def __reduce__(self):
        return type(self), (self.status, self.code, self.message)


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float
    stamp: float

    def status(self, now):
        age = now - self.stamp
        if not all(math.isfinite(v) for v in (self.x, self.y, self.yaw, age)) or not 0 <= age <= 1.5:
            return None
        return {'x': self.x, 'y': self.y, 'yaw': self.yaw, 'age_ms': round(age * 1000)}


class GridMap:
    """Rows run south to north; unknown and occupied cells are both non-traversable."""
    def __init__(self, map_id, origin, resolution, rows, clearance=0.22, center_mask=None, footprint=None):
        self.map_id = map_id
        self.origin = tuple(float(v) for v in origin)
        self.resolution = float(resolution)
        self.clearance = clearance
        if isinstance(rows, np.ndarray):
            if rows.ndim != 2 or not rows.size or not np.isin(rows, ('.', '#', '?')).all():
                raise ValueError('Invalid occupancy rows')
            self.cells = rows.copy()
        else:
            if not rows or not rows[0] or any(len(row) != len(rows[0]) or set(row) - {'.', '#', '?'} for row in rows):
                raise ValueError('Invalid occupancy rows')
            self.cells = np.array([list(row) for row in rows])
        if len(self.origin) != 2 or not all(math.isfinite(v) for v in self.origin):
            raise ValueError('Invalid map origin')
        if not math.isfinite(self.resolution) or self.resolution <= 0 or not math.isfinite(clearance) or clearance < 0:
            raise ValueError('Invalid map resolution or clearance')
        self.height, self.width = self.cells.shape
        self.center_mask = None if center_mask is None else np.asarray(center_mask, dtype=bool).copy()
        self.footprint = footprint
        if footprint is not None:
            if self.center_mask is None or len(footprint) != 2 or not all(math.isfinite(v) and v > 0 for v in footprint):
                raise ValueError('Rectangular footprint requires a surveyed centre mask and positive half extents')
            iy, ix = np.nonzero(self.cells == '#')
            self.obstacle_points = (np.column_stack((ix, iy)) + 0.5) * self.resolution + self.origin
        if self.center_mask is not None and self.center_mask.shape != self.cells.shape:
            raise ValueError('Centre-position mask differs from map size')
        free = (self.cells == '.') if self.center_mask is None else self.center_mask & (self.cells != '#')
        # The authored activity polygon already describes legal centre positions.
        # Inflate actual occupied hits, not its boundary a second time.
        obstacle_free = free if self.center_mask is None else self.cells != '#'
        distance = cv2.distanceTransform(np.pad(obstacle_free.astype(np.uint8), 1),
                                         cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
        # Account for cell quantization on legacy unmasked grids; the surveyed
        # activity polygon already defines exact centre positions so skip double-inflation.
        margin = self.resolution * math.sqrt(2) if (clearance and self.center_mask is None) else 0.0
        self.traversable = (free != 0) & (distance * self.resolution >= clearance + margin)
        self.boundary_distance = cv2.distanceTransform(np.pad(self.traversable.astype(np.uint8), 1),
                                                       cv2.DIST_L2, cv2.DIST_MASK_5)[1:-1, 1:-1] * self.resolution
        # Strongly prefer staying well away from walls/obstacles while planning,
        # without making narrow >=0.20 m passages impassable.
        self.path_cost = 1.0 + 2.5 * np.maximum(0, 1 - self.boundary_distance / 0.55) ** 2

    @classmethod
    def load(cls, path=DEFAULT_MAP, clearance=0.22):
        with open(path, encoding='utf-8') as stream:
            value = json.load(stream)
        grid = cls(value['mapId'], value['origin'], value['resolution'], value['rows'], clearance)
        grid.field_validated = value.get('fieldValidated') is True
        return grid

    @classmethod
    def load_theoretical(cls, clearance=0, footprint=None):
        """Annotated vehicle-centre positions with independent live obstacle inflation."""
        with open(DEFAULT_MAP, encoding='utf-8') as stream:
            reference = json.load(stream)
        with open(ACTIVITY_MAP, encoding='utf-8') as stream:
            activity = json.load(stream)
        if activity['mapId'] != reference['mapId']:
            raise ValueError('Theoretical activity map uses a different coordinate frame')
        origin, resolution = reference['origin'], reference['resolution']
        width, height = len(reference['rows'][0]), len(reference['rows'])
        xs = origin[0] + (np.arange(width) + 0.5) * resolution
        ys = origin[1] + (np.arange(height) + 0.5) * resolution
        x_grid, y_grid = np.meshgrid(xs, ys)

        def inside(ring):
            result = np.zeros((height, width), dtype=bool)
            boundary = np.zeros_like(result)
            for a, b in zip(ring, ring[1:] + ring[:1]):
                cross = (x_grid - a['x']) * (b['y'] - a['y']) - (y_grid - a['y']) * (b['x'] - a['x'])
                boundary |= ((np.abs(cross) < 1e-8) &
                             (x_grid >= min(a['x'], b['x']) - 1e-8) & (x_grid <= max(a['x'], b['x']) + 1e-8) &
                             (y_grid >= min(a['y'], b['y']) - 1e-8) & (y_grid <= max(a['y'], b['y']) + 1e-8))
                if a['y'] != b['y']:
                    crosses = (a['y'] > y_grid) != (b['y'] > y_grid)
                    intersection = a['x'] + (y_grid - a['y']) * (b['x'] - a['x']) / (b['y'] - a['y'])
                    result ^= crosses & (x_grid < intersection)
            return result | boundary

        free = inside(activity['outer'])
        for hole in activity['holes']:
            free &= ~inside(hole)
        rows = np.where(free, '.', '?')
        grid = cls(reference['mapId'], origin, resolution, [''.join(row) for row in rows],
                   clearance=clearance, center_mask=free, footprint=footprint)
        grid.field_validated = False
        return grid

    def cell(self, x, y):
        if not (self.origin[0] <= x < self.origin[0] + self.width * self.resolution and
                self.origin[1] <= y < self.origin[1] + self.height * self.resolution):
            return (-1, -1)
        return (math.floor((x - self.origin[0]) / self.resolution),
                math.floor((y - self.origin[1]) / self.resolution))

    def center(self, cell):
        return tuple(origin + (index + 0.5) * self.resolution for origin, index in zip(self.origin, cell))

    def restrict(self, bounds):
        """Keep a supervised field-test rectangle and inflate its boundary."""
        min_x, min_y, max_x, max_y = bounds
        if not all(math.isfinite(value) for value in bounds) or min_x >= max_x or min_y >= max_y:
            raise ValueError('Invalid field-test bounds')
        xs = self.origin[0] + (np.arange(self.width) + 0.5) * self.resolution
        ys = self.origin[1] + (np.arange(self.height) + 0.5) * self.resolution
        inside = ((xs >= min_x) & (xs <= max_x))[None, :] & ((ys >= min_y) & (ys <= max_y))[:, None]
        cells = np.where(inside, self.cells, '?')
        grid = GridMap(self.map_id, self.origin, self.resolution, [''.join(row) for row in cells], self.clearance)
        grid.field_validated = False
        return grid

    def in_bounds(self, cell):
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height

    def free(self, cell):
        return self.in_bounds(cell) and bool(self.traversable[cell[1], cell[0]])

    def plan(self, start, goal, yaw=None):
        try:
            return self._plan_circular(start, goal)
        except NavigationError:
            if self.footprint is None:
                raise
        return self._plan_footprint(start, goal, yaw)

    def _escape_source(self, source, max_depth=6):
        """Find nearest free cell within a few cells when grazing an inflation margin."""
        if self.center_mask is None or not self.allowed_center(source):
            return None
        from collections import deque
        queue = deque([(source, 0)])
        visited = {source}
        while queue:
            cell, depth = queue.popleft()
            if self.free(cell):
                if self._segment_free(self.center(source), self.center(cell),
                                      lambda c: self.in_bounds(c) and self.cells[c[1], c[0]] != '#'):
                    return cell
                continue
            if depth >= max_depth:
                continue
            cx, cy = cell
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nxt = (cx + dx, cy + dy)
                if nxt not in visited and self.in_bounds(nxt) and self.cells[nxt[1], nxt[0]] != '#':
                    visited.add(nxt)
                    queue.append((nxt, depth + 1))
        return None

    def _plan_circular(self, start, goal):
        source, target = self.cell(*start), self.cell(*goal)
        prefix = []
        if not self.free(source):
            escaped = self._escape_source(source)
            if escaped is None:
                raise NavigationError(409, 'goal_unreachable', 'Current position lacks navigable clearance')
            prefix = [self.center(escaped)]
            source = escaped
            start = prefix[0]
        if not self.free(target):
            raise NavigationError(409, 'goal_unreachable', 'Destination lacks navigable clearance')
        if self.preferred_segment(start, goal):
            return prefix + [tuple(goal)]
        pending = [(math.dist(source, target), 0, source)]
        previous = {source: None}
        cost = {source: 0}
        while pending:
            _, current_cost, current = heappop(pending)
            if current_cost != cost[current]:
                continue
            if current == target:
                path = []
                while current != source:
                    path.append(self.center(current))
                    current = previous[current]
                path.reverse()
                # Finish at the requested metric point inside the goal cell.
                return prefix + path + [tuple(goal)]
            x, y = current
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                adjacent = (x + dx, y + dy)
                if not self.free(adjacent) or (dx and dy and (not self.free((x + dx, y)) or not self.free((x, y + dy)))):
                    continue
                candidate = current_cost + math.hypot(dx, dy) * float(self.path_cost[adjacent[1], adjacent[0]])
                if candidate < cost.get(adjacent, math.inf):
                    previous[adjacent] = current
                    cost[adjacent] = candidate
                    heappush(pending, (candidate + math.dist(adjacent, target), candidate, adjacent))
        raise NavigationError(409, 'goal_unreachable', 'No traversable route to destination')

    def allowed_center(self, cell):
        return (self.in_bounds(cell) and bool(self.center_mask[cell[1], cell[0]]) and
                self.cells[cell[1], cell[0]] != '#')

    def footprint_clear(self, position, yaw):
        if self.footprint is None:
            return self.free(self.cell(*position))
        return self.allowed_center(self.cell(*position)) and self._swept_clear(position, 0, yaw)

    def _swept_clear(self, start, length, yaw):
        # Distances are to occupied-cell centres. Expand both half extents by
        # a cell's half diagonal, covering any hit within that occupied cell.
        half_length, half_width = (v + self.resolution / math.sqrt(2) for v in self.footprint)
        delta = self.obstacle_points - start
        cosine, sine = math.cos(yaw), math.sin(yaw)
        forward = delta[:, 0] * cosine + delta[:, 1] * sine
        lateral = -delta[:, 0] * sine + delta[:, 1] * cosine
        return not np.any((forward >= -half_length) & (forward <= length + half_length) &
                          (np.abs(lateral) <= half_width))

    def motion_segment_free(self, start, goal):
        if self.footprint is None:
            return self.segment_free(start, goal)
        if not self._segment_free(start, goal, self.allowed_center):
            return False
        dx, dy = goal[0] - start[0], goal[1] - start[1]
        if dx == dy == 0:
            return self.free(self.cell(*start))
        return self._swept_clear(start, math.hypot(dx, dy), math.atan2(dy, dx))

    def _plan_footprint(self, start, goal, yaw):
        """Search heading-aware grid states for a narrow passage.

        Translation uses the measured rectangle, turns still require the
        original circular clearance. The vehicle always advances nose-first.
        """
        source, target = self.cell(*start), self.cell(*goal)
        if not self.allowed_center(source) or not self.allowed_center(target):
            raise NavigationError(409, 'goal_unreachable', 'Start or destination is outside the activity polygon')
        direction_to_goal = math.atan2(goal[1] - start[1], goal[0] - start[0])
        aligned_to_goal = yaw is not None and abs((direction_to_goal - yaw + math.pi) % (2 * math.pi) - math.pi) <= math.radians(12)
        if (self.free(source) or aligned_to_goal) and self.motion_segment_free(start, goal):
            return [tuple(goal)]
        directions = ((1, 0), (2, 1), (1, 1), (1, 2), (0, 1), (-1, 2), (-1, 1), (-2, 1),
                      (-1, 0), (-2, -1), (-1, -1), (-1, -2), (0, -1), (1, -2), (1, -1), (2, -1))
        angles = [math.atan2(dy, dx) for dx, dy in directions]
        crossing_cells = []
        for dx, dy in directions:
            sx, sy = int(np.sign(dx)), int(np.sign(dy))
            if abs(dx) == 2:
                crossing_cells.append(((sx, 0), (sx, sy)))
            elif abs(dy) == 2:
                crossing_cells.append(((0, sy), (sx, sy)))
            elif dx and dy:
                crossing_cells.append(((sx, 0), (0, sy)))
            else:
                crossing_cells.append(())
        half_length, half_width = (v + self.resolution / math.sqrt(2) for v in self.footprint)
        span = math.ceil(math.hypot(half_length, half_width) / self.resolution)
        offsets = np.arange(-span, span + 1) * self.resolution
        xx, yy = np.meshgrid(offsets, offsets)
        open_cells = (self.cells != '#').astype(np.uint8)
        masks = []
        for angle in angles:
            cosine, sine = math.cos(angle), math.sin(angle)
            kernel = ((np.abs(xx * cosine + yy * sine) <= half_length) &
                      (np.abs(-xx * sine + yy * cosine) <= half_width)).astype(np.uint8)
            masks.append(self.center_mask & cv2.erode(open_cells, kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0))

        def fits(cell, direction):
            return self.in_bounds(cell) and bool(masks[direction][cell[1], cell[0]])

        if not any(fits(target, direction) for direction in range(len(directions))):
            raise NavigationError(409, 'goal_unreachable', 'Destination lacks rectangular footprint clearance')
        _, components = cv2.connectedComponents(np.logical_or.reduce(masks).astype(np.uint8), connectivity=8)
        if not components[source[1], source[0]] or components[source[1], source[0]] != components[target[1], target[0]]:
            raise NavigationError(409, 'goal_unreachable', 'No connected rectangular footprint corridor')

        pending, previous, costs = [], {}, {}
        for direction, angle in enumerate(angles):
            aligned = yaw is not None and abs((angle - yaw + math.pi) % (2 * math.pi) - math.pi) <= math.radians(12)
            if fits(source, direction) and (self.free(source) or aligned):
                state = (*source, direction)
                previous[state] = None
                costs[state] = 0.0
                heappush(pending, (math.dist(source, target), 0.0, state))
        while pending:
            _, cost, state = heappop(pending)
            if cost != costs[state]:
                continue
            x, y, heading = state
            if (x, y) == target:
                route = []
                while previous[state] is not None:
                    route.append(state)
                    state = previous[state]
                route.reverse()
                path = [self.center(step[:2]) for index, step in enumerate(route)
                        if index == len(route) - 1 or step[2] != route[index + 1][2]]
                if not path:
                    if yaw is not None and self.footprint_clear(start, yaw):
                        return [tuple(goal)]
                    path = [self.center(target)]
                # Every long segment must fit the precise swept rectangle,
                # including the actual (off-centre) initial pose.
                if all(self.motion_segment_free(a, b) for a, b in zip([start] + path, path)):
                    return path
                continue
            for direction, (dx, dy) in enumerate(directions):
                if direction != heading and not self.free((x, y)):
                    continue
                adjacent = (x + dx, y + dy)
                if not fits((x, y), direction) or not fits(adjacent, direction):
                    continue
                if any(not fits((x + ox, y + oy), direction) for ox, oy in crossing_cells[direction]):
                    continue
                neighbour = (*adjacent, direction)
                score = cost + math.hypot(dx, dy) + (0.8 if direction != heading else 0.0)
                if score < costs.get(neighbour, math.inf):
                    costs[neighbour] = score
                    previous[neighbour] = state
                    heappush(pending, (score + math.dist(adjacent, target), score, neighbour))
        raise NavigationError(409, 'goal_unreachable', 'No footprint-safe route to destination')

    def smooth_path(self, start, path):
        """Remove grid zigzags once per plan, retaining collision-free segments."""
        result = []
        index = 0
        cells = [self.cell(*point) for point in path]
        clearances = [float(self.boundary_distance[y, x]) for x, y in cells]
        while index < len(path):
            end = len(path) - 1
            while end > index:
                # Preserve generous corridor clearance when smoothing without
                # introducing zigzags in narrower passages.
                required = min(0.22, min(clearances[index:end + 1]))
                if self.preferred_segment(start, path[end], required):
                    break
                end -= 1
            result.append(path[end])
            start = path[end]
            index = end + 1
        return result

    def preferred_segment(self, start, goal, minimum_clearance=0.22):
        if not self.segment_free(start, goal):
            return False
        distance = math.dist(start, goal)
        if distance <= 0.15:
            return True
        # Preserve A*'s clearance preference rather than shortcutting along
        # the polygon edge at the expense of a robust control corridor.
        fractions = np.linspace(0, 1, max(3, math.ceil(distance / self.resolution)))
        fractions = fractions[np.minimum(fractions, 1 - fractions) * distance > 0.10]
        points = np.asarray(start) + fractions[:, None] * (np.asarray(goal) - start)
        cells = np.floor((points - self.origin) / self.resolution).astype(int)
        return bool(np.all(self.boundary_distance[cells[:, 1], cells[:, 0]] >= minimum_clearance))

    def segment_free(self, start, goal):
        return self._segment_free(start, goal, self.free)

    def _segment_free(self, start, goal, free):
        x, y = self.cell(*start)
        target = self.cell(*goal)
        if not free((x, y)) or not free(target):
            return False
        dx, dy = goal[0] - start[0], goal[1] - start[1]
        # Traverse every cell crossed by the segment, including both adjacent
        # cells at a corner. Sparse distance samples can miss a corner collision.
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        tx = ((self.origin[0] + (x + (sx > 0)) * self.resolution - start[0]) / dx
              if dx else math.inf)
        ty = ((self.origin[1] + (y + (sy > 0)) * self.resolution - start[1]) / dy
              if dy else math.inf)
        step_x = self.resolution / abs(dx) if dx else math.inf
        step_y = self.resolution / abs(dy) if dy else math.inf
        while (x, y) != target:
            # Once an axis reaches the goal cell, its next grid crossing lies
            # beyond the endpoint and must not be visited.
            if x == target[0]:
                tx = math.inf
            if y == target[1]:
                ty = math.inf
            if math.isclose(tx, ty, rel_tol=0, abs_tol=1e-10):
                if not free((x + sx, y)) or not free((x, y + sy)):
                    return False
                x, y = x + sx, y + sy
                tx, ty = tx + step_x, ty + step_y
            elif tx < ty:
                x, tx = x + sx, tx + step_x
            else:
                y, ty = y + sy, ty + step_y
            if not free((x, y)):
                return False
        return True

    def with_obstacles(self, world_points):
        """Overlay current range hits and inflate them with the same vehicle footprint."""
        points = np.asarray(world_points, dtype=float).reshape(-1, 2)
        points = points[np.isfinite(points).all(axis=1)]
        return self.with_obstacle_cells(np.floor((points - self.origin) / self.resolution).astype(int))

    def with_obstacle_cells(self, indices):
        indices = np.asarray(indices, dtype=int).reshape(-1, 2)
        valid = ((indices[:, 0] >= 0) & (indices[:, 0] < self.width) &
                 (indices[:, 1] >= 0) & (indices[:, 1] < self.height))
        x, y = indices[valid].T
        changed = self.cells[y, x] != '#' if self.center_mask is not None else self.cells[y, x] == '.'
        if not np.any(changed):
            return self
        cells = self.cells.copy()
        cells[y[changed], x[changed]] = '#'
        return GridMap(self.map_id, self.origin, self.resolution,
                       cells, self.clearance, self.center_mask, self.footprint)

    def raycast(self, pose, bearings, max_range=8.0):
        """Synthetic range observations from the uninflated occupancy grid."""
        result = []
        for bearing in bearings:
            angle = pose.yaw + bearing
            dx, dy = math.cos(angle), math.sin(angle)
            distance = self.resolution / 2
            while distance < max_range:
                cell = self.cell(pose.x + distance * dx, pose.y + distance * dy)
                if not self.in_bounds(cell) or self.cells[cell[1], cell[0]] != '.':
                    break
                distance += self.resolution / 2
            result.append(min(distance, max_range))
        return np.array(result)


@dataclass(frozen=True)
class Velocity:
    """Body-relative translation, using the existing chassis action contract."""
    speed: float
    direction: float
    angular_rate: float = 0.0

    def generate_speed_setting(self):
        return self.speed, self.direction, self.angular_rate


class Navigator:
    """Explicit pose and clearance providers; no pose or safety data means no movement."""
    def __init__(self, grid, pose_source, obstacle_clear, clock=time.monotonic, max_speed_mm_s=100,
                 patrol_points=(), detector=None, motion_ready=lambda: True, dynamic_map=None,
                 arrival_tolerance_m=None, report=lambda _: None, rotation_clear=None, planner_executor=None,
                 obstacle_source=lambda: [], on_motion_state=lambda active, moving: None,
                 clearance_profile=None, power_source=lambda: {'state': 'unconfigured'},
                 localization_quality=lambda: 'unavailable', reset_localization=None,
                 motion_clear=None, speed_scale=None, physical_speed_ratio=1.0,
                 braking_distance=0.0, localization_epoch=None):
        self.grid, self.pose_source, self.obstacle_clear = grid, pose_source, obstacle_clear
        self.clock, self.max_speed = clock, max_speed_mm_s
        self.patrol_points = tuple(patrol_points)
        self.detector = detector
        self.motion_ready = motion_ready
        self.dynamic_map = dynamic_map
        self.obstacle_source = obstacle_source
        self.on_motion_state = on_motion_state
        self.clearance_profile = clearance_profile
        self.power_source = power_source
        self.localization_quality = localization_quality
        self.reset_localization = reset_localization
        self.local_path = []
        self.motion_clear = None
        self.arrival_tolerance = arrival_tolerance_m if arrival_tolerance_m is not None else grid.resolution * 0.45
        self.report = report
        self.rotation_clear = rotation_clear if rotation_clear is not None else lambda pose, speed: obstacle_clear(pose, 0, speed)
        self.planner_executor = planner_executor
        self.pending_plan = None
        self.proactive_plan = None
        self.replan_required = False
        self.path = []
        self.goals = []
        self.kind = None
        self.destination = None
        self.last_motion = None
        self.turning = False
        self.blocked_since = None
        self.next_replan = 0.0
        self.segment_start = None
        self.arrival_stamp = None
        self.arrival_samples = 0
        self.arrival_started = None
        self.last_pose = None
        self.localization_lost_since = None
        self.status_message = ''
        self.backing_up_from = None
        self.escape_mode = None
        self.escape_bearing = 0.0
        self.escape_turn_dir = 1
        self.escape_origin = None
        self.escape_origin_yaw = None
        self.escape_started = 0.0
        self.escape_attempts = 0
        self.escape_target_dist = 0.25
        self.escape_target_yaw = math.radians(38)
        self.last_progress_pose = None
        self.last_progress_yaw = None
        self.last_progress_time = 0.0

    def phase(self):
        if self.localization_lost_since is not None:
            return 'localizing'
        if self.escape_mode is not None:
            return 'escaping'
        if self.pending_plan is not None or self.replan_required:
            return 'replanning'
        if self.status_message.startswith('速度为 0'):
            return 'paused'
        return 'tracking'

    def power_status(self):
        return self.power_source()

    def power_scale(self):
        state = self.power_status().get('state')
        if state == 'critical':
            raise NavigationError(503, 'battery_critical', '电量严重不足，已安全停止导航')
        return 0.4 if state == 'low' else 1.0

    def obstacles(self):
        if self.pose() is None:
            return []
        try:
            return list(self.obstacle_source())
        except Exception:
            return []

    def pose(self):
        pose = self.pose_source()
        if pose is None or pose.status(self.clock()) is None:
            return None
        return pose

    def model_ready(self):
        return self.detector is not None and self.detector.ready()

    def current_grid(self):
        if self.dynamic_map is None:
            return self.grid
        grid = self.dynamic_map()
        if grid is None:
            raise NavigationError(503, 'scan_unavailable', 'No current obstacle map')
        return grid

    def prepare(self, kind, goal):
        pose = self.pose()
        if pose is None:
            raise NavigationError(503, 'localization_unavailable', 'No fresh localization')
        if not self.motion_ready():
            raise NavigationError(503, 'navigation_unavailable', 'Navigation map and chassis calibration are required')
        self.kind = kind
        self.goals = [goal] if kind == 'navigation' else list(self.patrol_points)
        if not self.goals:
            raise NavigationError(503, 'patrol_route_unavailable', 'Patrol route has not been configured')
        if kind == 'patrol' and not self.model_ready():
            raise NavigationError(503, 'model_unavailable', 'Patrol detector is unavailable')
        # Validate the entire configured route before accepting the task.
        grid = self.current_grid()
        start = (pose.x, pose.y)
        paths = []
        for destination in self.goals:
            paths.append(grid.plan(start, destination, pose.yaw if not paths else None))
            start = destination
        self.segment_start = (pose.x, pose.y)
        self.path = grid.smooth_path(self.segment_start, paths[0])
        self.destination = self.goals.pop(0)
        self.report(f'Navigation planned: start={pose.x:.3f},{pose.y:.3f} goal={self.destination} path={self.path}')
        self.last_motion = None
        self.turning = False
        if self.pending_plan is not None:
            self.pending_plan.cancel()
            self.pending_plan = None
        if self.proactive_plan is not None:
            self.proactive_plan.cancel()
            self.proactive_plan = None
        self.replan_required = False
        self.blocked_since = None
        self.next_replan = 0.0
        self.arrival_stamp = None
        self.arrival_samples = 0
        self.arrival_started = None
        self.last_pose = pose
        self.localization_lost_since = None
        self.status_message = '正在前往目的地' if kind == 'navigation' else ''
        self.backing_up_from = None
        self.escape_mode = None
        self.escape_attempts = 0
        self.escape_origin = None
        self.escape_origin_yaw = None
        self.last_progress_pose = (pose.x, pose.y)
        self.last_progress_yaw = pose.yaw
        self.last_progress_time = self.clock()
        if kind == 'patrol':
            self.detector.reset()
        self.on_motion_state(kind == 'navigation', False)

    def set_idle(self):
        self.escape_mode = None
        self.on_motion_state(False, False)

    def stop(self, arbiter):
        self.last_motion = None
        self.backing_up_from = None
        self.escape_mode = None
        arbiter.stop()

    def _direction_safe(self, grid, pose, bearing, dist=0.14, speed_pct=25):
        if pose is None or not self.obstacle_clear(pose, bearing, speed_pct):
            return False
        angle = pose.yaw + bearing
        target = (pose.x + dist * math.cos(angle), pose.y + dist * math.sin(angle))
        cell = grid.cell(*target)
        if not grid.in_bounds(cell) or grid.cells[cell[1], cell[0]] == '#':
            return False
        if self.grid.center_mask is not None:
            return bool(self.grid.center_mask[cell[1], cell[0]])
        return grid.free(cell)

    def _open_side_sign(self, pose, goal_bearing):
        profile = self.clearance_profile(pose) if self.clearance_profile is not None else {}
        if profile:
            left_score = min(profile.get(45, profile.get(55, 2.0)), profile.get(90, 2.0))
            right_score = min(profile.get(-45, profile.get(-55, 2.0)), profile.get(-90, 2.0))
            if abs(left_score - right_score) >= 0.08:
                return 1 if left_score > right_score else -1
        return 1 if goal_bearing >= 0 else -1

    def _choose_escape(self, grid, pose, goal_bearing):
        profile = self.clearance_profile(pose) if self.clearance_profile is not None else {}
        preferred = self._open_side_sign(pose, goal_bearing)
        side = -preferred if self.escape_attempts % 3 == 2 else preferred
        strafe_candidates = [
            math.radians(side * 90),
            math.radians(-side * 90),
            math.radians(side * 135),
            math.radians(-side * 135),
        ]
        safe_strafes = []
        for bearing in strafe_candidates:
            if self._direction_safe(grid, pose, bearing, dist=0.14):
                deg = round(math.degrees(bearing))
                score = profile.get(deg, 1.0) + (0.15 if bearing * side > 0 else 0.0)
                safe_strafes.append((score, bearing))
        best_strafe = max(safe_strafes, key=lambda item: item[0])[1] if safe_strafes else None
        can_back = self._direction_safe(grid, pose, math.pi, dist=0.14)
        can_turn = self.rotation_clear(pose, 40)
        order = (
            ('strafe', 'backoff', 'turn'),
            ('backoff', 'strafe', 'turn'),
            ('turn', 'strafe', 'backoff'),
        )[self.escape_attempts % 3]
        for mode in order:
            if mode == 'strafe' and best_strafe is not None:
                return 'strafe', best_strafe, side
            if mode == 'backoff' and can_back:
                return 'backoff', math.pi, preferred
            if mode == 'turn' and can_turn:
                return 'turn', 0.0, side
        return None

    def _run_escape(self, arbiter, grid, pose, speed):
        if speed == 0 or pose is None:
            if self.last_motion is not None:
                self.stop(arbiter)
            if speed == 0:
                self.status_message = '速度为 0 · 已暂停移动'
            return 'running', False
        now = self.clock()
        position = (pose.x, pose.y)
        cruise = self.max_speed * speed / 100
        if self.escape_mode == 'strafe':
            if (math.dist(position, self.escape_origin) >= self.escape_target_dist or
                    now - self.escape_started >= 1.6 or
                    not self._direction_safe(grid, pose, self.escape_bearing, dist=0.13, speed_pct=20)):
                self.stop(arbiter)
                self.escape_attempts += 1
                self.replan_required = True
                self.next_replan = 0.0
                return 'running', False
            direction = round((90.0 - math.degrees(self.escape_bearing)) % 360.0, 1)
            vel = round(min(max(65.0, cruise * 0.55), 110.0), 1)
            action = Velocity(vel, direction, 0)
            self.status_message = '遇障平移脱困中'
            if action != self.last_motion:
                self.report(f'Navigation escape strafe: speed={action.speed:.1f} direction={action.direction:.1f}')
                arbiter.ctrl.execute(action)
            self.last_motion = action
            return 'running', True
        if self.escape_mode == 'backoff':
            moved = math.dist(position, self.escape_origin)
            if (moved >= self.escape_target_dist or
                    now - self.escape_started >= 1.6 or
                    not self._direction_safe(grid, pose, math.pi, dist=0.13, speed_pct=20)):
                if moved >= 0.08 and self.rotation_clear(pose, 40):
                    self.escape_mode = 'turn'
                    self.escape_origin_yaw = pose.yaw
                    self.escape_started = now
                    self.escape_target_yaw = math.radians(40)
                else:
                    self.stop(arbiter)
                    self.escape_attempts += 1
                    self.replan_required = True
                    self.next_replan = 0.0
                    return 'running', False
            else:
                vel = round(min(max(60.0, cruise * 0.50), 100.0), 1)
                action = Velocity(vel, 270, 0)
                self.status_message = '遇障后退脱困中'
                if action != self.last_motion:
                    self.report(f'Navigation escape backoff: speed={action.speed:.1f}')
                    arbiter.ctrl.execute(action)
                self.last_motion = action
                return 'running', True
        if self.escape_mode == 'turn':
            turned = abs((pose.yaw - self.escape_origin_yaw + math.pi) % (2 * math.pi) - math.pi)
            if (turned >= self.escape_target_yaw or
                    now - self.escape_started >= 2.0 or
                    not self.rotation_clear(pose, 40)):
                self.stop(arbiter)
                self.escape_attempts += 1
                self.replan_required = True
                self.next_replan = 0.0
                return 'running', False
            action = Velocity(0, 90, -self.escape_turn_dir * 0.24)
            self.status_message = '遇障转向重试中'
            if action != self.last_motion:
                self.report(f'Navigation escape turn: angular_rate={action.angular_rate:.3f}')
                arbiter.ctrl.execute(action)
            self.last_motion = action
            return 'running', True
        return 'running', False

    def wait_for_route(self, arbiter, grid, position, reason, speed=100):
        """Hold or execute directional Mecanum escape and retry with fresh obstacle data."""
        now = self.clock()
        self.status_message = '前方遇障，等待通行' if 'obstacle' in reason.lower() or 'blocked' in reason.lower() or 'clearance' in reason.lower() else '正在绕行障碍物'
        if self.blocked_since is None:
            self.blocked_since = now
            self.report(f'Navigation waiting: {reason}')
        # Persistent navigation keeps retrying instead of aborting after 6 s.
        if self.kind != 'navigation' and now - self.blocked_since >= 6.0:
            raise NavigationError(409, 'obstacle_or_sensor_unavailable', 'Unable to find a safe route after waiting')
        if speed == 0:
            if self.last_motion is not None:
                self.stop(arbiter)
            self.status_message = '速度为 0 · 已暂停移动'
            return 'running', False
        if self.kind == 'navigation' and self.escape_mode is not None:
            return self._run_escape(arbiter, grid, self.last_pose, speed)
        replan_failed = False
        if self.pending_plan is not None:
            if self.last_motion is not None:
                self.stop(arbiter)
            if not self.pending_plan.done():
                return 'running', False
            future, self.pending_plan = self.pending_plan, None
            try:
                path = future.result()
            except NavigationError:
                replan_failed = True
            else:
                if self.kind != 'navigation' and not grid.motion_segment_free(position, path[0]):
                    return 'running', False
                self.path = path
                self.segment_start = position
                self.turning = False
                self.replan_required = False
                self.backing_up_from = None
                self.escape_mode = None
                self.last_progress_pose = position
                self.last_progress_yaw = self.last_pose.yaw if self.last_pose is not None else None
                self.last_progress_time = now
                self.status_message = '正在绕行障碍物'
                self.report(f'Navigation replanned: position={position} goal={self.destination} path={path}')
                return 'running', False
        yaw = self.last_pose.yaw if self.last_pose is not None else None
        live_front_clear = (reason == 'Planned path blocked' and self.last_pose is not None and
                            self.obstacle_clear(self.last_pose, 0, 25))
        immediate_block = (not live_front_clear) and any(token in reason for token in (
            'Forward clearance', 'Turning clearance', 'Obstacle clearance',
            'No free forward segment', 'Turn requires', 'Planned path blocked', 'Stuck watchdog'))
        if self.kind == 'navigation' and self.last_pose is not None and not replan_failed and not immediate_block:
            if now >= self.next_replan and yaw is not None:
                self.next_replan = now + 0.25
                if self.planner_executor is not None:
                    self.pending_plan = self.planner_executor.submit(self.plan_route, grid, position, self.destination, yaw)
                    return 'running', False
                try:
                    path = self.plan_route(grid, position, self.destination, yaw)
                except NavigationError:
                    replan_failed = True
                else:
                    if path != self.path or self.replan_required:
                        self.path = path
                        self.segment_start = position
                        self.turning = False
                        self.backing_up_from = None
                        self.escape_mode = None
                        self.last_progress_pose = position
                        self.last_progress_yaw = self.last_pose.yaw if self.last_pose is not None else None
                        self.last_progress_time = now
                        self.status_message = '正在绕行障碍物'
                        self.report(f'Navigation replanned: position={position} goal={self.destination} path={path}')
                    self.replan_required = False
                    return 'running', False
        if self.kind == 'navigation' and self.last_pose is not None and (immediate_block or replan_failed):
            target = self.path[0] if self.path else self.destination
            goal_bearing = 0.0
            if target is not None:
                goal_bearing = (math.atan2(target[1] - position[1], target[0] - position[0]) - self.last_pose.yaw + math.pi) % (2 * math.pi) - math.pi
            choice = self._choose_escape(grid, self.last_pose, goal_bearing)
            if choice is not None:
                mode, bearing, turn_dir = choice
                self.escape_mode = mode
                self.escape_bearing = bearing
                self.escape_turn_dir = turn_dir
                self.escape_origin = position
                self.escape_origin_yaw = self.last_pose.yaw
                self.escape_started = now
                self.escape_target_dist = 0.25
                self.escape_target_yaw = math.radians(52 if self.escape_attempts % 3 == 2 else 38)
                self.report(f'Navigation escape start: mode={mode} bearing_deg={math.degrees(bearing):.0f} reason={reason}')
                return self._run_escape(arbiter, grid, self.last_pose, speed)
        if self.last_motion is not None:
            self.stop(arbiter)
        if now >= self.next_replan and yaw is not None and (grid.footprint_clear(position, yaw) or self.kind == 'navigation'):
            self.next_replan = now + 0.25
            if self.planner_executor is not None:
                self.pending_plan = self.planner_executor.submit(self.plan_route, grid, position, self.destination, yaw)
                return 'running', False
            try:
                path = self.plan_route(grid, position, self.destination, yaw)
            except NavigationError:
                return 'running', False
            if path != self.path or self.replan_required:
                self.path = path
                self.segment_start = position
                self.turning = False
                self.backing_up_from = None
                self.status_message = '正在绕行障碍物'
                self.report(f'Navigation replanned: position={position} goal={self.destination} path={path}')
            self.replan_required = False
        return 'running', False

    def _nearest_free_position(self, position, max_distance=0.25):
        cell = self.grid.cell(*position)
        if not self.grid.in_bounds(cell):
            return None
        iy, ix = np.nonzero(self.grid.traversable)
        if len(ix) == 0:
            return None
        centers = (np.column_stack((ix, iy)) + 0.5) * self.grid.resolution + self.grid.origin
        dists = np.linalg.norm(centers - position, axis=1)
        idx = int(dists.argmin())
        if dists[idx] > max_distance:
            return None
        return float(centers[idx, 0]), float(centers[idx, 1])

    def _check_proactive_replan(self, grid, position, yaw):
        if self.kind != 'navigation' or self.planner_executor is None:
            return
        if self.proactive_plan is not None:
            if not self.proactive_plan.done():
                return
            future, self.proactive_plan = self.proactive_plan, None
            try:
                path = future.result()
            except NavigationError:
                return
            if path and grid.motion_segment_free(position, path[0]):
                self.path = path
                self.segment_start = position
                self.turning = False
                self.status_message = '正在绕行障碍物'
                self.report(f'Navigation proactive detour: path={path}')
            return
        now = self.clock()
        if now < self.next_replan or len(self.path) < 1:
            return
        travelled = 0.0
        prev = position
        for waypoint in self.path:
            seg_len = math.dist(prev, waypoint)
            blocked = False
            if travelled + seg_len > 0.28:
                if travelled >= 0.28:
                    blocked = not grid.motion_segment_free(prev, waypoint)
                else:
                    ratio = (0.28 - travelled) / seg_len
                    mid = (prev[0] + ratio * (waypoint[0] - prev[0]),
                           prev[1] + ratio * (waypoint[1] - prev[1]))
                    blocked = not grid.motion_segment_free(mid, waypoint)
            if blocked:
                self.next_replan = now + 0.35
                self.status_message = '正在绕行障碍物'
                self.proactive_plan = self.planner_executor.submit(
                    self.plan_route, grid, position, self.destination, yaw)
                return
            travelled += seg_len
            prev = waypoint
            if travelled >= 2.5:
                break

    @staticmethod
    def plan_route(grid, start, destination, yaw=None):
        return grid.smooth_path(start, grid.plan(start, destination, yaw))

    def step(self, arbiter, speed):
        pose = self.pose()
        speed = speed * self.power_scale()
        if not self.motion_ready():
            raise NavigationError(503, 'navigation_unavailable', 'Navigation calibration unavailable')
        if self.kind == 'patrol' and not self.model_ready():
            raise NavigationError(503, 'model_unavailable', 'Patrol detector lost')
        grid = None
        if pose is not None:
            try:
                grid = self.current_grid()
            except NavigationError as exc:
                if exc.code != 'scan_unavailable':
                    raise
        if pose is None or grid is None:
            if self.localization_lost_since is None:
                self.stop(arbiter)
                self.localization_lost_since = self.clock()
                self.arrival_stamp = self.arrival_started = None
                self.arrival_samples = 0
                self.report('Navigation paused: localization or scan unavailable')
            self.status_message = '定位恢复中'
            if self.kind != 'navigation' and self.clock() - self.localization_lost_since >= 5.0:
                raise NavigationError(503, 'localization_unavailable', 'Localization recovery timed out')
            return 'running', False
        position = (pose.x, pose.y)
        if self.localization_lost_since is not None:
            previous = self.last_pose
            yaw_change = (pose.yaw - previous.yaw + math.pi) % (2 * math.pi) - math.pi
            translation = math.dist(position, (previous.x, previous.y))
            if self.kind != 'navigation':
                if (self.clock() - self.localization_lost_since >= 5.0 or
                        translation > 0.25 or abs(yaw_change) > math.radians(35)):
                    raise NavigationError(503, 'localization_unavailable', 'Recovered pose differs from last reliable position')
            elif translation > 0.65 or abs(yaw_change) > math.radians(65):
                self.status_message = '定位恢复中'
                return 'running', False
            elif not self.grid.free(self.grid.cell(*position)):
                if self._nearest_free_position(position) is None:
                    self.status_message = '定位恢复中'
                    return 'running', False
            self.localization_lost_since = None
            self.turning = False
            self.last_pose = pose
            self.last_progress_pose = position
            self.last_progress_yaw = pose.yaw
            self.last_progress_time = self.clock()
            self.report(f'Navigation localization recovered: position={position}')
            # A stationary pose refresh during a costly plan must not trigger
            # an endless chain of new plans. Reuse a still-safe segment after
            # a small recovery and keep an in-flight plan until it completes.
            if (self.pending_plan is not None or translation > 0.08 or abs(yaw_change) > math.radians(10) or
                    not grid.motion_segment_free(position, self.path[0])):
                self.replan_required = True
                return self.wait_for_route(arbiter, grid, position, 'Replanning after localization recovery', speed=speed)
        elif self.kind == 'navigation' and self.last_pose is not None:
            previous = self.last_pose
            yaw_change = (pose.yaw - previous.yaw + math.pi) % (2 * math.pi) - math.pi
            translation = math.dist(position, (previous.x, previous.y))
            if translation > 0.65 or abs(yaw_change) > math.radians(65):
                self.stop(arbiter)
                self.status_message = '定位异常，已暂停'
                self.report(f'Navigation rejected pose jump: translation={translation:.3f}m yaw_deg={math.degrees(yaw_change):.1f}')
                return 'running', False
        self.last_pose = pose
        if self.pending_plan is not None or self.replan_required:
            return self.wait_for_route(arbiter, grid, position, 'Replanning', speed=speed)
        if not self.grid.free(self.grid.cell(*position)):
            recovery = self._nearest_free_position(position) if self.kind == 'navigation' else None
            if recovery is None:
                raise NavigationError(409, 'unsafe_position', 'Current position is outside the permitted region')
            # Allow brief gentle recovery back into the permitted area.
            self.path = [recovery] + [p for p in self.path if p != recovery]
            self.segment_start = position
            self.status_message = '正在返回安全区域'
        elif self.kind != 'navigation' and not grid.footprint_clear(position, pose.yaw):
            return self.wait_for_route(arbiter, grid, position, 'Obstacle clearance at current position', speed=speed)
        remaining = math.dist(position, self.destination)
        if remaining <= self.arrival_tolerance or (self.arrival_samples and remaining <= self.arrival_tolerance + 0.03):
            if self.last_motion is not None:
                self.stop(arbiter)
            if self.arrival_started is None:
                self.arrival_started = self.clock()
            if pose.stamp != self.arrival_stamp:
                self.arrival_samples += 1
                self.arrival_stamp = pose.stamp
            if self.arrival_samples < 3 or self.clock() - self.arrival_started < 0.25:
                return 'running', False
            if not self.goals:
                self.stop(arbiter)
                self.status_message = '已到达目的地'
                self.report(f'Navigation arrived: position={position} goal={self.destination}')
                return 'arrived', False
            self.destination = self.goals.pop(0)
            self.path = self.plan_route(grid, position, self.destination, pose.yaw)
            self.segment_start = position
            remaining = math.dist(position, self.destination)
        self.arrival_samples = 0
        self.arrival_stamp = None
        self.arrival_started = None
        if speed == 0:
            if self.last_motion is not None:
                self.stop(arbiter)
            self.blocked_since = None
            self.last_progress_pose = position
            self.last_progress_yaw = pose.yaw
            self.last_progress_time = self.clock()
            self.status_message = '速度为 0 · 已暂停移动'
            return 'running', False
        if self.kind == 'navigation' and self.escape_mode is not None:
            return self._run_escape(arbiter, grid, pose, speed)
        if self.kind == 'navigation':
            yaw_delta = (abs((pose.yaw - self.last_progress_yaw + math.pi) % (2 * math.pi) - math.pi)
                         if self.last_progress_yaw is not None else 0.0)
            if self.last_progress_pose is None:
                self.last_progress_pose = position
                self.last_progress_yaw = pose.yaw
                self.last_progress_time = self.clock()
            elif (math.dist(position, self.last_progress_pose) >= 0.08 or
                  (self.turning and yaw_delta >= math.radians(10))):
                self.last_progress_pose = position
                self.last_progress_yaw = pose.yaw
                self.last_progress_time = self.clock()
                self.escape_attempts = 0
            elif (self.pending_plan is None and self.last_motion is not None and
                  self.clock() - self.last_progress_time >= 3.0 and
                  remaining > self.arrival_tolerance + 0.05):
                self.last_progress_time = self.clock()
                return self.wait_for_route(arbiter, grid, position, 'Stuck watchdog', speed=speed)
        self._check_proactive_replan(grid, position, pose.yaw)
        while len(self.path) > 1:
            waypoint = self.path[0]
            next_wp = self.path[1]
            in_vec = (waypoint[0] - self.segment_start[0], waypoint[1] - self.segment_start[1])
            out_vec = (next_wp[0] - waypoint[0], next_wp[1] - waypoint[1])
            in_heading = math.atan2(in_vec[1], in_vec[0]) if math.hypot(*in_vec) > 1e-4 else pose.yaw
            out_heading = math.atan2(out_vec[1], out_vec[0]) if math.hypot(*out_vec) > 1e-4 else in_heading
            turn_angle = abs((out_heading - in_heading + math.pi) % (2 * math.pi) - math.pi)
            advance_dist = 0.20 if turn_angle <= math.radians(28) else 0.14
            crossed = ((position[0] - waypoint[0]) * in_vec[0] + (position[1] - waypoint[1]) * in_vec[1]) >= 0
            if not (math.dist(position, waypoint) <= advance_dist or crossed):
                break
            if grid.footprint is not None and not grid.free(grid.cell(*position)):
                next_heading = math.atan2(next_wp[1] - pose.y, next_wp[0] - pose.x)
                next_error = (next_heading - pose.yaw + math.pi) % (2 * math.pi) - math.pi
                if abs(next_error) > math.radians(12):
                    if crossed:
                        return self.wait_for_route(arbiter, grid, position, 'Turn requires a wider position', speed=speed)
                    break
            if not grid.motion_segment_free(position, next_wp):
                if crossed or math.dist(position, waypoint) <= 0.04:
                    return self.wait_for_route(arbiter, grid, position, 'Waypoint reached outside next segment', speed=speed)
                break
            self.path.pop(0)
            self.segment_start = position
            self.turning = False
        if self.kind == 'navigation':
            seg_dist = math.dist(position, self.path[0])
            near_end = self.path[0]
            if seg_dist > 0.28:
                ratio = 0.28 / seg_dist
                near_end = (position[0] + ratio * (self.path[0][0] - position[0]),
                            position[1] + ratio * (self.path[0][1] - position[1]))
            if not grid.motion_segment_free(position, near_end):
                return self.wait_for_route(arbiter, grid, position, 'Planned path blocked', speed=speed)
        elif not grid.motion_segment_free(position, self.path[0]):
            return self.wait_for_route(arbiter, grid, position, 'Planned path blocked', speed=speed)
        goal = self.path[0]
        if self.kind != 'navigation' and not grid.motion_segment_free(position, goal):
            return self.wait_for_route(arbiter, grid, position, 'Planned segment blocked', speed=speed)
        dx, dy = goal[0] - pose.x, goal[1] - pose.y
        segment_dx, segment_dy = goal[0] - self.segment_start[0], goal[1] - self.segment_start[1]
        segment_length = math.hypot(segment_dx, segment_dy)
        target_heading = math.atan2(dy, dx)
        cell = grid.cell(*position)
        tight = grid.boundary_distance[cell[1], cell[0]] < 0.08
        if not tight and segment_length > 0.05 and (len(self.path) > 1 or remaining > 0.25):
            ux, uy = segment_dx / segment_length, segment_dy / segment_length
            cross_track = ux * (pose.y - self.segment_start[1]) - uy * (pose.x - self.segment_start[0])
            error = math.copysign(max(0, abs(cross_track) - 0.04), cross_track)
            correction = max(-math.radians(24), min(math.radians(24), math.atan2(error, 0.35)))
            target_heading = math.atan2(uy, ux) - correction
        lookahead = min(0.08 if tight else 0.15, math.hypot(dx, dy))
        # Choose a feasible short forward segment near a corner. All candidate
        # headings retain the forward-first control policy and progress toward
        # the current planned waypoint.
        for deviation in (0, 5, -5, 10, -10, 15, -15, 25, -25):
            heading = target_heading + math.radians(deviation)
            projected = (pose.x + lookahead * math.cos(heading), pose.y + lookahead * math.sin(heading))
            if grid.motion_segment_free(position, projected):
                target_heading = heading
                break
        else:
            if self.kind != 'navigation' or not self.obstacle_clear(pose, 0, 35):
                return self.wait_for_route(arbiter, grid, position, 'No free forward segment near waypoint', speed=speed)
        bearing = (target_heading - pose.yaw + math.pi) % (2 * math.pi) - math.pi
        heading_limit = math.radians((8 if self.turning else 20) if tight else (12 if self.turning else 28))
        forward = (pose.x + lookahead * math.cos(pose.yaw), pose.y + lookahead * math.sin(pose.yaw))
        forward_clear = grid.motion_segment_free(position, forward)
        if abs(bearing) > heading_limit or (not forward_clear and abs(bearing) > math.radians(1)):
            if ((self.kind != 'navigation' and grid.footprint is not None and not grid.free(cell)) or
                    not self.rotation_clear(pose, speed)):
                return self.wait_for_route(arbiter, grid, position, 'Turning clearance unavailable', speed=speed)
            self.turning = True
            max_turn = max(0.18, 0.30 * speed / 100)
            angular = min(max_turn, max(0.10, abs(bearing) * 0.65))
            # Existing chassis interprets negative angular rate as CCW.
            action = Velocity(0, 90, -math.copysign(angular, bearing))
        else:
            self.turning = False
            # Follow the car's forward axis boldly; live lidar clearance stops
            # immediately if an obstacle enters the actual collision corridor.
            if self.kind != 'navigation' and not forward_clear:
                return self.wait_for_route(arbiter, grid, position, 'Forward segment blocked', speed=speed)
            cruise = self.max_speed * speed / 100
            distance_to_turn = math.hypot(dx, dy)
            if len(self.path) == 1:
                slow_distance = remaining
            else:
                wp_in = (goal[0] - position[0], goal[1] - position[1])
                wp_out = (self.path[1][0] - goal[0], self.path[1][1] - goal[1])
                h_in = math.atan2(wp_in[1], wp_in[0])
                h_out = math.atan2(wp_out[1], wp_out[0])
                next_turn = abs((h_out - h_in + math.pi) % (2 * math.pi) - math.pi)
                slow_distance = distance_to_turn if next_turn > math.radians(28) else math.inf
            velocity = min(cruise, max(min(cruise, 60), cruise * slow_distance / 0.50))
            if tight:
                velocity = min(velocity, cruise * 0.80)
            velocity *= max(0.55, math.cos(bearing))
            for factor in (1.0, 0.65, 0.40, 0.22):
                candidate_speed = velocity * factor
                if self.obstacle_clear(pose, 0, candidate_speed / self.max_speed * 100):
                    velocity = candidate_speed
                    break
            else:
                if self.kind == 'navigation':
                    preferred = self._open_side_sign(pose, bearing)
                    for oblique_deg in (preferred * 35, -preferred * 35, preferred * 55, -preferred * 55):
                        oblique = math.radians(oblique_deg)
                        if self._direction_safe(grid, pose, oblique, dist=0.14, speed_pct=25):
                            direction = round((90.0 - oblique_deg) % 360.0, 1)
                            slide_vel = round(min(max(65.0, cruise * 0.55), 110.0), 1)
                            action = Velocity(slide_vel, direction, 0)
                            self.blocked_since = None
                            self.backing_up_from = None
                            self.status_message = '单侧避障平移绕行中'
                            if action != self.last_motion:
                                self.report(f'Navigation oblique slide: speed={action.speed:.1f} direction={action.direction:.1f}')
                                arbiter.ctrl.execute(action)
                            self.last_motion = action
                            return 'running', True
                return self.wait_for_route(arbiter, grid, position, 'Forward clearance unavailable', speed=speed)
            angular = 0 if abs(bearing) <= math.radians(5) else max(-0.14, min(0.14, -bearing * 0.40))
            angular = round(angular / 0.015) * 0.015
            velocity = round(velocity, 1)
            action = Velocity(velocity, 90, angular)
        self.blocked_since = None
        self.backing_up_from = None
        if self.proactive_plan is None:
            self.status_message = '正在前往目的地'
        if action != self.last_motion:
            if (self.last_motion is None or abs(action.speed - self.last_motion.speed) >= 5 or
                    (action.speed == 0) != (self.last_motion.speed == 0)):
                self.report(f'Navigation command: speed={action.speed:.1f} direction={action.direction:.0f} angular_rate={action.angular_rate:.3f}')
            arbiter.ctrl.execute(action)
        self.last_motion = action
        return 'running', True
