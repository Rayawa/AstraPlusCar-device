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
DEFAULT_PATROL_POINTS = (
    # 东叶（开阔区与门口）
    (4.35, 2.85),
    (5.55, 1.85),
    (7.55, 1.40),
    (7.85, 2.25),
    (5.80, 2.65),
    # 北叶（电视前厅）
    (3.95, 3.08),
    (3.78, 4.10),
    (4.40, 5.20),
    (3.72, 5.25),
    (3.58, 4.10),
    # 西叶（窗边工位通道，闭合环无往返）
    (3.45, 3.08),
    (1.60, 3.00),
    (1.60, 2.52),
    (3.00, 2.68),
    (3.75, 2.92),
)
LOCAL_PLANNING_RANGE_M = 5.0
NEAR_BLOCKAGE_RANGE_M = 1.5
RADAR_DANGER_MM = 200
RADAR_WARNING_MM = 500
NAVIGATION_CAUTION_MM = 1500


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


class ActivityBoundary:
    """Keep sub-cell motion inside the authored vehicle-centre polygon."""

    def __init__(self, activity):
        rings = [activity['outer']] + activity['holes']
        self.contours = []
        self.edges = []
        for ring in rings:
            vertices = [(p['x'], p['y']) for p in ring]
            self.contours.append(np.asarray(vertices, dtype=np.float32))
            for (x, y), (u, v) in zip(vertices, vertices[1:] + vertices[:1]):
                self.edges.append((x, y, u - x, v - y))

    def margin(self, point):
        position = float(point[0]), float(point[1])
        distance = cv2.pointPolygonTest(self.contours[0], position, True)
        for hole in self.contours[1:]:
            distance = min(distance, -cv2.pointPolygonTest(hole, position, True))
        return distance

    def contains_segment(self, start, end):
        first, last = self.margin(start), self.margin(end)
        if first < 0 or last < 0:
            return False
        # A segment covered by the two endpoint clearance discs cannot leave.
        if first + last >= math.dist(start, end):
            return True
        # At a re-entrant corner even two points in one permitted raster cell
        # can straddle forbidden space. Check each interval between crossings.
        x, y = start
        dx, dy = end[0] - x, end[1] - y
        crossings = [0., 1.]
        for u, v, ex, ey in self.edges:
            cross = dx * ey - dy * ex
            if abs(cross) < 1e-12:
                continue
            t = ((u - x) * ey - (v - y) * ex) / cross
            s = ((u - x) * dy - (v - y) * dx) / cross
            if 0 < t < 1 and -1e-9 <= s <= 1 + 1e-9:
                crossings.append(t)
        crossings.sort()
        for a, b in zip(crossings, crossings[1:]):
            mid = (a + b) / 2
            if self.margin((x + mid * dx, y + mid * dy)) < 0:
                return False
        return True


class GridMap:
    """Rows run south to north; unknown and occupied cells are both non-traversable."""
    def __init__(self, map_id, origin, resolution, rows, clearance=0.22, center_mask=None, footprint=None,
                 activity=None):
        self.map_id = map_id
        self.activity = activity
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
                   clearance=clearance, center_mask=free, footprint=footprint, activity=ActivityBoundary(activity))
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

    def plan(self, start, goal, yaw=None, preferred_heading=None):
        try:
            return self._plan_circular(start, goal, preferred_heading=preferred_heading)
        except NavigationError:
            if self.footprint is None:
                raise
        return self._plan_footprint(start, goal, yaw)

    def require_connected(self, start, goal, yaw):
        """Validate a request on the static map without running A* on the writer."""
        source, target = self.cell(*start), self.cell(*goal)
        if self.footprint is not None and len(self.obstacle_points):
            # A static rectangular corridor can depend on heading. Keep its
            # exact reachability check. Field-test hits belong to the live grid.
            self.plan(start, goal, yaw)
            return
        if not self.free(source) or not self.free(target):
            raise NavigationError(409, 'goal_unreachable', 'Start or destination lacks navigable clearance')
        # A diagonal in A* requires both orthogonal neighbours to be free, so
        # four-connectivity is sufficient and cannot join corner-only regions.
        mask = self.traversable.astype(np.uint8)
        cv2.floodFill(mask, None, source, 2, flags=4)
        if mask[target[1], target[0]] != 2:
            raise NavigationError(409, 'goal_unreachable', 'No traversable route to destination')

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
                if self._segment_free(self.center(source), self.center(cell), self.allowed_center):
                    return cell
                continue
            if depth >= max_depth:
                continue
            cx, cy = cell
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nxt = (cx + dx, cy + dy)
                if nxt not in visited and self.allowed_center(nxt):
                    visited.add(nxt)
                    queue.append((nxt, depth + 1))
        return None

    def _plan_circular(self, start, goal, partial=False, preferred_heading=None):
        source, target = self.cell(*start), self.cell(*goal)
        prefix = []
        if not self.free(source):
            escaped = self._escape_source(source)
            if escaped is None:
                raise NavigationError(409, 'goal_unreachable', 'Current position lacks navigable clearance')
            prefix = [self.center(escaped)]
            source = escaped
            start = prefix[0]
        if not self.free(target) and not partial:
            raise NavigationError(409, 'goal_unreachable', 'Destination lacks navigable clearance')
        if self.preferred_segment(start, goal):
            return prefix + [tuple(goal)]
        pending = [(math.dist(source, target), 0, source)]
        previous = {source: None}
        cost = {source: 0}
        heading_cost = None
        if preferred_heading is not None:
            # A newly observed obstacle can extend a wall farther than the
            # first scan revealed. Prefer extending the selected detour on
            # its current side over immediately turning back across it.
            yy, xx = np.indices(self.cells.shape)
            dx = (xx - source[0]) * self.resolution
            dy = (yy - source[1]) * self.resolution
            along = dx * math.cos(preferred_heading) + dy * math.sin(preferred_heading)
            heading_cost = 2.5 * np.clip(-along / 0.5, 0, 1) * np.clip(2.0 - np.hypot(dx, dy), 0, 1)
        best = source
        best_distance = math.dist(start, goal)
        while pending:
            _, current_cost, current = heappop(pending)
            if current_cost != cost[current]:
                continue
            if partial:
                distance = math.dist(self.center(current), goal)
                if distance < best_distance:
                    best, best_distance = current, distance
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
                weight = float(self.path_cost[adjacent[1], adjacent[0]])
                if heading_cost is not None:
                    weight += float(heading_cost[adjacent[1], adjacent[0]])
                candidate = current_cost + math.hypot(dx, dy) * weight
                if candidate < cost.get(adjacent, math.inf):
                    previous[adjacent] = current
                    cost[adjacent] = candidate
                    heappush(pending, (candidate + math.dist(adjacent, target), candidate, adjacent))
        if partial and best != source and math.dist(start, goal) - best_distance >= 0.08:
            path = []
            while best != source:
                path.append(self.center(best))
                best = previous[best]
            return prefix + list(reversed(path))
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

    def _plan_footprint(self, start, goal, yaw, partial=False):
        """Search heading-aware grid states for a narrow passage.

        Translation uses the measured rectangle, turns still require the
        original circular clearance. The vehicle always advances nose-first.
        """
        source, target = self.cell(*start), self.cell(*goal)
        if not self.allowed_center(source) or (not partial and not self.allowed_center(target)):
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

        # A cell can fit one heading but have no legal approach in that
        # direction. Precompute the exact supercover for each forward step,
        # both for fast rejection and to keep the search inner loop small.
        steps = []
        for mask, delta, crossed in zip(masks, directions, crossing_cells):
            kernel = np.zeros((5, 5), np.uint8)
            for dx, dy in ((0, 0), delta, *crossed):
                kernel[dy + 2, dx + 2] = 1
            steps.append(cv2.erode(mask.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0))
        if not partial and source != target:
            for (dx, dy), step in zip(directions, steps):
                predecessor = target[0] - dx, target[1] - dy
                if self.in_bounds(predecessor) and step[predecessor[1], predecessor[0]]:
                    break
            else:
                raise NavigationError(409, 'goal_unreachable', 'No footprint-safe approach to destination')
        _, components = cv2.connectedComponents(np.logical_or.reduce(masks).astype(np.uint8), connectivity=4)
        if not components[source[1], source[0]] or (not partial and components[source[1], source[0]] != components[target[1], target[0]]):
            raise NavigationError(409, 'goal_unreachable', 'No connected rectangular footprint corridor')

        pending, previous, costs = [], {}, {}
        for direction, angle in enumerate(angles):
            aligned = yaw is not None and abs((angle - yaw + math.pi) % (2 * math.pi) - math.pi) <= math.radians(12)
            if fits(source, direction) and (self.free(source) or aligned):
                state = (*source, direction)
                previous[state] = None
                costs[state] = 0.0
                heappush(pending, (math.dist(source, target), 0.0, state))
        def route_to(state):
            route = []
            while previous[state] is not None:
                route.append(state)
                state = previous[state]
            route.reverse()
            return [self.center(step[:2]) for index, step in enumerate(route)
                    if index == len(route) - 1 or step[2] != route[index + 1][2]]

        best, best_distance = None, math.dist(start, goal)
        while pending:
            _, cost, state = heappop(pending)
            if cost != costs[state]:
                continue
            x, y, heading = state
            if partial:
                distance = math.dist(self.center((x, y)), goal)
                if distance < best_distance:
                    best, best_distance = state, distance
            if (x, y) == target:
                path = route_to(state)
                if not path:
                    if yaw is not None and self.footprint_clear(start, yaw):
                        return [tuple(goal)]
                    path = [self.center(target)]
                # Every long segment must fit the precise swept rectangle,
                # including the actual (off-centre) initial pose.
                if all(self.motion_segment_free(a, b) for a, b in zip([start] + path, path)):
                    return path
                continue
            can_turn = self.free((x, y))
            for direction, (dx, dy) in enumerate(directions):
                if (direction != heading and not can_turn) or not steps[direction][y, x]:
                    continue
                adjacent = (x + dx, y + dy)
                if partial and math.dist(adjacent, source) * self.resolution > NEAR_BLOCKAGE_RANGE_M:
                    continue
                neighbour = (*adjacent, direction)
                score = cost + math.hypot(dx, dy) + (0.8 if direction != heading else 0.0)
                if score < costs.get(neighbour, math.inf):
                    costs[neighbour] = score
                    previous[neighbour] = state
                    heappush(pending, (score + math.dist(adjacent, target), score, neighbour))
        if partial and best is not None and math.dist(start, goal) - best_distance >= 0.08:
            path = route_to(best)
            if path and all(self.motion_segment_free(a, b) for a, b in zip([start] + path, path)):
                return path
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
        if self.activity is not None and not self.activity.contains_segment(start, goal):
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
                       cells, self.clearance, self.center_mask, self.footprint, self.activity)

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
    PLANNING_RANGE_M = LOCAL_PLANNING_RANGE_M
    BLOCKED_ATTEMPTS = 5
    BLOCKED_DURATION_S = 30.0
    LINGER_WARNING_S = 15.0
    LINGER_TIMEOUT_S = 30.0
    LINGER_RADIUS_M = 0.65
    LINGER_PROGRESS_M = 0.20

    def __init__(self, grid, pose_source, obstacle_clear, clock=time.monotonic, max_speed_mm_s=100,
                 patrol_points=(), detector=None, motion_ready=lambda: True, dynamic_map=None,
                 arrival_tolerance_m=None, report=lambda _: None, rotation_clear=None, planner_executor=None,
                 obstacle_source=lambda: [], on_motion_state=lambda active, moving: None,
                 clearance_profile=None, power_source=lambda: {'state': 'unconfigured'},
                 localization_quality=lambda: 'unavailable', reset_localization=None,
                 motion_clear=None, speed_scale=None, physical_speed_ratio=1.0,
                 braking_distance=0.0, localization_epoch=None, observed_obstacles=None, radar_sectors=None):
        self.grid, self.pose_source, self.obstacle_clear = grid, pose_source, obstacle_clear
        self.clock, self.max_speed = clock, max_speed_mm_s
        self.patrol_points = tuple(patrol_points)
        self.detector = detector
        self.motion_ready = motion_ready
        self.dynamic_map = dynamic_map
        self.obstacle_source = obstacle_source
        self.observed_obstacles = observed_obstacles
        self.radar_sectors = radar_sectors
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
        self.patrol_index = 0
        self.patrol_joining = False
        self.patrol_skipped = 0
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
        self.escape_target_yaw = 0.0
        self.last_progress_pose = None
        self.last_progress_yaw = None
        self.last_progress_time = 0.0
        self.blocked_regions = []
        self.next_obstacle_inspection = 0.0
        self.linger_anchor_pos = None
        self.linger_best_dist = math.inf
        self.linger_since = None
        self.linger_last_clock = None
        self.repeated_blocked_replans = 0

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

    def _reset_leg_tracking(self, pose):
        now = self.clock()
        position = (pose.x, pose.y)
        self.segment_start = position
        self.last_motion = None
        self.turning = False
        self.blocked_since = None
        self.blocked_regions.clear()
        self.next_obstacle_inspection = 0.0
        self.linger_anchor_pos = position
        self.linger_best_dist = math.dist(position, self.destination)
        self.linger_since = now
        self.linger_last_clock = now
        self.repeated_blocked_replans = 0
        self.next_replan = 0.0
        self.arrival_stamp = None
        self.arrival_samples = 0
        self.arrival_started = None
        self.backing_up_from = None
        self.escape_mode = None
        self.escape_attempts = 0
        self.escape_origin = None
        self.escape_origin_yaw = None
        self.last_progress_pose = position
        self.last_progress_yaw = pose.yaw
        self.last_progress_time = now

    def _patrol_entry(self, start, allowed):
        """Find the nearest point on the closed patrol loop and the next loop vertex."""
        points = self.patrol_points
        count = len(points)
        if count == 1:
            return points[0], 0, False
        best = None
        for index in range(count):
            a = points[index]
            nxt = (index + 1) % count
            b = points[nxt]
            dx, dy = b[0] - a[0], b[1] - a[1]
            seg_sq = dx * dx + dy * dy
            t = 0.0 if seg_sq <= 1e-9 else max(0.0, min(1.0, ((start[0] - a[0]) * dx + (start[1] - a[1]) * dy) / seg_sq))
            proj = (round(a[0] + t * dx, 3), round(a[1] + t * dy, 3))
            if not allowed(self.grid.cell(*proj)) or (self.grid.activity is not None and self.grid.activity.margin(proj) < 0):
                proj = a if t < 0.5 else b
                t = 0.0 if proj == a else 1.0
            dist = math.dist(start, proj)
            if best is None or dist < best[0]:
                best = (dist, proj, index, nxt, t)
        dist, proj, index, nxt, t = best
        # Already on or very close to the loop edge: continue forward along the loop.
        if dist <= max(0.30, self.arrival_tolerance + 0.12):
            target_idx = (nxt + 1) % count if math.dist(start, points[nxt]) <= self.arrival_tolerance + 0.08 else nxt
            return points[target_idx], target_idx, False
        # Nearest point is effectively a loop vertex: navigate directly to that vertex.
        if math.dist(proj, points[index]) <= 0.15:
            return points[index], index, False
        if math.dist(proj, points[nxt]) <= 0.15:
            return points[nxt], nxt, False
        return proj, nxt, True

    def _next_patrol_target(self):
        if self.patrol_joining:
            return self.patrol_points[self.patrol_index], self.patrol_index, False
        if len(self.patrol_points) > 1:
            nxt = (self.patrol_index + 1) % len(self.patrol_points)
            return self.patrol_points[nxt], nxt, False
        return self.patrol_points[0], 0, False

    def _advance_patrol_leg(self, grid, pose, status_message=None):
        self.destination, self.patrol_index, self.patrol_joining = self._next_patrol_target()
        for future in (self.pending_plan, self.proactive_plan):
            if future is not None:
                future.cancel()
        self.pending_plan = self.proactive_plan = None
        position = (pose.x, pose.y)
        self._reset_leg_tracking(pose)
        if status_message:
            self.status_message = status_message
        if grid.preferred_segment(position, self.destination) and grid.motion_segment_free(position, self.destination):
            self.path = [self.destination]
            self.replan_required = False
        elif self.planner_executor is not None:
            self.path = []
            self.replan_required = True
        else:
            try:
                self.path = self.plan_navigation_route(grid, position, self.destination, pose.yaw, ())
                self.replan_required = False
            except NavigationError:
                self.path = [position]
                self.replan_required = True
        self.report(f'Patrol next waypoint: index={self.patrol_index} goal={self.destination} path={self.path}')

    def _maybe_extend_patrol_path(self, grid, position, remaining):
        """Continuously chain the next patrol leg so the vehicle flows around corners without stopping."""
        if self.kind != 'patrol' or len(self.patrol_points) <= 1 or len(self.path) != 1:
            return remaining
        seg_len = math.dist(self.segment_start, self.destination) if self.segment_start is not None else remaining
        lookahead = min(0.32, max(self.arrival_tolerance + 0.08, 0.45 * seg_len))
        if remaining > lookahead:
            return remaining
        next_wp, next_idx, next_joining = self._next_patrol_target()
        if math.dist(self.destination, next_wp) <= 1e-3:
            return remaining
        if not grid.motion_segment_free(self.destination, next_wp):
            return remaining
        self.path.append(next_wp)
        self.patrol_index = next_idx
        self.patrol_joining = next_joining
        self.patrol_skipped = 0
        self.destination = next_wp
        now = self.clock()
        self.linger_anchor_pos = position
        self.linger_best_dist = math.dist(position, self.destination)
        self.linger_since = now
        self.linger_last_clock = now
        self.blocked_regions.clear()
        self.report(f'Patrol chained waypoint: index={self.patrol_index} goal={self.destination}')
        return math.dist(position, self.destination)

    def prepare(self, kind, goal):
        pose = self.pose()
        if pose is None:
            raise NavigationError(503, 'localization_unavailable', 'No fresh localization')
        if not self.motion_ready():
            raise NavigationError(503, 'navigation_unavailable', 'Navigation map and chassis calibration are required')
        self.kind = kind
        self.patrol_index = 0
        self.patrol_joining = False
        self.patrol_skipped = 0
        if kind == 'navigation':
            self.goals = [goal]
        else:
            if not self.patrol_points:
                raise NavigationError(503, 'patrol_route_unavailable', 'Patrol route has not been configured')
            self.goals = list(self.patrol_points)
        grid = self.current_grid()
        start = (pose.x, pose.y)
        if self.grid.activity is not None and self.grid.activity.margin(start) < 0:
            raise NavigationError(409, 'unsafe_position', 'Current position is outside the activity polygon')
        if kind == 'navigation':
            destination = self.goals[0]
            if self.grid.activity is not None and self.grid.activity.margin(destination) < 0:
                raise NavigationError(409, 'goal_unreachable', 'Destination is outside the activity polygon')
            self.grid.require_connected(start, destination, pose.yaw)
        else:
            allowed = self.grid.allowed_center if self.grid.center_mask is not None else self.grid.free
            for index, point in enumerate(self.patrol_points, 1):
                if (not allowed(self.grid.cell(*point)) or
                        (self.grid.activity is not None and self.grid.activity.margin(point) < 0)):
                    raise NavigationError(409, 'goal_unreachable', f'Patrol waypoint {index} {point} is outside the allowed area')
            destination, self.patrol_index, self.patrol_joining = self._patrol_entry(start, allowed)
        defer_plan = False
        if grid.preferred_segment(start, destination) and grid.motion_segment_free(start, destination):
            path = [destination]
        elif self.planner_executor is not None:
            # Large initial detours must not starve stop and renew requests.
            defer_plan = True
            path = []
        else:
            try:
                path = self.plan_navigation_route(grid, start, destination, pose.yaw, ())
            except NavigationError:
                path = [start]
        self.path = path
        self.destination = self.goals.pop(0) if kind == 'navigation' else destination
        self.report(f'Navigation planned: kind={kind} start={pose.x:.3f},{pose.y:.3f} goal={self.destination} path={self.path}')
        if self.pending_plan is not None:
            self.pending_plan.cancel()
            self.pending_plan = None
        if self.proactive_plan is not None:
            self.proactive_plan.cancel()
            self.proactive_plan = None
        self.replan_required = defer_plan
        self.last_pose = pose
        self.localization_lost_since = None
        self._reset_leg_tracking(pose)
        self.status_message = '巡检中' if kind == 'patrol' else '正在前往目的地'
        if kind == 'patrol' and self.detector is not None:
            self.detector.reset()
        self.on_motion_state(True, False)

    def set_idle(self):
        self.escape_mode = None
        for future in (self.pending_plan, self.proactive_plan):
            if future is not None:
                future.cancel()
        self.pending_plan = self.proactive_plan = None
        cancel = getattr(self.planner_executor, 'cancel_active', None)
        if cancel is not None:
            cancel()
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

    def _radar_readings(self):
        if self.radar_sectors is None:
            return {}
        readings = self.radar_sectors()
        return {direction: readings[key] for direction, key in
                ((0, 'front_nearest_mm'), (90, 'sector_270_mm'), (-90, 'sector_90_mm'))
                if readings.get(key) is not None}

    @staticmethod
    def _radar_red(readings):
        return {direction for direction, distance in readings.items() if 0 < distance <= RADAR_DANGER_MM}

    @staticmethod
    def _radar_speed_factor(readings):
        caution = [distance for distance in readings.values() if RADAR_DANGER_MM < distance <= NAVIGATION_CAUTION_MM]
        if not caution:
            return 1.0
        proximity = min(1.0, (min(caution) - RADAR_DANGER_MM) / (RADAR_WARNING_MM - RADAR_DANGER_MM))
        return 0.60 + 0.20 * proximity

    @staticmethod
    def _nearest_obstacle_distance(grid, position):
        if grid.footprint is not None:
            points = grid.obstacle_points
        else:
            iy, ix = np.nonzero(grid.cells == '#')
            if not len(ix):
                return math.inf
            points = (np.column_stack((ix, iy)) + 0.5) * grid.resolution + grid.origin
        if not len(points):
            return math.inf
        return float(np.linalg.norm(points - position, axis=1).min())

    def _escape_turn(self, grid, pose, goal_bearing, exploring=False, side=0, max_degrees=135, red=()):
        profile = self.clearance_profile(pose) if self.clearance_profile is not None else {}
        position = (pose.x, pose.y)
        candidates = []
        for degrees in range(-max_degrees, max_degrees + 1, 15):
            if (degrees == 0 or (side and degrees * side < 0) or
                    any(abs(degrees - blocked) <= 30 for blocked in red)):
                continue
            candidates.append(degrees)

        def score_choice(degrees, bearing):
            clearance = min(1.0, profile.get(degrees, 0.30))
            toward_goal = math.cos(bearing - goal_bearing)
            score = clearance + 0.55 * toward_goal - 0.25 * abs(bearing)
            if exploring:
                score += 0.4 * min(1.0, abs(bearing) / (math.pi / 2))
            return score

        choices = []
        for degrees in candidates:
            bearing = math.radians(degrees)
            if not self._direction_safe(grid, pose, bearing, dist=0.20):
                continue
            target = (pose.x + 0.20 * math.cos(pose.yaw + bearing),
                      pose.y + 0.20 * math.sin(pose.yaw + bearing))
            if not grid.motion_segment_free(position, target):
                continue
            choices.append((score_choice(degrees, bearing), bearing))
        if not choices:
            current_dist = self._nearest_obstacle_distance(grid, position)
            for degrees in candidates:
                bearing = math.radians(degrees)
                if not self._direction_safe(grid, pose, bearing, dist=0.14):
                    continue
                target = (pose.x + 0.14 * math.cos(pose.yaw + bearing),
                          pose.y + 0.14 * math.sin(pose.yaw + bearing))
                if grid.footprint is not None and not grid._segment_free(position, target, grid.allowed_center):
                    continue
                if self._nearest_obstacle_distance(grid, target) < current_dist - 1e-3:
                    continue
                choices.append((score_choice(degrees, bearing), bearing))
        if not choices:
            return None
        return max(choices)[1]

    def _goal_bearing(self, pose):
        target = self.path[0] if self.path else self.destination
        return (math.atan2(target[1] - pose.y, target[0] - pose.x) - pose.yaw + math.pi) % (2 * math.pi) - math.pi

    def _choose_escape(self, grid, pose, goal_bearing, exploring=False):
        red = self._radar_red(self._radar_readings())
        can_back = self._direction_safe(grid, pose, math.pi, dist=0.14)
        if len(red) >= 2 and can_back:
            return 'backoff', math.pi
        if len(red) == 3:
            return None
        can_turn = self.rotation_clear(pose, 40)
        side = -1 if 90 in red and -90 not in red else 1 if -90 in red and 90 not in red else 0
        turn = self._escape_turn(grid, pose, goal_bearing, exploring, side, red=red) if can_turn else None
        if turn is not None and (red or self.escape_attempts % 3 != 2 or not can_back):
            return 'turn', turn
        if can_back:
            return 'backoff', math.pi
        if turn is not None:
            return 'turn', turn
        # Pure side motion is the final escape option after reverse and turn.
        for bearing in (math.pi / 2, -math.pi / 2):
            if math.degrees(bearing) not in red and self._direction_safe(grid, pose, bearing, dist=0.14):
                return 'strafe', bearing
        return None

    def _red_forward_curve(self, arbiter, grid, pose, speed, readings, red):
        if len(red) != 1:
            return None
        side = -1 if red == {90} else 1 if red == {-90} else 0
        turn = self._escape_turn(grid, pose, self._goal_bearing(pose), side=side, max_degrees=45, red=red)
        if turn is None:
            return None
        cruise = self.max_speed * speed / 100
        velocity = round(cruise * min(0.60, self._radar_speed_factor(readings)), 1)
        speed_pct = velocity / self.max_speed * 100
        if not (self.obstacle_clear(pose, 0, speed_pct) and self.obstacle_clear(pose, turn / 2, speed_pct)):
            return None
        position = (pose.x, pose.y)
        forward = (pose.x + 0.10 * math.cos(pose.yaw), pose.y + 0.10 * math.sin(pose.yaw))
        curved = (pose.x + 0.10 * math.cos(pose.yaw + turn / 2),
                  pose.y + 0.10 * math.sin(pose.yaw + turn / 2))
        if not (grid.motion_segment_free(position, forward) and grid.motion_segment_free(position, curved)):
            if grid.footprint_clear(position, pose.yaw):
                return None
            if not (self._direction_safe(grid, pose, 0, dist=0.10, speed_pct=speed_pct) and
                    self._direction_safe(grid, pose, turn / 2, dist=0.12, speed_pct=speed_pct) and
                    self._nearest_obstacle_distance(grid, curved) > self._nearest_obstacle_distance(grid, position) + 0.005):
                return None
        angular = -math.copysign(min(0.14, max(0.10, abs(turn) * 0.40)), turn)
        action = Velocity(velocity, 90, angular)
        self.turning = False
        self.blocked_since = None
        self.status_message = '近距遇障，减速转弯绕行中'
        if action != self.last_motion:
            arbiter.ctrl.execute(action)
        self.last_motion = action
        return 'running', True

    def _start_escape_turn(self, pose, bearing, now):
        self.escape_mode = 'turn'
        self.escape_turn_dir = 1 if bearing > 0 else -1
        self.escape_origin_yaw = pose.yaw
        self.escape_target_yaw = abs(bearing)
        self.escape_started = now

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
        if len(self._radar_red(self._radar_readings())) == 3 and self.escape_mode != 'backoff':
            if not self._direction_safe(grid, pose, math.pi, dist=0.14):
                self.stop(arbiter)
                self.replan_required = True
                return 'running', False
            self.escape_mode = 'backoff'
            self.escape_origin = position
            self.escape_started = now
        if self.escape_mode == 'strafe':
            if (math.dist(position, self.escape_origin) >= self.escape_target_dist or
                    now - self.escape_started >= 1.6 or
                    not self._direction_safe(grid, pose, self.escape_bearing, dist=0.13, speed_pct=20)):
                self.stop(arbiter)
                self.escape_attempts += 1
                self.replan_required = True
                self.next_replan = 0.0
                return 'running', False
            direction = 0 if self.escape_bearing > 0 else 180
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
                red = self._radar_red(self._radar_readings())
                side = -1 if 90 in red and -90 not in red else 1 if -90 in red and 90 not in red else 0
                turn = (self._escape_turn(grid, pose, self._goal_bearing(pose), side=side, red=red)
                        if moved >= 0.08 and len(red) < 3 and self.rotation_clear(pose, 40) else None)
                if turn is not None:
                    self._start_escape_turn(pose, turn, now)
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
            remaining_turn = max(0.0, self.escape_target_yaw - turned)
            if (remaining_turn <= math.radians(4) or
                    now - self.escape_started >= self.escape_target_yaw / 0.18 + 1.5 or
                    not self.rotation_clear(pose, 40)):
                self.stop(arbiter)
                self.escape_attempts += 1
                self.replan_required = True
                self.next_replan = 0.0
                return 'running', False
            angular = min(0.38, max(0.24, remaining_turn * 0.80))
            action = Velocity(0, 90, -self.escape_turn_dir * angular)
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
        if self.linger_since is not None and now - self.linger_since >= self.LINGER_WARNING_S:
            self.status_message = '局部受阻，正在持续尝试绕行脱困'
        else:
            self.status_message = '前方遇障，等待通行' if 'obstacle' in reason.lower() or 'blocked' in reason.lower() or 'clearance' in reason.lower() else '正在绕行障碍物'
        if self.blocked_since is None:
            self.blocked_since = now
            self.report(f'Navigation waiting: {reason}')
        if speed == 0:
            if self.last_motion is not None:
                self.stop(arbiter)
            self.status_message = '速度为 0 · 已暂停移动'
            return 'running', False
        if self.escape_mode is not None:
            return self._run_escape(arbiter, grid, self.last_pose, speed)
        replan_failed = False
        explore_blockage = False
        if self.pending_plan is not None:
            if self.last_motion is not None:
                self.stop(arbiter)
            if not self.pending_plan.done():
                return 'running', False
            future, self.pending_plan = self.pending_plan, None
            try:
                path = future.result()
            except NavigationError:
                explore_blockage = self._note_blocked_route(grid, position)
                self.next_replan = now + 1.0
                replan_failed = True
            else:
                if reason == 'Planned path blocked' and path == self.path:
                    self.repeated_blocked_replans += 1
                else:
                    self.repeated_blocked_replans = 0
                self.path = path
                self.segment_start = position
                self.turning = False
                self.replan_required = False
                self.backing_up_from = None
                self.escape_mode = None
                self.last_progress_pose = position
                self.last_progress_yaw = self.last_pose.yaw if self.last_pose is not None else None
                self.last_progress_time = now
                if self.linger_since is not None and now - self.linger_since >= self.LINGER_WARNING_S:
                    self.status_message = '局部受阻，正在持续尝试绕行脱困'
                else:
                    self.status_message = '正在绕行障碍物'
                self.report(f'Navigation replanned: position={position} goal={self.destination} path={path}')
                return 'running', False
        yaw = self.last_pose.yaw if self.last_pose is not None else None
        live_front_clear = (reason == 'Planned path blocked' and self.last_pose is not None and
                            self.obstacle_clear(self.last_pose, 0, 25))
        readings = self._radar_readings()
        red = self._radar_red(readings)
        radar_red = bool(red)
        immediate_block = radar_red or self.repeated_blocked_replans >= 2 or ((not live_front_clear) and any(token in reason for token in (
            'Forward clearance', 'Turning clearance', 'Obstacle clearance',
            'No free forward segment', 'Turn requires', 'Planned path blocked', 'Stuck watchdog')))
        if self.last_pose is not None and not replan_failed and not immediate_block:
            if now >= self.next_replan and yaw is not None:
                self.next_replan = now + 0.25
                if self.planner_executor is not None:
                    self.pending_plan = self.planner_executor.submit(self._route_planner(), grid, position, self.destination, yaw, *self._route_preference())
                    return 'running', False
                try:
                    path = self._route_planner()(grid, position, self.destination, yaw, *self._route_preference())
                except NavigationError:
                    explore_blockage = self._note_blocked_route(grid, position)
                    self.next_replan = now + 1.0
                    replan_failed = True
                else:
                    if reason == 'Planned path blocked' and path == self.path:
                        self.repeated_blocked_replans += 1
                    else:
                        self.repeated_blocked_replans = 0
                    if path != self.path or self.replan_required:
                        self.path = path
                        self.segment_start = position
                        self.turning = False
                        self.backing_up_from = None
                        self.escape_mode = None
                        self.last_progress_pose = position
                        self.last_progress_yaw = self.last_pose.yaw if self.last_pose is not None else None
                        self.last_progress_time = now
                        if self.linger_since is not None and now - self.linger_since >= self.LINGER_WARNING_S:
                            self.status_message = '局部受阻，正在持续尝试绕行脱困'
                        else:
                            self.status_message = '正在绕行障碍物'
                        self.report(f'Navigation replanned: position={position} goal={self.destination} path={path}')
                    self.replan_required = False
                    return 'running', False
        if self.last_pose is not None:
            if radar_red:
                curve = self._red_forward_curve(arbiter, grid, self.last_pose, speed, readings, red)
                if curve is not None:
                    return curve
            choice = None
            if immediate_block or explore_blockage:
                choice = self._choose_escape(grid, self.last_pose, self._goal_bearing(self.last_pose), explore_blockage)
                if explore_blockage:
                    self.next_obstacle_inspection = now + 6.0
            elif replan_failed and now >= self.next_obstacle_inspection:
                self.next_obstacle_inspection = now + 6.0
                choice = self._inspect_remembered_blockage(grid, self.last_pose)
            if choice is not None:
                mode, bearing = choice
                self.escape_mode = mode
                self.escape_bearing = bearing
                self.escape_origin = position
                self.escape_started = now
                self.escape_target_dist = 0.25
                if mode == 'turn':
                    self._start_escape_turn(self.last_pose, bearing, now)
                self.report(f'Navigation escape start: mode={mode} bearing_deg={math.degrees(bearing):.0f} reason={reason}')
                return self._run_escape(arbiter, grid, self.last_pose, speed)
            if radar_red:
                if self.last_motion is not None:
                    self.stop(arbiter)
                self.next_replan = max(self.next_replan, now + 1.0)
                self._note_blocked_route(grid, position)
                return 'running', False
        if self.last_motion is not None:
            self.stop(arbiter)
        if now >= self.next_replan and yaw is not None:
            self.next_replan = now + 0.25
            if self.planner_executor is not None:
                self.pending_plan = self.planner_executor.submit(self._route_planner(), grid, position, self.destination, yaw, *self._route_preference())
                return 'running', False
            try:
                path = self._route_planner()(grid, position, self.destination, yaw, *self._route_preference())
            except NavigationError:
                self._note_blocked_route(grid, position)
                self.next_replan = now + 1.0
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

    def _path_blocked_ahead(self, grid, position):
        travelled = 0.0
        prev = position
        for waypoint in self.path:
            seg_len = math.dist(prev, waypoint)
            if seg_len <= 1e-6:
                continue
            begin = max(0.0, 0.28 - travelled)
            end = min(seg_len, self.PLANNING_RANGE_M - travelled)
            if begin < end:
                a = tuple(p + (w - p) * begin / seg_len for p, w in zip(prev, waypoint))
                b = tuple(p + (w - p) * end / seg_len for p, w in zip(prev, waypoint))
                if not grid.motion_segment_free(a, b):
                    return True
            travelled += seg_len
            prev = waypoint
            if travelled >= self.PLANNING_RANGE_M:
                break
        return False

    def _check_proactive_replan(self, grid, position, yaw):
        if self.planner_executor is None:
            return
        if self.proactive_plan is not None:
            if not self.proactive_plan.done():
                return
            future, self.proactive_plan = self.proactive_plan, None
            try:
                path = future.result()
            except NavigationError:
                return
            if (path and self._path_blocked_ahead(grid, position) and
                    grid.motion_segment_free(position, path[0])):
                self.path = path
                self.segment_start = position
                self.turning = False
                self.status_message = '正在绕行障碍物'
                self.report(f'Navigation proactive detour: path={path}')
            return
        now = self.clock()
        if now < self.next_replan or not self._path_blocked_ahead(grid, position):
            return
        self.next_replan = now + 0.35
        self.status_message = '正在绕行障碍物'
        self.proactive_plan = self.planner_executor.submit(
            self.plan_navigation_route, grid, position, self.destination, yaw, tuple(self.path))

    def _route_planner(self):
        return self.plan_navigation_route

    def _route_preference(self):
        return (tuple(self.path),)

    @staticmethod
    def plan_navigation_route(grid, start, destination, yaw, preferred):
        # Keep progressing along a viable detour even when a previously seen
        # obstacle is no longer in view. A shortened route alone is no reason
        # to abandon the remaining waypoints.
        if (preferred and grid.cell(*preferred[-1]) == grid.cell(*destination) and
                all(grid.motion_segment_free(a, b) for a, b in zip((start,) + preferred, preferred))):
            return list(preferred)
        preferred_heading = None
        for waypoint in preferred:
            if math.dist(start, waypoint) >= 0.15:
                preferred_heading = math.atan2(waypoint[1] - start[1], waypoint[0] - start[0])
                break
        try:
            path = grid.plan(start, destination, yaw, preferred_heading=preferred_heading)
        except NavigationError:
            # A temporary disconnected map can still have a reachable frontier.
            # Approach it before deciding whether the blockage persists.
            try:
                path = grid._plan_circular(start, destination, partial=True, preferred_heading=preferred_heading)
            except NavigationError:
                if grid.footprint is None:
                    raise
                path = grid._plan_footprint(start, destination, yaw, partial=True)
        return grid.smooth_path(start, path)

    def _mapped_obstacle_points(self, grid):
        iy, ix = np.nonzero((grid.cells == '#') & (self.grid.cells != '#'))
        return (np.column_stack((ix, iy)) + 0.5) * grid.resolution + grid.origin

    def _inspect_remembered_blockage(self, grid, pose):
        if self.observed_obstacles is None or not self.rotation_clear(pose, 40):
            return None
        position = (pose.x, pose.y)
        observed = np.asarray(self.observed_obstacles()).reshape(-1, 2)
        if np.any(np.linalg.norm(observed - position, axis=1) <= NEAR_BLOCKAGE_RANGE_M):
            return None
        # A remembered obstruction behind the scanner must be observed again
        # before it can count toward a blocked-route conclusion.
        remembered = self._mapped_obstacle_points(grid)
        distances = np.linalg.norm(remembered - position, axis=1)
        if not len(distances) or distances.min() > NEAR_BLOCKAGE_RANGE_M:
            return None
        nearest = remembered[distances.argmin()]
        bearing = (math.atan2(nearest[1] - pose.y, nearest[0] - pose.x) - pose.yaw + math.pi) % (2 * math.pi) - math.pi
        return ('turn', bearing) if abs(bearing) >= math.radians(15) else None

    def _note_blocked_route(self, grid, position):
        # Only actual mapped temporary obstacles can establish an obstructed
        # route. Count repeated failed local plans, not control loop iterations.
        if self.observed_obstacles is not None:
            points = np.asarray(self.observed_obstacles()).reshape(-1, 2)
        else:
            points = self._mapped_obstacle_points(grid)
        if not np.any(np.linalg.norm(points - position, axis=1) <= NEAR_BLOCKAGE_RANGE_M):
            return False
        now = self.clock()
        region = next((entry for entry in self.blocked_regions if math.dist(position, entry['position']) <= 0.8), None)
        remaining = math.dist(position, self.destination)
        if region is None:
            self.blocked_regions.append(dict(position=position, first=now, last=now, attempts=1, remaining=remaining))
            return True
        if remaining < region['remaining'] - 0.30:
            region.update(first=now, last=now, attempts=1, remaining=remaining)
            return True
        if now - region['last'] < 6.0:
            return False
        region['last'] = now
        region['attempts'] += 1
        if region['attempts'] >= self.BLOCKED_ATTEMPTS and now - region['first'] >= self.BLOCKED_DURATION_S:
            raise NavigationError(409, 'path_blocked', '附近持续受阻超过30秒（可能存在实际障碍或地图误差），已自动停止导航')
        return True

    def _pause_linger_timer(self):
        now = self.clock()
        if self.linger_since is not None and self.linger_last_clock is not None:
            self.linger_since += max(0.0, now - self.linger_last_clock)
        self.linger_last_clock = now

    def _update_linger_watchdog(self, grid, pose, speed):
        if speed == 0 or pose is None:
            return False
        now = self.clock()
        position = (pose.x, pose.y)
        remaining = math.dist(position, self.destination)
        if self.linger_anchor_pos is None or self.linger_since is None:
            self.linger_anchor_pos = position
            self.linger_best_dist = remaining
            self.linger_since = now
            self.linger_last_clock = now
            return False
        if (remaining <= self.linger_best_dist - self.LINGER_PROGRESS_M or
                math.dist(position, self.linger_anchor_pos) >= self.LINGER_RADIUS_M):
            self.linger_anchor_pos = position
            self.linger_since = now
        self.linger_best_dist = min(self.linger_best_dist, remaining)
        self.linger_last_clock = now
        lingered = now - self.linger_since
        if remaining <= self.arrival_tolerance + 0.05:
            return False
        if lingered >= self.LINGER_TIMEOUT_S:
            if self.observed_obstacles is not None:
                points = np.asarray(self.observed_obstacles()).reshape(-1, 2)
            else:
                points = self._mapped_obstacle_points(grid)
            near_obstacle = bool(len(points) and np.any(np.linalg.norm(points - position, axis=1) <= NEAR_BLOCKAGE_RANGE_M))
            partial_frontier = bool(self.path) and grid.cell(*self.path[-1]) != grid.cell(*self.destination)
            if near_obstacle or partial_frontier or self.blocked_regions:
                raise NavigationError(409, 'path_blocked', '附近持续受阻超过30秒（可能存在实际障碍或地图误差），已自动停止导航')
            raise NavigationError(409, 'navigation_stuck', '小车在同一区域徘徊超过30秒无法脱困，已自动停止导航')
        return lingered >= self.LINGER_WARNING_S

    @staticmethod
    def plan_route(grid, start, destination, yaw=None):
        return grid.smooth_path(start, grid.plan(start, destination, yaw))

    def step(self, arbiter, speed):
        try:
            return self._step_motion(arbiter, speed)
        except NavigationError as exc:
            if (self.kind == 'patrol' and exc.code in ('path_blocked', 'navigation_stuck') and
                    len(self.patrol_points) > 1 and self.patrol_skipped + 1 < len(self.patrol_points)):
                pose = self.pose()
                if pose is not None:
                    self.stop(arbiter)
                    self.patrol_skipped += 1
                    grid = self.current_grid()
                    self._advance_patrol_leg(grid, pose, '当前巡检点受阻，已切往下一巡检点')
                    return 'running', False
            raise

    def _step_motion(self, arbiter, speed):
        pose = self.pose()
        speed = speed * self.power_scale()
        if not self.motion_ready():
            raise NavigationError(503, 'navigation_unavailable', 'Navigation calibration unavailable')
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
            self._pause_linger_timer()
            return 'running', False
        position = (pose.x, pose.y)
        if self.localization_lost_since is not None:
            previous = self.last_pose
            yaw_change = (pose.yaw - previous.yaw + math.pi) % (2 * math.pi) - math.pi
            translation = math.dist(position, (previous.x, previous.y))
            if translation > 0.65 or abs(yaw_change) > math.radians(65):
                self.status_message = '定位恢复中'
                return 'running', False
            if not self.grid.free(self.grid.cell(*position)):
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
            # Reuse a still-safe segment after a small continuous recovery so
            # brief scan hiccups do not cause unnecessary stop-and-replan jerks.
            reuse_ok = (bool(self.path) and
                        translation <= 0.35 and abs(yaw_change) <= math.radians(25) and
                        grid.motion_segment_free(position, self.path[0]))
            if (self.pending_plan is not None or not reuse_ok) and (
                    self.pending_plan is not None or not self.path or
                    translation > 0.35 or
                    abs(yaw_change) > math.radians(25) or
                    not grid.motion_segment_free(position, self.path[0])):
                self.replan_required = True
                return self.wait_for_route(arbiter, grid, position, 'Replanning after localization recovery', speed=speed)
        elif self.last_pose is not None:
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
            recovery = self._nearest_free_position(position)
            if recovery is None:
                raise NavigationError(409, 'unsafe_position', 'Current position is outside the permitted region')
            # Allow brief gentle recovery back into the permitted area.
            self.path = [recovery] + [p for p in self.path if p != recovery]
            self.segment_start = position
            self.status_message = '正在返回安全区域'
        remaining = math.dist(position, self.destination)
        remaining = self._maybe_extend_patrol_path(grid, position, remaining)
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
            if self.kind == 'patrol':
                self.patrol_skipped = 0
                self._advance_patrol_leg(grid, pose, '巡检中')
                if self.replan_required:
                    return self.wait_for_route(arbiter, grid, position, 'Planning next patrol waypoint', speed=speed)
                remaining = math.dist(position, self.destination)
            elif not self.goals:
                self.stop(arbiter)
                self.status_message = '已到达目的地'
                self.report(f'Navigation arrived: position={position} goal={self.destination}')
                return 'arrived', False
            else:
                self.destination = self.goals.pop(0)
                self._reset_leg_tracking(pose)
                if self.planner_executor is not None:
                    self.path = []
                    self.replan_required = True
                    return self.wait_for_route(arbiter, grid, position, 'Planning next waypoint', speed=speed)
                self.path = self.plan_navigation_route(grid, position, self.destination, pose.yaw, ())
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
            self._pause_linger_timer()
            self.status_message = '速度为 0 · 已暂停移动'
            return 'running', False
        lingering_warning = self._update_linger_watchdog(grid, pose, speed)
        if lingering_warning:
            self.status_message = '局部受阻，正在持续尝试绕行脱困'
        if self.escape_mode is not None:
            result = self._run_escape(arbiter, grid, pose, speed)
            if lingering_warning:
                self.status_message = '局部受阻，正在持续尝试绕行脱困'
            return result
        if (len(self.path) == 1 and
                grid.cell(*self.path[0]) != grid.cell(*self.destination) and
                math.dist(position, self.path[0]) <= max(0.09, self.arrival_tolerance)):
            result = self.wait_for_route(arbiter, grid, position, 'Exploration frontier reached', speed=speed)
            if lingering_warning:
                self.status_message = '局部受阻，正在持续尝试绕行脱困'
            return result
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
            self.repeated_blocked_replans = 0
        elif (self.pending_plan is None and self.last_motion is not None and
              self.clock() - self.last_progress_time >= 3.0 and
              remaining > self.arrival_tolerance + 0.05):
            self.last_progress_time = self.clock()
            result = self.wait_for_route(arbiter, grid, position, 'Stuck watchdog', speed=speed)
            if lingering_warning:
                self.status_message = '局部受阻，正在持续尝试绕行脱困'
            return result
        readings = self._radar_readings()
        red = self._radar_red(readings)
        if red:
            curve = self._red_forward_curve(arbiter, grid, pose, speed, readings, red)
            if curve is not None:
                return curve
            return self.wait_for_route(arbiter, grid, position, 'Radar red obstacle clearance', speed=speed)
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
        seg_dist = math.dist(position, self.path[0])
        near_end = self.path[0]
        if seg_dist > 0.28:
            ratio = 0.28 / seg_dist
            near_end = (position[0] + ratio * (self.path[0][0] - position[0]),
                        position[1] + ratio * (self.path[0][1] - position[1]))
        if not grid.motion_segment_free(position, near_end):
            can_exit_halo = False
            if not grid.footprint_clear(position, pose.yaw):
                heading_bearing = (math.atan2(near_end[1] - pose.y, near_end[0] - pose.x) - pose.yaw + math.pi) % (2 * math.pi) - math.pi
                cell_end = grid.cell(*near_end)
                center_ok = (grid._segment_free(position, near_end, grid.allowed_center)
                             if grid.footprint is not None else
                             (grid.in_bounds(cell_end) and grid.cells[cell_end[1], cell_end[0]] != '#'))
                can_exit_halo = (
                    center_ok and
                    self._nearest_obstacle_distance(grid, near_end) > self._nearest_obstacle_distance(grid, position) + 0.005 and
                    self.obstacle_clear(pose, heading_bearing, 25)
                )
            if not can_exit_halo:
                result = self.wait_for_route(arbiter, grid, position, 'Planned path blocked', speed=speed)
                if lingering_warning:
                    self.status_message = '局部受阻，正在持续尝试绕行脱困'
                return result
        goal = self.path[0]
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
            if not self.obstacle_clear(pose, 0, 35):
                return self.wait_for_route(arbiter, grid, position, 'No free forward segment near waypoint', speed=speed)
        bearing = (target_heading - pose.yaw + math.pi) % (2 * math.pi) - math.pi
        heading_limit = math.radians((8 if self.turning else 20) if tight else (12 if self.turning else 28))
        forward = (pose.x + lookahead * math.cos(pose.yaw), pose.y + lookahead * math.sin(pose.yaw))
        forward_clear = grid.motion_segment_free(position, forward)
        if abs(bearing) > heading_limit or (not forward_clear and abs(bearing) > math.radians(1)):
            if not self.rotation_clear(pose, speed):
                return self.wait_for_route(arbiter, grid, position, 'Turning clearance unavailable', speed=speed)
            self.turning = True
            max_turn = max(0.28, 0.42 * speed / 100)
            angular = min(max_turn, max(0.14, abs(bearing) * 0.80))
            # Existing chassis interprets negative angular rate as CCW.
            action = Velocity(0, 90, -math.copysign(angular, bearing))
        else:
            self.turning = False
            # Follow the car's forward axis boldly; live lidar clearance stops
            # immediately if an obstacle enters the actual collision corridor.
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
            if self.proactive_plan is not None:
                velocity = min(velocity, cruise * 0.55)
            velocity *= max(0.55, math.cos(bearing))
            velocity = min(velocity, cruise * self._radar_speed_factor(readings))
            for factor in (1.0, 0.65, 0.40, 0.22):
                candidate_speed = velocity * factor
                if self.obstacle_clear(pose, 0, candidate_speed / self.max_speed * 100):
                    velocity = candidate_speed
                    break
            else:
                return self.wait_for_route(arbiter, grid, position, 'Forward clearance unavailable', speed=speed)
            angular = 0 if abs(bearing) <= math.radians(5) else max(-0.14, min(0.14, -bearing * 0.40))
            angular = round(angular / 0.015) * 0.015
            velocity = round(velocity, 1)
            action = Velocity(velocity, 90, angular)
        self.blocked_since = None
        self.backing_up_from = None
        if lingering_warning:
            self.status_message = '局部受阻，正在持续尝试绕行脱困'
        elif self.proactive_plan is None:
            self.status_message = '巡检中' if self.kind == 'patrol' else '正在前往目的地'
        if action != self.last_motion:
            if (self.last_motion is None or abs(action.speed - self.last_motion.speed) >= 5 or
                    (action.speed == 0) != (self.last_motion.speed == 0)):
                self.report(f'Navigation command: speed={action.speed:.1f} direction={action.direction:.0f} angular_rate={action.angular_rate:.3f}')
            arbiter.ctrl.execute(action)
        self.last_motion = action
        return 'running', True
