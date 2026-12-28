"""Correlative 2-D scan matching against the prebuilt metric map."""
from dataclasses import replace
from threading import Event, Lock, Thread
import math
import time

import cv2
import numpy as np

from navigation import LOCAL_PLANNING_RANGE_M, Pose
from lidar_probe import sector_distances


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class ScanMatcher:
    POSITION_HINT_RADIUS = 1.0

    def __init__(self, grid, sensor_x=0.0, sensor_y=0.0, sensor_yaw=0.0, position_mask=None):
        self.grid = grid
        # The surveyed free-space polygon is authoritative when navigation is
        # enabled. Camera-derived free cells elsewhere can be false matches.
        self.position_mask = grid.traversable if position_mask is None else np.asarray(position_mask, dtype=bool).copy()
        self.sensor_x, self.sensor_y, self.sensor_yaw = sensor_x, sensor_y, sensor_yaw
        # Only explicit occupied cells contribute positive localization evidence.
        self.distance = cv2.distanceTransform((grid.cells != '#').astype(np.uint8),
                                              cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * grid.resolution
        # A laser return lies on a surface, not necessarily at a cell centre.
        # Interpolate the zero crossing between occupied and free cell centres.
        self.surface = self.distance - cv2.distanceTransform(
            (grid.cells == '#').astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * grid.resolution
        offsets = np.arange(-2, 3) * min(.02, .4 * grid.resolution)
        self.refinement = np.array(np.meshgrid(offsets, offsets, np.radians(np.arange(-2, 3)))).reshape(3, -1)
        # A return confirms that the intervening ray was free. Unknown map
        # cells provide weaker contradiction evidence than occupied cells.
        self.ray_penalty = np.where(grid.cells == '#', 1.0, np.where(grid.cells == '?', 0.5, 0.0))
        self.pad = math.ceil((8 + math.hypot(sensor_x, sensor_y)) / grid.resolution) + 2
        self.lookup_width = grid.width + 2 * self.pad
        self.endpoint_lookup = np.pad(np.minimum(self.distance, 0.6).astype(np.float32),
                                      self.pad, constant_values=0.6).ravel()
        self.ray_lookup = np.pad(self.ray_penalty.astype(np.float32), self.pad, constant_values=1.0).ravel()
        stride = max(1, round(0.2 / grid.resolution))
        iy, ix = np.nonzero(self.position_mask[::stride, ::stride])
        centers = np.column_stack((ix, iy)) * stride
        self.global_xy = (centers + 0.5) * grid.resolution + grid.origin
        self._bin_cache = {}

    def robot_points(self, sweep, minimum_distance=0.05):
        angles = self.sensor_yaw - np.radians([p.angle_degrees for p in sweep.points])
        distances = np.array([p.distance_mm for p in sweep.points]) / 1000
        valid = np.isfinite(distances) & (distances >= minimum_distance) & (distances <= 8)
        angles, distances = angles[valid], distances[valid]
        return np.column_stack((self.sensor_x + distances * np.cos(angles),
                                self.sensor_y + distances * np.sin(angles)))

    def _matching_points(self, sweep, sector_degrees=5):
        # Equal angular bins prevent heavily sampled surfaces from dominating
        # the match. Very close returns can include the mounting hardware;
        # clearance checks still use the complete, unfiltered safety scan.
        cache_key = (id(sweep), sweep.stamp, sector_degrees)
        cached = self._bin_cache.get(cache_key)
        if cached is not None:
            return cached
        angles = np.array([p.angle_degrees for p in sweep.points])
        distances = np.array([p.distance_mm for p in sweep.points]) / 1000
        valid = np.isfinite(angles) & np.isfinite(distances) & (distances >= 0.18) & (distances <= 8)
        angles, distances = angles[valid], distances[valid]
        if len(angles) == 0:
            result = np.empty((0, 2))
        else:
            bins = (angles // sector_degrees).astype(np.int32)
            order = np.lexsort((distances, bins))
            sorted_bins = bins[order]
            starts = np.flatnonzero(np.r_[True, sorted_bins[1:] != sorted_bins[:-1]])
            ends = np.r_[starts[1:], len(order)]
            selected = order[starts + (ends - starts) // 2]
            angles = self.sensor_yaw - np.radians(angles[selected])
            distances = distances[selected]
            result = np.column_stack((self.sensor_x + distances * np.cos(angles),
                                      self.sensor_y + distances * np.sin(angles)))
        if len(self._bin_cache) >= 4:
            self._bin_cache.clear()
        self._bin_cache[cache_key] = result
        return result

    def _free_ray_points(self, points):
        rays = points[::2] - (self.sensor_x, self.sensor_y)
        distances = np.linalg.norm(rays, axis=1)
        # Uniform spacing gives long, informative rays more free-space
        # evidence while excluding the chassis and uncertain endpoints.
        if not len(distances):
            return np.empty((0, 2))
        stops = distances - 0.15
        positions = np.arange(0.25, stops.max(), 0.20)
        # Match the per-ray arange length even at a floating-point boundary.
        counts = np.ceil((stops - 0.25) / 0.20)
        i, j = np.nonzero(np.arange(len(positions)) < counts[:, None])
        samples = rays[i] * positions[j, None] / distances[i, None]
        return samples + (self.sensor_x, self.sensor_y)

    def _offsets(self, points, angle):
        cosine, sine = math.cos(angle), math.sin(angle)
        x = np.floor((cosine * points[:, 0] - sine * points[:, 1]) / self.grid.resolution + 0.5).astype(np.int32)
        y = np.floor((sine * points[:, 0] + cosine * points[:, 1]) / self.grid.resolution + 0.5).astype(np.int32)
        return y * self.lookup_width + x

    def _score(self, candidates, points, ray_points, robust=False):
        """Score occupied endpoints and contradictions along observed free rays."""
        if len(candidates) == 0:
            return (np.empty(0), np.empty(0)) if robust else np.empty(0)
        # Search positions are cell centres. For each heading, rotate the
        # scan once, then translate integer cell offsets into padded lookups.
        # This avoids recomputing floating-point transforms for every pose.
        cells = np.rint((candidates[:, :2] - self.grid.origin) / self.grid.resolution - 0.5).astype(np.int32)
        indices = (cells[:, 1] + self.pad) * self.lookup_width + cells[:, 0] + self.pad
        headings = np.round(candidates[:, 2], 10)
        scores = np.empty(len(candidates), dtype=np.float32)
        inliers = np.empty(len(candidates), dtype=np.float32) if robust else None
        # Nearby returns can dominate angular coverage when a temporary object
        # occludes the room. Keep them as evidence, but weight established
        # longer-range geometry more heavily for localization. The safety scan
        # and transient obstacle map still use the complete calibrated hits.
        ranges = np.linalg.norm(points - (self.sensor_x, self.sensor_y), axis=1)
        weights = np.minimum(1.0, (ranges / 0.65) ** 2).astype(np.float32)
        total_weight = weights.sum()
        for heading in np.unique(headings):
            group = np.flatnonzero(headings == heading)
            base = indices[group, None]
            offsets = self._offsets(points, heading)
            dists = self.endpoint_lookup[base + offsets]
            if robust:
                clipped = np.minimum(dists, 0.22)
                score = (clipped * weights).sum(axis=1) / total_weight
                inliers[group] = ((dists <= 0.14).astype(np.float32) * weights).sum(axis=1) / total_weight
            else:
                score = (dists * weights).sum(axis=1) / total_weight
            if len(ray_points):
                offsets = self._offsets(ray_points, heading)
                score += 0.15 * self.ray_lookup[base + offsets].mean(axis=1)
            scores[group] = score
        return (scores, inliers) if robust else scores

    def _candidates(self, xy, angles):
        if len(xy) == 0:
            return np.empty((0, 3))
        return np.column_stack((np.repeat(xy, len(angles), axis=0), np.tile(angles, len(xy))))

    def _local(self, center, radius, angle_radius, spacing, angular_step):
        cell_x, cell_y = np.rint((np.asarray(center[:2]) - self.grid.origin) / self.grid.resolution - 0.5).astype(int)
        span = round(radius / self.grid.resolution)
        stride = max(1, round(spacing / self.grid.resolution))
        xs = np.arange(max(0, cell_x - span), min(self.grid.width, cell_x + span + 1), stride)
        ys = np.arange(max(0, cell_y - span), min(self.grid.height, cell_y + span + 1), stride)
        xx, yy = np.meshgrid(xs, ys)
        valid = self.position_mask[yy, xx]
        xy = (np.column_stack((xx[valid], yy[valid])) + 0.5) * self.grid.resolution + self.grid.origin
        angles = center[2] + np.arange(-angle_radius, angle_radius + angular_step / 2, angular_step)
        return self._candidates(xy, angles)

    @staticmethod
    def _distinct(a, b, distance=0.35, angle=math.radians(25)):
        return math.dist(a[:2], b[:2]) >= distance or abs(wrap(a[2] - b[2])) >= angle

    def _surface_distances(self, x, y, yaw, points):
        res = self.grid.resolution
        cosine, sine = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        xs = (x[:, None] - self.grid.origin[0] + cosine * points[:, 0] - sine * points[:, 1]) / res - .5
        ys = (y[:, None] - self.grid.origin[1] + sine * points[:, 0] + cosine * points[:, 1]) / res - .5
        return cv2.remap(self.surface, xs.astype(np.float32), ys.astype(np.float32),
                         cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=.22)

    def _refine_local(self, sweep, prior, winner, position_hint=None):
        """Fine alignment around an accepted local match or one global hypothesis."""
        points = self._matching_points(sweep, sector_degrees=2)
        ox, oy, angles = self.refinement
        x, y, yaw = winner[0] + ox, winner[1] + oy, winner[2] + angles
        res = self.grid.resolution
        gx = (x - self.grid.origin[0]) / res
        gy = (y - self.grid.origin[1]) / res
        valid = (gx >= 0) & (gx < self.grid.width) & (gy >= 0) & (gy < self.grid.height)
        valid[valid] = self.position_mask[gy[valid].astype(int), gx[valid].astype(int)]
        if position_hint is not None:
            valid &= np.hypot(x - position_hint[0], y - position_hint[1]) <= self.POSITION_HINT_RADIUS
        residuals = self._surface_distances(x, y, yaw, points)
        # A transient obstacle must not drag the solution towards nearby walls.
        ranges = np.linalg.norm(points - (self.sensor_x, self.sensor_y), axis=1)
        weights = np.minimum(1., (ranges / .65) ** 2)
        cost = (np.minimum(.15, np.abs(residuals)) * weights).sum(axis=1) / weights.sum()
        if prior is not None:
            cost += .04 * np.hypot(x - prior.x, y - prior.y) + .015 * np.abs(wrap(yaw - prior.yaw))
        cost[~valid] = np.inf
        index = int(cost.argmin())
        if not math.isfinite(cost[index]):
            return None
        return Pose(float(x[index]), float(y[index]), wrap(float(yaw[index])), sweep.stamp)

    def _surface_score(self, candidates, points, rays):
        errors = np.abs(self._surface_distances(*candidates.T, points))
        cost = np.minimum(.09, errors).mean(axis=1)
        if len(rays):
            # A free beam that passes through a wall contradicts a proposed
            # pose even if its endpoint happens to match a different wall.
            interior = self._surface_distances(*candidates.T, rays)
            cost += .4 * (interior < -.5 * self.grid.resolution).mean(axis=1)
        return cost, (errors <= .05).mean(axis=1)

    def _global_match(self, sweep, candidates, scores, margin, position_hint):
        """Resolve competing sites using surface alignment and clear ray interiors."""
        # A near tie on a 5 cm grid can be several metres apart in the room.
        # Compare distinct neighbourhoods after sub-cell alignment. If the
        # room is too repetitive to bound the work, do not publish a guess.
        pool = candidates[scores <= min(.16, scores.min() + .03)]
        if not len(pool) or len(pool) > 1000:
            return None
        pool = np.unique(pool, axis=0)
        points = self._matching_points(sweep, sector_degrees=2)
        rays = self._free_ray_points(points)
        coarse, _ = self._surface_score(pool, points, rays)
        peaks = []
        limit = coarse.min() + .02
        for i in coarse.argsort():
            if coarse[i] > limit:
                break
            q = pool[i]
            if all(self._distinct(q, p, .12, math.radians(8)) for p in peaks):
                peaks.append(q)
                if len(peaks) > 16:
                    return None
        poses = [self._refine_local(sweep, None, q, position_hint) for q in peaks]
        if not poses or None in poses:
            return None
        aligned = np.array([(p.x, p.y, p.yaw) for p in poses])
        cost, support = self._surface_score(aligned, points, rays)
        best = int(cost.argmin())
        if (cost[best] > .06 or support[best] < .48 or
                not self._unambiguous(aligned, cost, aligned[best], margin=max(.009, margin),
                                      distance=.15, angle=math.radians(10))):
            return None
        return poses[best]

    def match(self, sweep, prior=None, allow_global=True, global_margin=0.010, local_score_limit=0.115,
              odometry_supported=False, search_radius=0.25, angle_radius=math.radians(20), position_hint=None):
        points = self._matching_points(sweep)
        if len(points) < 30:
            return None
        # Keep angular coverage while making the search bounded.
        points = points[np.linspace(0, len(points) - 1, min(96, len(points)), dtype=int)]
        ray_points = self._free_ray_points(points)
        if prior is not None:
            local = self._local((prior.x, prior.y, prior.yaw), search_radius, angle_radius, 0.05, math.radians(5))
            scores, inliers = self._score(local, points, ray_points, robust=True)
            if len(scores):
                # A fresh prior is independent motion continuity evidence.
                # Penalize large jumps within the search window, but retain
                # the absolute scan-quality gate on the selected candidate.
                translation = np.linalg.norm(local[:, :2] - (prior.x, prior.y), axis=1)
                rotation = np.abs((local[:, 2] - prior.yaw + math.pi) % (2 * math.pi) - math.pi)
                ranked = scores + 0.04 * translation + 0.015 * rotation
                index = ranked.argmin()
                winner = local[index]
                if (scores[index] <= local_score_limit and inliers[index] >= 0.30 and
                        self._unambiguous(local, ranked, winner, margin=0.015)):
                    return self._refine_local(sweep, prior, winner)
                if odometry_supported:
                    # Reuse the same score evaluation for a narrower search
                    # supported by independently measured scan displacement.
                    nearby = (translation <= 0.15) & (rotation <= math.radians(10))
                    if np.any(nearby):
                        candidates, local_rank = local[nearby], ranked[nearby]
                        closest = local_rank.argmin()
                        winner = candidates[closest]
                        if (scores[nearby][closest] <= max(0.145, local_score_limit) and
                                inliers[nearby][closest] >= 0.30 and
                                self._unambiguous(local, ranked, winner, margin=0.015)):
                            return self._refine_local(sweep, prior, winner)
        if not allow_global:
            return None
        xy = self.global_xy
        if position_hint is not None:
            xy = xy[np.linalg.norm(xy - position_hint, axis=1) <= self.POSITION_HINT_RADIUS]
        if not len(xy):
            return None
        coarse = self._candidates(xy, np.radians(np.arange(-180, 180, 15)))
        scores = self._score(coarse, points, ray_points)
        seeds = []
        for index in scores.argsort():
            candidate = coarse[index]
            if all(self._distinct(candidate, seed) for seed in seeds):
                seeds.append(candidate)
                if len(seeds) == 16:
                    break
        if not seeds:
            return None
        refined = np.concatenate([self._local(seed, 0.2, math.radians(15), 0.05, math.radians(5)) for seed in seeds])
        if position_hint is not None:
            refined = refined[np.linalg.norm(refined[:, :2] - position_hint, axis=1) <= self.POSITION_HINT_RADIUS]
        if not len(refined):
            return None
        refined_scores = self._score(refined, points, ray_points)
        if not len(refined_scores) or refined_scores.min() > 0.16:
            return None
        return self._global_match(sweep, refined, refined_scores, global_margin, position_hint)

    def _unambiguous(self, candidates, scores, winner, margin=0.025, distance=.35, angle=math.radians(25)):
        best = scores.min()
        for i in scores.argsort():
            if scores[i] > best + margin:
                break
            if self._distinct(candidates[i], winner, distance, angle):
                return False
        return True

    def relative_motion(self, previous_sweep, sweep):
        """Point-to-line scan odometry, returning the new body pose in the old frame."""
        past = self._matching_points(previous_sweep, 2).astype(np.float32)
        current = self._matching_points(sweep, 2).astype(np.float32)
        if len(past) < 40 or len(current) < 40:
            return None
        left, right = np.roll(past, 1, axis=0), np.roll(past, -1, axis=0)
        tangent = right - left
        length = np.linalg.norm(tangent, axis=1)
        valid = ((length > 0.025) & (length < 0.55) &
                 (np.linalg.norm(past - left, axis=1) < 0.28) &
                 (np.linalg.norm(past - right, axis=1) < 0.28))
        reference, tangent = past[valid], tangent[valid]
        if len(reference) < 30:
            return None
        normal = np.column_stack((-tangent[:, 1], tangent[:, 0])) / length[valid, None]
        offset = np.zeros(2)
        heading = 0.0
        for _ in range(5):
            cosine, sine = math.cos(heading), math.sin(heading)
            rotation = np.array([[cosine, -sine], [sine, cosine]])
            transformed = (current @ rotation.T + offset).astype(np.float32)
            # At most 180 angular bins. Subtract first to avoid subtracting two
            # nearly equal float32 norms when matching millimetre-scale motion.
            d2 = ((transformed[:, None, 0] - reference[:, 0]) ** 2 +
                  (transformed[:, None, 1] - reference[:, 1]) ** 2)
            indices = d2.argmin(axis=1)
            min_d2 = d2[np.arange(len(transformed)), indices]
            valid = min_d2 < 0.25 ** 2
            if np.count_nonzero(valid) < max(25, len(current) * 0.35):
                return None
            q = transformed[valid]
            r, n = reference[indices[valid]], normal[indices[valid]]
            residual = (n * (q - r)).sum(axis=1)
            keep = np.abs(residual) <= max(0.018, np.quantile(np.abs(residual), 0.75))
            q, n, residual = q[keep], n[keep], residual[keep]
            if len(residual) < 25:
                return None
            jacobian = np.column_stack((n[:, 0], n[:, 1], n[:, 1] * q[:, 0] - n[:, 0] * q[:, 1]))
            j64 = jacobian.astype(np.float64, copy=False)
            r64 = residual.astype(np.float64, copy=False)
            jtj = j64.T @ j64
            eigvals = np.linalg.eigvalsh(jtj)
            if eigvals[0] <= 0 or eigvals[2] <= 0:
                return None
            s_min, s_max = math.sqrt(float(eigvals[0])), math.sqrt(float(eigvals[2]))
            if s_min < max(0.5, s_max * 0.07):
                return None
            delta = np.linalg.solve(jtj, -(j64.T @ r64))
            angle = float(delta[2])
            cosine, sine = math.cos(angle), math.sin(angle)
            offset = np.array([[cosine, -sine], [sine, cosine]]) @ offset + delta[:2]
            heading += angle
            if math.hypot(*delta[:2]) < 0.002 and abs(angle) < 0.002:
                break
        if np.linalg.norm(offset) > 0.25 or abs(heading) > 0.45 or np.sqrt(np.mean(residual ** 2)) > 0.045:
            return None
        return float(offset[0]), float(offset[1]), heading

    def track(self, sweep, previous, previous_sweep):
        """Fuse measured scan displacement with a fresh absolute map match."""
        pose, _ = self.track_quality(sweep, previous, previous_sweep)
        return pose

    def track_quality(self, sweep, previous, previous_sweep, last_absolute=None,
                      nav_active=False, nav_moving=False, inertial_distance=0.0):
        """Allow a short, measured odometry bridge between good map matches."""
        if previous_sweep is None:
            pose = self.match(sweep, previous, allow_global=False, local_score_limit=0.16)
            return pose, pose is not None
        delta = self.relative_motion(previous_sweep, sweep)
        predicted = previous
        if delta is not None:
            dx, dy, yaw = delta
            cosine, sine = math.cos(previous.yaw), math.sin(previous.yaw)
            predicted = Pose(previous.x + dx * cosine - dy * sine,
                             previous.y + dx * sine + dy * cosine,
                             wrap(previous.yaw + yaw), sweep.stamp)
        measured = self.match(sweep, predicted, allow_global=False, odometry_supported=delta is not None)
        if measured is None or (math.dist((predicted.x, predicted.y), (measured.x, measured.y)) > 0.22 or
                                abs(wrap(measured.yaw - predicted.yaw)) > math.radians(20)):
            cell = self.grid.cell(predicted.x, predicted.y)
            if nav_active:
                if delta is not None and last_absolute is not None:
                    step_dist = math.hypot(delta[0], delta[1])
                    if (0 < sweep.stamp - last_absolute.stamp <= 12.0 and
                            0 < sweep.stamp - previous_sweep.stamp <= 0.50 and
                            inertial_distance + step_dist <= 2.5 and
                            self.grid.in_bounds(cell) and self.position_mask[cell[1], cell[0]] and
                            self.grid.cells[cell[1], cell[0]] != '#'):
                        return predicted, False
                elif delta is None and not nav_moving and last_absolute is not None:
                    if (0 < sweep.stamp - last_absolute.stamp <= 12.0 and
                            0 < sweep.stamp - previous_sweep.stamp <= 0.50 and
                            inertial_distance <= 2.5):
                        return Pose(previous.x, previous.y, previous.yaw, sweep.stamp), False
                return None, False
            if (delta is not None and last_absolute is not None and
                    0 < sweep.stamp - last_absolute.stamp <= 0.65 and
                    0 < sweep.stamp - previous_sweep.stamp <= 0.40 and
                    math.dist((predicted.x, predicted.y), (last_absolute.x, last_absolute.y)) <= 0.28 and
                    abs(wrap(predicted.yaw - last_absolute.yaw)) <= math.radians(28) and
                    self.grid.in_bounds(cell) and self.position_mask[cell[1], cell[0]]):
                return predicted, False
            return None, False
        # ICP captures sub-cell motion. The absolute scan match corrects drift
        # without forcing every 5 cm / 5 degree quantisation jump into control.
        gain = 0.12 if delta is not None else 0.35
        yaw_error = wrap(measured.yaw - predicted.yaw)
        filtered = Pose(predicted.x + gain * (measured.x - predicted.x),
                        predicted.y + gain * (measured.y - predicted.y),
                        wrap(predicted.yaw + gain * yaw_error), sweep.stamp)
        cell = self.grid.cell(filtered.x, filtered.y)
        pose = filtered if self.grid.in_bounds(cell) and self.position_mask[cell[1], cell[0]] else measured
        return pose, True


class ConfirmedObstacleHits:
    """Consecutive scan observations used by the existing map obstacle overlay."""
    def __init__(self, grid):
        self.grid = grid
        self.observed = np.full(grid.cells.shape, -math.inf)
        self.last_hits = np.zeros(grid.cells.shape, dtype=np.uint8)
        self.earlier_hits = self.last_hits.copy()
        self.neighbourhood = np.ones((3, 3), dtype=np.uint8)

    def reset(self):
        self.observed.fill(-math.inf)
        self.last_hits.fill(0)
        self.earlier_hits.fill(0)

    def _cells(self, points, pose):
        cosine, sine = math.cos(pose.yaw), math.sin(pose.yaw)
        world = np.column_stack((pose.x + cosine * points[:, 0] - sine * points[:, 1],
                                 pose.y + sine * points[:, 0] + cosine * points[:, 1]))
        cells = np.floor((world - self.grid.origin) / self.grid.resolution).astype(int)
        valid = ((cells[:, 0] >= 0) & (cells[:, 0] < self.grid.width) &
                 (cells[:, 1] >= 0) & (cells[:, 1] < self.grid.height))
        return cells[valid].T

    def record(self, points, pose, stamp):
        x, y = self._cells(points, pose)
        hits = np.zeros_like(self.last_hits)
        hits[y, x] = 1
        recent = cv2.dilate(self.last_hits | self.earlier_hits, self.neighbourhood)
        self.observed[(hits != 0) & (recent != 0)] = stamp
        self.earlier_hits, self.last_hits = self.last_hits, hits
        return hits

    def update(self, points, pose, stamp):
        self.record(points, pose, stamp)
        return stamp - self.observed <= 0.75


class PlanningObstacleMemory(ConfirmedObstacleHits):
    """Remember close, confirmed hits in map coordinates across blind sectors."""
    RANGE_M = LOCAL_PLANNING_RANGE_M

    def __init__(self, grid, sensor_offset):
        super().__init__(grid)
        self.sensor_offset = np.asarray(sensor_offset)
        self.clear_sweeps = self.last_hits.copy()

    def reset(self):
        super().reset()
        self.clear_sweeps.fill(0)

    def planning_hits(self, hits, pose):
        yy, xx = np.ogrid[:self.grid.height, :self.grid.width]
        x = self.grid.origin[0] + (xx + 0.5) * self.grid.resolution - pose.x
        y = self.grid.origin[1] + (yy + 0.5) * self.grid.resolution - pose.y
        return hits & (x * x + y * y <= self.RANGE_M ** 2)

    def update(self, points, pose, persist):
        near = np.linalg.norm(points, axis=1) <= self.RANGE_M
        hits = self.record(points[near], pose, pose.stamp)

        # Only rays passing through a remembered cell supply evidence that it
        # opened up. Missing returns or rear occlusion supply no such evidence.
        if np.any(np.isfinite(self.observed)):
            ray_points = points[::2] if len(points) > 360 else points
            rays = (ray_points - self.sensor_offset).astype(np.float32, copy=False)
            lengths = np.linalg.norm(rays, axis=1)
            keep_rays = lengths > 0.17
            if np.any(keep_rays):
                rays = rays[keep_rays]
                lengths = lengths[keep_rays]
                directions = rays / lengths[:, None]
                steps = np.arange(0.05, self.RANGE_M, self.grid.resolution * 0.75, dtype=np.float32)
                max_step = np.minimum(lengths - 0.12, self.RANGE_M)
                ray_idx, step_idx = np.nonzero(steps[None, :] < max_step[:, None])
                if len(ray_idx):
                    offset32 = self.sensor_offset.astype(np.float32)
                    samples = directions[ray_idx] * steps[step_idx, None] + offset32
                    if np.any(self.sensor_offset != 0):
                        samples = samples[np.einsum('ij,ij->i', samples, samples) <= self.RANGE_M ** 2]
                    x, y = self._cells(samples, pose)
                    clear = np.zeros_like(hits, dtype=bool)
                    clear[y, x] = True
                    clear &= cv2.dilate(hits, self.neighbourhood) == 0
                    clear &= np.isfinite(self.observed)
                    self.clear_sweeps[~clear] = 0
                    self.clear_sweeps[clear] += 1
                    self.observed[self.clear_sweeps >= 4] = -math.inf
                else:
                    self.clear_sweeps.fill(0)
            else:
                self.clear_sweeps.fill(0)
        else:
            self.clear_sweeps.fill(0)
        if not persist:
            self.observed[pose.stamp - self.observed > 0.75] = -math.inf
        return np.isfinite(self.observed)


class LiveLocalization:
    """Run matching outside the chassis writer; reject expired scans and ambiguous matches."""
    def __init__(self, lidar, matcher, radius=None, max_speed_mm_s=None, braking_distance=None,
                 report=print, initial_pose=None, diagnostic_reference=None,
                 navigation_grid=None, self_echoes=()):
        self.lidar, self.matcher = lidar, matcher
        self.radius, self.max_speed, self.braking_distance = radius, max_speed_mm_s, braking_distance
        self.report = report
        self.initial_pose = initial_pose
        self.diagnostic_reference = diagnostic_reference
        self.navigation_grid = navigation_grid if navigation_grid is not None else matcher.grid
        self.self_echoes = tuple(self_echoes)
        self.lock = Lock()
        self.stopping = Event()
        self.latest = None
        self.latest_grid = None
        self.latest_obstacles = []
        self.latest_observed_points = np.empty((0, 2))
        self.latest_quality = 'unavailable'
        self.reset_request = None
        self.safety_cache = None
        self.radar_cache = None
        self.nav_active = False
        self.nav_moving = False
        self.obstacle_roi = self._build_obstacle_roi()
        self.thread = Thread(target=self.run, name='lidar-localization', daemon=True)

    def set_navigation_state(self, active, moving=False):
        with self.lock:
            self.nav_active = bool(active)
            self.nav_moving = bool(moving)

    def quality(self):
        with self.lock:
            q = self.latest_quality
        return q if self.pose() is not None else 'unavailable'

    def reset(self, seed=None):
        with self.lock:
            self.reset_request = (True, seed)
            self.latest = None
            self.latest_grid = None
            self.latest_obstacles = []
            self.latest_observed_points = np.empty((0, 2))
            self.latest_quality = 'unavailable'

    def _build_obstacle_roi(self):
        h, w = self.navigation_grid.cells.shape
        in_activity = (self.navigation_grid.center_mask.copy()
                       if self.navigation_grid.center_mask is not None
                       else (self.navigation_grid.cells == '.'))
        dist_to_activity = cv2.distanceTransform((~in_activity).astype(np.uint8),
                                                 cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * self.navigation_grid.resolution
        static_slice = self.matcher.grid.cells[:h, :w]
        if static_slice.shape != (h, w):
            static_occ = np.zeros((h, w), dtype=bool)
            sh, sw = static_slice.shape
            static_occ[:sh, :sw] = static_slice == '#'
        else:
            static_occ = static_slice == '#'
        dist_to_static = cv2.distanceTransform((~static_occ).astype(np.uint8),
                                               cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * self.navigation_grid.resolution
        return (in_activity | (dist_to_activity <= 0.12)) & (dist_to_static > 0.14)

    def _extract_obstacles(self, active_hits, pose):
        detected = (active_hits & self.obstacle_roi).astype(np.uint8)
        if not np.any(detected):
            return []
        clustered = cv2.dilate(detected, np.ones((3, 3), dtype=np.uint8))
        count, labels = cv2.connectedComponents(clustered, connectivity=8)
        origin_x, origin_y = self.navigation_grid.origin
        res = self.navigation_grid.resolution
        boxes = []
        for label in range(1, count):
            iy, ix = np.nonzero((labels == label) & (detected != 0))
            if len(ix) == 0:
                continue
            min_x = origin_x + float(ix.min()) * res
            max_x = origin_x + float(ix.max() + 1) * res
            min_y = origin_y + float(iy.min()) * res
            max_y = origin_y + float(iy.max() + 1) * res
            cx, cy = (min_x + max_x) / 2, (min_y + max_y) / 2
            half_w = max(0.06, (max_x - min_x) / 2)
            half_h = max(0.06, (max_y - min_y) / 2)
            dist = math.hypot(cx - pose.x, cy - pose.y)
            boxes.append((dist, {
                'minX': round(cx - half_w, 3),
                'minY': round(cy - half_h, 3),
                'maxX': round(cx + half_w, 3),
                'maxY': round(cy + half_h, 3),
            }))
        boxes.sort(key=lambda item: item[0])
        return [box for _, box in boxes[:32]]

    def start(self):
        self.thread.start()

    def close(self):
        self.stopping.set()
        if self.thread.ident is not None:
            self.thread.join(timeout=3)

    def run(self):
        previous = None
        previous_sweep = None
        memory = PlanningObstacleMemory(self.navigation_grid, (self.matcher.sensor_x, self.matcher.sensor_y))
        map_history = ConfirmedObstacleHits(self.navigation_grid)
        previous_hits = None
        previous_map_hits = None
        obstacles = None
        obstacle_boxes = []
        pending_global = None
        global_confirmations = 0
        stable_matches = 0
        last_absolute = None
        last_tracked_pose = None
        inertial_distance = 0.0
        local_retry_until = 0.0
        stamp = None
        initial_pose = self.initial_pose
        position_hint = None
        last_report = float('-inf')
        while not self.stopping.wait(0.02):
            sweep = self.lidar.scan()
            if sweep is None or sweep.stamp == stamp:
                continue
            stamp = sweep.stamp
            raw_sweep = sweep
            sweep = self._without_self_echoes(raw_sweep)
            with self.lock:
                nav_active, nav_moving = self.nav_active, self.nav_moving
                pending_reset = self.reset_request
                self.reset_request = None
            if pending_reset is not None:
                _, seed = pending_reset
                previous = None
                previous_sweep = None
                stable_matches = 0
                last_absolute = None
                last_tracked_pose = None
                inertial_distance = 0.0
                local_retry_until = 0.0
                pending_global = None
                global_confirmations = 0
                obstacles = None
                obstacle_boxes = []
                previous_hits = None
                previous_map_hits = None
                memory.reset()
                map_history.reset()
                initial_pose = tuple(map(float, seed)) if seed is not None and len(seed) == 3 else None
                position_hint = tuple(map(float, seed)) if seed is not None and len(seed) == 2 else None
            absolute = False
            if previous is not None and stamp - previous.stamp > 0.9:
                previous = None
                previous_sweep = None
                stable_matches = 0
            try:
                if initial_pose is not None:
                    previous = Pose(*initial_pose, sweep.stamp)
                    initial_pose = None
                    previous_sweep = None
                tracked, absolute = (self.matcher.track_quality(
                    sweep, previous, previous_sweep, last_absolute if stable_matches >= 3 else None,
                    nav_active=nav_active, nav_moving=nav_moving, inertial_distance=inertial_distance)
                    if previous is not None else (None, False))
                if tracked is not None:
                    if absolute:
                        inertial_distance = 0.0
                        stable_matches += 1
                        if stable_matches >= 3:
                            last_absolute = tracked
                            local_retry_until = stamp + 2.5
                    elif previous is not None:
                        inertial_distance += math.dist((tracked.x, tracked.y), (previous.x, previous.y))
                    previous = tracked
                    last_tracked_pose = tracked
                    pending_global = None
                    global_confirmations = 0
                else:
                    previous = None
                    stable_matches = 0
                    memory.reset()
                    map_history.reset()
                    # While actively navigating, never run global search that
                    # could teleport the car to a look-alike region behind walls.
                    # Only attempt bounded local re-locking around the anchored pose.
                    if nav_active and (last_tracked_pose is not None or last_absolute is not None):
                        anchors = []
                        if last_tracked_pose is not None:
                            anchors.append(last_tracked_pose)
                        if last_absolute is not None and (
                                not anchors or math.dist((last_absolute.x, last_absolute.y),
                                                         (anchors[0].x, anchors[0].y)) > 0.08 or
                                abs(wrap(last_absolute.yaw - anchors[0].yaw)) > math.radians(10)):
                            anchors.append(last_absolute)
                        for anchor in anchors:
                            recovered = self.matcher.match(
                                sweep, anchor, allow_global=False, local_score_limit=0.145,
                                search_radius=0.45, angle_radius=math.radians(35))
                            if recovered is not None:
                                previous = recovered
                                stable_matches = 1
                                inertial_distance = 0.0
                                break
                        candidate = None
                        pending_global = None
                        global_confirmations = 0
                    # Try the last confirmed neighbourhood briefly before a
                    # costly global search. A recovered fix still needs three
                    # consecutive absolute scan matches before publication.
                    elif last_absolute is not None and stamp <= local_retry_until:
                        previous = self.matcher.match(sweep, last_absolute, allow_global=False,
                                                      local_score_limit=0.16)
                        if previous is not None:
                            stable_matches = 1
                            inertial_distance = 0.0
                        candidate = None
                    else:
                        last_absolute = None
                        last_tracked_pose = None
                        inertial_distance = 0.0
                        candidate = self.matcher.match(sweep, global_margin=0.003, position_hint=position_hint)
                    # Only accumulate a weak global hypothesis; five distinct,
                    # agreeing rotations must support it before a fresh local
                    # scan can publish a new fix.
                    if pending_global is not None and stamp - pending_global.stamp > 1.5:
                        pending_global = None
                        global_confirmations = 0
                    if candidate is not None:
                        if (pending_global is not None and
                                math.dist((candidate.x, candidate.y), (pending_global.x, pending_global.y)) <= 0.25 and
                                abs(wrap(candidate.yaw - pending_global.yaw)) <= math.radians(15)):
                            global_confirmations += 1
                        else:
                            global_confirmations = 1
                        pending_global = candidate
                        if global_confirmations >= 5:
                            latest = self.lidar.scan()
                            if latest is not None and latest.stamp > candidate.stamp:
                                raw_sweep = latest
                                sweep = self._without_self_echoes(raw_sweep)
                                previous = self.matcher.match(sweep, candidate, allow_global=False)
                                stable_matches = 1 if previous is not None else 0
                                stamp = sweep.stamp
                            else:
                                # Re-evaluate the candidate against the next
                                # fresh rotation, without exposing a seed as a fix.
                                initial_pose = (candidate.x, candidate.y, candidate.yaw)
                            pending_global = None
                            global_confirmations = 0
                if previous is not None and self.radius is not None:
                    points = self.safety_points(raw_sweep)
                    active_hits = memory.planning_hits(memory.update(points, previous, persist=nav_active), previous)
                    if previous_hits is None or not np.array_equal(active_hits, previous_hits):
                        iy, ix = np.nonzero(active_hits)
                        obstacles = self.navigation_grid.with_obstacle_cells(np.column_stack((ix, iy)))
                        previous_hits = active_hits
                    # The overlay retains the original full scan range and
                    # short-lived confirmations, independent of navigation memory.
                    map_hits = map_history.update(points, previous, stamp)
                    if previous_map_hits is None or not np.array_equal(map_hits, previous_map_hits):
                        obstacle_boxes = self._extract_obstacles(map_hits, previous)
                        previous_map_hits = map_hits
                else:
                    obstacles = None
                    obstacle_boxes = []
                    previous_hits = None
                    previous_map_hits = None
                    if previous is None:
                        memory.reset()
                        map_history.reset()
            except Exception as exc:
                self.report(f'Localization failed: {exc}')
                previous = None
                absolute = False
                stable_matches = 0
                last_absolute = None
                last_tracked_pose = None
                inertial_distance = 0.0
                local_retry_until = 0.0
                pending_global = None
                global_confirmations = 0
                obstacles = None
                obstacle_boxes = []
                previous_hits = None
                previous_map_hits = None
                memory.reset()
                map_history.reset()
            previous_sweep = sweep if previous is not None else None
            with self.lock:
                # Discard an in-flight match if a new reset arrived during it.
                if self.reset_request is not None:
                    continue
                # A cold or reacquired pose must remain valid over successive
                # fresh local matches before external consumers can move.
                self.latest = previous if stable_matches >= 3 else None
                self.latest_grid = obstacles if stable_matches >= 3 else None
                self.latest_obstacles = obstacle_boxes if stable_matches >= 3 else []
                if stable_matches >= 3:
                    recent = ((stamp - memory.observed <= 1.5) &
                              (self.navigation_grid.cells != '#'))
                    iy, ix = np.nonzero(recent)
                    self.latest_observed_points = ((np.column_stack((ix, iy)) + 0.5) *
                                                   self.navigation_grid.resolution + self.navigation_grid.origin)
                else:
                    self.latest_observed_points = np.empty((0, 2))
                self.latest_quality = ('absolute' if absolute else 'bridged') if (
                    previous is not None and stable_matches >= 3) else 'unavailable'
                if self.latest is not None:
                    position_hint = None
            if self.diagnostic_reference and stamp - last_report >= 1:
                result = 'unavailable' if previous is None else (
                    f'x={previous.x:.3f} y={previous.y:.3f} '
                    f'yaw_deg={math.degrees(previous.yaw):.1f}')
                self.report(f'Localization ({self.diagnostic_reference}): {result}')
                last_report = stamp

    def pose(self):
        with self.lock:
            pose = self.latest
        if pose is None or self.lidar.scan() is None or not 0 <= time.monotonic() - pose.stamp <= 1.0:
            return None
        return pose

    def obstacle_map(self):
        with self.lock:
            pose, grid = self.latest, self.latest_grid
        if pose is None or self.lidar.scan() is None or not 0 <= time.monotonic() - pose.stamp <= 1.0:
            return None
        return grid

    def obstacles(self):
        with self.lock:
            pose, boxes = self.latest, self.latest_obstacles
        if pose is None or self.lidar.scan() is None or not 0 <= time.monotonic() - pose.stamp <= 1.0:
            return []
        return list(boxes)

    def observed_obstacles(self):
        with self.lock:
            return self.latest_observed_points

    def _without_self_echoes(self, sweep):
        if not self.self_echoes:
            return sweep
        # Ignore only the narrow, calibrated signatures of the fixed
        # mounting hardware. Every other return remains an observation.
        points = tuple(point for point in sweep.points if not any(
            lo <= point.angle_degrees <= hi and near <= point.distance_mm <= far
            for lo, hi, near, far in self.self_echoes))
        return replace(sweep, points=points)

    def safety_points(self, sweep):
        with self.lock:
            cached = self.safety_cache
        if cached is not None and cached[0] is sweep:
            return cached[1]
        original = sweep
        sweep = self._without_self_echoes(sweep)
        points = self.matcher.robot_points(sweep, minimum_distance=0.0)
        with self.lock:
            self.safety_cache = (original, points)
        return points

    def obstacle_clear(self, pose, bearing, speed):
        if self.radius is None:
            return False
        sweep = self.lidar.scan()
        if sweep is None:
            return False
        points = self.safety_points(sweep)
        if len(points) < 30:
            return False
        forward, left = np.cos(bearing), np.sin(bearing)
        longitudinal = points[:, 0] * forward + points[:, 1] * left
        lateral = -points[:, 0] * left + points[:, 1] * forward
        if abs(wrap(bearing)) < 0.15:
            angles = np.arctan2(lateral, longitudinal)
            # Missing returns down long open corridors are tolerated as long as we
            # have reasonable forward angular coverage, while any close hit still stops.
            covered = sum(np.any((angles >= a) & (angles < b)) for a, b in zip(
                np.radians([-45, -30, -15, 0, 15, 30]), np.radians([-30, -15, 0, 15, 30, 45])))
            front_count = int(np.count_nonzero((angles >= math.radians(-45)) & (angles <= math.radians(45))))
            if covered < 2 and front_count < 5:
                return False
        fraction = min(1.0, max(0.0, speed / 100))
        limit = 0.12 + min(0.06, self.braking_distance) * fraction + (self.max_speed / 1000) * fraction * 0.08
        corridor_half_width = 0.12
        in_corridor = (longitudinal >= -0.02) & (longitudinal <= limit) & (np.abs(lateral) <= corridor_half_width)
        front_arc_close = (longitudinal > 0.0) & (np.hypot(longitudinal, lateral) <= 0.12)
        return not np.any(in_corridor | front_arc_close)

    def radar_sectors(self):
        sweep = self.lidar.scan()
        if sweep is None:
            return {}
        with self.lock:
            cached = self.radar_cache
        if cached is not None and cached[0] is sweep:
            return cached[1]
        readings = sector_distances(self._without_self_echoes(sweep).points)
        with self.lock:
            self.radar_cache = (sweep, readings)
        return readings

    def direction_clearances(self, pose):
        if self.radius is None:
            return {}
        sweep = self.lidar.scan()
        if sweep is None:
            return {}
        points = self.safety_points(sweep)
        if len(points) < 30:
            return {}
        result = {}
        for deg in range(-165, 181, 15):
            bearing = math.radians(deg)
            forward, left = math.cos(bearing), math.sin(bearing)
            longitudinal = points[:, 0] * forward + points[:, 1] * left
            lateral = -points[:, 0] * left + points[:, 1] * forward
            hits = (longitudinal > 0.0) & (np.abs(lateral) <= 0.12)
            result[deg] = float(min(PlanningObstacleMemory.RANGE_M, longitudinal[hits].min())) if np.any(hits) else PlanningObstacleMemory.RANGE_M
        return result

    def rotation_clear(self, pose, speed):
        if self.radius is None:
            return False
        sweep = self.lidar.scan()
        if sweep is None:
            return False
        points = self.safety_points(sweep)
        if len(points) < 30:
            return False
        angles = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
        sectors = np.histogram(angles, bins=np.arange(-180, 181, 30))[0]
        # The calibrated rear mounting and vehicle components can occlude up to
        # four rear sectors; the circular footprint and inflated map still govern rotation.
        if np.count_nonzero(sectors) < 7:
            return False
        return not np.any(np.hypot(points[:, 0], points[:, 1]) <= min(self.radius, 0.12))
