"""Bounded, opt-in Astra+ depth acquisition and navigation shadow observations."""

from dataclasses import dataclass
from collections import deque
import json
import math
from multiprocessing import get_context
from pathlib import Path
from threading import Event, Thread
import time

import cv2
import numpy as np


DEPTH_WIDTH, DEPTH_HEIGHT = 640, 480
SAMPLE_STEP = 2
MAX_FRAME_AGE = 0.25
MAX_POSE_SKEW = 0.20
MAX_OBSERVATION_AGE = 0.75


@dataclass(frozen=True)
class DepthSettings:
    fps: int
    rotation: np.ndarray
    translation: np.ndarray
    vehicle_height: float

    @classmethod
    def from_config(cls, config):
        mount = config['camera_to_base']
        rotation = np.asarray(mount['rotation'], dtype=float).reshape(3, 3)
        translation = np.asarray(mount['translation_m'], dtype=float).reshape(3)
        height = float(config['vehicle_height_m'])
        fps = config.get('depth_fps', 15)
        if (not np.isfinite(rotation).all() or not np.isfinite(translation).all()
                or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-4)
                or not np.isclose(np.linalg.det(rotation), 1, atol=1e-4)
                or not 0.05 <= height <= 1.0 or not 0 < translation[2] <= 1.0
                or type(fps) is not int or fps not in (10, 15, 30)):
            raise ValueError('Depth assistance requires measured optical-to-base calibration')
        return cls(fps, rotation, translation, height)


def depth_settings(path):
    if not path:
        return None
    config = json.loads(Path(path).read_text(encoding='utf-8'))
    settings = config.get('depth_assist')
    return DepthSettings.from_config(settings) if settings is not None else None


@dataclass(frozen=True)
class DepthFrame:
    pixels: np.ndarray
    stamp: float
    scale_mm: float
    calibration: tuple


class DepthMailbox:
    """One sampled frame, requested on demand. Never wait in the RGB producer."""

    def __init__(self):
        ctx = get_context('spawn')
        self.requested = ctx.Event()
        self.lock = ctx.Lock()
        self.pixels = ctx.RawArray('H', DEPTH_WIDTH * DEPTH_HEIGHT // SAMPLE_STEP ** 2)
        # fx, fy, cx, cy, then OpenCV's eight distortion coefficients.
        self.calibration = ctx.RawArray('d', 12)
        self.stamp = ctx.Value('d', 0, lock=False)
        self.scale_mm = ctx.Value('d', 0, lock=False)
        self.device_stamp = None

    def request(self):
        self.requested.set()

    def publish(self, frame, params, now):
        if not self.requested.is_set() or frame is None:
            return
        sensor_stamp = frame.get_timestamp()
        if sensor_stamp == self.device_stamp:
            return
        intrinsic, distortion = params.depth_intrinsic, params.depth_distortion
        if (frame.get_width(), frame.get_height(), intrinsic.width, intrinsic.height) != (
                DEPTH_WIDTH, DEPTH_HEIGHT, DEPTH_WIDTH, DEPTH_HEIGHT):
            raise ValueError('Unexpected native Astra+ depth resolution')
        values = tuple(float(getattr(intrinsic, key)) for key in ('fx', 'fy', 'cx', 'cy'))
        values += tuple(float(getattr(distortion, key))
                        for key in ('k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6'))
        scale = float(frame.get_depth_scale())
        if not all(math.isfinite(value) for value in values) or min(values[:2]) <= 0 or not 0 < scale <= 10:
            raise ValueError('Invalid Astra+ native depth calibration')
        if not self.lock.acquire(False):
            return
        try:
            raw = np.frombuffer(frame.get_data(), dtype='<u2').reshape(DEPTH_HEIGHT, DEPTH_WIDTH)
            np.frombuffer(self.pixels, dtype=np.uint16)[:] = raw[::SAMPLE_STEP, ::SAMPLE_STEP].ravel()
            self.calibration[:] = values
            self.scale_mm.value, self.stamp.value = scale, now
            self.device_stamp = sensor_stamp
            self.requested.clear()
        finally:
            self.lock.release()

    def read(self, after, now):
        if not self.lock.acquire(False):
            return None
        try:
            stamp = self.stamp.value
            if stamp <= after or not 0 <= now - stamp <= MAX_FRAME_AGE:
                return None
            pixels = np.frombuffer(self.pixels, dtype=np.uint16).reshape(
                DEPTH_HEIGHT // SAMPLE_STEP, DEPTH_WIDTH // SAMPLE_STEP).copy()
            return DepthFrame(pixels, stamp, self.scale_mm.value, tuple(self.calibration))
        finally:
            self.lock.release()


class DepthProjector:
    """Extract supported collision-height cells from native (unaligned) depth."""

    CELL_M = 0.05
    RANGE_M = 2.5
    MIN_DEPTH_M = 0.6
    MIN_HEIGHT_M = 0.025

    def __init__(self, settings):
        self.settings = settings
        self.translation = settings.translation.astype(np.float32)
        self.calibration = self.rays = None

    def project(self, frame):
        if self.calibration != frame.calibration:
            fx, fy, cx, cy, *distortion = frame.calibration
            camera_matrix = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]])
            v, u = np.indices(frame.pixels.shape, dtype=np.float32)
            uv = np.stack((u, v), axis=-1).reshape(-1, 1, 2) * SAMPLE_STEP
            rays = cv2.undistortPoints(uv, camera_matrix, np.asarray(distortion)).reshape(-1, 2)
            self.rays = np.einsum('ij,kj->ik', np.column_stack((rays, np.ones(len(rays)))),
                                  self.settings.rotation).astype(np.float32)
            if not np.isfinite(self.rays).all():
                raise ValueError('Invalid undistorted depth rays')
            self.calibration = frame.calibration
        depth = frame.pixels.ravel().astype(np.float32) * (frame.scale_mm / 1000)
        valid = (depth >= self.MIN_DEPTH_M) & (depth <= self.RANGE_M)
        if np.count_nonzero(valid) < 100:
            return np.empty((0, 2)), False
        points = self.rays[valid] * depth[valid, None] + self.translation
        range_squared = points[:, 0] ** 2 + points[:, 1] ** 2
        hit = ((points[:, 0] > 0) & (range_squared <= self.RANGE_M ** 2)
               & (points[:, 2] >= self.MIN_HEIGHT_M)
               & (points[:, 2] <= self.settings.vehicle_height + 0.02))
        cells = np.floor(points[hit, :2] / self.CELL_M).astype(int)
        # Three independent sampled pixels in a 5 cm cell reject single-pixel
        # speckles. A separate temporal check confirms distinct depth frames.
        bins = int(self.RANGE_M / self.CELL_M) + 1
        indices = cells[:, 0] * (2 * bins) + cells[:, 1] + bins
        counts = np.bincount(indices, minlength=2 * bins ** 2)
        supported = np.flatnonzero(counts >= 3)
        x, y = supported // (2 * bins), supported % (2 * bins) - bins
        return (np.column_stack((x, y)) + 0.5) * self.CELL_M, True


class DepthEvidence:
    """Positive depth observations in the existing grid, independent of lidar rays."""

    def __init__(self):
        self.previous = None
        self.stamp = 0.0

    def update(self, points, stamp, pose, grid):
        if stamp <= self.stamp:
            return np.empty((0, 2), dtype=int)
        if pose is None or abs(pose.stamp - stamp) > MAX_POSE_SKEW:
            self.reset()
            return np.empty((0, 2), dtype=int)
        cosine, sine = math.cos(pose.yaw), math.sin(pose.yaw)
        world = points @ np.array([[cosine, sine], [-sine, cosine]]) + (pose.x, pose.y)
        cells = np.floor((world - grid.origin) / grid.resolution).astype(int)
        valid = ((cells[:, 0] >= 0) & (cells[:, 0] < grid.width) &
                 (cells[:, 1] >= 0) & (cells[:, 1] < grid.height))
        x, y = cells[valid].T
        current = np.zeros(grid.cells.shape, dtype=np.uint8)
        current[y, x] = 1
        confirmed = np.zeros_like(current)
        if self.previous is not None and stamp - self.stamp <= 0.65:
            confirmed = current & cv2.dilate(self.previous, np.ones((3, 3), dtype=np.uint8))
        self.previous, self.stamp = current, stamp
        y, x = np.nonzero(confirmed)
        return np.column_stack((x, y))

    def reset(self):
        self.previous, self.stamp = None, 0.0


class DepthPoseBuffer:
    """Wait for delayed lidar poses using only compact, projected observations."""

    def __init__(self):
        self.pending = deque(maxlen=8)
        self.last_pose_stamp = -math.inf

    def offer(self, stamp, points):
        self.pending.append((stamp, points))

    def match(self, pose, now):
        expired = 0
        while self.pending and now - self.pending[0][0] > MAX_OBSERVATION_AGE:
            self.pending.popleft()
            expired += 1
        if pose is None or pose.stamp <= self.last_pose_stamp:
            return None, expired
        # Wait until the lidar pose catches up, instead of immediately mapping
        # current camera data against a substantially older published pose.
        candidates = [(abs(pose.stamp - stamp), index)
                      for index, (stamp, _) in enumerate(self.pending)
                      if stamp <= pose.stamp + 0.05 and abs(pose.stamp - stamp) <= MAX_POSE_SKEW]
        if not candidates:
            return None, expired
        _, index = min(candidates)
        for _ in range(index):
            self.pending.popleft()
        self.last_pose_stamp = pose.stamp
        return self.pending.popleft(), expired


class DepthAssist:
    """Pre-sample while idle, increase to 5 Hz when navigating; shadow only."""

    def __init__(self, mailbox, settings, pose_source, grid_source, report=print):
        self.mailbox, self.pose_source, self.grid_source = mailbox, pose_source, grid_source
        self.projector, self.evidence = DepthProjector(settings), DepthEvidence()
        self.pose_buffer = DepthPoseBuffer()
        self.report = report
        self.active, self.stopping = Event(), Event()
        self.thread = Thread(target=self.run, name='astra-depth-assist', daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.stopping.set()
        self.thread.join(timeout=2)

    def set_active(self, active):
        if active:
            self.active.set()
        else:
            self.active.clear()

    def run(self):
        stamp, next_request = 0., 0.
        started_window = time.monotonic()
        active = False
        frames = invalid = expired = paired = 0
        compute_ms, age_ms, skew_ms, pair_age_ms = [], [], [], []
        peak_cells, peak_world = 0, []
        while not self.stopping.wait(0.025):
            now = time.monotonic()
            requested_active = self.active.is_set()
            if now >= next_request or (requested_active and not active):
                self.mailbox.request()
                next_request = now + (0.2 if requested_active else 0.5)
            active = requested_active
            if now - started_window >= 5.:
                elapsed = now - started_window
                timing = (f'compute_p95_ms={np.percentile(compute_ms, 95):.1f} '
                          f'age_p95_ms={np.percentile(age_ms, 95):.1f}') if compute_ms else 'no valid timing'
                pairing = (f'pair_skew_p95_ms={np.percentile(skew_ms, 95):.1f} '
                           f'pair_age_p95_ms={np.percentile(pair_age_ms, 95):.1f}') if skew_ms else 'no pose pairs'
                self.report(f'Astra+ depth shadow: fps={frames / elapsed:.2f} invalid={invalid} '
                            f'paired={paired} expired={expired} additional_traversable_peak={peak_cells} '
                            f'{timing} {pairing} example_world_xy={peak_world}')
                started_window = now
                frames = invalid = expired = paired = 0
                compute_ms, age_ms, skew_ms, pair_age_ms = [], [], [], []
                peak_cells, peak_world = 0, []
            frame = self.mailbox.read(stamp, now)
            if frame is not None:
                stamp = frame.stamp
                frames += 1
                started = time.perf_counter()
                age_ms.append((now - stamp) * 1000)
                try:
                    points, valid = self.projector.project(frame)
                    if valid:
                        self.pose_buffer.offer(stamp, points)
                    else:
                        invalid += 1
                        self.evidence.reset()
                except Exception:
                    invalid += 1
                    self.evidence.reset()
                finally:
                    compute_ms.append((time.perf_counter() - started) * 1000)
            if not self.pose_buffer.pending:
                continue
            pose = self.pose_source()
            observation, dropped = self.pose_buffer.match(pose, time.monotonic())
            expired += dropped
            if observation is None:
                continue
            observed_at, points = observation
            grid = self.grid_source()
            if grid is None:
                self.evidence.reset()
                continue
            try:
                confirmed = self.evidence.update(points, observed_at, pose, grid)
                paired += 1
                skew_ms.append(abs(pose.stamp - observed_at) * 1000)
                pair_age_ms.append((time.monotonic() - observed_at) * 1000)
                x, y = confirmed.T
                additional = confirmed[grid.traversable[y, x]]
                if len(additional) > peak_cells:
                    peak_cells = len(additional)
                    peak_world = np.round((additional[:12] + 0.5) * grid.resolution + grid.origin, 2).tolist()
            except Exception:
                self.evidence.reset()
                invalid += 1
