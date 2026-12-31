"""Hardware-free runtime for the production PhoneService and navigation stack."""
from contextlib import ExitStack
import math
from threading import Lock
import time

import cv2
import numpy as np

from camera_tasks import SnapshotWriter
from motion_control import CommandInbox, MotionArbiter
from navigation import DEFAULT_PATROL_POINTS, GridMap, Navigator, Pose
from phone_mode import PhoneControl, PhoneService
from src.actions import Stop


# Default patrol loop inside the surveyed activity polygon.
SIMULATED_PATROL_POINTS = DEFAULT_PATROL_POINTS


class SimulatedChassis:
    def __init__(self, grid, initial=(5.5, 2.5, 0.0), clock=time.monotonic):
        self.grid, self.clock = grid, clock
        self.obstacles = grid
        self.x, self.y, self.yaw = initial
        if not grid.free(grid.cell(self.x, self.y)):
            raise ValueError('Simulation start must be in a free cell')
        self.velocity = (0, 0, 0)
        self.stamp = clock()
        self.lock = Lock()
        self.blocked = False
        self.localization_ready_at = self.stamp

    def _advance(self):
        now = self.clock()
        dt = min(max(now - self.stamp, 0), 0.1)
        self.stamp = now
        speed, direction, rotation = self.velocity
        angle = self.yaw + math.radians(90 - direction)
        distance = speed * dt / 1000
        goal = self.x + distance * math.cos(angle), self.y + distance * math.sin(angle)
        if not self.blocked and self.obstacles.segment_free((self.x, self.y), goal):
            self.x, self.y = goal
            self.yaw = math.atan2(math.sin(self.yaw - rotation * dt), math.cos(self.yaw - rotation * dt))
        else:
            self.velocity = (0, 0, 0)

    def execute(self, action):
        with self.lock:
            self._advance()
            self.velocity = action.generate_speed_setting()

    def pose(self):
        with self.lock:
            self._advance()
            return Pose(self.x, self.y, self.yaw, self.stamp)

    def localized_pose(self):
        with self.lock:
            if self.clock() < self.localization_ready_at:
                return None
            self._advance()
            return Pose(self.x, self.y, self.yaw, self.stamp)

    def reset_localization(self, seed=None):
        with self.lock:
            self.localization_ready_at = self.clock() + 2.0

    def obstacle_clear(self, pose, bearing, speed):
        # Simulated integration and planning already check the entire swept
        # segment against the exact obstacle grid. `blocked` models loss of
        # clearance evidence from an independent safety sensor.
        return not self.blocked and self.obstacles.free(self.obstacles.cell(pose.x, pose.y))

    def motion_clear(self, pose, action, horizon):
        return not self.blocked

    def obstacle_map(self):
        return self.obstacles

    def set_obstacles(self, points):
        with self.lock:
            self.obstacles = self.grid.with_obstacles(points)


class SimulatedCamera:
    def __init__(self, name, chassis):
        self.name, self.chassis = name, chassis

    def check_fresh(self):
        pass

    def read(self):
        pose = self.chassis.pose()
        color = (89, 60, 22) if self.name == 'astra' else (35, 73, 103)
        frame = np.full((360, 640, 3), color, dtype=np.uint8)
        cv2.rectangle(frame, (18, 18), (621, 341), (230, 230, 230), 2)
        for index, line in enumerate((f'SIMULATED CAMERA: {self.name.upper()}',
                                      f'Position: {pose.x:.2f}, {pose.y:.2f} m',
                                      time.strftime('%H:%M:%S'))):
            cv2.putText(frame, line, (32, 65 + 42 * index), cv2.FONT_HERSHEY_SIMPLEX,
                        0.75, (255, 255, 255), 2)
        return frame, time.monotonic()


class SimulatedLidar:
    def __init__(self, chassis):
        self.chassis = chassis
        self.cached = None
        self.stamp = 0
        self.lock = Lock()

    def status(self):
        with self.lock:
            if time.monotonic() - self.stamp < 0.25:
                return dict(self.cached)
            pose = self.chassis.pose()
            bearings = np.arange(0, 360, 10)
            ranges = self.chassis.obstacle_map().raycast(pose, -np.radians(bearings))
            if self.chassis.blocked:
                ranges[0] = 0.12
            def sector(angle):
                indices = abs((bearings - angle + 180) % 360 - 180) <= 30
                return round(float(ranges[indices].min()) * 1000)
            self.cached = {'status': 'scanning', 'health': 'OK', 'points': len(bearings),
                           'nearest_mm': round(float(ranges.min()) * 1000), 'front_nearest_mm': sector(0),
                           'sector_90_mm': sector(90), 'sector_180_mm': sector(180),
                           'sector_270_mm': sector(270), 'age_seconds': 0,
                           'observed_at': time.strftime('%Y-%m-%dT%H:%M:%S')}
            self.stamp = time.monotonic()
            return dict(self.cached)


class SimulatedDetector:
    """One deliberately synthetic event per patrol; no model or class choice implied."""
    def __init__(self, clock=time.monotonic, map_id=None):
        self.clock = clock
        self.map_id = map_id
        self.reset()

    def reset(self):
        self.started = self.clock()
        self.sent = False

    def ready(self):
        return True

    def snapshot(self):
        result = {'available': True, 'ready': True, 'age_ms': 0, 'boxes': [], 'messages': {}}
        if self.map_id and 0.5 <= self.clock() - self.started < 15:
            result.update(mapId=self.map_id, boxes=[{'label': 'person', 'confidence': 0.87,
                          'box': [0.58, 0.21, 0.78, 0.88], 'position': {'x': 6.4, 'y': 2.7}}],
                          messages={'person': '模拟检测到 1 人'})
        return result

    def poll(self):
        if not self.sent and self.clock() - self.started >= 0.5:
            self.sent = True
            return 'simulated', '模拟巡检目标事件'
        return None


def run_simulation(args):
    grid = GridMap.load_theoretical()
    chassis = SimulatedChassis(grid)
    primary = SimulatedCamera('astra', chassis)
    secondary = SimulatedCamera('orange_pi', chassis)
    navigator = Navigator(grid, chassis.localized_pose, chassis.obstacle_clear, max_speed_mm_s=350,
                          patrol_points=SIMULATED_PATROL_POINTS, detector=SimulatedDetector(map_id=grid.map_id),
                          dynamic_map=chassis.obstacle_map, motion_clear=chassis.motion_clear,
                          reset_localization=chassis.reset_localization,
                          localization_quality=lambda: 'absolute' if chassis.localized_pose() else 'unavailable')
    with ExitStack() as cleanup:
        first = SnapshotWriter(primary, args.capture_dir)
        second = SnapshotWriter(secondary, args.capture_dir)
        for snapshots in (first, second):
            cleanup.callback(snapshots.close)
            snapshots.start()
        arbiter = MotionArbiter(chassis, first.request)
        phone = PhoneControl(CommandInbox(), navigator, simulation=True)
        service = PhoneService(primary, first, SimulatedLidar(chassis), phone, port=args.phone_port,
                               host='127.0.0.1', secondary=(secondary, second))
        cleanup.callback(service.close)
        cleanup.callback(chassis.execute, Stop())
        service.start()
        print('SIMULATION: no physical hardware is open', flush=True)
        while True:
            phone.tick(arbiter)
            arbiter.tick()
            time.sleep(0.02)
