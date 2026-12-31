"""Configure real phone-mode localization and the navigation backend."""
import json
import math
from pathlib import Path

import numpy as np

from lidar_localization import LiveLocalization, ScanMatcher
from navigation import DEFAULT_MAP, DEFAULT_PATROL_POINTS, MAP_ID, GridMap, Navigator
from patrol_detection import load_detector
from planning_worker import PlanningWorker
from power_monitor import PowerMonitor


def positive(config, key):
    value = float(config[key])
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f'{key} must be positive and finite')
    return value


def live_navigator(config_path, lidar, camera, cleanup, report=print):
    if not config_path:
        grid = GridMap.load()
        return Navigator(grid, lambda: None, lambda *_: False, motion_ready=lambda: False)
    config_path = Path(config_path)
    config = json.loads(config_path.read_text(encoding='utf-8'))
    grid_path = config_path.parent / config['map'] if 'map' in config else DEFAULT_MAP
    calibration = config.get('calibration')
    localization_config = config.get('localization')
    grid = GridMap.load(grid_path)
    if grid.map_id != MAP_ID:
        raise ValueError('Navigation map does not match the current App map ID')
    detector = None
    if 'detector' in config:
        try:
            detector = load_detector(camera, config['detector'], report)
            cleanup.callback(detector.close)
            detector.start()
        except Exception as exc:
            detector = None
            report(f'Patrol model unavailable: {exc}')
    if 'patrol_points' in config:
        patrol_points = []
        for point in config.get('patrol_points', []):
            xy = (float(point['x']), float(point['y']))
            if not all(math.isfinite(value) for value in xy):
                raise ValueError('Patrol point must be finite')
            patrol_points.append(xy)
    else:
        patrol_points = list(DEFAULT_PATROL_POINTS)
    if calibration is None and localization_config is None:
        return Navigator(grid, lambda: None, lambda *_: False, patrol_points=patrol_points,
                         detector=detector, motion_ready=lambda: False)
    initial_pose = None
    if localization_config is not None and 'initial_pose' in localization_config:
        seed = localization_config['initial_pose']
        initial_pose = (float(seed['x']), float(seed['y']), math.radians(float(seed['yaw_deg'])))
        if not all(math.isfinite(value) for value in initial_pose):
            raise ValueError('Initial localization pose must be finite')
    mount = calibration if calibration is not None else localization_config
    offsets = [float(mount[key]) for key in ('lidar_x_m', 'lidar_y_m', 'lidar_yaw_deg')]
    if not all(math.isfinite(value) for value in offsets):
        raise ValueError('Lidar mounting transform must be finite')
    if calibration is None:
        # Vehicle pose can be verified before speed, braking and footprint are
        # calibrated. Do not expose obstacle clearance or enable autonomy yet.
        grid = GridMap.load(grid_path, clearance=0)
        matcher = ScanMatcher(grid, offsets[0], offsets[1], math.radians(offsets[2]))
        localization = LiveLocalization(lidar, matcher, report=report, initial_pose=initial_pose,
                                        diagnostic_reference='vehicle')
        cleanup.callback(localization.close)
        localization.start()
        return Navigator(grid, localization.pose, lambda *_: False, patrol_points=patrol_points,
                         detector=detector, motion_ready=lambda: False,
                         localization_quality=localization.quality, reset_localization=localization.reset)
    radius = positive(calibration, 'robot_radius_m')
    braking = positive(calibration, 'braking_distance_m')
    speed = positive(calibration, 'max_speed_mm_s')
    physical_speed = positive(calibration, 'max_physical_speed_mm_s') if 'max_physical_speed_mm_s' in calibration else speed
    if speed > 250:
        raise ValueError('max_speed_mm_s exceeds safe navigation chassis range (250 mm/s)')
    max_echo_range = positive(calibration, 'max_self_echo_range_mm') if 'max_self_echo_range_mm' in calibration else radius * 1000
    if max_echo_range > max(240, radius * 1000 + 60):
        raise ValueError('Self echo calibration exceeds the measured mounting envelope')
    self_echoes = []
    for echo in calibration.get('self_echoes', []):
        lo, hi, near, far = (float(echo[key]) for key in ('angle_min_deg', 'angle_max_deg', 'distance_min_mm', 'distance_max_mm'))
        if not all(math.isfinite(value) for value in (lo, hi, near, far)) or not (
                0 <= lo < hi <= 360 and 0 < near <= far <= max_echo_range):
            raise ValueError('Self echo mask must lie within the calibrated mounting envelope')
        self_echoes.append((lo, hi, near, far))
    field_test = config.get('field_test')
    grid = GridMap.load(grid_path, clearance=radius + braking)
    tolerance = None
    if field_test is not None:
        if field_test.get('activity_polygon') is True:
            obstacle_margin = positive(field_test, 'obstacle_margin_m')
            footprint = None
            if 'robot_length_m' in calibration and 'robot_width_m' in calibration:
                length, width = positive(calibration, 'robot_length_m'), positive(calibration, 'robot_width_m')
                if math.hypot(length, width) / 2 > radius:
                    raise ValueError('Rectangular footprint exceeds calibrated circular radius')
                footprint = (length / 2 + obstacle_margin, width / 2 + obstacle_margin)
            grid = GridMap.load_theoretical(clearance=radius + obstacle_margin, footprint=footprint)
            report(f'Navigation field test enabled within annotated activity polygon with command limit {speed} mm/s')
        else:
            bounds = tuple(float(value) for value in field_test['bounds'])
            if len(bounds) != 4:
                raise ValueError('Field-test bounds must contain four coordinates')
            grid = grid.restrict(bounds)
            report(f'Navigation field test enabled within {bounds} with command limit {speed} mm/s')
        tolerance = positive(field_test, 'arrival_tolerance_m')
        if tolerance > 0.20:
            raise ValueError('Field-test arrival tolerance must not exceed 0.20 m')
    reference = GridMap.load(grid_path, clearance=0)
    position_mask = grid.center_mask
    if field_test is not None and field_test.get('activity_polygon') is True:
        reference = GridMap.load(DEFAULT_MAP.with_name('704sdi-lidar-reference.json'), clearance=0)
        if (reference.map_id != grid.map_id or reference.origin != grid.origin or
                reference.resolution != grid.resolution or reference.width < grid.width or
                reference.height < grid.height):
            raise ValueError('Lidar reference differs from navigation coordinate frame')
        # The lidar reference has measured endpoints beyond the camera image.
        # Only the original surveyed vehicle-centre polygon contains poses.
        position_mask = np.pad(position_mask, ((0, reference.height - grid.height),
                                               (0, reference.width - grid.width)))
    matcher = ScanMatcher(reference, offsets[0], offsets[1], math.radians(offsets[2]),
                         position_mask=position_mask)
    localization = LiveLocalization(lidar, matcher, radius, physical_speed, braking, report,
                                    initial_pose=initial_pose, navigation_grid=grid, self_echoes=self_echoes)
    cleanup.callback(localization.close)
    localization.start()
    on_motion_state = localization.set_navigation_state
    if getattr(camera, 'depth_mailbox', None) is not None and 'depth_assist' in config:
        from depth_assist import DepthAssist, DepthSettings
        try:
            settings = DepthSettings.from_config(config['depth_assist'])
            assistance = DepthAssist(camera.depth_mailbox, settings, localization.pose, localization.obstacle_map, report)
            assistance.start()
            cleanup.callback(assistance.close)
            if detector is not None and camera.depth_mailbox.color_requested is not None:
                from patrol_position import PatrolPosition
                detector.positioner = PatrolPosition(camera.depth_mailbox, settings, localization.pose, grid.map_id)

            def on_motion_state(active, moving=False):
                localization.set_navigation_state(active, moving)
                assistance.set_active(active or moving)
        except Exception as exc:
            report(f'Depth assist unavailable: {exc}')
    planner = cleanup.enter_context(PlanningWorker())
    power = None
    if 'battery' in config:
        battery = config['battery']
        power = PowerMonitor(battery['capacity_path'], battery.get('warning_percent', 15),
                             battery.get('critical_percent', 5))
        power.start()
        cleanup.callback(power.close)
    return Navigator(grid, localization.pose, localization.obstacle_clear, max_speed_mm_s=speed,
                     patrol_points=patrol_points, detector=detector,
                     motion_ready=lambda: grid.field_validated or field_test is not None,
                     dynamic_map=localization.obstacle_map, arrival_tolerance_m=tolerance, report=report,
                     rotation_clear=localization.rotation_clear, planner_executor=planner,
                     obstacle_source=localization.obstacles,
                     observed_obstacles=localization.observed_obstacles,
                     on_motion_state=on_motion_state,
                     clearance_profile=localization.direction_clearances,
                     radar_sectors=localization.radar_sectors,
                     power_source=power.status if power else lambda: {"state": "unconfigured"},
                     localization_quality=localization.quality,
                     reset_localization=localization.reset)
