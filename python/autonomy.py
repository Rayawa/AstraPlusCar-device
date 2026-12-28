"""Phone autonomous task lifecycle. Called only by PhoneControl's main-loop writer."""
import math
import time
from uuid import uuid4

from motion_control import Command
from navigation import NavigationError
from planning_worker import PlanningFailure


class AutonomousTasks:
    LEASE_SECONDS = 1.2

    def __init__(self, navigator=None, clock=time.monotonic):
        self.navigator, self.clock = navigator, clock
        self.operation = None
        self.retired = set()
        self.lease_until = 0.0
        self.speed = 40
        self.moving = False
        self.detection = None
        self.control_epoch = 0
        self.stop_results = {}
        self.renew_sequence = -1
        self.state_revision = 0
        self.path_revision = 0
        self.path_signature = None

    @property
    def busy(self):
        return self.operation is not None and self.operation['state'] in ('armed', 'running')

    def _identity(self, data, boot_id, force=False):
        identifier = data.get('operationId')
        if force:
            return identifier if isinstance(identifier, str) and len(identifier) <= 80 else '*'
        if not isinstance(identifier, str) or not 1 <= len(identifier) <= 80:
            raise NavigationError(400, 'invalid_operation', 'operationId is required')
        if data.get('bootId') != boot_id:
            raise NavigationError(409, 'boot_expired', 'Vehicle restarted or bootId is invalid')
        return identifier

    def _speed(self, data, default):
        speed = data.get('speed', default)
        if not isinstance(speed, int) or isinstance(speed, bool) or not 0 <= speed <= 100:
            raise NavigationError(400, 'invalid_speed', 'speed must be an integer from 0 to 100')
        return speed

    def _finish(self, state, arbiter, message=None, code=None):
        # Use the arbiter's stop input: it also invalidates earlier voice commands.
        arbiter.handle(Command('space', 'autonomy'))
        self.moving = False
        if self.navigator is not None and hasattr(self.navigator, 'set_idle'):
            self.navigator.set_idle()
        self.lease_until = 0.0
        self.detection = None
        self.retired.add(self.operation['operationId'])
        self.operation['state'] = state
        if message:
            self.operation['message'] = message
        if code:
            self.operation['code'] = code
        return self._operation_snapshot()

    def cancel(self, arbiter):
        if self.busy:
            self._finish('stopped', arbiter)

    def _expire(self, arbiter):
        # Map navigation has an infinite lease. Voice navigation and patrol
        # stop when their controlling client stops renewing.
        if self.busy and self.clock() >= self.lease_until:
            self._finish('failed', arbiter, '自动任务连接超时，已停止', 'lease_expired')

    def _operation_snapshot(self):
        if self.operation is None:
            return None
        snapshot = dict(self.operation)
        self.state_revision += 1
        snapshot['stateRevision'] = self.state_revision
        snapshot['controlEpoch'] = self.control_epoch
        snapshot['targetSpeed'] = self.speed
        snapshot['updateSequence'] = self.renew_sequence
        if self.busy and self.navigator is not None:
            dest = self.navigator.destination
            if dest is not None:
                snapshot['goal'] = {'x': round(dest[0], 3), 'y': round(dest[1], 3)}
            path = getattr(self.navigator, 'path', None)
            signature = (snapshot['operationId'], tuple(path or ()))
            if signature != self.path_signature:
                self.path_revision += 1
                self.path_signature = signature
            snapshot['pathRevision'] = self.path_revision
            if path:
                pose = self.navigator.pose()
                points = ([(pose.x, pose.y)] if pose is not None else []) + list(path)
                snapshot['path'] = [{'x': round(x, 3), 'y': round(y, 3)} for x, y in points]
            elif self.operation['kind'] == 'patrol':
                snapshot['path'] = []
            snapshot['phase'] = self.navigator.phase() if hasattr(self.navigator, 'phase') else 'tracking'
            local_path = getattr(self.navigator, 'local_path', [])
            snapshot['localPath'] = [{'x': round(x, 3), 'y': round(y, 3)} for x, y in local_path]
            detail = getattr(self.navigator, 'status_message', '')
            if detail:
                snapshot['message'] = detail
        return snapshot

    def process(self, verb, data, boot_id, arbiter, manual_busy):
        force = verb == 'stop' and data.get('force') is True
        identifier = self._identity(data, boot_id, force=force)
        self._expire(arbiter)
        matches = self.operation is not None and self.operation['operationId'] == identifier
        if verb == 'stop':
            if force:
                stop_id = data.get('stopId')
                if isinstance(stop_id, str) and stop_id in self.stop_results:
                    return dict(self.stop_results[stop_id])
                self.retired.add(identifier)
                self.control_epoch += 1
                # Stop even when no autonomous task is recorded (manual/voice motion).
                if not self.busy:
                    arbiter.handle(Command('space', 'autonomy'))
                    self.moving = False
                result = {'operationId': identifier or '*', 'kind': '', 'state': 'stopped'}
                if self.operation is not None:
                    active_id = self.operation['operationId']
                    self.retired.add(active_id)
                    if self.busy:
                        result = self._finish('stopped', arbiter)
                    else:
                        self.operation['state'] = 'stopped'
                        result = dict(self.operation)
                result['controlEpoch'] = self.control_epoch
                if isinstance(stop_id, str) and 0 < len(stop_id) <= 80:
                    self.stop_results[stop_id] = dict(result)
                return result
            # A cancellation may beat its delayed start. Keep its identity for
            # this boot and never stop an unrelated, newer operation.
            self.retired.add(identifier)
            if matches:
                if self.busy:
                    return self._finish('stopped', arbiter)
                self.operation['state'] = 'stopped'
                return dict(self.operation)
            return {'operationId': identifier, 'kind': '', 'state': 'stopped'}
        if verb in ('start', 'renew'):
            epoch = data.get('controlEpoch', 0)
            if type(epoch) is not int or epoch != self.control_epoch:
                raise NavigationError(409, 'control_epoch_expired', 'Emergency stop changed control epoch')
        if verb == 'start':
            if identifier in self.retired:
                raise NavigationError(409, 'operation_expired', 'Operation was already cancelled or finished')
            if matches and self.busy:
                return self._operation_snapshot()
            if self.busy or manual_busy:
                raise NavigationError(409, 'control_busy', 'Another movement owns the chassis')
            kind = data.get('kind')
            if kind not in ('navigation', 'patrol'):
                raise NavigationError(400, 'invalid_kind', 'Unknown automatic task')
            if self.navigator is None:
                raise NavigationError(503, 'navigation_unavailable', 'Navigation backend unavailable')
            if data.get('mapId') != self.navigator.grid.map_id:
                raise NavigationError(409, 'map_mismatch', 'Map version differs from the vehicle')
            voice_navigation = data.get('voiceNavigation', False)
            if type(voice_navigation) is not bool or (voice_navigation and kind != 'navigation'):
                raise NavigationError(400, 'invalid_kind', 'Voice navigation requires a navigation task')
            goal = None
            if kind == 'navigation':
                point = data.get('goal')
                if not isinstance(point, dict) or any(type(point.get(axis)) not in (float, int) for axis in ('x', 'y')):
                    raise NavigationError(400, 'invalid_goal', 'A finite x and y are required')
                try:
                    goal = (float(point['x']), float(point['y']))
                except OverflowError as exc:
                    raise NavigationError(400, 'invalid_goal', 'Goal is out of range') from exc
                if not all(math.isfinite(v) for v in goal):
                    raise NavigationError(400, 'invalid_goal', 'Goal must be finite')
                speed = self._speed(data, arbiter.speed)
            else:
                if 'goal' in data or 'speed' in data:
                    raise NavigationError(400, 'invalid_patrol', 'Patrol route and speed are vehicle settings')
                speed = 40
            self.navigator.prepare(kind, goal)
            arbiter.handle(Command('space', 'autonomy'))
            self.speed = speed
            self.renew_sequence = -1
            self.operation = {'operationId': identifier, 'kind': kind,
                              'state': 'running' if kind == 'navigation' else 'armed'}
            if kind == 'navigation':
                self.operation['goal'] = {'x': round(goal[0], 3), 'y': round(goal[1], 3)}
                if voice_navigation:
                    self.operation['voiceNavigation'] = True
                self.lease_until = self.clock() + self.LEASE_SECONDS if voice_navigation else math.inf
            else:
                self.lease_until = self.clock() + self.LEASE_SECONDS
            self.detection = None
            if kind == 'navigation':
                self.tick(arbiter)
            return self._operation_snapshot()
        if verb != 'renew' or not matches:
            raise NavigationError(409, 'operation_expired', 'No matching automatic task')
        if not self.busy:
            return self._operation_snapshot()
        if self.operation['kind'] == 'navigation':
            speed = self._speed(data, self.speed)
            seq = data.get('seq')
            if seq is None and self.renew_sequence >= 0:
                return self._operation_snapshot()
            if seq is not None:
                if type(seq) is not int or seq < 0:
                    raise NavigationError(400, 'invalid_sequence', 'Invalid navigation update sequence')
                if seq <= self.renew_sequence:
                    return self._operation_snapshot()
                self.renew_sequence = seq
            self.speed = speed
            self.lease_until = self.clock() + self.LEASE_SECONDS if self.operation.get('voiceNavigation') else math.inf
        else:
            if 'speed' in data:
                raise NavigationError(400, 'invalid_speed', 'Patrol speed is a vehicle setting')
            self.lease_until = self.clock() + self.LEASE_SECONDS
        self.operation['state'] = 'running'
        self.tick(arbiter)
        return self._operation_snapshot()

    def tick(self, arbiter):
        self._expire(arbiter)
        if not self.busy or self.operation['state'] != 'running':
            return
        try:
            state, self.moving = self.navigator.step(arbiter, self.speed)
            if self.busy and hasattr(self.navigator, 'on_motion_state'):
                self.navigator.on_motion_state(self.operation['kind'] == 'navigation', self.moving)
            if state == 'arrived':
                if self.operation['kind'] == 'patrol':
                    self._finish('stopped', arbiter, '巡检完成')
                else:
                    self._finish('arrived', arbiter)
            elif self.operation['kind'] == 'patrol':
                # A detector returns a new observation at most once, or None.
                observation = self.navigator.detector.poll()
                if observation:
                    label, message = observation
                    self.detection = {'eventId': uuid4().hex, 'operationId': self.operation['operationId'],
                                      'label': label, 'message': message}
        except (NavigationError, PlanningFailure) as exc:
            self._finish('failed', arbiter, str(exc), exc.code)
        except Exception as exc:
            self._finish('failed', arbiter, str(exc), 'navigation_failed')

    def status(self):
        pose = self.navigator.pose() if self.navigator else None
        result = {'controlEpoch': self.control_epoch, 'voiceNavigationLease': True, 'modelReady': self.navigator.model_ready() if self.navigator else False}
        if self.navigator:
            obstacles = self.navigator.obstacles() if hasattr(self.navigator, 'obstacles') else []
            if hasattr(self.navigator, 'power_status'):
                result['power'] = self.navigator.power_status()
            result['map'] = {'mapId': self.navigator.grid.map_id,
                             'patrolRouteConfigured': bool(getattr(self.navigator, 'patrol_points', ())),
                             'localizationResetAvailable': getattr(self.navigator, 'reset_localization', None) is not None,
                             'localizationQuality': self.navigator.localization_quality() if hasattr(self.navigator, 'localization_quality') else 'unavailable',
                             'pose': pose.status(self.clock()) if pose else None,
                             'obstacles': obstacles}
        if self.operation:
            result['autonomy'] = self._operation_snapshot()
        if self.detection:
            result['detection'] = dict(self.detection)
        return result
