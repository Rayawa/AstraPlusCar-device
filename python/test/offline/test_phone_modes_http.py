"""Real HTTP adapter + production task logic + simulated camera and vehicle."""
from contextlib import ExitStack
import json
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import cv2
import numpy as np

from camera_tasks import SnapshotWriter
from motion_control import CommandInbox, MotionArbiter
from navigation import GridMap, Navigator
from phone_mode import PhoneControl, PhoneService
from phone_simulation import SimulatedCamera, SimulatedChassis, SimulatedDetector, SimulatedLidar
from src.actions import Stop


class PhoneModesHttpTest(unittest.TestCase):
    def test_dual_camera_and_automatic_tasks_over_production_http(self):
        grid = GridMap.load_theoretical()
        chassis = SimulatedChassis(grid)
        first, second = (SimulatedCamera(source, chassis) for source in ('astra', 'orange_pi'))
        navigator = Navigator(grid, chassis.localized_pose, chassis.obstacle_clear, max_speed_mm_s=350,
                              patrol_points=((5.8, 2.5), (5.4, 2.1)), detector=SimulatedDetector(map_id=grid.map_id),
                              dynamic_map=chassis.obstacle_map, motion_clear=chassis.motion_clear,
                              reset_localization=chassis.reset_localization)
        with TemporaryDirectory() as directory, ExitStack() as cleanup:
            snapshots, secondary = (SnapshotWriter(camera, directory, lambda _: None) for camera in (first, second))
            for writer in (snapshots, secondary):
                cleanup.callback(writer.close)
                writer.start()
            control = PhoneControl(CommandInbox(), navigator)
            arbiter = MotionArbiter(chassis, snapshots.request)
            try:
                service = PhoneService(first, snapshots, SimulatedLidar(chassis), control, port=0,
                                       host='127.0.0.1', secondary=(second, secondary))
            except OSError as exc:
                self.skipTest(f'loopback unavailable: {exc}')
            cleanup.callback(service.close)
            stopping = Event()

            def pump():
                while not stopping.wait(0.02):
                    control.tick(arbiter)
                    arbiter.tick()

            thread = Thread(target=pump, daemon=True)
            thread.start()

            def stop_pump():
                stopping.set()
                thread.join(2)
                chassis.execute(Stop())

            cleanup.callback(stop_pump)
            service.start()
            base = f'http://127.0.0.1:{service.server.server_port}'

            def request(path, body=None):
                data = None if body is None else json.dumps(body).encode()
                return urlopen(Request(base + path, data=data, headers={'Content-Type': 'application/json'}), timeout=3)

            for page_path in ('/', '/preview'):
                with request(page_path) as page:
                    self.assertEqual(page.headers['Content-Type'], 'text/html; charset=utf-8')
                    html = page.read().decode('utf-8')
                    self.assertIn('/api/v1/camera/stream.mjpg?source=astra&amp;fps=15', html)
                    self.assertIn('/api/v1/camera/stream.mjpg?source=orange_pi&amp;fps=15', html)
                    self.assertIn('astra-overlay', html)
                    self.assertIn('/api/v1/detection', html)


            def status():
                with request('/api/v1/status') as response:
                    return json.load(response)

            with request('/api/v1/detection') as response:
                detection = json.load(response)
                self.assertTrue(detection['available'])
                self.assertTrue(detection['ready'])
                self.assertIsInstance(detection['boxes'], list)
                self.assertIsInstance(detection['messages'], dict)

            def post(path, body):
                with request(path, body) as response:
                    return json.load(response)

            def image(data):
                return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)

            deadline = time.monotonic() + 2
            current = status()
            while any(camera['status'] != 'live' for camera in current['cameras'].values()) and time.monotonic() < deadline:
                time.sleep(0.02)
                current = status()
            self.assertTrue(all(camera['status'] == 'live' for camera in current['cameras'].values()))
            self.assertEqual(current['map']['mapId'], grid.map_id)
            self.assertTrue(current['map']['patrolRouteConfigured'])
            self.assertTrue(current['modelReady'])
            for source, expected in (('astra', (89, 60, 22)), ('orange_pi', (35, 73, 103))):
                with request('/api/v1/camera/frame.jpg?source=' + source) as frame:
                    self.assertGreater(int(frame.headers['X-Frame-Sequence']), 0)
                    self.assertTrue(np.allclose(image(frame.read())[0, 0], expected, atol=4))
                with request('/api/v1/camera/stream.mjpg?fps=30&frames=2&source=' + source) as stream:
                    self.assertEqual(stream.read().count(b'--frame\r\n'), 2)
                saved = post('/api/v1/camera/captures', {'source': source})
                with request(saved['url']) as jpeg:
                    self.assertTrue(np.allclose(image(jpeg.read())[0, 0], expected, atol=4))
            for path in ('/api/v1/camera/frame.jpg?source=invalid',
                         '/api/v1/camera/stream.mjpg?source=astra&source=orange_pi'):
                with self.assertRaises(HTTPError) as error:
                    request(path)
                self.assertEqual(error.exception.code, 400)
            with self.assertRaises(HTTPError) as error:
                post('/api/v1/camera/captures', {'source': 'bad'})
            self.assertEqual(error.exception.code, 400)

            identity = {'bootId': current['bootId'], 'operationId': 'nav-http'}
            started = post('/api/v1/autonomy/start', {**identity, 'kind': 'navigation', 'mapId': grid.map_id,
                                                      'goal': {'x': 5.4, 'y': 2.1}, 'speed': 0})
            self.assertEqual(started['state'], 'running')
            self.assertEqual(started['goal'], {'x': 5.4, 'y': 2.1})
            self.assertGreaterEqual(len(started['path']), 2)
            self.assertIn('obstacles', status()['map'])
            self.assertFalse(status()['moving'])
            with self.assertRaises(HTTPError) as error:
                post('/api/v1/control/session', {})
            self.assertEqual(error.exception.code, 409)
            self.assertEqual(post('/api/v1/autonomy/renew', {**identity, 'speed': 0})['state'], 'running')
            self.assertFalse(status()['moving'])
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                result = post('/api/v1/autonomy/renew', {**identity, 'speed': 100})
                if result['state'] != 'running':
                    break
                time.sleep(0.2)
            self.assertEqual(result['state'], 'arrived')
            self.assertFalse(status()['moving'])
            self.assertEqual(post('/api/v1/autonomy/stop', identity)['state'], 'stopped')

            patrol = {'bootId': current['bootId'], 'operationId': 'patrol-http'}
            started = post('/api/v1/autonomy/start', {**patrol, 'kind': 'patrol', 'mapId': grid.map_id, 'speed': 60})
            self.assertEqual(started['state'], 'running')
            self.assertEqual(started['targetSpeed'], 60)
            self.assertEqual(started['goal'], {'x': 5.8, 'y': 2.5})
            self.assertGreaterEqual(len(started['path']), 2)
            self.assertEqual(len(status()['map']['patrolRoute']), 2)
            deadline = time.monotonic() + 3
            event = None
            while time.monotonic() < deadline and event is None:
                renewed = post('/api/v1/autonomy/renew', {**patrol, 'speed': 75})
                self.assertEqual(renewed['state'], 'running')
                self.assertEqual(renewed['targetSpeed'], 75)
                event = status().get('detection')
                time.sleep(0.2)
            self.assertIsNotNone(event)
            self.assertEqual(event['operationId'], patrol['operationId'])
            self.assertEqual(event['label'], 'simulated')
            with request('/api/v1/detection') as response:
                detection = json.load(response)
            self.assertEqual(detection['mapId'], grid.map_id)
            self.assertEqual(detection['boxes'][0]['position'], {'x': 6.4, 'y': 2.7})
            self.assertEqual(post('/api/v1/autonomy/stop', patrol)['state'], 'stopped')
            self.assertFalse(status()['moving'])
            late = {'bootId': current['bootId'], 'operationId': 'cancelled-http'}
            post('/api/v1/autonomy/stop', late)
            with self.assertRaises(HTTPError) as error:
                post('/api/v1/autonomy/start', {**late, 'kind': 'navigation', 'mapId': grid.map_id,
                                                'goal': {'x': 5.4, 'y': 2.1}})
            self.assertEqual(error.exception.code, 409)
            self.assertIn('sessionId', post('/api/v1/control/session', {}))

            position_reset = {'bootId': current['bootId'], 'controlEpoch': 0,
                              'positionHint': {'x': 5.5, 'y': 2.5}}
            self.assertTrue(status()['map']['localizationResetAvailable'])
            for reset_body in (position_reset, {'bootId': current['bootId'], 'controlEpoch': 1}):
                reset = post('/api/v1/localization/reset', reset_body)
                self.assertTrue(reset['reset'])
                self.assertEqual(reset['controlEpoch'], reset_body['controlEpoch'] + 1)
                current = status()
                self.assertIsNone(current['map']['pose'])
                self.assertFalse(current['moving'])
                self.assertFalse(current['controlBusy'])
                with request('/api/v1/camera/frame.jpg?source=astra') as response:
                    self.assertEqual(response.status, 200)
                deadline = time.monotonic() + 3
                while status()['map']['pose'] is None and time.monotonic() < deadline:
                    time.sleep(0.1)
                self.assertIsNotNone(status()['map']['pose'])

            def disconnected_camera():
                raise RuntimeError('simulated USB camera disconnected')

            second.check_fresh = disconnected_camera
            deadline = time.monotonic() + 2
            while status()['cameras']['orange_pi']['status'] == 'live' and time.monotonic() < deadline:
                time.sleep(0.02)
            current = status()
            self.assertNotEqual(current['cameras']['orange_pi']['status'], 'live')
            self.assertEqual(current['cameras']['astra']['status'], 'live')
            with self.assertRaises(HTTPError) as error:
                request('/api/v1/camera/frame.jpg?source=orange_pi')
            self.assertEqual(error.exception.code, 503)
            with request('/api/v1/camera/frame.jpg?source=astra') as response:
                self.assertEqual(response.status, 200)


if __name__ == '__main__':
    unittest.main()
