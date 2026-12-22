"""Exercise the real phone HTTP server with fake hardware on loopback."""
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
import json
import time
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen
from urllib.error import HTTPError

import numpy as np

from camera_tasks import SnapshotWriter
from motion_control import CommandInbox, MotionArbiter
from phone_mode import PhoneControl, PhoneService
from src.actions import Advance, Stop


class FakeCamera:
    def read(self):
        return np.full((64, 96, 3), 127, dtype=np.uint8), time.monotonic()

    def check_fresh(self):
        pass


class FakeLidar:
    def status(self):
        return {'status': 'live', 'health': 'OK', 'points': 10,
                'nearest_mm': 500, 'front_nearest_mm': 600}


class FakeController:
    def __init__(self):
        self.actions = []

    def execute(self, action):
        self.actions.append(action)


class PhoneHttpIntegrationTest(unittest.TestCase):
    def test_control_preview_lidar_and_capture_over_http(self):
        with TemporaryDirectory() as directory:
            camera = FakeCamera()
            snapshots = SnapshotWriter(camera, directory, lambda _message: None)
            snapshots.start()
            controller = FakeController()
            arbiter = MotionArbiter(controller, snapshots.request)
            phone = PhoneControl(CommandInbox())
            try:
                service = PhoneService(camera, snapshots, FakeLidar(), phone, port=0, host='127.0.0.1')
            except OSError as exc:
                snapshots.close()
                self.skipTest(f'loopback unavailable: {exc}')
            stopping = Event()

            def pump():
                while not stopping.is_set():
                    phone.tick(arbiter)
                    arbiter.tick()
                    time.sleep(0.02)

            worker = Thread(target=pump, daemon=True)
            worker.start()
            service.start()
            base = f'http://127.0.0.1:{service.server.server_port}'

            def request(path, body=None):
                data = None if body is None else json.dumps(body).encode('utf-8')
                result = urlopen(Request(base + path, data=data,
                                         headers={'Content-Type': 'application/json'}), timeout=3)
                return result.read()

            try:
                status = json.loads(request('/api/v1/status'))
                self.assertEqual(status['lidar']['front_nearest_mm'], 600)
                deadline = time.monotonic() + 2
                while service.stream.sequence == 0 and time.monotonic() < deadline:
                    time.sleep(0.02)
                with urlopen(base + '/api/v1/camera/frame.jpg', timeout=3) as frame_response:
                    self.assertTrue(frame_response.read().startswith(b'\xff\xd8'))
                    self.assertGreater(int(frame_response.headers['X-Frame-Sequence']), 0)
                stream_response = urlopen(base + '/api/v1/camera/stream.mjpg', timeout=3)
                try:
                    self.assertIn('multipart/x-mixed-replace', stream_response.headers['Content-Type'])
                    self.assertIn(b'Content-Type: image/jpeg', stream_response.read(256))
                finally:
                    stream_response.close()
                for invalid in ('0', '31', 'abc', '', '15&fps=20'):
                    with self.assertRaises(HTTPError) as error:
                        urlopen(base + '/api/v1/camera/stream.mjpg?fps=' + invalid, timeout=3)
                    self.assertEqual(error.exception.code, 400)
                with urlopen(base + '/api/v1/camera/stream.mjpg?fps=10', timeout=3) as limited:
                    self.assertEqual(limited.headers['X-Stream-Fps'], '10')
                    received, sequences = [], []
                    for _ in range(5):
                        self.assertEqual(limited.readline(), b'--frame\r\n')
                        headers = {}
                        while True:
                            line = limited.readline()
                            if line == b'\r\n':
                                break
                            key, value = line.decode('ascii').split(':', 1)
                            headers[key.lower()] = value.strip()
                        jpeg = limited.read(int(headers['content-length']))
                        self.assertTrue(jpeg.startswith(b'\xff\xd8'))
                        self.assertTrue(jpeg.endswith(b'\xff\xd9'))
                        self.assertEqual(limited.read(2), b'\r\n')
                        received.append(time.monotonic())
                        sequences.append(int(headers['x-frame-sequence']))
                    self.assertGreaterEqual(received[-1] - received[0], .35)
                    self.assertGreater(sequences[-1] - sequences[0], 4,
                                       'slow stream skips intermediate frames, never queues them')
                    self.assertEqual(service.stream.fps, 30, 'camera publication cadence is unchanged')
                with urlopen(base + '/api/v1/camera/stream.mjpg?fps=30&frames=3', timeout=3) as segment:
                    self.assertEqual(segment.headers['X-Stream-Frames'], '3')
                    body = segment.read()
                    self.assertEqual(body.count(b'--frame\r\n'), 3,
                                     'a segment closes normally after exactly the requested frame count')
                for invalid in ('0', '31', 'abc', '', '3&frames=4'):
                    with self.assertRaises(HTTPError) as error:
                        urlopen(base + '/api/v1/camera/stream.mjpg?frames=' + invalid, timeout=3)
                    self.assertEqual(error.exception.code, 400)
                capture = json.loads(request('/api/v1/camera/captures', {}))
                capture_id = capture['captureId']
                self.assertTrue(Path(directory, capture_id).is_file())
                self.assertEqual(request('/api/v1/camera/captures/' + capture_id),
                                 Path(directory, capture_id).read_bytes())
                session = json.loads(request('/api/v1/control/session', {}))['sessionId']
                speed = {'sessionId': session, 'seq': 1, 'commandId': 'speed-1', 'speed': 60}
                self.assertEqual(json.loads(request('/api/v1/control/speed', speed))['speed'], 60)
                move = {'sessionId': session, 'seq': 2, 'commandId': 'move-1', 'key': 'w'}
                self.assertTrue(json.loads(request('/api/v1/control/command', move))['accepted'])
                self.assertIsInstance(controller.actions[-1], Advance)
                self.assertEqual(controller.actions[-1].speed, 60)
                request('/api/v1/control/renew', {'sessionId': session, 'commandId': 'move-1'})
                parsing, release_parse = Event(), Event()
                replies, failures = [], []

                def blocked_parse(data):
                    parsing.set()
                    if not release_parse.wait(2):
                        raise RuntimeError('test parser was not released')
                    return {'requestId': data['requestId'], 'status': 'ready', 'question': '',
                            'commands': [{'kind': 'move', 'key': 'w', 'value': 2000, 'label': '前进 2 秒'}]}

                def parse_request():
                    try:
                        replies.append(json.loads(request('/api/v1/voice/parse',
                            {'requestId': 'voice-contract', 'text': '向前挪两秒', 'context': '', 'currentSpeed': 60})))
                    except Exception as exc:
                        failures.append(exc)

                with patch.object(service.server.voice, 'parse', side_effect=blocked_parse):
                    parser_thread = Thread(target=parse_request, daemon=True)
                    parser_thread.start()
                    try:
                        self.assertTrue(parsing.wait(1))
                        request('/api/v1/control/stop', {'sessionId': session})
                        self.assertIsInstance(controller.actions[-1], Stop,
                                              'a blocked model request cannot block HTTP stop or the main loop')
                        actions_after_stop = len(controller.actions)
                    finally:
                        release_parse.set()
                        parser_thread.join(3)
                    self.assertFalse(parser_thread.is_alive())
                    self.assertEqual(failures, [])
                    self.assertTrue(replies[0]['ok'])
                    self.assertEqual(replies[0]['requestId'], 'voice-contract')
                    self.assertEqual(len(controller.actions), actions_after_stop,
                                     'a late ready plan returns data without actuating the vehicle')
                self.assertIsInstance(controller.actions[-1], Stop)
            finally:
                stopping.set()
                worker.join(timeout=2)
                service.close()
                snapshots.close()
