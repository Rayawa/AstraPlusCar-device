"""Synthetic geometry and native-depth capture contracts, without hardware."""

from multiprocessing import get_context
from threading import Thread
from types import SimpleNamespace
from unittest.mock import Mock, patch
import time
import unittest

import cv2
import numpy as np

from depth_assist import DepthAssist, DepthEvidence, DepthFrame, DepthMailbox, DepthPoseBuffer, DepthProjector, DepthSettings
from navigation import GridMap, Pose
from src.utils.camera_broadcaster import CameraBroadcaster


CALIBRATION = (525., 525., 320., 240., *([0.] * 8))
SETTINGS = {
    'camera_to_base': {'rotation': [[0, 0, 1], [-1, 0, 0], [0, -1, 0]],
                       'translation_m': [0., 0., 0.16]},
    'vehicle_height_m': 0.17,
    'depth_fps': 15,
}


def scene(height=None):
    """Render floor and a 16 cm wide suspended/low bar using pinhole rays."""
    v, u = np.indices((240, 320))
    down = (v * 2 - 240) / 525
    right = (u * 2 - 320) / 525
    distance = np.divide(0.16, down, out=np.full_like(down, np.inf), where=down > 0)
    if height is not None:
        x = 0.85
        z = 0.16 - down * x
        hit = (np.abs(right * x) <= 0.08) & (z >= height[0]) & (z <= height[1]) & (distance > x)
        distance[hit] = x
    return np.where((distance >= .6) & (distance <= 2.5), distance * 1000, 0).astype(np.uint16)


class DepthAssistTest(unittest.TestCase):
    def setUp(self):
        self.projector = DepthProjector(DepthSettings.from_config(SETTINGS))
        self.grid = GridMap('depth-test', (0, 0), .05, ['.' * 60] * 40, clearance=.15)

    def project(self, height=None, stamp=1.0):
        return self.projector.project(DepthFrame(scene(height), stamp, 1., CALIBRATION))

    def test_floor_and_high_crossbar_are_not_vehicle_obstacles(self):
        for height in (None, (.24, .28)):
            points, valid = self.project(height)
            self.assertTrue(valid)
            self.assertEqual(len(points), 0)

    def test_invalid_and_near_range_are_not_evidence(self):
        for value in (0, 450):
            points, valid = self.projector.project(
                DepthFrame(np.full((240, 320), value, dtype=np.uint16), 1., 1., CALIBRATION))
            self.assertFalse(valid)
            self.assertEqual(len(points), 0)

    def test_additional_low_and_suspended_obstacles_change_actual_a_star_route(self):
        start, goal = (.5, 1.), (2.5, 1.)
        self.assertTrue(self.grid.segment_free(start, goal))
        for band in ((.035, .065), (.145, .165)):
            with self.subTest(height=band):
                points, valid = self.project(band)
                self.assertTrue(valid)
                self.assertGreater(len(points), 0)
                evidence = DepthEvidence()
                first = evidence.update(points, 1., Pose(*start, 0, 1.), self.grid)
                self.assertEqual(len(first), 0)
                duplicate = evidence.update(points, 1., Pose(*start, 0, 1.), self.grid)
                self.assertEqual(len(duplicate), 0)
                confirmed = evidence.update(points, 1.1, Pose(*start, 0, 1.1), self.grid)
                self.assertGreater(len(confirmed), 0)
                fused = self.grid.with_obstacle_cells(confirmed)
                self.assertFalse(fused.segment_free(start, goal))
                path = fused.smooth_path(start, fused.plan(start, goal))
                self.assertGreater(len(path), 1)
                self.assertTrue(all(fused.segment_free(a, b) for a, b in zip([start] + path, path)))
                self.assertTrue(self.grid.segment_free(start, goal))

    def test_pose_skew_prevents_projection_and_confirmation(self):
        evidence = DepthEvidence()
        points, _ = self.project((.035, .065))
        for stamp in (1., 1.1):
            confirmed = evidence.update(points, stamp, Pose(.5, 1., 0., stamp - .3), self.grid)
            self.assertEqual(len(confirmed), 0)
        self.assertEqual(evidence.stamp, 0.)

    def test_compact_observations_wait_for_delayed_pose_and_expire(self):
        buffer = DepthPoseBuffer()
        points = np.array([[.8, 0.]])
        buffer.offer(10.0, points)
        result, expired = buffer.match(Pose(.5, 1., 0., 9.75), 10.01)
        self.assertIsNone(result)
        self.assertEqual(expired, 0)
        # A later publication is older than wall time, but aligned with the
        # depth acquisition timestamp and can safely feed the shadow grid.
        result, expired = buffer.match(Pose(.5, 1., 0., 10.02), 10.35)
        self.assertEqual(result[0], 10.0)
        self.assertTrue(np.array_equal(result[1], points))
        self.assertEqual(expired, 0)
        buffer.offer(10.4, points)
        self.assertIsNone(buffer.match(Pose(.5, 1., 0., 10.02), 10.42)[0])
        result, expired = buffer.match(Pose(.5, 1., 0., 10.7), 11.2)
        self.assertIsNone(result)
        self.assertEqual(expired, 1)
        self.assertFalse(buffer.pending)

    def test_depth_worker_prefetches_and_increases_requests_for_navigation(self):
        mailbox = Mock()
        mailbox.read.return_value = None
        assistance = DepthAssist(mailbox, DepthSettings.from_config(SETTINGS),
                                 lambda: None, lambda: self.grid)
        assistance.start()
        try:
            deadline = time.monotonic() + 1
            while mailbox.request.call_count == 0 and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertEqual(mailbox.request.call_count, 1)
            assistance.set_active(True)
            deadline = time.monotonic() + .5
            while mailbox.request.call_count < 3 and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertGreaterEqual(mailbox.request.call_count, 3)
        finally:
            assistance.close()
        self.assertFalse(assistance.thread.is_alive())

    def test_mailbox_is_demand_driven_fresh_and_nonblocking(self):
        mailbox = DepthMailbox()
        params = camera_params()
        frame = depth_frame()
        mailbox.publish(frame, params, 1.)
        self.assertIsNone(mailbox.read(0, 1.))
        mailbox.request()
        with mailbox.lock:
            mailbox.publish(frame, params, 1.)
        self.assertTrue(mailbox.requested.is_set())
        mailbox.publish(frame, params, 1.)
        sample = mailbox.read(0, 1.05)
        self.assertEqual(sample.pixels.shape, (240, 320))
        self.assertTrue(np.all(sample.pixels == 850))
        self.assertFalse(mailbox.requested.is_set())
        self.assertIsNone(mailbox.read(1., 1.05))
        self.assertIsNone(mailbox.read(0, 1.3))
        mailbox.request()
        mailbox.publish(frame, params, 1.2)
        self.assertIsNone(mailbox.read(1., 1.2))

    def test_mailbox_crosses_the_real_spawn_boundary(self):
        mailbox = DepthMailbox()
        mailbox.request()
        ctx = get_context('spawn')
        process = ctx.Process(target=publish_child, args=(mailbox,))
        try:
            process.start()
            process.join(3)
            self.assertEqual(process.exitcode, 0)
            sample = mailbox.read(0, time.monotonic())
            # The process may take longer than the freshness window to exit;
            # inspect the shared publication at its actual acquisition time.
            if sample is None:
                sample = mailbox.read(0, mailbox.stamp.value)
            self.assertIsNotNone(sample)
            self.assertTrue(np.all(sample.pixels == 850))
        finally:
            if process.is_alive():
                process.terminate()
                process.join(2)
            process.close()

    def test_native_depth_profile_does_not_enable_color_alignment(self):
        from astra_camera import open_color_pipeline
        pipeline = Mock()
        sdk = SimpleNamespace(Pipeline=lambda: pipeline, Config=Mock(),
                              OBFormat=SimpleNamespace(MJPG=1, YUYV=2, RGB=3, Y16=4),
                              OBSensorType=SimpleNamespace(COLOR_SENSOR=1, DEPTH_SENSOR=2),
                              OBAlignMode=SimpleNamespace(SW_MODE=1))
        with patch.dict('sys.modules', {'pyorbbecsdk': sdk}), patch('astra_camera.Path.is_dir', return_value=False):
            open_color_pipeline(1280, 720, 30, depth_fps=15)
            pipeline.get_stream_profile_list.return_value.get_video_stream_profile.assert_any_call(640, 480, 4, 15)
            sdk.Config.return_value.set_align_mode.assert_not_called()

    def test_camera_uses_one_pipeline_and_continues_rgb_after_depth_error(self):
        camera = CameraBroadcaster(dict(width=32, height=32, fps=30, jpeg_only=True, depth_fps=15))
        pipeline = Mock()
        pipeline.wait_for_frames.side_effect = lambda _: (time.sleep(.005) or pipeline)
        pipeline.get_camera_param.return_value = camera_params()
        pipeline.get_depth_frame.side_effect = [depth_frame(), RuntimeError('depth error')]
        jpeg = cv2.imencode('.jpg', np.zeros((32, 32, 3), dtype=np.uint8))[1].tobytes()
        sdk = SimpleNamespace(open_color_pipeline=Mock(return_value=(pipeline, 'fake')),
                              frame_to_bgr_image=Mock(), frame_to_jpeg=lambda _: jpeg,
                              prefer_color_frame_rate=lambda _: None, restore_color_exposure_priority=lambda *_: None)
        with patch.dict('sys.modules', {'astra_camera': sdk}):
            capture = Thread(target=camera.run)
            capture.start()
            try:
                camera.depth_mailbox.request()
                self.assertTrue(camera.ready.wait(1))
                deadline = time.monotonic() + 1
                while camera.depth_mailbox.requested.is_set() and time.monotonic() < deadline:
                    time.sleep(.005)
                sample = camera.depth_mailbox.read(0, time.monotonic())
                self.assertIsNotNone(sample)
                camera.depth_mailbox.request()
                deadline = time.monotonic() + 1
                while pipeline.get_depth_frame.call_count < 2 and time.monotonic() < deadline:
                    time.sleep(.005)
                self.assertEqual(pipeline.get_depth_frame.call_count, 2)
                _, stamp = camera.read_jpeg()
                camera.wait_for_frame(stamp)
                self.assertGreater(camera.read_jpeg()[1], stamp)
                self.assertFalse(camera.failed.is_set())
                sdk.open_color_pipeline.assert_called_once_with(32, 32, 30, depth_fps=15)
            finally:
                camera.stop_sign.value = True
                capture.join(2)
                camera.close()

    def test_unsupported_depth_profile_falls_back_to_color(self):
        camera = CameraBroadcaster(dict(width=32, height=32, fps=30, jpeg_only=True, depth_fps=15))
        pipeline = Mock()
        pipeline.wait_for_frames.side_effect = lambda _: (time.sleep(.005) or pipeline)
        jpeg = cv2.imencode('.jpg', np.zeros((32, 32, 3), dtype=np.uint8))[1].tobytes()
        open_pipeline = Mock(side_effect=[RuntimeError('unsupported profile'), (pipeline, 'color-only')])
        sdk = SimpleNamespace(open_color_pipeline=open_pipeline, frame_to_bgr_image=Mock(),
                              frame_to_jpeg=lambda _: jpeg, prefer_color_frame_rate=lambda _: None,
                              restore_color_exposure_priority=lambda *_: None)
        with patch.dict('sys.modules', {'astra_camera': sdk}):
            capture = Thread(target=camera.run)
            capture.start()
            try:
                self.assertTrue(camera.ready.wait(1))
                self.assertEqual(camera.read_jpeg()[0], jpeg)
                self.assertFalse(camera.failed.is_set())
                self.assertEqual(open_pipeline.call_count, 2)
                open_pipeline.assert_called_with(32, 32, 30)
                pipeline.get_depth_frame.assert_not_called()
            finally:
                camera.stop_sign.value = True
                capture.join(2)
                camera.close()


def camera_params():
    return SimpleNamespace(
        depth_intrinsic=SimpleNamespace(width=640, height=480, fx=525, fy=525, cx=320, cy=240),
        depth_distortion=SimpleNamespace(**{key: 0 for key in ('k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6')}))


def depth_frame():
    frame = Mock()
    frame.get_width.return_value, frame.get_height.return_value = 640, 480
    frame.get_timestamp.return_value, frame.get_depth_scale.return_value = 100, 1.
    frame.get_data.return_value = np.full((480, 640), 850, dtype='<u2')
    return frame


def publish_child(mailbox):
    mailbox.publish(depth_frame(), camera_params(), time.monotonic())
