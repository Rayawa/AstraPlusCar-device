import csv
import json
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from main import parse_args
from rgbd_scan import RgbdScan


class RgbdScanTest(unittest.TestCase):
    def test_scan_uses_phone_services(self):
        args = parse_args(['--scan', '--usb-device', '/dev/video10'])
        self.assertEqual(args.mode, 'scan')
        self.assertEqual(args.usb_device, '/dev/video10')
        self.assertTrue(args.camera and args.lidar)

    def test_capture_preserves_paired_depth_and_time_limit(self):
        metadata = SimpleNamespace(
            rgb_intrinsic=SimpleNamespace(width=4, height=2, fx=100, fy=100, cx=2, cy=1),
            rgb_distortion=None, depth_distortion=None, transform=None)
        color = Mock()
        color.get_width.return_value = 4
        color.get_height.return_value = 2
        color.get_timestamp.return_value = 103
        depth = Mock()
        depth.get_width.return_value = 4
        depth.get_height.return_value = 2
        depth.get_timestamp.return_value = 100
        depth.get_depth_scale.return_value = 1.0
        pixels = np.arange(260, 268, dtype=np.uint16).reshape(2, 4)
        depth.get_data.return_value = pixels.tobytes()
        with TemporaryDirectory() as directory:
            scan = RgbdScan(directory, 2, metadata)
            try:
                scan.record(color, None, b'', 10)
                self.assertFalse(scan.has_pair)
                scan.record(color, depth, b'jpeg', 10.1)
                self.assertTrue(scan.has_pair)
                scan.record(color, depth, b'late', 12)
            finally:
                scan.close()
            self.assertEqual((scan.directory / '00000.jpg').read_bytes(), b'jpeg')
            saved = cv2.imread(str(scan.directory / '00000.png'), cv2.IMREAD_UNCHANGED)
            np.testing.assert_array_equal(saved, pixels)
            with (scan.directory / 'frames.csv').open() as index:
                self.assertEqual(list(csv.reader(index))[1:], [['00000', '0.1', '103', '100']])
            calibration = json.loads((scan.directory / 'calibration.json').read_text())
            self.assertEqual(calibration['depth_scale_mm'], 1.0)
