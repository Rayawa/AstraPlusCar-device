"""Record aligned Astra+ color and depth for offline reconstruction."""

import csv
import json
from pathlib import Path
from queue import Full, Queue
from tempfile import mkdtemp
from threading import Thread

import cv2
import numpy as np


class RgbdScan:
    def __init__(self, parent, seconds, calibration):
        parent = Path(parent).resolve()
        parent.mkdir(parents=True, exist_ok=True)
        self.directory = Path(mkdtemp(prefix='scan-', dir=parent))
        self.seconds = seconds
        self.started = None
        self.last_pair = None
        self.has_pair = False
        self.next_frame = 0
        intrinsic = calibration.rgb_intrinsic
        self.calibration = {key: getattr(intrinsic, key)
                            for key in ('width', 'height', 'fx', 'fy', 'cx', 'cy')}
        self.calibration['aligned_depth_to_color'] = True
        for name in ('rgb_distortion', 'depth_distortion', 'transform'):
            self.calibration[name] = repr(getattr(calibration, name))
        self.queue = Queue(maxsize=4)
        self.error = None
        self.writer = Thread(target=self.write, name='rgbd-scan-writer', daemon=True)
        self.writer.start()

    def record(self, color, depth, jpeg, now):
        if self.error is not None:
            raise RuntimeError('Could not write RGB-D scan') from self.error
        if self.started is None:
            self.started = self.last_pair = now
        if now - self.started >= self.seconds:
            return
        if depth is None:
            if now - self.last_pair >= 2:
                raise RuntimeError('Astra+ scan has no paired depth frames')
            return
        self.last_pair = now
        self.has_pair = True
        if now < self.next_frame:
            return
        self.next_frame = now + 0.1
        width, height = depth.get_width(), depth.get_height()
        if (width, height) != (color.get_width(), color.get_height()):
            raise RuntimeError('Astra+ aligned depth resolution does not match color')
        if (width, height) != (self.calibration['width'], self.calibration['height']):
            raise RuntimeError('Astra+ scan resolution does not match camera calibration')
        pixels = np.frombuffer(depth.get_data(), dtype='<u2').reshape(height, width).copy()
        try:
            self.queue.put_nowait((jpeg, pixels, now - self.started,
                                   color.get_timestamp(), depth.get_timestamp(),
                                   depth.get_depth_scale()))
        except Full:
            # Storage pressure may drop a recording pair. The live preview never waits for disk.
            pass

    def write(self):
        try:
            with (self.directory / 'frames.csv').open('w', newline='', buffering=1) as index:
                rows = csv.writer(index)
                rows.writerow(('frame', 'seconds', 'color_timestamp', 'depth_timestamp'))
                count = 0
                while True:
                    pair = self.queue.get()
                    if pair is None:
                        return
                    jpeg, depth, elapsed, color_stamp, depth_stamp, scale = pair
                    if count == 0:
                        self.calibration['depth_scale_mm'] = scale
                        (self.directory / 'calibration.json').write_text(
                            json.dumps(self.calibration, indent=2))
                    stem = f'{count:05d}'
                    (self.directory / f'{stem}.jpg').write_bytes(jpeg)
                    if not cv2.imwrite(str(self.directory / f'{stem}.png'), depth,
                                       [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                        raise OSError('Could not save RGB-D depth PNG')
                    rows.writerow((stem, round(elapsed, 4), color_stamp, depth_stamp))
                    count += 1
        except Exception as exc:
            self.error = exc

    def close(self):
        if self.writer.is_alive():
            try:
                self.queue.put(None, timeout=1)
            except Full:
                return
            self.writer.join(timeout=2)


def main():
    """Open only Astra+, leaving the Q8 and chassis to the phone service."""
    from argparse import ArgumentParser
    import signal
    import time

    from astra_camera import frame_to_jpeg, open_color_pipeline

    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--directory', default='scans', help='parent directory for recordings')
    parser.add_argument('--seconds', type=int, default=120)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('--seconds must be greater than 0')

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    cv2.setNumThreads(2)
    pipeline, _ = open_color_pipeline(640, 480, 30, aligned_depth=True)
    scan = None
    try:
        scan = RgbdScan(args.directory, args.seconds, pipeline.get_camera_param())
        first_frame_deadline = time.monotonic() + 10
        print(f'RGB-D scan directory: {scan.directory}', flush=True)
        while True:
            now = time.monotonic()
            if scan.started is not None and now - scan.started >= args.seconds:
                break
            frames = pipeline.wait_for_frames(200)
            color = frames.get_color_frame() if frames is not None else None
            if color is not None:
                scan.record(color, frames.get_depth_frame(), frame_to_jpeg(color), time.monotonic())
            elif scan.last_pair is not None and now - scan.last_pair >= 2:
                raise RuntimeError('Astra+ scan has stopped delivering frames')
            if not scan.has_pair and now >= first_frame_deadline:
                raise RuntimeError('Astra+ scan did not deliver a color and depth pair')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            pipeline.stop()
        finally:
            if scan is not None:
                scan.close()
    if scan is not None and scan.error is not None:
        raise RuntimeError('Could not write RGB-D scan') from scan.error


if __name__ == '__main__':
    main()
