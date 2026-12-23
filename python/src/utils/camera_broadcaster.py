import time
from ctypes import c_bool
from multiprocessing import get_context, shared_memory

_context = get_context("spawn")
Event, Lock, Value = _context.Event, _context.Lock, _context.Value

import cv2
import numpy as np

from src.utils.logger import logger_instance as log


class CameraBroadcaster:
    """Publish full color frames: JPEG for phone mode, BGR for AI/manual."""

    def __init__(self, camera_info):
        self.height = camera_info.get('height', 480)
        self.width = camera_info.get('width', 640)
        self.fps = camera_info.get('fps', 30)
        self.jpeg_only = camera_info.get('jpeg_only', False)
        self.usb_device = camera_info.get('usb_device')
        self.depth_fps = camera_info.get('depth_fps')
        self.depth_mailbox = None
        if self.depth_fps is not None:
            from depth_assist import DepthMailbox
            self.depth_mailbox = DepthMailbox()
        self.jpeg_length = Value('i', 0, lock=False)
        self.stop_sign = Value(c_bool, False)
        self.frame_lock = Lock()
        self.frame_condition = _context.Condition(self.frame_lock)
        self.ready = Event()
        self.failed = Event()
        self.last_frame_time = Value('d', 0.0, lock=False)
        self.frame = shared_memory.SharedMemory(create=True, size=self.height * self.width * 3)
        self.memory_name = self.frame.name

    def run(self):
        pipeline = None
        sender = None
        exposure_priority = None
        depth_params = None
        depth_enabled = self.depth_mailbox is not None
        try:
            if self.usb_device:
                from usb_camera import usb_frames

                sender = np.ndarray((self.height * self.width * 3,), dtype=np.uint8,
                                    buffer=self.frame.buf)
                frames = usb_frames(lambda: self.stop_sign.value, self.usb_device,
                                    self.width, self.height, self.fps)
                try:
                    for jpeg, _ in frames:
                        self.publish_jpeg(sender, jpeg)
                finally:
                    frames.close()
                return

            # Import in the child so startup failures reach the failed event.
            from astra_camera import frame_to_bgr_image, open_color_pipeline
            if self.jpeg_only:
                from astra_camera import (frame_to_jpeg, prefer_color_frame_rate,
                                          restore_color_exposure_priority)

            if depth_enabled:
                try:
                    pipeline, profile = open_color_pipeline(
                        self.width, self.height, self.fps, depth_fps=self.depth_fps)
                except Exception:
                    depth_enabled = False
                    log.exception('Depth profile unavailable; opening the normal RGB stream')
            if not depth_enabled:
                pipeline, profile = open_color_pipeline(self.width, self.height, self.fps)
            if self.jpeg_only:
                try:
                    exposure_priority = prefer_color_frame_rate(pipeline)
                    log.info(f'Phone color frame-rate priority; original exposure priority: {exposure_priority}')
                except Exception:
                    log.exception('Could not set color frame-rate priority')
            log.info(f'Astra+ color profile: {profile}')
            sender = np.ndarray((self.height * self.width * 3,) if self.jpeg_only else
                                (self.height, self.width, 3), dtype=np.uint8, buffer=self.frame.buf)
            last_frame = time.monotonic()

            while not self.stop_sign.value:
                frames = pipeline.wait_for_frames(200)
                received_at = time.monotonic()
                color_frame = frames.get_color_frame() if frames is not None else None
                if self.jpeg_only and color_frame is not None:
                    last_frame = self.publish_jpeg(sender, frame_to_jpeg(color_frame))
                if depth_enabled and frames is not None and self.depth_mailbox.requested.is_set():
                    try:
                        depth_frame = frames.get_depth_frame()
                        if depth_frame is not None:
                            if depth_params is None:
                                depth_params = pipeline.get_camera_param()
                            self.depth_mailbox.publish(depth_frame, depth_params, received_at)
                    except Exception:
                        depth_enabled = False
                        log.exception('Depth shadow capture disabled; RGB capture continues')
                if self.jpeg_only and color_frame is not None:
                    continue
                image = frame_to_bgr_image(color_frame) if color_frame is not None else None
                if image is None:
                    if time.monotonic() - last_frame > 5:
                        raise TimeoutError('Astra+ color stream produced no frames for 5 seconds')
                    continue
                if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
                    raise ValueError(f'Unexpected Astra+ color frame: {image.shape}, {image.dtype}')
                if image.shape[:2] != (self.height, self.width):
                    image = cv2.resize(image, (self.width, self.height))
                with self.frame_condition:
                    sender[:] = image
                    last_frame = time.monotonic()
                    self.last_frame_time.value = last_frame
                    self.frame_condition.notify_all()
                self.ready.set()
        except Exception:
            self.failed.set()
            log.exception('Camera color capture failed')
        finally:
            self.ready.clear()
            if pipeline is not None:
                try:
                    pipeline.stop()
                except Exception:
                    log.exception('Failed to stop Astra+ pipeline')
                if self.jpeg_only and exposure_priority is not None:
                    try:
                        restore_color_exposure_priority(pipeline, exposure_priority)
                    except Exception:
                        log.exception('Failed to restore color exposure priority')
            del sender
            self.frame.close()

    def publish_jpeg(self, sender, jpeg):
        if not jpeg or len(jpeg) > sender.size:
            raise ValueError('Camera JPEG does not fit shared memory')
        with self.frame_condition:
            sender[:len(jpeg)] = np.frombuffer(jpeg, dtype=np.uint8)
            self.jpeg_length.value = len(jpeg)
            stamp = time.monotonic()
            self.last_frame_time.value = stamp
            self.frame_condition.notify_all()
        self.ready.set()
        return stamp

    def camera_info(self):
        return dict(height=self.height, width=self.width, fps=self.fps,
                    frame_lock=self.frame_lock, last_frame_time=self.last_frame_time,
                    camera_failed=self.failed, camera_ready=self.ready,
                    jpeg_only=self.jpeg_only, jpeg_length=self.jpeg_length)

    def read(self):
        return read_frame(self.frame, self.camera_info())

    def read_jpeg(self):
        if not self.jpeg_only:
            raise RuntimeError('Camera is not publishing JPEGs')
        if not self.frame_lock.acquire(timeout=0.2):
            raise RuntimeError('Camera frame lock timed out')
        try:
            self.check_fresh()
            return bytes(self.frame.buf[:self.jpeg_length.value]), self.last_frame_time.value
        finally:
            self.frame_lock.release()

    def wait_for_frame(self, after, timeout=0.2):
        """Wake the encoder on publication instead of racing a polling timer."""
        with self.frame_condition:
            self.frame_condition.wait_for(
                lambda: self.last_frame_time.value != after or self.failed.is_set(),
                timeout=timeout)
        self.check_fresh()

    def check_fresh(self):
        check_fresh(self.camera_info())

    def close(self):
        """Release the shared memory after all scene processes have exited."""
        self.frame.close()
        self.frame.unlink()

    def wait_until_ready(self, process, timeout=10):
        deadline = time.monotonic() + timeout
        while not self.ready.wait(timeout=0.1):
            if self.failed.is_set() or not process.is_alive() or time.monotonic() >= deadline:
                return False
        return not self.failed.is_set() and process.is_alive()


def check_fresh(info, max_age=2):
    failed, ready = info.get('camera_failed'), info.get('camera_ready')
    stamp = info.get('last_frame_time')
    # Snapshot the shared timestamp before sampling the clock. Otherwise a
    # producer publishing between those reads can make a live frame look future-dated.
    frame_time = stamp.value if stamp is not None else None
    if ((failed is not None and failed.is_set()) or
            (ready is not None and not ready.is_set()) or
            frame_time is None or not 0 <= time.monotonic() - frame_time < max_age):
        raise RuntimeError('Camera unavailable or frame expired; refusing stale image')


def read_frame(memory, info):
    """Copy one complete frame, with a bounded wait if the producer dies."""
    lock = info['frame_lock']
    if not lock.acquire(timeout=0.2):
        raise RuntimeError('Camera frame lock timed out')
    try:
        check_fresh(info)
        if info.get('jpeg_only', False):
            jpeg = bytes(memory.buf[:info['jpeg_length'].value])
            frame = None
        else:
            frame = np.ndarray((info['height'], info['width'], 3), dtype=np.uint8,
                               buffer=memory.buf).copy()
        stamp = info['last_frame_time'].value
    finally:
        lock.release()
    if frame is None:
        frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError('Could not decode shared camera JPEG')
    return frame, stamp
