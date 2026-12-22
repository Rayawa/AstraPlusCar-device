"""Run a delivered detector against the existing camera, independently of control."""
from collections import deque
from importlib import import_module
from threading import Event, Lock, Thread
import time


class DetectionWorker:
    """infer(frame) returns (label, message) pairs, one event on target appearance."""
    def __init__(self, camera, infer, report=print):
        self.camera, self.infer, self.report = camera, infer, report
        self.lock = Lock()
        self.stopping = Event()
        self.events = deque(maxlen=16)
        self.visible = set()
        self.last_success = None
        self.reset_at = time.monotonic()
        self.thread = Thread(target=self.run, name='patrol-detector', daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.stopping.set()
        if self.thread.ident is not None:
            self.thread.join(timeout=3)

    def reset(self):
        with self.lock:
            self.events.clear()
            self.visible.clear()
            self.reset_at = time.monotonic()

    def ready(self):
        with self.lock:
            stamp = self.last_success
        return stamp is not None and 0 <= time.monotonic() - stamp < 2

    def poll(self):
        with self.lock:
            return self.events.popleft() if self.events else None

    def run(self):
        while not self.stopping.wait(0.1):
            try:
                frame, stamp = self.camera.read()
                observations = dict(self.infer(frame))
                if any(not isinstance(label, str) or not label or not isinstance(message, str)
                       for label, message in observations.items()):
                    raise ValueError('Detector must return nonempty string labels and string messages')
                self.camera.check_fresh()
                if not 0 <= time.monotonic() - stamp < 2:
                    raise RuntimeError('Detection frame expired')
                with self.lock:
                    self.last_success = stamp
                    if stamp < self.reset_at:
                        continue
                    for label, message in observations.items():
                        if label not in self.visible:
                            self.events.append((label, message))
                    self.visible = set(observations)
            except Exception as exc:
                with self.lock:
                    was_ready = self.last_success is not None
                    self.last_success = None
                    self.events.clear()
                    self.visible.clear()
                if was_ready:
                    self.report(f'Patrol detector unavailable: {exc}')


def load_detector(camera, config, report=print):
    """Factory returns a frame inference callable; the model is supplied separately."""
    module, name = config['factory'].split(':', 1)
    infer = getattr(import_module(module), name)(config)
    if not callable(infer):
        raise TypeError('Detector factory must return a callable')
    return DetectionWorker(camera, infer, report)
