"""Optional battery-capacity monitor. Requires a verified percentage source."""
from pathlib import Path
from threading import Event, Lock, Thread
import time


class PowerMonitor:
    def __init__(self, capacity_path, warning_percent=15, critical_percent=5, clock=time.monotonic):
        if not 0 < critical_percent < warning_percent < 100:
            raise ValueError('Invalid battery percentage thresholds')
        self.path = Path(capacity_path)
        self.warning, self.critical, self.clock = warning_percent, critical_percent, clock
        self.lock = Lock()
        self.stopping = Event()
        self.capacity = None
        self.stamp = None
        self.thread = Thread(target=self.run, name='battery-monitor', daemon=True)

    def start(self):
        self.sample()
        self.thread.start()

    def close(self):
        self.stopping.set()
        self.thread.join(timeout=1)

    def sample(self):
        try:
            value = int(self.path.read_text().strip())
            if not 0 <= value <= 100:
                raise ValueError('Invalid battery percentage')
        except (OSError, ValueError):
            value = None
        with self.lock:
            self.capacity = value
            self.stamp = self.clock()

    def run(self):
        while not self.stopping.wait(.5):
            self.sample()

    def status(self):
        with self.lock:
            capacity, stamp = self.capacity, self.stamp
        if capacity is None or stamp is None or self.clock() - stamp > 2:
            return {'state': 'unavailable'}
        state = 'critical' if capacity <= self.critical else 'low' if capacity <= self.warning else 'normal'
        return {'state': state, 'percent': capacity}
