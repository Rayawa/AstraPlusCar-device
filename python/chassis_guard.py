"""Host-side motion deadline and latched I/O fault protection."""
from threading import Event, Lock, Thread
import time


class ChassisGuard:
    def __init__(self, write_velocity, report, timeout=.75, clock=time.monotonic):
        self.write_velocity, self.report, self.timeout, self.clock = write_velocity, report, timeout, clock
        self.lock = Lock()
        self.stopping = Event()
        self.thread = None
        self.last_heartbeat = clock()
        self.active = False
        self.fault = False
        self.fault_reason = None
        self.fault_message = ''

    def start(self):
        self.heartbeat()
        self.thread = Thread(target=self._watch, name='chassis-watchdog', daemon=True)
        self.thread.start()

    def heartbeat(self):
        self.last_heartbeat = self.clock()

    def close(self):
        self.stopping.set()
        if self.thread is not None:
            self.thread.join(timeout=.5)

    def clear_fault(self):
        """Verify live zero-velocity communication before clearing a latched fault."""
        with self.lock:
            try:
                self.write_velocity(0, 0, 0)
            except Exception as exc:
                self.fault = True
                self.fault_reason = 'io_error'
                self.fault_message = str(exc)
                self.report(f'Chassis fault reset failed: {exc}')
                raise
            self.active = False
            self.fault = False
            self.fault_reason = None
            self.fault_message = ''
            self.last_heartbeat = self.clock()
            self.report('Chassis fault cleared after zero-velocity check')

    def check_deadline(self):
        if not self.active or self.clock() - self.last_heartbeat <= self.timeout:
            return
        # Latch before waiting for a potentially in-flight motor write.
        self.fault = True
        self.fault_reason = 'watchdog_timeout'
        self.fault_message = 'Control loop heartbeat timed out'
        with self.lock:
            try:
                self.write_velocity(0, 0, 0)
                self.active = False
                self.report('Chassis watchdog stopped motion after control-loop timeout')
            except Exception as exc:
                self.report(f'Chassis watchdog stop write failed: {exc}')

    def _watch(self):
        while not self.stopping.wait(.05):
            self.check_deadline()

    def write(self, speed, direction, angular_rate):
        with self.lock:
            moving = bool(speed or angular_rate)
            if moving and self.thread is not None and self.clock() - self.last_heartbeat > self.timeout:
                self.fault = True
                self.fault_reason = 'watchdog_timeout'
                self.fault_message = 'Control loop heartbeat timed out'
            if moving and self.fault:
                raise RuntimeError('Chassis motion watchdog fault is latched')
            # A partial transfer can be unsafe even when the driver raises.
            self.active = self.active or moving
            try:
                self.write_velocity(speed, direction, angular_rate)
            except Exception as exc:
                self.fault = True
                self.fault_reason = 'io_error'
                self.fault_message = str(exc)
                self.active = True
                try:
                    self.write_velocity(0, 0, 0)
                    self.active = False
                except Exception as stop_exc:
                    self.report(f'Emergency zero write failed: {stop_exc}')
                raise
            self.active = moving
