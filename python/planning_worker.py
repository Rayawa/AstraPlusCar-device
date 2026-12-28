"""A single, replaceable route planner. Only the main control loop can drive."""
from concurrent.futures import CancelledError, ThreadPoolExecutor
import math
from multiprocessing import get_context
from threading import Event, Lock, Timer
import time


class PlanningFailure(RuntimeError):
    """A worker failure is terminal for this task, unlike an obstructed route."""
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def _serve(channel):
    with channel:
        while True:
            try:
                function, args = channel.recv()
            except EOFError:
                return
            try:
                reply = True, function(*args)
            except Exception as error:
                # A normal NavigationError is a valid response. Let the
                # navigator decide when to retry a locally blocked route.
                reply = False, error
            channel.send(reply)
            del function, args, reply


class PlanningWorker:
    """Serialize jobs on a private pipe, isolated from the motor writer.

    A running process-pool Future cannot be cancelled on Python 3.9. A timed
    out child, including its pipe, belongs to one generation only. Replacement
    is lazy. Never re-submit work for an expired operation.
    """
    def __init__(self, timeout=12.):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Expected a positive planning timeout')
        self.timeout = timeout
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='planner')
        self._context = get_context('spawn')
        self._lock = Lock()
        self._generation = 0
        self._active = None
        self._child = self._channel = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.cancel_active()
        self._executor.shutdown(wait=True, cancel_futures=True)
        self._discard()

    def submit(self, function, *args):
        with self._lock:
            generation = self._generation
        return self._executor.submit(self._plan, generation, function, args)

    def cancel_active(self):
        # No process joins, pipe I/O or startup on the control thread.
        with self._lock:
            self._generation += 1
            if self._active is not None:
                self._child.kill()

    def _expire(self, ticket):
        with self._lock:
            if self._active is ticket:
                ticket.set()
                self._child.kill()

    def _discard(self):
        if self._child is not None:
            self._channel.close()
            self._child.join(.25)
            if self._child.is_alive():
                self._child.kill()
                self._child.join(1.)
            self._child.close()
            self._child = self._channel = None

    def _start(self):
        if self._child is not None and self._child.is_alive():
            return
        self._discard()
        parent, child = self._context.Pipe()
        process = self._context.Process(target=_serve, args=(child,), daemon=True)
        try:
            process.start()
        except Exception:
            parent.close()
            raise
        finally:
            child.close()
        self._child, self._channel = process, parent

    def _plan(self, generation, function, args):
        with self._lock:
            if generation != self._generation:
                raise CancelledError()
        deadline = time.monotonic() + self.timeout
        try:
            self._start()
        except Exception as error:
            raise PlanningFailure('planner_failed', '规划进程无法启动') from error
        ticket = Event()
        timer = Timer(max(0., deadline - time.monotonic()), self._expire, args=(ticket,))
        with self._lock:
            if generation != self._generation:
                raise CancelledError()
            self._active = ticket
        failure = None
        try:
            timer.start()
            self._channel.send((function, args))
            ok, result = self._channel.recv()
        except Exception as error:
            failure = error
        finally:
            timer.cancel()
            with self._lock:
                self._active = None
                retired = generation != self._generation
        expired = ticket.is_set() or time.monotonic() >= deadline
        if failure is not None or expired or retired:
            self._discard()
            if retired:
                raise CancelledError()
            if expired:
                raise PlanningFailure('planner_timeout', '路线规划超时') from failure
            raise PlanningFailure('planner_failed', '规划进程已中断') from failure
        if not ok:
            raise result
        return result
