"""Hardware-free fault and deadline regressions for the motor writer."""
import unittest
from chassis_guard import ChassisGuard
from motion_control import Command, MotionArbiter


class ChassisGuardTest(unittest.TestCase):
    def test_expired_local_heartbeat_stops_and_latches_until_cleared(self):
        now, writes = [10.0], []
        guard = ChassisGuard(lambda *values: writes.append(values), lambda _: None, clock=lambda: now[0])
        guard.write(80, 90, 0)
        now[0] += .76
        guard.check_deadline()
        self.assertEqual(writes[-1], (0, 0, 0))
        self.assertEqual(guard.fault_reason, 'watchdog_timeout')
        guard.heartbeat()
        with self.assertRaises(RuntimeError):
            guard.write(80, 90, 0)
        guard.write(0, 0, 0)
        self.assertTrue(guard.fault)
        guard.clear_fault()
        self.assertFalse(guard.fault)
        self.assertIsNone(guard.fault_reason)
        guard.write(60, 90, 0)
        self.assertEqual(writes[-1], (60, 90, 0))

    def test_failed_nonzero_write_attempts_zero_and_rejects_later_motion(self):
        writes = []
        def writer(*values):
            writes.append(values)
            if values[0]:
                raise OSError('I2C failure')
        guard = ChassisGuard(writer, lambda _: None)
        with self.assertRaises(OSError):
            guard.write(80, 90, 0)
        self.assertEqual(writes, [(80, 90, 0), (0, 0, 0)])
        self.assertTrue(guard.fault)
        self.assertEqual(guard.fault_reason, 'io_error')
        with self.assertRaises(RuntimeError):
            guard.write(80, 90, 0)

    def test_clear_fault_keeps_latch_when_zero_write_fails(self):
        fail = [False]
        def writer(*values):
            if fail[0]:
                raise OSError('I2C bus down')
        guard = ChassisGuard(writer, lambda _: None)
        guard.write(50, 90, 0)
        fail[0] = True
        with self.assertRaises(OSError):
            guard.write(60, 90, 0)
        self.assertTrue(guard.fault)
        with self.assertRaises(OSError):
            guard.clear_fault()
        self.assertTrue(guard.fault)
        fail[0] = False
        guard.clear_fault()
        self.assertFalse(guard.fault)
        self.assertIsNone(guard.fault_reason)

    def test_manual_filter_stops_motion_when_sensor_clearance_changes(self):
        class Controller:
            def __init__(self):
                self.action = None
            def execute(self, action):
                self.action = action.generate_speed_setting()
        controller = Controller()
        arbiter = MotionArbiter(controller, lambda: None)
        clear = [True]
        arbiter.motion_filter = lambda _: clear[0]
        arbiter.handle(Command('w', 'phone'))
        self.assertGreater(controller.action[0], 0)
        clear[0] = False
        arbiter.tick()
        self.assertEqual(controller.action, (0, 0, 0))
        self.assertIsNone(arbiter.active_motion)

    def test_phone_force_stop_and_reset_fault_clear_recoverable_latch(self):
        try:
            from motion_control import CommandInbox
            from phone_mode import PhoneControl, PhoneError
        except ModuleNotFoundError:
            self.skipTest('Optional vision dependencies unavailable locally')
        writes = []
        fail_zero = [False]
        class Controller:
            def __init__(self):
                def writer(*values):
                    writes.append(values)
                    if fail_zero[0] and values == (0, 0, 0):
                        raise OSError('I2C offline')
                self.motion_guard = ChassisGuard(writer, lambda _: None)
                self.motion_guard.fault = True
                self.motion_guard.fault_reason = 'watchdog_timeout'
            @property
            def motion_fault(self):
                return self.motion_guard.fault
            @property
            def motion_fault_reason(self):
                return self.motion_guard.fault_reason
            def clear_motion_fault(self):
                self.motion_guard.clear_fault()
            def execute(self, action):
                self.motion_guard.write(*action.generate_speed_setting())

        ctrl = Controller()
        arbiter = MotionArbiter(ctrl, lambda: None)
        phone = PhoneControl(CommandInbox())
        phone.arbiter = arbiter
        self.assertTrue(phone.status()['motionFault'])
        self.assertEqual(phone.status()['motionFaultReason'], 'watchdog_timeout')
        # Force stop clears recoverable latch.
        result = phone._process('autonomy_stop', {'force': True, 'stopId': 's1'}, arbiter)
        self.assertFalse(result['motionFault'])
        self.assertFalse(ctrl.motion_fault)
        # If zero write fails during reset_fault, latch remains active.
        ctrl.motion_guard.fault = True
        fail_zero[0] = True
        with self.assertRaises(PhoneError) as ctx:
            phone._process('reset_fault', {}, arbiter)
        self.assertEqual(ctx.exception.status, 503)
        self.assertTrue(ctrl.motion_fault)
        fail_zero[0] = False
        result = phone._process('reset_fault', {}, arbiter)
        self.assertEqual(result, {'motionFault': False})
        self.assertFalse(ctrl.motion_fault)
