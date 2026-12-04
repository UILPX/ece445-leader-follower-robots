"""Exercise the PC wheel requests as the motor PCB would receive them."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motor_output import B_MOTOR_MAC, MotorOutput, balanced_pivot


class MotorOutputTests(unittest.TestCase):
    def setUp(self):
        self.motor = MotorOutput()

    def packet(self, target, sent, received=None):
        command = self.motor.next(target, sent)
        self.motor.acknowledge(sent if received is None else received)
        self.assertEqual(command, self.motor.wheels)
        return command

    def test_measured_pivot_trim_only_applies_to_the_calibrated_board_and_duty(self):
        for target, expected in [((30,-30),(30,-32)), ((-30,30),(-31,30)),
                                 ((35,-35),(35,-35)), ((30,30),(30,30)), ((0,0),(0,0))]:
            self.assertEqual(balanced_pivot(target, B_MOTOR_MAC), expected)
            self.assertEqual(balanced_pivot(target, None), target)
            self.assertEqual(balanced_pivot(target, "other"), target)

    def test_encoder_balance_signs_and_reference_reset(self):
        for target,counts,expected in [
                ((30,30),(160,-100),(30,31)), ((-30,-30),(-100,150),(-32,-30)),
                ((30,-30),(150,100),(30,-34)), ((-30,30),(-100,-150),(-33,30))]:
            motor=MotorOutput()
            def packet(t,command,feedback):
                wheels=motor.next(command,t,motor_mac=B_MOTOR_MAC,encoders=feedback)
                motor.acknowledge(t)
                return wheels
            packet(0,target,(0,0))
            for tick in range(1,8):
                cmd=packet(tick/10,target,counts)
            self.assertEqual(cmd,expected)
            for tick in range(8,14): packet(tick/10,(0,0),counts)
            for tick in range(14,20): cmd=packet(tick/10,target,counts)
            self.assertEqual(cmd,balanced_pivot(target,B_MOTOR_MAC))

    def test_cap_scales_both_wheel_targets_and_honors_the_minimum(self):
        for sign in (1, -1):
            with self.subTest(sign=sign):
                self.motor.reset()
                target = (sign * 100, -sign * 60)
                self.assertEqual(self.packet(target, 0), (0, 0))
                for tick in range(25):
                    duty = 30 + 250 * tick // 100
                    self.assertEqual(self.packet(target, 1 + tick / 100),
                                     (sign * duty, -sign * min(duty, 54)))
                for tick in range(26):
                    self.packet((sign * 100, -sign * 28), 2 + tick / 100)
                self.assertEqual(self.motor.wheels, (sign * 90, -sign * 30))

    def test_pivot_steps_to_30_then_slews_60_points_in_240_ms(self):
        pivot = (100, -100)
        self.assertEqual(self.packet(pivot, 0), (0, 0))
        # A delayed request still starts at the breakaway duty on both wheels.
        for tick in range(25):
            duty = 30 + 250 * tick // 100
            self.assertEqual(self.packet(pivot, 1 + tick / 100), (duty, -duty))
        for tick in range(24):
            duty = 90 - 250 * tick // 100
            self.assertEqual(self.packet((0, 0), 2 + tick / 100), (duty, -duty))
        self.assertIn(self.packet((0, 0), 2.24), ((30, -30), (0, 0)))
        self.assertEqual(self.packet((0, 0), 2.25), (0, 0))

    def test_small_requests_hold_at_30_and_true_neutral_stays_zero(self):
        self.assertEqual(self.packet((0, 0), 0), (0, 0))
        for sign in (-1, 1):
            start = 1 if sign < 0 else 3
            for i, requested in enumerate((1, 29, 30, 12)):
                self.assertEqual(self.packet((sign * requested, 0), start + i / 20),
                                 (sign * 30, 0))
            # Holding at the floor cannot save up time toward a later, larger request.
            self.assertEqual(self.packet((sign * 55, 0), start + .8), (sign * 30, 0))
            self.assertEqual(self.packet((sign * 55, 0), start + .9), (sign * 55, 0))
            for tick in range(15):
                result = self.packet((0, 0), start + 1 + tick / 100)
                self.assertTrue(result[0] == 0 or 30 <= abs(result[0]) <= 55)
                self.assertEqual(result[1], 0)
            self.assertEqual(result, (0, 0))

    def test_loaded_reversal_restarts_both_wheels_from_acknowledged_zero(self):
        for tick in range(41):
            self.packet((80, 40), tick / 100)
        self.assertEqual(self.motor.wheels, (80, 40))
        trace = [self.packet((80, -5), 1 + tick / 100) for tick in range(70)]
        first_reverse = next(i for i, (_, right) in enumerate(trace) if right < 0)
        self.assertGreater(first_reverse, 0)
        self.assertEqual(trace[first_reverse - 1], (0, 0))
        self.assertEqual(trace[first_reverse], (30, -30))
        self.assertTrue(all(duty == 0 or abs(duty) >= 30 for packet in trace for duty in packet))
        self.assertEqual(trace[-1], (80, -30))

    def test_forward_to_pivot_waits_for_measured_rest_after_zero_pwm(self):
        def packet(target, t, rates):
            wheels=self.motor.next(target,t,wheel_cps=rates)
            self.motor.acknowledge(t)
            return wheels
        packet((30,30),1,(0,0))
        self.assertEqual(packet((30,30),1.05,(0,0)),(30,30))
        self.assertEqual(packet((30,-30),1.10,(1155,1863)),(0,0))
        self.assertEqual(packet((30,-30),1.16,(400,700)),(0,0))
        self.assertEqual(packet((30,-30),1.22,(190,65)),(0,0))
        self.assertEqual(packet((30,-30),1.28,(85,72)),(30,-30))

    def test_independent_duty_and_no_saved_time_at_steady_throttle(self):
        for tick in range(26):
            self.packet((60, 34), tick / 50)
        self.assertEqual(self.packet((60, 34), 200.), (60, 34))
        self.assertEqual(self.packet((35, 44), 201.), (60, 34))
        self.assertEqual(self.packet((35, 44), 201.05), (48, 44))
        self.assertEqual(self.packet((35, 44), 201.15), (35, 44))

    def test_braking_during_an_active_ramp_uses_time_after_the_last_ack(self):
        self.packet((90, 90), 0)
        self.assertEqual(self.packet((90, 90), .01), (30, 30))
        self.assertEqual(self.packet((90, 90), .05, .06), (40, 40))
        self.assertEqual(self.packet((0, 0), .09), (33, 33))

    def test_direction_change_under_load_first_sends_joint_zero(self):
        for tick in range(26):
            self.packet((90, 30), tick / 50)
        trace = [self.packet((90, -30), 1 + tick / 50) for tick in range(55)]
        zero = trace.index((0, 0))
        negative = next(i for i, (_, right) in enumerate(trace) if right < 0)
        self.assertEqual(zero / 50, .24)
        self.assertGreater(negative, zero)
        self.assertEqual(trace[-1], (90, -30))

    def test_zero_duty_retains_direction_when_other_wheel_is_loaded(self):
        for tick in range(26):
            self.packet((30, -30), tick / 50)
        for tick in range(20):
            self.packet((30, 0), 1 + tick / 50)
        self.assertEqual(self.motor.wheels, (30, 0))
        trace = [self.packet((30, 30), 2 + tick / 50) for tick in range(30)]
        self.assertIn((0, 0), trace)
        self.assertEqual(trace[-1], (30, 30))

    def test_slow_reply_and_keepalives_do_not_accelerate_or_starve_ramp(self):
        goal = (90, 90)
        self.assertEqual(self.packet(goal, 0, .15), (0, 0))
        self.assertEqual(self.packet(goal, .151, .154), (30, 30))
        self.assertEqual(self.packet(goal, .160, .356), (31, 31))
        self.assertEqual(self.packet(goal, .357, .360), (31, 31))
        self.assertEqual(self.packet(goal, .364, .365), (33, 33))
        self.assertEqual(self.packet(goal, .665)[0] - 33, 25)
        self.motor.next((-90, 90), .7)  # Unknown result of an interrupted request.
        self.motor.reset()
        self.assertEqual(self.packet((-90, 90), 10., 10.1), (0, 0))
        self.assertEqual(self.packet((-90, 90), 10.13), (-30, 30))


if __name__ == "__main__":
    unittest.main()
