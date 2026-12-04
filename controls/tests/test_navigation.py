import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation import Geometry, Navigator, Observation, SCAN_STOPS, Tuning
from motor_output import MotorOutput


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.g = Geometry()
        self.nav = Navigator(self.g)
        self.nav.update_odometry("board", 0, 0, 0.0)

    def observation(self, t, depth=None, bearing=0.0, left=0, right=0):
        self.nav.update_odometry("board", left, right, t)
        ground_range = depth / math.cos(math.radians(bearing)) if depth is not None else None
        return self.nav.step(t, Observation(t, depth, bearing, ground_range))

    def encoder_count_for_pivot(self, degrees):
        return round(degrees * self.g.track_width_m * self.g.counts_per_rev / (360 * self.g.wheel_diameter_m))

    def test_signed_travel_and_clockwise_scan(self):
        self.nav.update_odometry("board", 3840, -3840, 1.0)
        self.assertAlmostEqual(self.nav.pose.x_m, math.pi * self.g.wheel_diameter_m)
        self.assertAlmostEqual(self.nav.pose.y_m, 0)
        self.assertAlmostEqual(self.nav.pose.heading_deg, 0)
        ticks = round(self.g.track_width_m * math.pi / 6 /
                      (math.pi * self.g.wheel_diameter_m / self.g.counts_per_rev))
        self.nav.update_odometry("board", 3840 + ticks, -3840 + ticks, 1.3)
        self.assertAlmostEqual(self.nav.pose.heading_deg, 60.0, delta=0.1)

    def test_forward_mixer_pivot_and_standoff(self):
        self.assertEqual(self.observation(0.05, 1.0, 30), (0, 0))
        self.assertEqual(self.observation(0.10, 1.0, 30), (25, 90))
        self.assertEqual(self.observation(0.15, 0.15, 30), (-90, 90))
        self.assertEqual(self.observation(0.20, 0.15, 0), (0, 0))
        self.assertEqual(self.nav.state, "ALIGNED")
        self.assertEqual(self.observation(0.25, 1.0, -30), (90, 25))

    def test_receding_tag_gets_sustained_steering_on_both_sides(self):
        for sign in (-1, 1):
            with self.subTest(side=sign):
                self.nav = Navigator(self.g)
                self.nav.update_odometry("board", 0, 0, 0.0)
                for frame in range(1, 8):
                    now = frame * .1
                    left, right = self.observation(now, .6 + frame * .04, sign * 10)
                    if frame > 1:
                        self.assertEqual(max(left, right), 90)
                        self.assertGreater((right - left) * sign, 40)
                        self.assertEqual(self.nav.step(now + .085), (left, right))
                # A modest offset also gets continuous steering between frames.
                for frame in range(8, 18):
                    now = frame * .1
                    left, right = self.observation(now, 1. + frame * .04, sign * 4)
                self.assertGreater((right - left) * sign, 12)
                self.assertEqual(self.nav.step(now + .09), (left, right))

    def test_encoder_turn_cancels_a_visually_stale_steering_correction(self):
        self.observation(.05, .70, 10)
        left, right = self.observation(.10, .70, 10)
        self.assertGreater(right - left, 40)
        tick_m = math.pi * self.g.wheel_diameter_m / self.g.counts_per_rev
        count = round(-math.radians(10) * self.g.track_width_m / (2 * tick_m))
        self.nav.update_odometry("board", count, count, .20)
        # The latest frame still shows 10° but we have turned those 10° already.
        self.assertEqual(self.nav.step(.20), (90, 90))
        # A later frame exposed half-way through that turn is also compensated.
        self.assertEqual(self.nav.step(.21, Observation(.15, .70, 5., .71)), (90, 90))

    def test_usable_near_duty_until_20_cm_camera_depth(self):
        self.observation(.05, .49)
        for t, depth in ((.10, .49), (.15, .32), (.20, .22), (.25, .201)):
            self.assertEqual(self.observation(t, depth), (55, 55))
        # A tag 20 cm ahead but off center has a longer line-of-sight range.
        left, right = self.observation(.30, .20, 30)
        self.assertEqual(left, -right)
        self.assertEqual(self.observation(.35, .203), (0, 0))
        self.assertEqual(self.observation(.40, .210), (55, 55))

    def test_delayed_video_approach_stops_near_20_cm_despite_stiction(self):
        # Simulate an approach from cruise and a restart close to the setpoint.
        dt = .035
        tick_m = math.pi * self.g.wheel_diameter_m / self.g.counts_per_rev
        for start_depth, camera_delay in ((.70, .192), (.24, .275)):
            with self.subTest(start_depth=start_depth):
                nav, motor = Navigator(self.g), MotorOutput()
                position = speed = 0.
                positions = []
                for i in range(180):
                    now = i * dt
                    positions.append(position)
                    count = round(position / tick_m)
                    nav.update_odometry("board", count, -count, now)
                    frame = None
                    if now >= camera_delay:
                        stamp = math.floor((now - camera_delay) * 12) / 12
                        index, remainder = divmod(stamp / dt, 1.)
                        a, b = positions[int(index):int(index)+2]
                        depth = start_depth - a - remainder * (b - a)
                        frame = Observation(stamp, depth, 0., depth)
                    request = nav.step(now, frame)
                    duty, right = motor.next(request, now)
                    motor.acknowledge(now + .004)
                    self.assertEqual(duty, right)
                    self.assertTrue(duty == 0 or 30 <= duty <= 90)
                    if start_depth - position <= .22:
                        self.assertIn(request[0], (0, 55))
                    if i > 150:
                        self.assertEqual(duty, 0)
                    # Requires 45% to start, then coasts with a 55 ms time constant.
                    desired = .36 * duty / 100 if duty >= 45 or speed > .018 else 0.
                    speed += (1 - math.exp(-dt / .055)) * (desired - speed)
                    position += speed * dt
                self.assertAlmostEqual(start_depth - position, .20, delta=.012)

    def test_fixed_tag_moves_toward_image_center_while_approaching_or_pivoting(self):
        meters_per_tick = math.pi * self.g.wheel_diameter_m / self.g.counts_per_rev
        for depth in (1.0, 0.15):
            for initial in (-28.0, 28.0):
                with self.subTest(depth=depth, initial_bearing=initial):
                    nav = Navigator(self.g)
                    forward, image_right = depth, depth * math.tan(math.radians(initial))
                    left_m = right_m = 0.0
                    for frame in range(12):
                        now = frame * .05
                        nav.update_odometry("board", round(left_m / meters_per_tick),
                                            -round(right_m / meters_per_tick), now)
                        bearing = math.degrees(math.atan2(image_right, forward))
                        wheels = nav.step(now, Observation(now, forward, bearing, math.hypot(forward, image_right)))
                        # At 0.2 m/s full duty each wheel covers 1 cm per frame.
                        dl, dr = (duty / 100 * .01 for duty in wheels)
                        left_m += dl
                        right_m += dr
                        # On this installation positive encoder yaw moves the tag right in the image.
                        turn = (dl - dr) / self.g.track_width_m
                        forward -= (dl + dr) / 2
                        c, s = math.cos(turn), math.sin(turn)
                        forward, image_right = forward * c - image_right * s, forward * s + image_right * c
                    self.assertLess(abs(bearing), abs(initial) - 4)
                    if depth > nav.tuning.forward_start:
                        self.assertGreater(min(left_m, right_m), 0)
                    else:
                        self.assertAlmostEqual(left_m, -right_m)

    def test_lost_tag_recovery_and_search_use_same_bearing_convention(self):
        for sign in (-1, 1):
            with self.subTest(camera_bearing_sign=sign):
                self.nav = Navigator(replace(self.g, camera_bearing_sign=sign), Tuning(search_wait=.1, search_pause=.25))
                self.nav.update_odometry("board", 0, 0, 0.)
                self.observation(.05, 1., 30.)
                self.observation(.10, 1., 30.)
                self.assertAlmostEqual(self.nav.target_xy[1], sign * math.tan(math.radians(30.)))
                left, right = self.observation(.15)
                self.assertEqual(self.nav.state, "RECOVER_POSITION")
                self.assertEqual(left, -right)
                self.assertGreater(sign * left, 0)
                # Reacquire at standoff, lose the tag, and start a sweep toward its last side.
                for t in (.20, .35):
                    self.observation(t, .15, 30.)
                self.observation(.40)
                self.observation(.45)
                self.assertEqual(self.observation(.60), (0, 0))
                self.assertEqual(self.nav.state, "SCAN_LOOK 1/7")
                left, right = self.observation(.72)
                self.assertEqual(self.nav.state, "SCAN_TURN 2/7")
                self.assertEqual(left, -right)
                self.assertGreater(sign * left, 0)

    def test_no_motion_on_duplicate_stale_frames_or_restarted_mainboard(self):
        obs = Observation(0.10, 0.5, 0, 0.5)
        self.nav.update_odometry("board", 0, 0, 0.10)
        for now in (0.10, 0.12, 0.15):
            self.assertEqual(self.nav.step(now, obs), (0, 0))
        self.assertEqual(self.observation(0.20, 0.5), (90, 90))
        self.nav.update_odometry("board", 0, 0, 0.56)
        self.assertEqual(self.nav.step(0.56, obs), (0, 0))
        self.assertEqual(self.nav.state, "WAIT_VIDEO")
        self.nav.update_odometry("reboot", 0, 0, 0.60)
        self.assertIsNone(self.nav.target_xy)
        self.assertEqual(self.nav.step(0.60, obs), (0, 0))
        self.assertEqual(self.nav.step(1.0, Observation(1.0, 1, 0, 1)), (0, 0))
        self.assertEqual(self.nav.state, "WAIT_ENCODERS")

    def test_remembers_tag_at_exposure_and_approaches_the_last_position(self):
        g = replace(self.g, camera_forward_m=0.04)
        nav = Navigator(g)
        tick_m = math.pi * g.wheel_diameter_m / g.counts_per_rev
        for t, distance in ((1.0, 0.0), (1.20, 0.10)):
            count = round(distance / tick_m)
            nav.update_odometry("board", count, -count, t)
        nav.step(1.20, Observation(1.05, 0.50, 0, 0.50))
        nav.step(1.21, Observation(1.10, 0.50, 0, 0.50))
        self.assertAlmostEqual(nav.target_xy[0], 0.05 + 0.04 + 0.50, delta=0.001)
        left, right = nav.step(1.22, Observation(1.22))
        self.assertEqual(nav.state, "RECOVER_POSITION")
        self.assertGreater(left, 0)
        self.assertEqual(left, right)
        count = round(0.35 / tick_m)
        nav.update_odometry("board", count, -count, 1.65)
        self.assertEqual(nav.step(1.65, Observation(1.65)), (0, 0))
        self.assertEqual(nav.state, "SEARCH_WAIT")

    def test_open_stream_with_stalled_frames_requires_reconfirmation(self):
        self.observation(.10, .6)
        self.assertEqual(self.observation(.20, .6), (90, 90))
        self.nav.update_odometry("board", 0, 0, .70)
        self.assertEqual(self.nav.step(.70, Observation(.20, .6, 0, .6)), (0, 0))
        self.assertEqual(self.nav.state, "WAIT_VIDEO")
        self.assertEqual(self.observation(.75, .6), (0, 0))
        self.assertEqual(self.nav.state, "ACQUIRING")
        self.assertEqual(self.observation(.90, .6), (90, 90))

    def test_continuous_delayed_video_reacquires_after_completed_scan(self):
        for latency in (.192, .275):
            with self.subTest(latency=latency):
                nav = Navigator(self.g)
                nav.update_odometry("board", 0, 0, 0.)
                nav.phase = nav.state = "SCAN_DONE"
                nav.scan_step = SCAN_STOPS
                for frame in range(24):
                    now = .5 + frame / 12.
                    nav.update_odometry("board", 0, 0, now)
                    wheels = nav.step(now, Observation(now - latency, .6, 0, .6))
                    self.assertEqual(wheels, (0, 0) if frame == 0 else (90, 90))
                    self.assertEqual(nav.state, "ACQUIRING" if frame == 0 else "APPROACHING")
                now += .5
                nav.update_odometry("board", 0, 0, now)
                self.assertEqual(nav.step(now, Observation(now - .350, .6, 0, .6)), (0, 0))
                self.assertEqual(nav.state, "WAIT_VIDEO")

    def test_gap_between_captures_requires_confirmation_even_if_new_frame_is_fresh(self):
        self.observation(.05, .6)
        self.assertEqual(self.observation(.10, .6), (90, 90))
        self.assertEqual(self.observation(.65, .6), (0, 0))
        self.assertEqual(self.nav.state, "ACQUIRING")
        self.assertEqual(self.observation(.80, .6), (90, 90))

    def test_seven_stationary_looks_span_one_full_turn_in_either_direction(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                self.check_full_scan(direction)

    def test_search_accepts_settled_near_misses_without_accumulating_heading_error(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                self.nav = Navigator(self.g, Tuning(search_wait=.1, search_pause=.25))
                self.nav.update_odometry("board", 0, 0, 0.)
                self.nav.search_sign = direction
                self.observation(.05)
                now = .32
                turn = self.observation(now)
                self.assertEqual(turn[0], -turn[1])
                self.assertGreater(direction * turn[0], 0)
                self.assertLessEqual(abs(turn[0]), 60)
                # Overshoot 60° by 3.8°, then undershoot the original 120° goal by 3.8°.
                # Advancing by 60° from the first actual stop would miss the second look.
                for step, heading in ((2, 63.8), (3, 116.2)):
                    counts = self.encoder_count_for_pivot(direction * heading)
                    now += .22
                    self.assertEqual(self.observation(now, left=counts, right=counts), (0, 0))
                    look = f"SCAN_LOOK {step}/7"
                    self.assertNotEqual(self.nav.state, look)  # The last encoder sample still shows motion.
                    for _ in range(20):
                        now += .05
                        self.assertEqual(self.observation(now, left=counts, right=counts), (0, 0))
                        if self.nav.state == look:
                            break
                    self.assertEqual(self.nav.state, look)
                    frame_at_rest = Observation(now)
                    for offset in (.10, .20, .28):
                        self.nav.update_odometry("board", counts, counts, now + offset)
                        self.assertEqual(self.nav.step(now + offset, frame_at_rest), (0, 0))
                        self.assertEqual(self.nav.scan_step, step)
                    now += .30
                    self.observation(now, left=counts, right=counts)
                    self.assertEqual(self.nav.scan_step, step + 1)
                    now += .04
                    self.assertGreater(direction * self.observation(now, left=counts, right=counts)[0], 0)

    def test_extra_settling_tolerance_requires_a_crossing_and_is_bounded(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                self.nav = Navigator(self.g, Tuning(search_wait=.1, search_pause=.25))
                self.nav.update_odometry("board", 0, 0, 0.)
                self.nav.search_sign = direction
                self.observation(.05)
                now = .32
                self.observation(now)
                # Seven degrees short on the first approach and nine degrees past
                # the goal both require correction, even after the wheels stop.
                for heading, correction in ((53., direction), (69., -direction)):
                    count = self.encoder_count_for_pivot(direction * heading)
                    commands = []
                    for _ in range(24):
                        now += .05
                        commands.append(self.observation(now, left=count, right=count)[0])
                        self.assertEqual(self.nav.scan_step, 2)
                    self.assertTrue(any(duty * correction > 0 for duty in commands))
                count = self.encoder_count_for_pivot(direction * 67.2)
                for _ in range(24):
                    now += .05
                    self.assertEqual(self.observation(now, left=count, right=count), (0, 0))
                    if self.nav.scan_step == 3:
                        break
                self.assertEqual(self.nav.scan_step, 3)

    def check_full_scan(self, direction):
        self.nav = Navigator(tuning=Tuning(search_wait=0.1, search_pause=0.25))
        self.nav.update_odometry("board", 0, 0, 0.0)
        self.nav.search_sign = direction
        dt, ticks, velocity = 0.035, 0.0, 0.0
        last_count = 0
        tick_m = math.pi * self.g.wheel_diameter_m / self.g.counts_per_rev
        motor = MotorOutput()
        looks, turns = {}, set()
        for i in range(1, 650):
            now = i * dt
            # The PC plans each /drive using counts from the previous reply.
            self.nav.update_odometry("board", last_count, last_count, now - dt)
            # Twelve captures/sec with 192 ms of camera-to-controller latency.
            frame = Observation(math.floor((now - .192) * 12) / 12) if now >= .192 else None
            left, right = self.nav.step(now, frame)
            self.assertEqual(left, -right)
            if self.nav.state.startswith("SCAN_LOOK"):
                step = int(self.nav.state.split()[1].split("/")[0])
                looks.setdefault(step, []).append((now, self.nav.pose.heading_deg))
                self.assertEqual(left, 0)
            if self.nav.state.startswith("SCAN_TURN"):
                turns.add(self.nav.scan_step)
            if self.nav.state == "SCAN_DONE":
                break
            # Integrate each wheel's response and 45 ms coast under the actual
            # signed, slew-limited wire command. The next reply samples now.
            duty, _ = motor.next((left, right), now)
            motor.acknowledge(now + .004)
            desired = duty / 100 * 0.36 if abs(duty) >= 12 or abs(velocity) > 0.01 else 0.0
            last_count = round(ticks)
            response = -math.expm1(-dt / .045)
            ticks += (desired * dt + (velocity - desired) * .045 * response) / tick_m
            velocity += (desired - velocity) * response
        self.assertEqual(self.nav.state, "SCAN_DONE")
        self.assertEqual(list(looks), list(range(1, 8)))
        self.assertEqual(turns, set(range(2, 8)))
        self.assertEqual(self.nav.scan_step, 7)
        for step, samples in looks.items():
            self.assertGreaterEqual(samples[-1][0] - samples[0][0], 0.25)
            self.assertAlmostEqual(samples[-1][1], direction * 60 * (step - 1), delta=5)
        for i in range(1, 21):
            t = now + i * dt
            self.nav.update_odometry("board", round(ticks), round(ticks), t)
            self.assertEqual(self.nav.step(t, Observation(t)), (0, 0))
            self.assertEqual(self.nav.state, "SCAN_DONE")

    def test_stationary_fine_pivot_with_slew_and_stiction(self):
        dt, lag = .035, .192
        meters_per_tick = math.pi * self.g.wheel_diameter_m / self.g.counts_per_rev
        # With a 30% first step, the familiar floor aligns on the first nudge.
        # A faster wheel can cross center too far for another minimum nudge.
        for full_speed, breakaway, expected in ((.36, 18, "ALIGNED"), (.60, 30, "ALIGNMENT_LIMIT")):
            nav, motor = Navigator(self.g), MotorOutput()
            nav.update_odometry("board", 0, 0, 0.)
            ticks = velocity = 0.
            history = [0.]
            resting = []
            for i in range(1, 201):
                now = i * dt
                nav.update_odometry("board", round(ticks), round(ticks), now)
                history.append(nav.pose.heading_deg)
                frame = None
                if now >= lag:
                    capture = math.floor((now-lag) * 12) / 12
                    bearing = history[round(capture / dt)] - 3.
                    frame = Observation(capture, .15 * math.cos(math.radians(bearing)), bearing, .15)
                left, right = nav.step(now, frame)
                self.assertEqual(left, -right)
                duty, _ = motor.next((left, right), now)
                motor.acknowledge(now + .004)
                self.assertTrue(duty == 0 or abs(duty) >= 30)
                desired = duty / 100 * full_speed if abs(duty) >= breakaway or abs(velocity) > .01 else 0.
                velocity += (1-math.exp(-dt/.055)) * (desired-velocity)
                ticks += velocity * dt / meters_per_tick
                if now > 6.:
                    resting.append((nav.state, duty))
            self.assertGreater(max(map(abs, history)), 2.)
            self.assertEqual(set(resting), {(expected, 0)})
            if expected == "ALIGNED":
                self.assertAlmostEqual(nav.pose.heading_deg, 3., delta=nav.tuning.turn_tolerance_deg)
            else:
                self.assertGreater(abs(3. - nav.pose.heading_deg), nav.tuning.turn_tolerance_deg)
            # New visual heading releases either hold, and loss clears measured step size.
            now += dt
            nav.update_odometry("board", round(ticks), round(ticks), now)
            nav.step(now, Observation(now, .14, 5., .15))
            self.assertEqual(nav.state, "NUDGE")
            now += dt
            nav.update_odometry("board", round(ticks), round(ticks), now)
            nav.step(now, Observation(now))
            self.assertIsNone(nav.fine_heading)
            self.assertEqual(nav.half_nudge_deg, 0.)

    def test_initial_look_waits_for_a_frame_exposed_after_the_longer_dwell(self):
        for wait, pause in ((.30, .25), (.10, .30)):
            with self.subTest(wait=wait, pause=pause):
                self.nav = Navigator(tuning=Tuning(search_wait=wait, search_pause=pause))
                self.nav.update_odometry("board", 0, 0, 0.)
                self.observation(.05)
                self.observation(.15)
                self.nav.update_odometry("board", 0, 0, .42)
                self.assertEqual(self.nav.step(.42, Observation(.31)), (0, 0))
                self.assertEqual(self.nav.state, "SCAN_LOOK 1/7")
                self.assertEqual(self.nav.step(.43, Observation(.31)), (0, 0))
                self.assertGreater(self.nav.step(.44, Observation(.36))[0], 0)
                self.assertEqual(self.nav.state, "SCAN_TURN 2/7")

    def test_tag_confirmed_during_the_initial_look_cancels_the_sweep(self):
        self.observation(.05)
        self.assertEqual(self.nav.state, "SCAN_LOOK 1/7")
        self.assertEqual(self.observation(.15, .60), (0, 0))
        self.assertEqual(self.observation(.20, .60), (0, 0))
        self.assertEqual(self.observation(.27, .60), (90, 90))
        self.assertEqual(self.nav.scan_step, 0)

    def test_disabled_search_never_starts_a_look_or_a_turn(self):
        self.nav.configure(Tuning(search_enable=False))
        self.observation(.05)
        self.observation(.15, .6)
        self.observation(.25, .6)
        for i in range(1, 21):
            self.assertEqual(self.observation(.25 + .1 * i), (0, 0))
            self.assertEqual(self.nav.state, "WAIT_TAG")
            self.assertEqual(self.nav.scan_step, 0)

    def test_scan_candidate_stops_and_needs_another_settled_exposure(self):
        self.nav.configure(Tuning(search_wait=0.1, search_pause=.25))
        self.observation(0.02)
        self.assertEqual(self.observation(.20), (0, 0))
        left, right = self.observation(0.30)
        self.assertGreater(left, 0)
        self.assertEqual(left, -right)
        self.assertEqual(self.observation(0.34, 0.6), (0, 0))
        self.assertEqual(self.observation(0.36, 0.6), (0, 0))
        self.assertEqual(self.nav.state, "ACQUIRING")
        self.assertEqual(self.observation(0.50, 0.6), (90, 90))

    def test_broken_encoder_cannot_drive_a_timed_spin_indefinitely(self):
        self.nav.configure(Tuning(search_wait=0.1))
        self.assertEqual(self.observation(.05), (0, 0))
        self.observation(.30)
        self.assertGreater(self.observation(.56)[0], 0)
        for i in range(1, 401):
            now = .56 + .05 * i
            self.observation(now)
            if self.nav.state == "SCAN_STALLED":
                break
        self.assertEqual(self.nav.state, "SCAN_STALLED")
        self.assertEqual(self.observation(now + .05), (0, 0))
        self.nav.pause(now + .06)
        self.assertEqual(self.observation(now + .10), (0, 0))
        self.assertEqual(self.nav.state, "SCAN_STALLED")

    def test_camera_pauses_and_unconfirmed_tags_do_not_spend_turn_stall_time(self):
        for hold in ("camera pause", "tag candidate"):
            with self.subTest(hold=hold):
                self.nav = Navigator(self.g, Tuning(search_wait=.1, search_pause=.25))
                self.nav.update_odometry("board", 0, 0, 0.)
                self.observation(.05)
                now = .32
                self.assertGreater(self.observation(now)[0], 0)
                # Each turn is interrupted after 40 ms. Encoders should be still through each hold.
                for _ in range(15):
                    now += .04
                    candidate = None
                    if hold == "camera pause":
                        self.nav.pause(now)
                    else:
                        candidate = Observation(now, .60, 0., .60)
                    for offset in (0., .08, .16, .24):
                        self.nav.update_odometry("board", 0, 0, now + offset)
                        self.assertEqual(self.nav.step(now + offset, candidate), (0, 0))
                    now += .28
                    self.assertGreater(self.observation(now)[0], 0)
                    self.assertEqual(self.nav.state, "SCAN_TURN 2/7")

    def test_turning_away_from_goal_has_a_bounded_effort_budget(self):
        self.nav.configure(Tuning(search_wait=.1, search_pause=.25))
        self.observation(.05)
        self.assertGreater(self.observation(.32)[0], 0)
        for tick in range(1, 151):
            count = self.encoder_count_for_pivot(-1.2 * tick)
            self.observation(.32 + .08 * tick, left=count, right=count)
            if self.nav.state == "SCAN_STALLED":
                break
        self.assertEqual(self.nav.state, "SCAN_STALLED")
        self.assertIn("improvement", self.nav.scan_stall_detail)

    def test_correcting_after_crossing_the_goal_is_real_encoder_progress(self):
        self.nav.configure(Tuning(search_wait=.1, search_pause=.25))
        self.observation(.05)
        self.assertGreater(self.observation(.32)[0], 0)
        # A fast crossing sets the smallest recorded goal error to nearly zero, then the robot coasts.
        for now, angle in ((.60, 60.), (.76, 82.)):
            count = self.encoder_count_for_pivot(angle)
            self.observation(now, left=count, right=count)
        # The encoders now show a genuine correction for over four seconds. It cannot beat
        # the original crossing's best error until it is already back inside the look tolerance.
        for i in range(1, 121):
            angle = max(63.8, 82. - .2 * i)
            count = self.encoder_count_for_pivot(angle)
            self.observation(.76 + .05 * i, left=count, right=count)
            self.assertNotEqual(self.nav.state, "SCAN_STALLED")
            if self.nav.scan_step == 3:
                break
        self.assertEqual(self.nav.scan_step, 3)
        self.assertLessEqual(abs(angle - 60), 5)

    def test_link_pause_requires_new_frames_and_can_recover_remembered_position(self):
        self.observation(0.1, 0.6)
        self.observation(0.2, 0.6)
        old_target = self.nav.target_xy
        self.nav.pause(0.30)
        self.nav.update_odometry("board", 0, 0, 0.4)
        old = Observation(0.28, 0.6, 0, 0.6)
        self.assertEqual(self.nav.step(0.4, old), (0, 0))
        self.assertEqual(self.nav.state, "WAIT_VIDEO")
        self.assertEqual(self.nav.target_xy, old_target)
        self.assertTrue(all(v > 0 for v in self.observation(0.45)))
        self.assertEqual(self.nav.state, "RECOVER_POSITION")
        self.nav.pause(0.50)
        self.assertEqual(self.observation(0.55, 0.6), (0, 0))
        self.assertEqual(self.nav.state, "ACQUIRING")
        self.assertEqual(self.observation(0.70, 0.6), (90, 90))

    def test_pause_does_not_extend_expiry_or_restart_search_on_missing_tag(self):
        self.observation(0.1, 0.6)
        self.observation(0.2, 0.6)
        for i in range(3, 19):
            self.nav.update_odometry("board", 0, 0, i / 10)
            self.nav.pause(i / 10)
        self.assertIsNone(self.nav.target_xy)
        self.assertEqual(self.observation(1.9), (0, 0))
        self.assertEqual(self.nav.state, "SCAN_DONE")
        self.assertEqual(self.observation(2.0, 0.6), (0, 0))
        self.assertEqual(self.observation(2.1, 0.6), (90, 90))

    def test_midstep_pause_keeps_the_original_sixty_degree_goal(self):
        self.nav.configure(Tuning(search_wait=0.1, search_pause=.25))
        self.observation(0.05)
        self.assertEqual(self.observation(0.20), (0, 0))
        self.assertGreater(self.observation(0.32)[0], 0)
        ticks = self.encoder_count_for_pivot(15)
        self.observation(0.44, left=ticks, right=ticks)
        self.nav.pause(0.45)
        left, right = self.observation(0.60, left=ticks, right=ticks)
        self.assertGreater(left, 0)
        self.assertEqual(left, -right)
        self.assertEqual(self.nav.scan_step, 2)
        self.assertAlmostEqual(self.nav.scan_origin, 0.0)
        left, right = self.observation(0.80, left=4*ticks, right=4*ticks)
        self.assertEqual((left, right), (0, 0))
        self.assertEqual(self.nav.state, "SETTLING")
        for t in (.92, 1.04, 1.16, 1.28):
            self.assertEqual(self.observation(t, left=4*ticks, right=4*ticks), (0, 0))
        self.assertEqual(self.nav.state, "SCAN_LOOK 2/7")


if __name__ == "__main__":
    unittest.main()
