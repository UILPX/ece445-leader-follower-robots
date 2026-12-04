"""PC-side AprilTag and quadrature-encoder navigation.

World X is forward at the first encoder sample. World Y points toward a
positive encoder turn (left channel travels farther forward than right).
All sample times use the PC monotonic clock. Wheel outputs are signed integer
PWM percentages, left channel then right.
"""

from collections import deque
from dataclasses import dataclass, fields
import math

from motor_output import BREAKAWAY_PERCENT, MAX_PERCENT, SECONDS_PER_100_POINTS


FRAME_MAX_AGE = 0.350
ODOM_MAX_AGE = 0.300
VIDEO_MEMORY = 1.5
SETTLE = 0.100
MAX_DUTY = MAX_PERCENT / 100.0
STANDOFF_HYSTERESIS_M = 0.005
FINE_PIVOT_ATTEMPT = 0.5
BREAKAWAY_YAW_RATE = math.radians(2.)
SCAN_STOPS = 7   # Both the starting heading and the final full turn are looks.
SCAN_KP_SCALE = 0.80
SCAN_NUDGE_DEG = 18.
SCAN_NUDGE_SETTLE = .22
SCAN_OVERSHOOT_ALLOWANCE_DEG = 3.0
SCAN_NO_MOTION_S = 2.5
SCAN_NO_GAIN_S = 10.


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


@dataclass(frozen=True)
class Geometry:
    # FIT0450 estimate: 8 single-channel cycles * 120 gearbox * 4 PCNT edges.
    # Measure counts in one wheel turn, rolling circumference and track on the chassis.
    wheel_diameter_m: float = 0.065
    track_width_m: float = 0.140
    counts_per_rev: float = 3840
    camera_forward_m: float = 0.0
    camera_right_m: float = 0.0
    camera_bearing_sign: int = -1  # r6.2 REVERSE_TURN: image bearing to encoder yaw.

    def __post_init__(self):
        if (not all(math.isfinite(getattr(self, f.name)) for f in fields(self)) or
                min(self.wheel_diameter_m, self.track_width_m, self.counts_per_rev) <= 0):
            raise ValueError("Wheel diameter, track and encoder counts must be positive; offsets must be finite.")
        if self.camera_bearing_sign not in (-1, 1):
            raise ValueError("Camera bearing sign must be -1 or +1.")


@dataclass(frozen=True)
class Tuning:
    # Reference r6.2 tracking parameters, in degrees, metres and duty fractions.
    turn_start: float = 0.30
    turn_full: float = 30.0
    turn_min: float = 0.35
    turn_max: float = MAX_DUTY
    steer_diff: float = 0.65
    steer_diff_min: float = 0.0
    steer_full_deg: float = 15.0
    forward_start: float = 0.20
    forward_full: float = 0.50
    approach_duty: float = 0.55
    search_enable: bool = True
    search_duty: float = 0.60
    search_wait: float = 1.0
    search_pause: float = 0.50
    # Encoder PD gains in duty per radian, radian/s, metre, and metre/s.
    yaw_kp: float = 0.95
    yaw_kd: float = 0.14
    distance_kp: float = 1.6
    distance_kd: float = 0.40
    turn_tolerance_deg: float = 2.0
    distance_tolerance_m: float = 0.005
    encoder_min_duty: float = 0.23
    search_tolerance_deg: float = 5.0

    def __post_init__(self):
        if not all(math.isfinite(getattr(self, f.name)) for f in fields(self)):
            raise ValueError("Motion settings must be finite.")
        if not (0.05 <= self.turn_start < self.turn_full <= 85 and
                0 <= self.turn_min < self.turn_max <= MAX_DUTY and
                0 <= self.steer_diff_min <= self.steer_diff <= MAX_DUTY and
                self.turn_start < self.steer_full_deg <= 85 and
                0 < self.approach_duty <= MAX_DUTY and
                0.10 <= self.forward_start < self.forward_full <= 20):
            raise ValueError("Check tracking angle, distance, and min/max duty settings.")
        if not (self.search_enable in (False, True) and 0 < self.search_duty <= MAX_DUTY and
                0.1 <= self.search_wait <= 5 and 0.25 <= self.search_pause <= 2 and 0 < self.search_tolerance_deg < 15 and
                self.yaw_kp > 0 and self.distance_kp > 0 and min(self.yaw_kd, self.distance_kd) >= 0 and
                0 < self.turn_tolerance_deg < 15 and 0 < self.distance_tolerance_m <= 0.10 and
                0 <= self.encoder_min_duty <= MAX_DUTY):
            raise ValueError("Check search timing, encoder gains, tolerances, and minimum duty.")


@dataclass(frozen=True)
class Observation:
    """One decoded image, including actual images containing no accepted tag."""
    captured_at: float
    depth_m: float | None = None
    bearing_deg: float | None = None
    range_m: float | None = None

    def has_tag(self):
        values = self.depth_m, self.bearing_deg, self.range_m
        return (all(v is not None and math.isfinite(v) for v in values) and
                0.04 <= self.range_m <= 20 and 0 < self.depth_m <= self.range_m + 0.01 and
                abs(self.bearing_deg) <= 85)


@dataclass(frozen=True)
class Pose:
    x_m: float = 0.0
    y_m: float = 0.0
    heading_deg: float = 0.0   # Unwrapped so the final look follows a full revolution.

    def project(self, forward, right):
        yaw = math.radians(self.heading_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        return self.x_m + c * forward - s * right, self.y_m + s * forward + c * right


class Navigator:
    def __init__(self, geometry=None, tuning=None):
        self.geometry = geometry or Geometry()
        self.tuning = tuning or Tuning()
        self.pose = Pose()
        self.boot = self.counts = self.odom_time = None
        self.speed = self.instant_speed = self.yaw_rate = 0.0
        self.history = deque(maxlen=192)
        self.frame_time = -math.inf
        self.scan_stall_detail = ""
        self.reset()

    def reset(self, now=None):
        """Cancel the current maneuver and discard all earlier images."""
        cutoff = self.odom_time if now is None else now
        if cutoff is not None:
            self.frame_time = max(self.frame_time, cutoff)
        self.capture_floor = self.frame_time
        self.paused = False
        self.have_video = False
        self.target_xy = None
        self.phase = self.state = "WAIT_TAG"
        self.scan_step = 0
        self.scan_command_at = None
        self.search_sign = 1
        self.scan_origin = self.phase_start = 0.0
        self.stationary_since = self.confirm_after = self.progress_time = None
        self.progress_distance = self.progress_angle = math.inf
        self.confirmed = 0
        self.last_pose_time = None
        self._clear_tracking()

    def _expire_video(self, now):
        if self.have_video and now - self.frame_time >= VIDEO_MEMORY:
            # A stream that only reconnects/heartbeats cannot start a new search.
            terminal = "SCAN_STALLED" if self.phase == "SCAN_STALLED" else "SCAN_DONE"
            step = self.scan_step
            self.reset(self.frame_time)
            self.phase, self.scan_step = terminal, step

    def pause(self, now):
        """Stop for a transient link outage; keep the map and outstanding scan goal.

        No image captured before this call can move the robot. Repeated calls
        keep the original video-memory deadline, which is based on exposure.
        """
        self._finish_scan_command(now)
        self._expire_video(now)
        self.capture_floor = max(self.capture_floor, now)
        self.state = "WAIT_VIDEO"
        if self.paused:
            return
        self.paused = True
        self.confirmed = 0
        self.last_pose_time = self.confirm_after = self.stationary_since = None
        self._clear_tracking()
        if self.phase == "TRACK":
            self.phase = "TRACK_PAUSED"

    def configure(self, tuning):
        self.tuning = tuning
        self.reset()

    def _clear_tracking(self):
        self.tracking_turn = self.rate = 0.0
        self.turning = self.fine = False
        self.previous_error = self.pulse_until = self.settle_until = None
        self.fine_heading = self.nudge_origin = None
        self.half_nudge_deg = 0.0
        self.cruise = 0.0
        self.at_standoff = False

    def update_odometry(self, boot, left, right, sample_time):
        """Integrate one extended-counter sample. A new boot begins a new local map."""
        if (boot is None or type(left) is not int or type(right) is not int or
                not math.isfinite(sample_time)):
            raise ValueError("Odometry requires a boot ID, two extended integer counts and a finite sample time.")
        if self.odom_time is not None and sample_time <= self.odom_time:
            return False
        dt = sample_time - self.odom_time if self.odom_time is not None else 0.0
        geometry = self.geometry
        reset_map = self.counts is None or boot != self.boot
        if not reset_map:
            left_ticks, right_ticks = left - self.counts[0], self.counts[1] - right
            # Very large counter jumps include an unannounced counter reset.
            # Allow for network sampling jitter and speeds above the rated 160 RPM.
            limit = geometry.counts_per_rev * 6 * (dt + 0.1)
            reset_map = max(abs(left_ticks), abs(right_ticks)) > limit or dt >= VIDEO_MEMORY
        if reset_map:
            same_boot_gap = self.boot is not None and boot == self.boot
            previous_phase, previous_step = self.phase, self.scan_step
            self.pose = Pose()
            self.speed = self.instant_speed = self.yaw_rate = 0.0
            self.history.clear()
            self.reset(sample_time)
            if same_boot_gap:
                # Encoders jumped or the interval was too long to place the
                # robot on its previous map. A missing tag cannot restart a sweep.
                self.phase = "SCAN_STALLED" if previous_phase == "SCAN_STALLED" else "SCAN_DONE"
                self.scan_step = previous_step
        else:
            meters_per_tick = math.pi * geometry.wheel_diameter_m / geometry.counts_per_rev
            dl, dr = left_ticks * meters_per_tick, right_ticks * meters_per_tick
            distance, angle = (dl + dr) / 2, (dl - dr) / geometry.track_width_m
            half_angle = angle / 2
            chord = distance * math.sin(half_angle) / half_angle if abs(half_angle) > 1e-8 else distance
            heading = math.radians(self.pose.heading_deg) + half_angle
            self.pose = Pose(self.pose.x_m + chord * math.cos(heading),
                             self.pose.y_m + chord * math.sin(heading),
                             self.pose.heading_deg + math.degrees(angle))
            weight = dt / (0.08 + dt)
            self.instant_speed = distance / dt
            self.speed += weight * (self.instant_speed - self.speed)
            self.yaw_rate += weight * (angle / dt - self.yaw_rate)
        self.boot, self.counts, self.odom_time = boot, (left, right), sample_time
        self.history.append((sample_time, self.pose))
        while len(self.history) > 2 and self.history[1][0] < sample_time - VIDEO_MEMORY:
            self.history.popleft()
        return True

    def _capture_pose(self, stamp):
        # Use the robot pose at exposure, even when vision finishes mid-turn.
        if not self.history or stamp < self.history[0][0] or stamp > self.odom_time + ODOM_MAX_AGE:
            return None
        if stamp >= self.odom_time:
            return self.pose
        for i in range(1, len(self.history)):
            t1, b = self.history[i]
            if stamp <= t1:
                t0, a = self.history[i - 1]
                f = (stamp - t0) / (t1 - t0)
                return Pose(a.x_m + f * (b.x_m - a.x_m), a.y_m + f * (b.y_m - a.y_m),
                            a.heading_deg + f * (b.heading_deg - a.heading_deg))
        return None

    def _stationary(self):
        return abs(self.speed) < 0.025 and abs(self.yaw_rate) < math.radians(8)

    def _wait(self, now):
        self.phase, self.phase_start = "SEARCH_WAIT", now
        self.scan_step = 1
        self.stationary_since = None

    def _see_tag(self, now, obs, at_capture):
        if self.confirmed == 0:
            self.confirmed = 1
            self.stationary_since = None
            moving = self.phase in ("RECOVER", "SEARCH_WAIT", "SCAN_TURN", "SCAN_LOOK", "TRACK_PAUSED")
            self.confirm_after = now + SETTLE if moving else None
            self.state = "ACQUIRING"
            return
        if self.confirm_after is not None and (obs.captured_at < self.confirm_after or not self._stationary()):
            self.state = "ACQUIRING"
            return
        # A camera frame represents forward depth Z and lateral offset X in the
        # horizontal plane. Total 3-D PnP range includes the tag's height.
        bearing_deg = self.geometry.camera_bearing_sign * obs.bearing_deg
        lateral_m = obs.depth_m * math.tan(math.radians(bearing_deg))
        self.target_xy = at_capture.project(self.geometry.camera_forward_m + obs.depth_m,
                                            self.geometry.camera_right_m + lateral_m)
        if abs(bearing_deg) >= self.tuning.turn_start:
            self.search_sign = 1 if bearing_deg > 0 else -1
        self.phase = "TRACK"
        self.confirmed, self.confirm_after = 2, None
        self.scan_step = 0
        self._update_tracking(now, obs, bearing_deg, at_capture.heading_deg)
        self.last_pose_time = obs.captured_at

    def _no_tag(self, now):
        self.confirmed = 0
        self.confirm_after = None
        if self.phase in ("TRACK", "TRACK_PAUSED"):
            self._clear_tracking()
            self.last_pose_time = None
            if self.tuning.search_enable:
                self.phase, self.phase_start = "RECOVER", now
                self.progress_time = now
                self.progress_distance = self.progress_angle = math.inf
            else:
                self.phase = "WAIT_TAG"
        elif self.phase == "WAIT_TAG" and self.tuning.search_enable:
            self._wait(now)

    def _braking_distance(self, duty):
        # Allow for the duty ramp and two Auto packets for command/feedback.
        # The latest wheel speed catches acceleration before the PD filter settles.
        return max(0.0, self.instant_speed, self.speed) * (0.5 * duty * SECONDS_PER_100_POINTS + 0.07)

    def _relative_target(self):
        # Correct both steering and standoff using motion since exposure.
        g = self.geometry
        cx, cy = self.pose.project(g.camera_forward_m, g.camera_right_m)
        dx, dy = self.target_xy[0] - cx, self.target_xy[1] - cy
        yaw = math.radians(self.pose.heading_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        return dx * c + dy * s, dy * c - dx * s

    def _approach_duty(self, depth):
        t = self.tuning
        stop = t.forward_start
        if self.at_standoff:
            stop += STANDOFF_HYSTERESIS_M
        self.at_standoff = depth <= stop
        if self.at_standoff or depth <= t.forward_start + self._braking_distance(t.approach_duty):
            return 0.0
        return MAX_DUTY if depth >= t.forward_full else t.approach_duty

    def _update_tracking(self, now, obs, bearing_deg, capture_heading):
        t = self.tuning
        angle = math.radians(bearing_deg)
        dt = obs.captured_at - self.last_pose_time if self.last_pose_time is not None else 0.0
        if self.previous_error is not None and 0.001 < dt <= 0.5:
            raw = clamp((angle - self.previous_error) / dt, -3, 3)
            self.rate += dt / (0.12 + dt) * (raw - self.rate)
        else:
            self.rate = 0.0
        self.previous_error = angle
        depth, _ = self._relative_target()
        self.cruise = self._approach_duty(depth)
        degrees = abs(bearing_deg)
        fine_limit = min(6.0, t.turn_full)
        observed_heading = capture_heading + bearing_deg
        if self.cruise:
            # Keep steering between images while following a moving tag. Reserve
            # the pivot-and-settle nudges for when forward motion has stopped.
            self.fine = False
            self.pulse_until = self.settle_until = self.fine_heading = self.nudge_origin = None
            self.half_nudge_deg = 0.0
            self.tracking_turn = 0.0
            return
        if self.fine_heading is not None and self.pulse_until is not None:
            if angle * self.tracking_turn <= 0 or abs(observed_heading - self.fine_heading) > t.turn_tolerance_deg:
                self.pulse_until = now
            return  # The encoder loop completes the current nudge between images.
        elif self.settle_until is not None and obs.captured_at < self.settle_until:
            self.state = "SETTLING"
            return
        if self.fine_heading is not None:
            if abs(observed_heading - self.fine_heading) <= t.turn_tolerance_deg:
                # Coasting past the same target still calls for a fine correction.
                fine_limit = max(fine_limit, degrees)
            else:
                self.fine_heading = self.nudge_origin = None
                self.half_nudge_deg = 0.0
        if self.nudge_origin is not None:
            travelled = self.pose.heading_deg - self.nudge_origin
            # After crossing the target, another minimum nudge would worsen
            # a residual smaller than half the observed step on this floor.
            self.half_nudge_deg = abs(travelled) / 2 if travelled * bearing_deg < 0 else 0.0
            self.nudge_origin = None
        fine_aligned = degrees <= min(t.turn_tolerance_deg, fine_limit)
        limited = degrees <= min(self.half_nudge_deg, fine_limit) and not fine_aligned
        if fine_aligned or limited or degrees <= t.turn_start * 0.5 or (not self.turning and degrees < t.turn_start):
            self.turning = self.fine = False
            self.tracking_turn = 0.0
            self.pulse_until = self.settle_until = None
            self.state = "ALIGNED"
            if limited:
                self.state = "ALIGNMENT_LIMIT"
            return
        self.turning = True
        if self.pulse_until is not None:
            if now < self.pulse_until and angle * self.tracking_turn > 0:
                return
            self.settle_until = now + SETTLE
            self.pulse_until = None
        if self.settle_until is not None:
            self.tracking_turn = 0.0
            self.state = "SETTLING"
            if obs.captured_at < self.settle_until:
                return
            self.settle_until = self.previous_error = None
            self.rate = 0.0
        fraction = clamp((degrees - t.turn_start) / (t.turn_full - t.turn_start), 0, 1)
        envelope = t.turn_min + fraction * (MAX_DUTY - t.turn_min)
        sign = 1 if angle > 0 else -1
        if degrees <= fine_limit:
            if not self.fine and self.tracking_turn:
                self.fine = True
                self.tracking_turn, self.settle_until, self.state = 0.0, now + SETTLE, "SETTLING"
                return
            self.fine = True
            self.fine_heading = observed_heading
            self.nudge_origin = self.pose.heading_deg
            self.pulse_until = now + FINE_PIVOT_ATTEMPT
            self.tracking_turn, self.state = sign * envelope, "NUDGE"
            return
        if self.fine:
            self.rate = 0.0
            self.fine = False
        effort = envelope + min(0.0, sign * 0.18 * self.rate)
        self.tracking_turn = sign * effort if effort >= t.turn_min else 0.0
        self.state = "TRACKING" if self.tracking_turn else "DAMPING"

    def _tracking_wheels(self, now):
        if self.cruise:
            t = self.tuning
            depth, lateral = self._relative_target()
            forward = self._approach_duty(depth)
            if not forward:
                self.cruise = self.tracking_turn = 0.0
                self.state = "STOPPING"
                return 0.0, 0.0
            bearing = math.degrees(math.atan2(lateral, depth))
            self.turning = abs(bearing) > (t.turn_start * 0.5 if self.turning else t.turn_start)
            turn = 0.0
            if self.turning:
                sign = 1 if bearing > 0 else -1
                fraction = clamp((abs(bearing) - t.turn_start) / (t.steer_full_deg - t.turn_start), 0, 1)
                # Encoders measure the current turn rate between camera frames.
                # Damping here avoids reacting twice to an already-corrected bearing.
                effort = t.steer_diff * fraction - sign * t.yaw_kd * self.yaw_rate
                turn = sign * min(forward, clamp(effort, t.steer_diff_min, t.steer_diff))
            self.state = "TRACKING" if turn else "APPROACHING"
            return forward + min(turn, 0.0), forward - max(turn, 0.0)
        if self.fine_heading is not None and self.pulse_until is not None:
            error = math.radians(self.fine_heading - self.pose.heading_deg)
            turn = self._yaw_pd(error, min(abs(self.tracking_turn), self.tuning.turn_max))
            rate_toward_goal = math.copysign(1., self.tracking_turn) * self.yaw_rate
            if now < self.pulse_until and turn * self.tracking_turn > 0 and rate_toward_goal < BREAKAWAY_YAW_RATE:
                # Stop the nudge when the encoders register breakaway. A tight
                # turn may need more than the motor limiter's initial 30%.
                elapsed = now - (self.pulse_until - FINE_PIVOT_ATTEMPT)
                extra = abs(self.tracking_turn) * clamp(elapsed / .4, 0., 1.)
                turn = math.copysign(max(abs(turn), extra), turn)
                return turn, -turn
            self.pulse_until = now
        if self.pulse_until is not None and now >= self.pulse_until:
            self.tracking_turn = 0.0
            self.pulse_until = None
            self.settle_until, self.state = now + SETTLE, "SETTLING"
        turn = clamp(self.tracking_turn, -self.tuning.turn_max, self.tuning.turn_max)
        return turn, -turn

    def _yaw_pd(self, error, max_duty, *, kp_scale=1.0):
        if abs(error) <= math.radians(self.tuning.turn_tolerance_deg):
            return 0.0
        direction = 1 if error > 0 else -1
        effort = kp_scale * self.tuning.yaw_kp * abs(error) - self.tuning.yaw_kd * self.yaw_rate * direction
        if effort <= 0:
            return 0.0
        if abs(self.yaw_rate) < BREAKAWAY_YAW_RATE:
            effort = max(effort, self.tuning.encoder_min_duty)
        return direction * min(max_duty, effort)

    def _recover(self, now):
        g, t = self.geometry, self.tuning
        cx, cy = self.pose.project(g.camera_forward_m, g.camera_right_m)
        dx, dy = self.target_xy[0] - cx, self.target_xy[1] - cy
        distance = math.hypot(dx, dy) - t.forward_start
        error = wrap(math.atan2(dy, dx) - math.radians(self.pose.heading_deg))
        if distance <= t.distance_tolerance_m:
            self._wait(now)
            self.state = self.phase
            return 0.0, 0.0
        if distance < self.progress_distance - 0.01 or abs(error) < self.progress_angle - math.radians(2):
            self.progress_time = now
            self.progress_distance = min(self.progress_distance, distance)
            self.progress_angle = min(self.progress_angle, abs(error))
        if now - self.progress_time > 2.5 or now - self.phase_start > 45.0:
            self._wait(now)
            self.state = "RECOVERY_HALTED"
            return 0.0, 0.0
        turn = self._yaw_pd(error, min(t.search_duty, 0.55))
        self.state = "RECOVER_POSITION"
        if abs(error) > math.radians(18):
            return turn, -turn
        if distance <= self._braking_distance(min(t.approach_duty, 0.50)):
            return 0.0, 0.0
        forward = clamp(t.distance_kp * distance - t.distance_kd * self.speed, 0.0, 0.50)
        if forward > 0 and abs(self.speed) < 0.035:
            forward = max(forward, min(t.approach_duty, 0.50))
        # Keep the less loaded wheel inside the turn, allow either to stop.
        turn = clamp(turn, -forward, forward)
        return forward + min(turn, 0), forward - max(turn, 0)

    def _finish_scan_command(self, now):
        # Account for a turn up to the next command or pause. A gap in feedback
        # cannot establish how long the board actually kept turning.
        if self.scan_command_at is not None:
            self.scan_active_s += clamp(now - self.scan_command_at, 0., ODOM_MAX_AGE)
            self.scan_command_at = None

    def _start_step(self):
        self.scan_step += 1
        self.phase = "SCAN_TURN"
        self.stationary_since = None
        self.scan_active_s = self.scan_motion_at = self.scan_gain_at = 0.0
        self.scan_motion_heading = self.pose.heading_deg
        self.scan_best_error = math.inf
        self.scan_crossed_goal = False
        self.scan_nudge_origin = None
        self.scan_nudge_end = self.scan_nudge_duration = 0.0

    def _scan_turn(self, now, error):
        t = self.tuning
        turn = self._yaw_pd(error, t.search_duty, kp_scale=SCAN_KP_SCALE)
        if abs(math.degrees(error)) > SCAN_NUDGE_DEG:
            # A sticky chassis can stop mid-turn below its breakaway duty. Increase
            # effort only while the encoders show it is still waiting to move.
            still_s = self.scan_active_s - self.scan_motion_at
            if still_s > .25 and abs(self.yaw_rate) < BREAKAWAY_YAW_RATE:
                boost = BREAKAWAY_PERCENT / 100 + .25 * (still_s - .25)
                turn = math.copysign(min(t.search_duty, max(abs(turn), boost)), error)
            return turn
        # Near the goal even a tiny request applies 30% on the wire. Brake first,
        # then try one command and let its encoder motion settle before another.
        if abs(self.yaw_rate) >= math.radians(6):
            return 0.0
        if self.scan_nudge_origin is None or now >= self.scan_nudge_end + SCAN_NUDGE_SETTLE:
            if self.scan_nudge_origin is not None and abs(self.pose.heading_deg - self.scan_nudge_origin) < .25:
                # No measurable response: extend the next pulse so the wheel
                # limiter can rise above its first 30% packet on a sticky floor.
                self.scan_nudge_duration = min(.18, self.scan_nudge_duration + .04)
            else:
                self.scan_nudge_duration = 0.0
            self.scan_nudge_origin = self.pose.heading_deg
            self.scan_nudge_end = now + self.scan_nudge_duration
        elif now > self.scan_nudge_end:
            return 0.0
        pulse_duty = BREAKAWAY_PERCENT / 100 + self.scan_nudge_duration / SECONDS_PER_100_POINTS
        effort = max(abs(turn), pulse_duty)
        return math.copysign(min(effort, t.search_duty), error)

    def _search(self, now):
        t = self.tuning
        if self.phase == "SEARCH_WAIT":
            if not self._stationary():
                self.stationary_since = None
                self.state = self.phase
                return 0.0, 0.0
            if (self.stationary_since is None or
                    abs(self.pose.heading_deg - self.scan_origin) > t.turn_tolerance_deg):
                self.stationary_since = now
                self.scan_origin = self.pose.heading_deg
            # Count the initial wait as the zero-degree look. The camera must
            # supply an exposure taken after the entire settled dwell.
            if self.frame_time < self.stationary_since + max(t.search_wait, t.search_pause):
                self.state = f"SCAN_LOOK 1/{SCAN_STOPS}"
                return 0.0, 0.0
            self._start_step()
        offset_deg = 360.0 * (self.scan_step - 1) / (SCAN_STOPS - 1)
        goal = self.scan_origin + self.search_sign * offset_deg
        error = math.radians(goal - self.pose.heading_deg)
        if abs(self.pose.heading_deg - self.scan_motion_heading) >= 1.0:
            self.scan_motion_heading = self.pose.heading_deg
            self.scan_motion_at = self.scan_active_s
            self.stationary_since = None
        if abs(error) < self.scan_best_error - math.radians(1):
            self.scan_best_error, self.scan_gain_at = abs(error), self.scan_active_s
        if error * self.search_sign <= 0:
            self.scan_crossed_goal = True
        # Once the encoders show a crossing, a minimum-power reversal may simply send
        # the robot back across the goal. Allow a little more room if it settles here.
        tolerance = t.search_tolerance_deg + (SCAN_OVERSHOOT_ALLOWANCE_DEG if self.scan_crossed_goal else 0.)
        if abs(error) > math.radians(tolerance):
            reason = None
            if self.scan_active_s - self.scan_motion_at >= SCAN_NO_MOTION_S:
                reason = f"encoders moved less than 1° in {SCAN_NO_MOTION_S:g} s of commanded turning"
            elif self.scan_active_s - self.scan_gain_at >= SCAN_NO_GAIN_S:
                reason = f"no further 1° improvement in {SCAN_NO_GAIN_S:g} s of commanded turning"
            if reason:
                self.phase = self.state = "SCAN_STALLED"
                self.scan_stall_detail = (f"Scan stopped at {self.scan_step}/{SCAN_STOPS} · {reason}"
                                          f" · {abs(math.degrees(error)):.1f}° from goal")
                return 0.0, 0.0
            self.stationary_since = None
            self.phase = "SCAN_TURN"
            self.state = f"SCAN_TURN {self.scan_step}/{SCAN_STOPS}"
            turn = self._scan_turn(now, error)
            return turn, -turn
        self.phase = "SCAN_LOOK"
        if not self._stationary() or (self.scan_nudge_origin is not None and now < self.scan_nudge_end + SETTLE):
            self.stationary_since = None
            self.state = "SETTLING"
            return 0.0, 0.0
        self.state = f"SCAN_LOOK {self.scan_step}/{SCAN_STOPS}"
        if self.stationary_since is None:
            self.stationary_since = now
        # Check capture time: a blurry frame that sat in a JPEG queue cannot
        # authorize the next sweep step, even when detection just completed.
        if self.stationary_since is not None and self.frame_time >= self.stationary_since + t.search_pause:
            if self.scan_step == SCAN_STOPS:
                self.phase = self.state = "SCAN_DONE"
            else:
                self._start_step()
        return 0.0, 0.0

    def step(self, now, observation=None):
        """Return wheel percentages; repeated image stamps never advance recognition."""
        self._finish_scan_command(now)
        if self.odom_time is None or not 0 <= now - self.odom_time < ODOM_MAX_AGE:
            self.pause(now)
            self.state = "WAIT_ENCODERS"
            return 0, 0
        self._expire_video(now)
        oldest_allowed = now - FRAME_MAX_AGE
        stamp = observation.captured_at if observation is not None else None
        at_capture = None
        if (stamp is not None and oldest_allowed < stamp <= now
                and stamp > max(self.frame_time, self.capture_floor)):
            at_capture = self._capture_pose(stamp)
        # A new usable exposure extends the sequence up to its capture time.
        # Only measure the gap through "now" while waiting for the next usable frame.
        gap_end = stamp if at_capture is not None else now
        if self.have_video and not self.paused and self.frame_time <= gap_end - FRAME_MAX_AGE:
            self.pause(self.frame_time + FRAME_MAX_AGE)
        if self.confirm_after is not None and not self._stationary():
            self.confirm_after = max(self.confirm_after, now + SETTLE)
        if self.settle_until is not None and not self.cruise and not self._stationary():
            self.settle_until = max(self.settle_until, now + SETTLE)
        if at_capture is not None and stamp > self.capture_floor:
            self.have_video, self.frame_time, self.paused = True, stamp, False
            if observation.has_tag():
                self._see_tag(now, observation, at_capture)
            else:
                self._no_tag(now)
        if self.paused or not self.have_video or self.frame_time <= oldest_allowed:
            self.state = "WAIT_VIDEO"
            return 0, 0
        if self.confirmed == 1:
            self.state = "ACQUIRING"
            return 0, 0
        if self.phase == "TRACK":
            wheels = self._tracking_wheels(now)
        elif self.phase == "RECOVER":
            wheels = self._recover(now)
        elif self.phase in ("SEARCH_WAIT", "SCAN_TURN", "SCAN_LOOK"):
            wheels = self._search(now)
        else:
            self.state = self.phase
            return 0, 0
        command = tuple(round(100 * clamp(wheel, -MAX_DUTY, MAX_DUTY)) for wheel in wheels)
        if self.phase == "SCAN_TURN" and any(command):
            self.scan_command_at = now
        return command
