"""Limit signed wheel requests immediately before sending them to the motor PCB."""
from __future__ import annotations


MAX_PERCENT = 90
BREAKAWAY_PERCENT = 30
SECONDS_PER_100_POINTS = 0.4
RATE = 100.0 / SECONDS_PER_100_POINTS
# A stalled control thread must not send all its missed increments in one packet.
MAX_STEP_SECONDS = 0.10
# 100 counts/s is about 5.4 mm/s on the measured wheels.
REVERSAL_MAX_CPS = 100

# Loaded B chassis on the December 2 test surface. Keys are requested (left, right)
# wheel percentages, values are the measured low-speed pivot settings.
B_MOTOR_MAC = "02:00:00:00:00:02"  # Local example identifier for board-specific trim.
B_PIVOT_DUTIES = {(30, -30): (30, -32), (-30, 30): (-31, 30)}


def balanced_pivot(target, motor_mac):
    if motor_mac == B_MOTOR_MAC:
        return B_PIVOT_DUTIES.get(target, target)
    return target


def _sign(value):
    return (value > 0) - (value < 0)


class _WheelRamp:
    def __init__(self):
        self.applied = self.planned = self.target = 0
        self.pin_sign = self.trend = 0
        self.anchor = self.fraction = self.next_fraction = 0.0

    def plan(self, target, now, *, gamepad_manual):
        if not gamepad_manual and 0 < abs(target) < BREAKAWAY_PERCENT:
            target = _sign(target) * BREAKAWAY_PERCENT
        self.target = target
        trend = _sign(target - self.applied)
        if trend != self.trend:
            # A changing wheel can begin braking as soon as the previous
            # acknowledged step permits it. Time at a steady duty earns no credit.
            if self.trend == 0:
                self.anchor = now
            self.trend = trend
            self.fraction = 0.0
        if target and self.applied == 0:
            # Start at breakaway. Time on the ramp above it starts at its acknowledgement.
            self.planned = _sign(target) * min(abs(target), BREAKAWAY_PERCENT)
            self.next_fraction = 0.0
            return self.planned
        elapsed = min(MAX_STEP_SECONDS, max(0.0, now - self.anchor))
        budget = elapsed * RATE + self.fraction
        steps = min(abs(target - self.applied), int(budget + 1e-9))
        self.planned = self.applied + trend * steps
        if target == 0 and abs(self.planned) <= BREAKAWAY_PERCENT:
            self.planned = 0
        self.next_fraction = max(0.0, budget - steps) if self.planned != target else 0.0
        return self.planned

    def acknowledge(self, now):
        if self.planned != self.applied or self.planned == self.target:
            self.anchor, self.fraction = now, self.next_fraction
        if self.planned == self.target:
            self.trend = 0  # A steady command cannot save up ramp time.
        self.applied = self.planned
        if self.applied:
            self.pin_sign = _sign(self.applied)  # The board retains DIR at zero duty.


class MotorOutput:
    """One outstanding /drive request. Times are PC monotonic seconds.

    Call next immediately before sending. After a successful reply call
    acknowledge. Reset after a lost session, uncertain reply, or immediate stop.
    The first packet of a new session always establishes a zero baseline.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self._sides = (_WheelRamp(), _WheelRamp())
        self._first = True
        self._pending = False
        self._balance_target = None
        self._balance_origin = None

    @property
    def wheels(self):
        return self._sides[0].applied, self._sides[1].applied

    def _balance(self, target, motor_mac, encoders):
        base = balanced_pivot(target, motor_mac)
        if (motor_mac != B_MOTOR_MAC or abs(target[0]) != 30 or abs(target[1]) != 30
                or encoders is None or len(encoders) != 2 or not all(type(c) is int for c in encoders)):
            self._balance_target = self._balance_origin = None
            return base
        if self._balance_target != target:
            self._balance_target, self._balance_origin = target, tuple(encoders)
            return base
        left = _sign(target[0]) * (encoders[0] - self._balance_origin[0])
        # Right raw counts decrease when that wheel rolls forward.
        right = _sign(target[1]) * (self._balance_origin[1] - encoders[1])
        error = left - right
        # Forward trials tracked well without trim; tolerate small start/coast differences.
        threshold = 48 if target == (30, 30) else 16
        if abs(error) < threshold:
            return base
        boost = min(2, 1 + (abs(error) - threshold) // 19)
        if error > 0:
            return base[0], base[1] + _sign(target[1]) * boost
        return base[0] + _sign(target[0]) * boost, base[1]

    def next(self, target: tuple[int, int], now: float, *, motor_mac=None, encoders=None, wheel_cps=None, gamepad_manual=False) -> tuple[int, int]:
        if self._pending:
            raise RuntimeError("Previous wheel request still needs acknowledgement or reset")
        target = self._balance(target, motor_mac, encoders)
        peak = max(abs(target[0]), abs(target[1]))
        if peak > MAX_PERCENT:
            target = tuple(_sign(v) * ((abs(v) * MAX_PERCENT + peak // 2) // peak) for v in target)
        # On this PCB changing either DIR pin disables the common RUN and zeros
        # both outputs. Reach a confirmed joint zero before such a transition.
        changing_direction = any(v and side.pin_sign and _sign(v) != side.pin_sign
                                 for v, side in zip(target, self._sides))
        # Zero PWM precedes the mechanical stop. Keep the bridge idle until
        # the next sync origin can be taken without counting the old motion.
        if wheel_cps is not None:
            opposing = any(v and _sign(v)*rate < -REVERSAL_MAX_CPS for v, rate in zip(target,wheel_cps))
            if (changing_direction and max(map(abs,wheel_cps)) > REVERSAL_MAX_CPS) or (not any(self.wheels) and opposing):
                target = (0, 0)
        if any(self.wheels) and any(v and _sign(v) != side.pin_sign for v, side in zip(target, self._sides)):
            target = (0, 0)
        if self._first:
            target = (0, 0)
        self._pending = True
        return tuple(side.plan(value, now, gamepad_manual=gamepad_manual) for side, value in zip(self._sides, target))

    def acknowledge(self, now: float):
        if not self._pending:
            raise RuntimeError("No wheel request to acknowledge")
        # Use the reply as the latest possible time a changed command reached
        # the board. Identical keepalives leave a pending fractional step intact.
        for side in self._sides:
            side.acknowledge(now)
        self._pending = self._first = False
