"""Qualify front VL53L4CD samples for navigation and forward braking."""
import math

MIN_SIGNAL_KCPS = 3000
MAX_SIGMA_MM = 10
MIN_SIGNAL_AMBIENT_RATIO = 25
MAX_AGE_MS = 250
OBSTACLE_MM = 150
BACKUP_PERCENT = 45
QUALITY_FIELDS = ("signal_kcps", "ambient_kcps", "sigma_mm")


def sensor_pair(records):
    return tuple(records[i] if isinstance(records, list) and i < len(records) else None for i in (0, 1))


def has_quality_fields(sample):
    return isinstance(sample, dict) and all(key in sample for key in QUALITY_FIELDS)


def qualified_range(sample, packet_age_s, *, min_ratio=MIN_SIGNAL_AMBIENT_RATIO):
    """Return (millimeters, display text). Only a fresh, qualified measurement has a distance."""
    if not isinstance(sample, dict):
        return None, "unavailable"
    if sample.get("state") != "valid":
        return None, str(sample.get("state") or "unavailable")
    mm, age = sample.get("mm"), sample.get("age_ms")
    if type(age) is not int or not 0 <= age <= MAX_AGE_MS or not 0 <= packet_age_s <= (MAX_AGE_MS - age) / 1000:
        return None, "stale"
    if type(mm) is not int or not 1 <= mm <= 1200:
        return None, "invalid range"
    if not has_quality_fields(sample):
        return None, f"{mm} mm (unverified)"
    if type(sample.get("status")) is not int or sample["status"] != 0:
        return None, "invalid status"
    signal, ambient, sigma = (sample[key] for key in QUALITY_FIELDS)
    if (type(signal) is not int or type(ambient) is not int or type(sigma) not in (int, float) or
            not 0 <= signal <= 65535 * 8 or not 0 <= ambient <= 65535 * 8):
        return None, "invalid quality"
    if signal < MIN_SIGNAL_KCPS:
        return None, "weak signal"
    if not 0 <= sigma <= MAX_SIGMA_MM:
        return None, "invalid sigma"
    if signal < min_ratio * ambient:
        return None, "high ambient"
    return mm, f"{mm} mm"


def rear_surface_ranges(records, packet_age_s, readings, expected_m, aligned):
    """Corroborate a low-ratio channel only on the optically aligned, measured rear target."""
    if not aligned or None not in readings or all(v is None for v in readings):
        return readings, False
    samples = sensor_pair(records)
    pair = [qualified_range(s,packet_age_s,min_ratio=15.5)[0] for s in samples]
    if (all(v is not None and 120 <= v <= 232 for v in pair)
            and abs(pair[0]-pair[1]) <= 8
            and all(s["signal_kcps"] >= 8500 and s["sigma_mm"] <= 2 for s in samples)
            and all(abs(v/1000-predicted)<.04 for v,predicted in zip(pair,expected_m))):
        return pair, True
    return readings, False


class FrontClearance:
    def __init__(self):
        self.backing = False

    def update(self, records, packet_age_s):
        ranges = [qualified_range(sample, packet_age_s)[0] for sample in sensor_pair(records)]
        was_backing = self.backing
        self.backing = any(mm is not None and mm <= OBSTACLE_MM for mm in ranges)
        if self.backing:
            return "FRONT_BLOCKED" if None in ranges else "TOF_BACKUP"
        if was_backing and any(mm is not None for mm in ranges):
            return "TOF_CLEAR"
        return None


class BumperBrake:
    """Limit forward travel toward a flat obstacle in the follower's front beams."""
    def __init__(self, sensor_recess_mm):
        self.recess = sensor_recess_mm
        self.stop_ranges = {}

    @staticmethod
    def ranges(samples, packet_age):
        pair = sensor_pair(samples)
        strict = [qualified_range(s,packet_age)[0] for s in pair]
        if None not in strict:
            return strict
        # The loaded cardboard test target gives coherent low-sigma returns even
        # under room light. Require two matching beams to accept a moderate ratio.
        moderate = [qualified_range(s,packet_age,min_ratio=6)[0] for s in pair]
        if (None not in moderate and abs(moderate[0]-moderate[1]) <= 15
                and all(s["sigma_mm"]<=2 for s in pair)):
            return moderate
        return strict

    @classmethod
    def measurement_pair(cls, samples, packet_age):
        ranges = cls.ranges(samples, packet_age)
        return ranges if None not in ranges else [None, None]

    def limit(self, target, wheels, samples, packet_age, forward_mps, encoders_ok):
        if sum(target) <= 0 and sum(wheels) <= 0:
            self.stop_ranges.clear()
            return target, None
        if not encoders_ok:
            return None, "Front brake · waiting for encoders"
        samples_by_side = sensor_pair(samples)
        ranges = self.ranges(samples, packet_age)
        speed = max(60., 1000*forward_mps)
        slow = False
        for side, mm in enumerate(ranges):
            if mm is None:
                self.stop_ranges.pop(side, None)
                continue
            age = packet_age + samples_by_side[side]["age_ms"]/1000
            gap = mm - self.recess
            # Include the measured 5 mm outside-corner allowance and wheel coast.
            stop_gap = 20 + 5 + speed*(age+.15)
            if side in self.stop_ranges and mm >= self.stop_ranges[side]+12:
                del self.stop_ranges[side]
            if gap <= stop_gap:
                self.stop_ranges.setdefault(side, mm)
            slow |= gap < max(130, stop_gap+70)
        if self.stop_ranges:
            return None, "Front brake · obstacle"
        # Enter the final approach at breakaway duty, even if RT is held fully.
        peak = max(map(abs,target))
        if None not in ranges and slow and peak > 30 and sum(target)>0:
            return tuple(round(v*30/peak) for v in target), "Front brake · slow approach"
        return target, None


class StraightRangeCheck:
    """Display agreement with a stationary surface over straight motion."""
    def __init__(self):
        self.anchors=[None,None]
        self.results=[None,None]

    def update(self, nav, records, stamp):
        for side,mm in enumerate(BumperBrake.measurement_pair(records,0)):
            if mm is None:
                self.anchors[side]=self.results[side]=None
                continue
            echo=stamp-records[side]["age_ms"]/1000
            pose=nav._capture_pose(echo)
            if pose is None:
                self.anchors[side]=self.results[side]=None
                continue
            anchor=self.anchors[side]
            if anchor is None:
                self.anchors[side]=(echo,pose,mm)
                continue
            t0,p0,r0=anchor
            dt=echo-t0
            if dt<.45:
                continue
            self.anchors[side]=(echo,pose,mm)
            yaw=math.radians(p0.heading_deg)
            dx,dy=pose.x_m-p0.x_m,pose.y_m-p0.y_m
            travel=1000*(dx*math.cos(yaw)+dy*math.sin(yaw))
            if dt>.8 or abs(pose.heading_deg-p0.heading_deg)>3 or abs(travel)<15:
                self.results[side]=None
                continue
            change=r0-mm
            self.results[side]=dict(stamp=echo,wheel_mm_s=round(travel/dt),tof_mm_s=round(change/dt),
                                    agrees=abs(change-travel)<=max(8,.2*abs(travel)))
