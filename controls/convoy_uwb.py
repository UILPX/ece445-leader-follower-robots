"""Cross-car UWB observations in the follower body frame."""
import math
import re
from collections import deque

import numpy as np

from navigation import Pose


def parse_uwb(port):
    line = port.get("line") or ""
    pattern = (r"tid:(\d+),mask:([0-9a-fA-F]+),seq:(\d+),range:\(([^)]*)\),ancid:\(([^)]*)\)")
    match = re.search(pattern, line.replace(" ", ""))
    links = []
    if match:
        try:
            mask = int(match[2],16)
            for i,(distance,anchor) in enumerate(zip(match[4].split(","),match[5].split(","))):
                if mask & (1 << i) and int(anchor)>=0 and int(distance)>0:
                    links.append({"tag":int(match[1]),"anchor":int(anchor),"cm":int(distance)})
        except ValueError:
            links.clear()
    return {"line":line, "age_ms":port.get("age_ms"), "links":links}


class CrossCarRanges:
    """Use calibrated cross-car distances, with a visual reference for mirror ambiguity."""
    def __init__(self, mount):
        half = mount["baseline_mm"] / 2000
        fore = mount["forward_of_body_center_mm"] / 1000
        self.antennas = np.array([[fore,-half],[fore,half]])
        self.initial_bias = np.array(mount.get("aligned_median_bias_mm",[0]*4))/1000
        self.reset()

    def reset(self):
        self.keys = None
        self.offsets = deque(maxlen=9)
        self.accepted = -math.inf
        self.latest_ranges = None
        self.range_stamp = -math.inf
        self.pose_conflict = False
        self.consistency_history = deque(maxlen=32)
        self.reanchored = False
        self.recent_ranges = deque(maxlen=3)
        self.coarse = None

    def coarse_position(self, distances, prior):
        # Each column measures one leader antenna from both ends of our
        # baseline. Their squared range differences measure its lateral offset.
        d = distances.reshape(2,2)
        baseline = self.antennas[1,1]-self.antennas[0,1]
        fore = self.antennas[0,0]
        if np.min(d)<=0 or np.max(np.abs(np.diff(d,axis=0)))>baseline+.13 or np.max(np.abs(np.diff(d,axis=1)))>baseline+.13:
            # A single obstructed path can corrupt the left/right difference.
            # Three consistent ranges can still correct range along the last bearing.
            ordered = np.sort(distances)
            triples = (ordered[:3],ordered[1:])
            cluster = min(triples,key=np.ptp)
            antenna_x = prior[0]+fore*math.cos(prior[2])-fore
            antenna_y = prior[1]+fore*math.sin(prior[2])
            norm = math.hypot(antenna_x,antenna_y)
            if cluster[0]<=0 or np.ptp(cluster)>2*baseline+.06 or norm<.15:
                return None
            scale = np.median(cluster)/norm
            return Pose(antenna_x*scale+fore*(1-math.cos(prior[2])),
                        antenna_y*scale-fore*math.sin(prior[2]),math.degrees(prior[2]))
        radius = math.sqrt(max(0.,np.mean(d*d)-baseline**2/2))
        if radius<.10:
            return None
        y = float(np.clip(np.mean(d[0]**2-d[1]**2)/(2*baseline),-radius,radius))
        predicted_x = prior[0]+fore*math.cos(prior[2])-fore
        if abs(predicted_x)<.12 and abs(y)<.85*radius:
            return None  # A broadside prior cannot choose the fore/aft mirror.
        x = math.copysign(math.sqrt(max(0.,radius**2-y**2)),predicted_x)
        return Pose(fore+x-fore*math.cos(prior[2]), y-fore*math.sin(prior[2]), math.degrees(prior[2]))

    def packet(self, now, sample):
        stamp, board = sample
        ports = board.get("uwb", [])
        if len(ports)!=2 or not 0 <= now-stamp < .32:
            return None
        values, times, keys = [], [], []
        for tag,port in enumerate(ports):
            age = port.get("age_ms")
            if type(age) is not int or age<0 or now-stamp+age/1000 > .32:
                return None
            links = {r["anchor"]:r["cm"] for r in parse_uwb(port)["links"] if r["tag"]==tag}
            if set(links)!={6,7}:
                return None
            keys.append(port.get("range_frames",port["line"]))
            times.append(stamp-age/1000)
            values.extend([links[7]/100,links[6]/100])
        if abs(times[0]-times[1])>.12 or self.keys and any(a==b for a,b in zip(self.keys,keys)):
            return None
        self.keys=keys
        self.range_stamp = sum(times)/2
        self.latest_ranges = np.array(values)
        return self.range_stamp, self.latest_ranges

    def expected(self, x):
        c,s = math.cos(x[2]),math.sin(x[2])
        leader = self.antennas @ np.array([[c,s],[-s,c]]) + x[:2]
        # B left to A left/right, followed by B right to A left/right.
        return np.linalg.norm(leader[None,:,:]-self.antennas[:,None,:],axis=2).ravel()

    def check_consistency(self, stamp, residual):
        # Use independent, time-aligned quartets. A single obstructed link or a
        # missing packet is not evidence that the wheel-based pose is wrong.
        farther = np.count_nonzero(residual > .25) >= 3
        nearer = np.count_nonzero(residual < -.25) >= 3
        shape_changed = np.count_nonzero(abs(residual) > .12) >= 2
        verdict = 1 if farther else -1 if nearer else 2 if shape_changed else 0 if max(abs(residual)) <= .12 else None
        history = self.consistency_history
        if history and (stamp <= history[-1][0] or stamp-history[-1][0] > 1.
                        or verdict != history[-1][1]):
            history.clear()
        history.append((stamp, verdict))
        if verdict is not None and len(history)>=3 and stamp-history[0][0] >= .20:
            self.pose_conflict = verdict != 0

    def fit_external(self, distances, seed):
        # The antenna baselines admit a mirror solution. Stay on the branch
        # selected by the last pose. Range comes from the current measurements.
        if np.any(distances <= 0):
            return None
        x = seed.copy()
        radius = np.linalg.norm(x[:2])
        if radius < .05:
            return None
        x[:2] *= np.median(distances) / radius
        anchor = x.copy()
        penalty = np.diag([.0025, .0025, .008])
        for _ in range(10):
            expected = self.expected(x)
            jac = np.column_stack([(self.expected(x+step*.001)-expected)/.001 for step in np.eye(3)])
            delta = np.linalg.solve(jac.T@jac + penalty,
                                    jac.T@(distances-expected) - penalty@(x-anchor))
            x += delta
            if np.linalg.norm(delta) < .0001:
                break
        if np.max(np.abs(distances-self.expected(x))) > .035:
            return None
        return x

    def update(self, stamp, ranges, center, clear):
        x = np.array([center.x_m,center.y_m,math.radians(center.heading_deg)])
        self.reanchored = False
        self.coarse = None
        expected = self.expected(x)
        offset = ranges - expected
        if clear:
            self.recent_ranges.clear()
            self.pose_conflict = False
            self.consistency_history.clear()
            if not self.offsets or np.max(np.abs(offset-np.median(self.offsets,axis=0))) < .22:
                self.offsets.append(offset)
            return None
        bias = np.median(self.offsets,axis=0) if self.offsets else self.initial_bias
        distances = ranges-bias
        residual = distances-expected
        self.recent_ranges.append((stamp,ranges.copy()))
        self.check_consistency(stamp, residual)
        # Confirm the radio against its own independent samples. Wheel disagreement
        # triggers a measurement fit, regardless of the size or sign of the error.
        if self.pose_conflict or np.max(np.abs(residual))>.12 or abs(np.median(residual))>.07 or len(self.offsets)<3:
            if (len(self.recent_ranges)<2 or not 0<stamp-self.recent_ranges[-2][0]<.40
                    or any(np.max(np.abs(ranges-prev)) > .08+.8*(stamp-t) for t,prev in list(self.recent_ranges)[-2:])):
                return None
            self.coarse = self.coarse_position(distances,x)
            if self.coarse is None or len(self.offsets)<3:
                return None
            seed = np.array([self.coarse.x_m,self.coarse.y_m,x[2]])
            corrected = self.fit_external(distances,seed)
            if corrected is None:
                return None
            self.accepted = stamp
            self.reanchored = True
            return Pose(*corrected[:2],math.degrees(corrected[2]))
        # Reject whole quartets inconsistent with the seeded mirror branch or a blocked link.
        if np.max(np.abs(residual))>.20 or np.sqrt(np.mean(residual**2))>.14:
            return None
        H=np.column_stack([(self.expected(x+axis*.001)-expected)/.001 for axis in np.eye(3)])
        # Encoder prior regularizes poorly observed lateral motion and heading on a straight approach.
        sigma=.045
        prior=np.array([.075,.075,math.radians(8)])
        delta=np.linalg.solve(H.T@H+np.diag((sigma/prior)**2), H.T@residual)
        if np.linalg.norm(delta[:2])>.12 or abs(delta[2])>math.radians(15):
            return None
        if np.max(np.abs(residual-H@delta))>.10:
            return None
        self.accepted=stamp
        return Pose(x[0]+delta[0],x[1]+delta[1],math.degrees(x[2]+delta[2]))
