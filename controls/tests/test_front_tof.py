import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from front_tof import BumperBrake, FrontClearance, StraightRangeCheck, qualified_range
from navigation import Geometry, Navigator


class FrontTofTests(unittest.TestCase):
    def test_straight_range_check_matches_a_stationary_wall_and_flags_a_frozen_echo(self):
        nav=Navigator(Geometry(wheel_diameter_m=.065868))
        check=StraightRangeCheck()
        for i in range(8):
            t=1+i*.1
            nav.update_odometry("board",i*160,-i*160,t)
            samples=[dict(self.sample,age_ms=0,mm=round(400-i*8.62)),dict(self.sample,age_ms=0,mm=400)]
            check.update(nav,samples,t)
        self.assertTrue(check.results[0]["agrees"])
        self.assertFalse(check.results[1]["agrees"])
        check.update(nav,None,t)
        self.assertEqual(check.results,[None,None])
    def test_bumper_brake_predicts_stopping_and_holds_until_clear(self):
        guard=BumperBrake(18.35)
        def drive(mm,v=.06):
            pair=[dict(self.sample,mm=mm,age_ms=30),dict(self.sample,mm=200)]
            return guard.limit((48,48),(30,30),pair,.02,v,True)[0]
        self.assertEqual(drive(400),(48,48))
        self.assertEqual(drive(110),(30,30))
        self.assertIsNone(drive(80,.25))
        self.assertIsNone(drive(83))
        self.assertEqual(drive(105),(30,30))
        self.assertIsNone(drive(46))

    def test_bumper_brake_ignores_absent_or_stale_echoes_and_checks_encoders(self):
        guard=BumperBrake(18.35)
        samples=[dict(self.sample,mm=400)]*2
        for pair,age in ((samples,.2),([samples[0],None],.01),(None,.01)):
            self.assertEqual(guard.limit((30,30),(0,0),pair,age,.06,True)[0],(30,30))
        self.assertIsNone(guard.limit((30,30),(0,0),samples,.01,.06,False)[0])
        self.assertIsNone(guard.limit((0,0),(30,30),None,0,.05,False)[0])
        self.assertEqual(guard.limit((-30,-30),(0,0),None,0,0,False)[0],(-30,-30))

    def test_brake_uses_each_live_echo_and_releases_when_that_echo_disappears(self):
        guard=BumperBrake(18.35)
        far=dict(self.sample,mm=450)
        near=dict(self.sample,mm=32)
        forward=(40,40)
        def drive(pair,cmd=forward,encoders=True):
            return guard.limit(cmd,(0,0),pair,0,.05,encoders)[0]
        for side in (0,1):
            pair=[None,None]
            self.assertEqual(drive(pair),forward)
            pair[side]=near
            self.assertIsNone(drive(pair))
            pair[side]=None
            pair[1-side]=far
            self.assertEqual(drive(pair),forward)
            pair[side]=far
            self.assertEqual(drive(pair),forward)
            pair[side]=near
            self.assertIsNone(drive(pair))
            self.assertEqual(drive([None,None],(0,0)),(0,0))
        self.assertIsNone(drive([None,None],encoders=False))

    def test_lone_echo_never_sets_speed_or_distance_but_still_brakes(self):
        guard=BumperBrake(18.35)
        for side in (0,1):
            for mm, expected in ((400,(60,60)), (115,(60,60)), (40,None)):
                pair=[None,None]
                pair[side]=dict(self.sample,mm=mm)
                self.assertEqual(guard.measurement_pair(pair,0),[None,None])
                self.assertEqual(guard.limit((60,60),(0,0),pair,0,.05,True)[0],expected)
            self.assertEqual(guard.limit((60,60),(0,0),[],0,.05,True)[0],(60,60))
        pair=[dict(self.sample,mm=115)]*2
        self.assertEqual(guard.measurement_pair(pair,0),[115,115])
        self.assertEqual(guard.limit((60,60),(0,0),pair,0,.05,True)[0],(30,30))

    def test_bumper_cross_check_accepts_only_coherent_moderate_returns(self):
        s=dict(self.sample,mm=400,signal_kcps=9100,ambient_kcps=1050,sigma_mm=1.25)
        self.assertEqual(BumperBrake.ranges([s,s|{"mm":402}],0),[400,402])
        for changes in ({"mm":450},{"sigma_mm":3},{"state":"bus_error"},{"signal_kcps":2900}):
            self.assertIn(None,BumperBrake.ranges([s,s|changes],0))
    def setUp(self):
        self.sample = dict(state="valid", status=0, mm=150, age_ms=150,
                           signal_kcps=3000, ambient_kcps=120, sigma_mm=10.0)

    def test_thresholds_include_equality_and_account_for_network_age(self):
        self.assertEqual(qualified_range(self.sample, .100)[0], 150)
        for changes, age in (({"signal_kcps": 2999}, 0), ({"ambient_kcps": 121}, 0),
                             ({"sigma_mm": 10.25}, 0), ({}, .101), ({"status": 1}, 0),
                             ({"state": "bus_error"}, 0), ({"mm": 0}, 0), ({"mm": 65535}, 0),
                             ({"age_ms": -1}, 0), ({"sigma_mm": float('nan')}, 0),
                             ({"ambient_kcps": False}, 0), ({"sigma_mm": None}, 0)):
            with self.subTest(changes=changes, age=age):
                self.assertIsNone(qualified_range(self.sample | changes, age)[0])
        self.assertEqual(qualified_range(self.sample | {"ambient_kcps": 0}, 0)[0], 150)

    def test_old_firmware_can_display_distance_but_cannot_authorize_backup_or_clearance(self):
        legacy = {k: self.sample[k] for k in ("state", "status", "age_ms", "mm")}
        self.assertEqual(qualified_range(legacy, 0), (None, "150 mm (unverified)"))
        guard = FrontClearance()
        self.assertIsNone(guard.update([legacy, None], 0))
        self.assertEqual(guard.update([self.sample, None], 0), "FRONT_BLOCKED")
        self.assertIsNone(guard.update([legacy | {"mm": 300}, None], 0))
        self.assertIsNone(guard.update(None, 0))
        self.assertEqual(guard.update([self.sample, None], 0), "FRONT_BLOCKED")
        self.assertEqual(guard.update([self.sample | {"mm": 151}, None], 0), "TOF_CLEAR")
        self.assertIsNone(guard.update([self.sample | {"mm": 151}, None], 0))
