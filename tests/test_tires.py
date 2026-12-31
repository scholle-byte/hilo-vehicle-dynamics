"""Regression cases for transient inverse yaw, tire demands and custom hubs."""
from dataclasses import replace
import unittest

import numpy as np
from numpy.testing import assert_allclose

from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.dynamics import sample
from hilo_vehicle_dynamics.model import Plan, PROFILES, Road, Settings
from hilo_vehicle_dynamics.planner import plan
from hilo_vehicle_dynamics.road import demo, make_road
from hilo_vehicle_dynamics.tires import G, TUNES


GT = PROFILES["GT"]


def circle(radius=40., direction=1):
    a = direction*np.linspace(0., 2.*np.pi, 256, endpoint=False)
    width = np.full(len(a), 5.)
    xyz = np.column_stack((radius*np.cos(a), radius*np.sin(a), a*0.))
    return Road(xyz, width, width, np.zeros(len(a)), True)


def motion(road, speed, curvature=0.):
    z = np.zeros(len(road.xyz))
    return Plan(road.xyz, z, speed+z, curvature+z, z+1., z, "Reference", {})


class TestTires(unittest.TestCase):
    def test_open_arc_steers_through_both_ends(self):
        for count in (9,17,81):
            angles = np.linspace(0.,2.,count)
            if count==81:
                angles[1],angles[-2] = .002,1.999
            points = np.column_stack((40*np.sin(angles),40*(1-np.cos(angles)),angles*0))
            for sign in (1,-1):
                with self.subTest(count=count, direction=sign):
                    src = points[::sign]
                    r = make_road(src)
                    assert_allclose(r.xyz[[0,-1]],src[[0,-1]],atol=1.e-10)
                    p,s,report = run(r,Settings(mode='CENTER',tires=True,speed_kmh=60.),24.)
                    assert_allclose(p.curvature,sign/40.,rtol=.06)
                    steer = np.degrees(sign*s['steer'][:,:2])
                    self.assertGreater(steer.min(),3.4)
                    self.assertLess(steer.max(),4.3)
                    self.assertLess(report['max_steer_rate_deg_s'],2.)
                    assert_allclose(s['speed'],60./3.6,atol=1.e-8)

    def test_sparse_endpoint_requires_more_geometry(self):
        points = [[0,0,0],[100,0,0],[110,1.8,0]]
        for order in (1,-1):
            with self.assertRaisesRegex(ValueError,'Ambiguous road end'):
                make_road(points[::order],width=8.)

    def test_constant_speed_straight_and_rest(self):
        r = make_road([[0, 0, 0], [100, 0, 0]])
        p = motion(r, 20.)
        a = sample(r, GT, p, 25., tires=True)
        for key in ("tire_slip_front", "tire_slip_rear", "sideslip", "steer", "tire_limited"):
            assert_allclose(a[key], 0., atol=1e-10)
        tune = TUNES["GT"]
        assert_allclose(a["load_front"], tune.front_share*tune.mass*G)
        assert_allclose(a["load_rear"], (1.-tune.front_share)*tune.mass*G)
        p = plan(r, GT, Settings(mode="CENTER", start_kmh=0., end_kmh=0., pace=.6))
        a = sample(r, GT, p, 30., tires=True)
        assert_allclose(a["speed"][[0,-1]], 0., atol=1.e-8)
        assert_allclose(a["yaw_rate"], 0., atol=1.e-12)
        self.assertTrue(np.all(np.diff(a["spin"], axis=0) >= 0.))

    def test_static_load_transfer_under_braking_and_power(self):
        r = make_road([[0, 0, 0], [80, 0, 0]])
        t = TUNES["GT"]
        for acceleration in (-4., 4.):
            p = motion(r, np.sqrt(900. + 2.*acceleration*r.xyz[:,0]))
            a = sample(r, GT, p, 30., tires=True)
            expected = t.mass*(t.front_share*G - t.height*acceleration/GT.wheelbase)
            assert_allclose(a["load_front"], expected, atol=1.e-7)
            assert_allclose(a["load_front"]+a["load_rear"], t.mass*G, atol=1.e-7)
            assert_allclose(a["force_x_front"]+a["force_x_rear"], acceleration*t.mass)
            if acceleration > 0.:
                assert_allclose(a["force_x_front"], 0.)
            else:
                self.assertTrue(np.all(a["force_x_front"] < a["force_x_rear"]))

    def test_steady_turn_moment_balance_and_mirror_symmetry(self):
        pairs = []
        tune = TUNES["GT"]
        for sign in (-1, 1):
            r = circle(direction=sign)
            p = motion(r, 15., sign/40.)
            a = sample(r, GT, p, 24., tires=True)
            assert_allclose(a["yaw_rate"], sign*15./40., atol=1.e-10)
            assert_allclose((1.-tune.front_share)*a["force_y_front"],
                            tune.front_share*a["force_y_rear"], atol=1.e-8)
            self.assertTrue(np.all(sign*a["tire_slip_front"] > 0.))
            self.assertTrue(np.all(sign*a["tire_slip_rear"] > 0.))
            self.assertFalse(a["tire_limited"].any())
            pairs.append(a)
        for key in ("sideslip", "tire_slip_front", "tire_slip_rear", "body_roll"):
            assert_allclose(pairs[0][key], -pairs[1][key], atol=1.e-9)
        assert_allclose(pairs[0]["steer"], -pairs[1]["steer"][:,[1,0,3,2]], atol=1.e-9)
        assert_allclose(pairs[0]["spin"], pairs[1]["spin"][:,[1,0,3,2]], atol=1.e-8)

    def test_profile_balance_and_grip_demand(self):
        r = circle()
        p = motion(r, 14., 1./40.)
        extra = []
        for name in ("GT", "SPORT", "SUV"):
            k = sample(r, PROFILES[name], p, 24.)
            a = sample(r, PROFILES[name], p, 24., tires=True)
            extra.append(np.mean(a["steer"][:, :2]-k["steer"][:, :2]))
            self.assertLess(a["sideslip"][0], k["sideslip"][0])
            assert_allclose(a["xyz"], k["xyz"], atol=1.e-12)
            assert_allclose(a["t"], k["t"])
        self.assertLess(extra[0], extra[1])
        self.assertLess(extra[1], extra[2])
        wet = sample(r, replace(GT, mu=.28), p, 24., tires=True)
        self.assertTrue(wet["tire_limited"].all())
        self.assertGreater(wet["demand_rear"].max(), 1.)

    def test_seam_and_fps_independence(self):
        r = demo("CIRCUIT")
        p = plan(r, GT, Settings(mode="CENTER", pace=.5))
        a = sample(r, GT, p, 24., tires=True)
        b = sample(r, GT, p, 48., tires=True)
        for key in a:
            assert_allclose(a[key][:-1], b[key][:-1:2], atol=1.e-9, err_msg=key)
            if key not in ("t", "distance", "yaw", "spin"):
                assert_allclose(a[key][0], a[key][-1], atol=1.e-9)
        self.assertLess(np.max(abs(np.diff(a["yaw"]))), .08)
        self.assertLess(np.max(abs(np.diff(a["steer"], axis=0))), .035)

    def test_transient_yaw_and_step_convergence(self):
        r = demo("CORKSCREW")
        p = plan(r, GT, Settings(mode="CENTER", pace=.6))
        k = sample(r, GT, p, 24.)
        a = sample(r, GT, p, 24., tires=True)
        b = sample(r, GT, p, 24., tires=True, hz=240.)
        self.assertGreater(max(abs(a["yaw_rate"]-k["yaw_rate"])), .005)
        self.assertGreater(max(abs(a["yaw"]-k["yaw"])), .005)
        assert_allclose(a["yaw"], b["yaw"], rtol=0., atol=.0005)
        assert_allclose(a["steer"], b["steer"], rtol=0., atol=.001)
        self.assertLess(np.max(abs(a["tire_slip_rear"])), np.radians(8.))
        self.assertLess(np.max(abs(a["tire_slip_front"])), np.radians(8.))

    def test_api_checks_capacity_before_bake(self):
        p, a, report = run(demo("CORKSCREW"), Settings(tires=True), 24.)
        self.assertTrue(report["tire_checks"])
        self.assertLessEqual(report["tire_checks"][-1]["peak_demand"], 1.00001)
        self.assertFalse(a["tire_limited"].any())
        self.assertGreaterEqual(report["checks"]["sampled_gap_m"], .35-1.e-4)

    def test_frame_grid_anchored_to_camera_mark(self):
        r = make_road([[0.,0.,0.], [80.,0.,0.]])
        p = motion(r, 20.)
        fps = 24000./1001.
        for mark in (0., .123456, 2.875, 4.):
            a = sample(r, GT, p, fps, tires=True, key_time=mark, align_key=True)
            times = a["t"]
            assert_allclose(times[[0, -1]], [0., 4.], atol=1e-10)
            self.assertTrue(np.all(np.diff(times) > 1.e-6))
            self.assertEqual(np.count_nonzero(abs(times-mark) < 1.e-7), 1)
            frames = (times[1:-1] - mark)*fps
            assert_allclose(frames, np.rint(frames), atol=1.e-9)
            assert_allclose(a["distance"], 20.*times)
        default = sample(r, GT, p, fps)
        unmarked = sample(r, GT, p, fps, align_key=True)
        assert_allclose(default["t"], unmarked["t"])

    def test_requested_key_and_independent_axle_dimensions(self):
        r = make_road([[0.,0.,0.], [80.,0.,0.]])
        p = motion(r, 20.)
        v = replace(GT, axles=((1.56, .31, .23), (1.64, .35, .29)))
        for when in (0., 1./24., 1.234567, 4.):
            a = sample(r, v, p, 24., tires=True, key_time=when)
            self.assertEqual(np.count_nonzero(abs(a["t"]-when)<1.e-7), 1)
            assert_allclose(a["spin"][-1], 80./np.array([.31,.31,.35,.35]))
            assert_allclose(a["wheel_z"][0], [.31,.31,.35,.35])
        with self.assertRaises(ValueError):
            sample(r, v, p, 24., key_time=-.1)
        with self.assertRaises(ValueError):
            sample(r, replace(v, axles=((1.56,.31,.23),(1.6,0.,.29))), p, 24.)


if __name__ == "__main__":
    unittest.main()
