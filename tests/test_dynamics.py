"""Analytical and convergence checks for the path-to-rig stage."""
from dataclasses import replace
import math
import unittest

import numpy as np
from numpy.testing import assert_allclose

from hilo_vehicle_dynamics.dynamics import bicycle, sample
from hilo_vehicle_dynamics.model import Plan, PROFILES, Road, Settings
from hilo_vehicle_dynamics.planner import plan
from hilo_vehicle_dynamics.road import demo, make_road


GT = PROFILES["GT"]
G = 9.80665


def scripted(road, speed, curvature=0.):
    """Prescribe an analytical trajectory independently from the line optimizer."""
    zeros = np.zeros(len(road.xyz))
    return Plan(road.xyz, zeros, speed + zeros, curvature + zeros, zeros + 1.,
                zeros, "Reference", {})


def circle(radius, direction=1):
    a = direction * np.linspace(0., 2. * np.pi, 384, endpoint=False)
    width = np.full(len(a), 5.)
    xyz = np.column_stack((radius * np.cos(a), radius * np.sin(a), a * 0.))
    return Road(xyz, width, width, np.zeros(len(a)), True)


class TestDynamics(unittest.TestCase):
    def test_constant_acceleration_from_rest(self):
        road = make_road([[0, 0, 0], [100, 0, 0]])
        p = scripted(road, np.sqrt(4. * (road.xyz[:, 0] - road.xyz[0, 0])))
        m = sample(road, GT, p, 23.976)
        self.assertAlmostEqual(m["t"][-1], 10., places=10)
        self.assertGreater(m["t"][-1], m["t"][-2])
        self.assertLess(m["t"][-1] - m["t"][-2], 1./23.976)
        assert_allclose(m["distance"], m["t"]**2, atol=1e-10)
        assert_allclose(m["xyz"][:, 0], m["distance"], atol=1e-10)
        assert_allclose(m["speed"], 2. * m["t"], atol=1e-10)
        assert_allclose(m["ax"], 2., atol=1e-10)
        assert_allclose(m["body_pitch"], -2. * GT.pitch_gain/G, atol=1e-10)
        for key in ["yaw", "pitch", "roll", "steer", "body_roll", "body_heave"]:
            assert_allclose(m[key], 0., atol=1e-10)
        assert_allclose(m["wheel_z"], GT.radius, atol=1e-10)
        assert_allclose(m["spin"].T, np.vstack(4 * [m["distance"]/GT.radius]), atol=1e-10)

    def test_braking_to_rest_and_fractional_key(self):
        road = make_road([[0, 0, 0], [81, 0, 0]])
        p = scripted(road, np.sqrt(8. * (road.xyz[-1, 0] - road.xyz[:, 0])))
        a = sample(road, GT, p, 25.)
        self.assertAlmostEqual(a["speed"][-1], 0., places=8)
        self.assertAlmostEqual(a["distance"][-1], 81., places=10)
        self.assertTrue(np.all(a["body_pitch"] > 0.))
        self.assertTrue(np.all(np.diff(a["spin"], axis=0) > 0.))

    def test_opposing_circles_and_rolling_distances(self):
        radius, speed = 35., 13.
        rear_radius = math.sqrt(radius**2 - (GT.wheelbase / 2.)**2)
        r_left, r_right = rear_radius + np.array([-.5, .5]) * GT.track
        steering = np.arctan2(GT.wheelbase, [r_left, r_right])
        for sign in (-1, 1):
            road = circle(radius, sign)
            m = sample(road, GT, scripted(road, speed, sign / radius), 24.)
            assert_allclose(m["yaw_rate"], sign * speed/radius)
            assert_allclose(m["sideslip"], sign * math.asin(.5 * GT.wheelbase / radius))
            assert_allclose(m["steer"][0, :2], sign * steering[::sign])
            assert_allclose(m["steer"][:, 2:], 0.)
            self.assertAlmostEqual(m["yaw"][-1] - m["yaw"][0], sign*2.*np.pi)
            self.assertLess(abs(np.diff(m["yaw"])).max(), .03)
            self.assertTrue(np.all(m["body_roll"] * sign > 0.))
            # The planner measures distance as a chord sum, not an arc integral.
            per_rad = np.array([np.hypot(GT.wheelbase, r_left),
                                np.hypot(GT.wheelbase, r_right), r_left, r_right])
            expected = per_rad.reshape(2, 2)[:, ::sign].ravel()
            assert_allclose(m["spin"][-1] * GT.radius, 2 * np.pi * expected, rtol=2e-5)

    def test_bank_grade_and_gravity_are_not_body_motion(self):
        grade, bank = .12, -.08
        road = make_road([[0., 0., 0.], [80., 0., 80.*np.tan(grade)]], bank=bank)
        m = sample(road, GT, scripted(road, 15.), 24.)
        assert_allclose(m["roll"], bank, atol=1e-10)
        assert_allclose(m["pitch"], -grade, atol=1e-10)
        assert_allclose(m["ax"], G * np.sin(grade), atol=1e-10)
        assert_allclose(m["ay"], G * np.cos(grade)*np.sin(bank), atol=1e-10)
        assert_allclose(m["normal_g"], np.cos(grade)*np.cos(bank), atol=1e-10)
        assert_allclose(m["wheel_z"], GT.radius, atol=1e-9)
        assert_allclose(m["body_heave"], 0., atol=1e-10)

    def test_crest_and_hollow_contact(self):
        # At x=0 on the parabola a full-radius wheel must be tangent to the
        # plane under its centre. Solve the expected local support analytically.
        x = np.arange(-30., 31.)
        for sign in (-1., 1.):
            width = np.full(len(x), 5.)
            k = sign / 130.
            points = np.column_stack((x, x*0., .5*k*x*x))
            road = Road(points, width, width, x*0., False)
            velocity = np.linalg.norm(np.diff(points, axis=0), axis=1).sum() / 4.
            m = sample(road, GT, scripted(road, velocity), 25.)
            self.assertAlmostEqual(m["xyz"][50, 0], 0., places=9)
            a = .5 * GT.wheelbase
            height = .5*k*a*a + GT.radius*np.hypot(1., k*a)
            assert_allclose(m["wheel_z"][50], height, atol=1e-7)
            self.assertGreater(sign*(m["normal_g"][50]-1.), .1)
            self.assertLess(sign*m["body_heave"][50], 0.)

    def test_periodic_filter_and_non_integer_end_time(self):
        r = demo("CIRCUIT")
        p = plan(r, GT, Settings(mode="CENTER"))
        a = sample(r, GT, p, 29.97)
        for k, x in a.items():
            if k not in ("t", "spin", "distance", "yaw"):
                assert_allclose(x[0], x[-1], atol=1.e-9, err_msg=k)
        # Rule out a forced seam hiding a discontinuous periodic response.
        for k in ("body_roll", "body_pitch", "body_heave", "steer"):
            trend = np.diff(a[k], axis=0)
            dt = a["t"][-1] - a["t"][-2]
            self.assertLess(np.max(abs(trend[-1]))/dt, np.max(abs(trend[:-1]))*30. + .005)
        self.assertTrue(np.all(a["spin"][-1] > 0.))

    def test_frame_rate_independence_and_mode_convergence(self):
        r = demo("CORKSCREW")
        p = plan(r, GT, Settings())
        a, b = [sample(r, GT, p, fps) for fps in (24., 48.)]
        c = sample(r, GT, p, 24., hz=240.)
        for k in a:
            assert_allclose(a[k][:-1], b[k][:-1:2], atol=1e-10, err_msg=k)
            assert_allclose(a[k][-1], b[k][-1], atol=1e-10, err_msg=k)
        for k in ("body_pitch", "body_roll", "body_heave", "spin"):
            assert_allclose(a[k], c[k], atol=.00015, rtol=0., err_msg=k)

    def test_subframe_speed_ripple_on_crossing_line(self):
        r = demo("CORKSCREW")
        p = plan(r, GT, Settings())
        a = sample(r, GT, p, 120.)
        ds = np.linalg.norm(np.diff(a["xyz"], axis=0), axis=1)
        expected = np.diff(a["distance"])
        self.assertLess(np.max(abs(ds / expected - 1.)), .001)
        dt = np.diff(a["t"])
        apparent_error = np.diff((ds - expected) / dt) / (.5*(dt[1:] + dt[:-1]))
        self.assertLess(np.max(abs(apparent_error)), .8)

    def test_nonconstant_course_response(self):
        k = np.r_[np.zeros(12), np.full(15, .02)]
        b = bicycle(k, np.ones(len(k)-1), GT.wheelbase, False)
        self.assertTrue(0. < b[12] < b[-1])
        self.assertAlmostEqual(b[-1], math.asin(.01*GT.wheelbase), places=5)
        cycle = bicycle(k, np.ones(len(k)), GT.wheelbase, True)
        shifted = bicycle(np.roll(k, 4), np.ones(len(k)), GT.wheelbase, True)
        assert_allclose(np.roll(cycle, 4), shifted, atol=1e-12)

    def test_invalid_rates_stops_and_tires(self):
        r = make_road([[0., 0., 0.], [40., 0., 0.]])
        p = scripted(r, 10.)
        for fps in (0., -1., np.nan, np.inf):
            with self.assertRaises(ValueError):
                sample(r, GT, p, fps)
        with self.assertRaises(ValueError):
            sample(r, GT, scripted(r, 0.), 25.)
        with self.assertRaises(ValueError):
            sample(r, replace(GT, radius=0.), p, 25.)


if __name__ == "__main__":
    unittest.main()
