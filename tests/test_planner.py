"""Regression tests for the spatial planner. All fixtures are synthetic."""
from dataclasses import replace
import unittest

import numpy as np

from hilo_vehicle_dynamics.model import PROFILES, Settings
from hilo_vehicle_dynamics.planner import G, plan
from hilo_vehicle_dynamics.road import demo, make_road, frame


GT = PROFILES["GT"]
SUV = PROFILES["SUV"]
CENTER = Settings(mode="CENTER")


def circle(radius, bank=0.):
    theta = np.linspace(0, 2*np.pi, int(2*np.pi*radius), endpoint=False)
    return make_road(np.column_stack((radius*np.cos(theta), radius*np.sin(theta),
                                      np.zeros_like(theta))), bank=bank, closed=True)


def elapsed(p):
    return p.candidates[p.label]


class SpatialPlannerTests(unittest.TestCase):
    def test_motion_from_and_to_rest(self):
        road = make_road([[0, 0, 0], [300, 0, 0]])
        p = plan(road, GT, Settings(start_kmh=0., end_kmh=0., speed_kmh=90.))
        self.assertAlmostEqual(p.speed[0], 0.)
        self.assertAlmostEqual(p.speed[-1], 0.)
        self.assertTrue((p.speed[1:-1] > 0).all())
        self.assertAlmostEqual(p.speed.max(), 25.)
        self.assertGreater(elapsed(p), 12.)
        self.assertTrue(np.all(p.offset == 0))
        ax = np.diff(p.speed**2) / 2
        self.assertLessEqual(ax.max(), GT.accel + 1e-6)
        self.assertGreaterEqual(ax.min(), -GT.brake - 1e-6)

    def test_flat_skidpad_and_camber_sign(self):
        radius = 35.
        p = plan(circle(radius), GT, CENTER)
        # 3.5 percent lateral reserve under the commanded driver pace.
        expected = np.sqrt(.965 * GT.mu * G * CENTER.pace * radius)
        np.testing.assert_allclose(p.speed, expected, rtol=.002)
        np.testing.assert_allclose(p.curvature, 1/radius, rtol=.002)
        # Left turn. Raising the left (inside) edge is adverse camber.
        self.assertLess(plan(circle(radius, .08), GT, CENTER).speed.max(), p.speed.min())
        self.assertGreater(plan(circle(radius, -.08), GT, CENTER).speed.min(), p.speed.max())

    def test_tighter_circle_can_win_despite_lower_speed(self):
        road = circle(44.)
        p = plan(road, GT, Settings())
        self.assertLess(p.candidates["Inside"], p.candidates["Low curvature"])
        self.assertLess(elapsed(p), p.candidates["Center"])
        self.assertLess(p.speed.mean(), plan(road, GT, CENTER).speed.mean())
        self.assertGreaterEqual(p.clearance.min(), Settings().margin)

    def test_identical_speed_rules_and_reproducibility(self):
        road = demo('CORKSCREW')
        cfg = Settings(start_kmh=90., end_kmh=80.)
        p = plan(road, GT, cfg)
        repeat = plan(road, GT, cfg)
        center = plan(road, GT, replace(cfg, mode='CENTER'))
        np.testing.assert_array_equal(p.xyz, repeat.xyz)
        np.testing.assert_array_equal(p.speed, repeat.speed)
        self.assertEqual(p.candidates, repeat.candidates)
        self.assertEqual(p.candidates["Center"], elapsed(center))
        self.assertIn("Low curvature", p.candidates)
        self.assertAlmostEqual(elapsed(p), min(p.candidates.values()), places=5)
        self.assertLess(elapsed(p), elapsed(center))
        self.assertLessEqual(p.speed[0], cfg.start_kmh/3.6)
        self.assertLessEqual(p.speed[-1], cfg.end_kmh/3.6)
        self.assertGreaterEqual(p.clearance.min(), cfg.margin)
        self.assertLessEqual(p.utilization.max(), cfg.pace + 1e-6)
        left = frame(road)[1]
        np.testing.assert_allclose(p.xyz, road.xyz + left*p.offset[:, None])

    def test_start_line_does_not_change_closed_speed_solution(self):
        road = demo('CIRCUIT')
        shift = 112
        shifted = replace(road, xyz=np.roll(road.xyz, shift, axis=0),
                          bank=np.roll(road.bank, shift))
        p = plan(road, GT, CENTER)
        q = plan(shifted, GT, CENTER)
        np.testing.assert_allclose(np.roll(p.speed, shift), q.speed, atol=.0001)
        self.assertAlmostEqual(elapsed(p), elapsed(q), places=5)
        with self.assertRaises(ValueError):
            plan(road, GT, replace(CENTER, end_kmh=0))

    def test_reduced_grip_slows_matched_line(self):
        road = demo('CIRCUIT')
        dry = plan(road, GT, CENTER)
        wet = plan(road, replace(GT, mu=GT.mu*.68), CENTER)
        self.assertGreater(elapsed(wet), elapsed(dry))
        self.assertLess(wet.speed.min(), dry.speed.min())
        self.assertLessEqual(wet.utilization.max(), CENTER.pace + 1e-6)

    def test_grade_costs_traction(self):
        cfg = replace(CENTER, start_kmh=0)
        flat = plan(make_road([[0, 0, 0], [180, 0, 0]]), GT, cfg)
        hill = plan(make_road([[0, 0, 0], [180, 0, 22]]), GT, cfg)
        self.assertGreater(elapsed(hill), elapsed(flat))
        self.assertLess(hill.speed[-1], flat.speed[-1])

    def test_crest_decreases_normal_load(self):
        s = np.arange(-50., 51.)
        road = make_road(np.column_stack((s, np.zeros_like(s), -s*s/250.)))
        p = plan(road, GT, CENTER)
        self.assertLess(p.speed[len(p.speed)//2], 35.)  # gravity-only flight threshold
        self.assertGreater(p.speed.min(), 20.)

    def test_keep_lane_and_round_the_braking_transition(self):
        road = demo('COAST')
        for mode, direction in [('LEFT', 1), ('RIGHT', -1)]:
            cfg = Settings(mode=mode, profile='SUV', speed_kmh=70., pace=.48)
            p = plan(road, SUV, cfg)
            self.assertTrue((direction * p.offset >= SUV.width/2 + cfg.margin).all())
            self.assertGreaterEqual(p.clearance.min(), cfg.margin)
            ds = np.linalg.norm(np.diff(p.xyz, axis=0), axis=1)
            ax = np.diff(p.speed**2) / (2 * ds)
            self.assertGreaterEqual(ax.min(), -3.6*cfg.pace - 1e-5)
            self.assertLessEqual(ax.max(), 2.5*cfg.pace + 1e-5)
            jerk = np.diff(ax) * p.speed[1:-1] * 2 / (ds[1:] + ds[:-1])
            self.assertLess(np.percentile(abs(jerk), 99), 4.)

    def test_refuse_narrow_road_and_invalid_requests(self):
        road = demo('COAST')
        bad = road.left.copy()
        bad[30] = 2.
        with self.assertRaisesRegex(ValueError, 'narrow'):
            plan(replace(road, left=bad), SUV, Settings(mode='LEFT'))
        for opts in (dict(margin=-1), dict(pace=1.1), dict(speed_kmh=np.nan),
                     dict(mode='UNKNOWN'), dict(start_kmh=-2)):
            with self.assertRaises(ValueError):
                plan(road, GT, Settings(**opts))

    def test_steering_limits_and_vehicle_body_matter(self):
        with self.assertRaisesRegex(ValueError, 'steering'):
            plan(circle(15.), replace(GT, steer_limit=.04), CENTER)
        # A long vehicle can fail clearance even when its centre fits.
        with self.assertRaisesRegex(ValueError, 'clearance'):
            plan(circle(15.), replace(GT, length=13.), replace(CENTER, margin=4.0))


if __name__ == '__main__':
    unittest.main()
