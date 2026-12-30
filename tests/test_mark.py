"""Director's lateral marks are spatial constraints, independent of shot FPS."""
from dataclasses import replace
import unittest

import numpy as np

from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.model import PROFILES, Settings
from hilo_vehicle_dynamics.planner import mark_location, mark_time, mark_value, plan
from hilo_vehicle_dynamics.road import demo, make_road


GT = PROFILES['GT']


class CameraMarkTests(unittest.TestCase):
    def test_fractional_crossing_on_banked_road(self):
        bank = .12
        road = make_road([[0, 0, 0], [157, 0, 0]], bank=bank)
        cfg = Settings(mark_at=.371, mark_offset=-1.42, mark_tolerance=0,
                       start_kmh=0., end_kmh=40.)
        p, s, report = run(road, cfg, fps=23.976)
        mark = report['mark']
        index = np.argmin(abs(s['t'] - mark['time']))
        self.assertAlmostEqual(mark['time'], s['t'][index], places=9)
        self.assertAlmostEqual(mark['offset'], cfg.mark_offset, places=9)
        self.assertAlmostEqual(s['offset'][index], cfg.mark_offset, places=9)
        np.testing.assert_allclose(s['xyz'][index], [
            157 * cfg.mark_at, cfg.mark_offset*np.cos(bank), cfg.mark_offset*np.sin(bank)
        ], atol=2.e-8)
        self.assertAlmostEqual(mark_location(road, cfg.mark_at), 157*cfg.mark_at)
        self.assertNotAlmostEqual(mark['time'] / report['duration'], cfg.mark_at, places=3)
        self.assertAlmostEqual(mark_time(road, GT, p, 0.), 0.)
        self.assertAlmostEqual(mark_time(road, GT, p, 1.), report['duration'])

    def test_mark_across_chicane_recomputes_speed_and_cornering(self):
        road = demo('CORKSCREW')
        cfg = Settings(start_kmh=90., end_kmh=80., mark_at=.3881,
                       mark_offset=-1.8, mark_tolerance=0.)
        original = plan(road, GT, replace(cfg, mark_at=None))
        a, t, report = run(road, cfg, fps=24)
        b, _, high = run(road, cfg, fps=60)
        np.testing.assert_array_equal(a.speed, b.speed)
        np.testing.assert_array_equal(a.offset, b.offset)
        self.assertAlmostEqual(report['mark']['time'], high['mark']['time'])
        self.assertAlmostEqual(mark_value(road, a.offset, cfg.mark_at), cfg.mark_offset)
        self.assertAlmostEqual(t['offset'][np.argmin(abs(t['t'] - report['mark']['time']))],
                               cfg.mark_offset, places=8)
        self.assertGreater(np.max(abs(a.speed - original.speed)), .1)
        self.assertGreater(np.max(abs(a.curvature - original.curvature)), .001)
        self.assertGreaterEqual(a.clearance.min(), cfg.margin)
        self.assertGreaterEqual(report['checks']['sampled_gap_m'], cfg.margin)
        self.assertLessEqual(a.utilization.max(), cfg.pace + 1.e-5)
        self.assertGreater(len(a.candidates), 5)
        self.assertNotIn('Center', a.candidates)
        self.assertAlmostEqual(a.candidates[a.label], min(a.candidates.values()), places=5)

    def test_lap_seam_marks_are_the_same_location_but_different_times(self):
        road = demo('CIRCUIT')
        cfg = Settings(mark_at=0., mark_offset=1.5, mark_tolerance=.0)
        first = plan(road, GT, cfg)
        last = plan(road, GT, replace(cfg, mark_at=1.))
        for p in (first, last):
            self.assertAlmostEqual(p.offset[0], cfg.mark_offset, places=9)
            self.assertLess(abs(p.offset[-1] - p.offset[0]), .35)
            self.assertLess(abs(p.curvature[-1] - p.curvature[0]), .01)
        np.testing.assert_allclose(first.offset, last.offset, atol=1e-8)
        self.assertAlmostEqual(mark_time(road, GT, first, 0.), 0.)
        self.assertAlmostEqual(mark_time(road, GT, last, 1.), last.candidates[last.label])

    def test_station_uses_distance_not_point_count(self):
        road = make_road([[0, 0, 0], [120, 0, 0]])
        # Deliberately unequal sampling to identify an index-based shortcut.
        road.xyz[:, 0] = 120*np.linspace(0, 1, len(road.xyz))**2
        self.assertAlmostEqual(mark_location(road, .25), 60.)

    def test_unreachable_and_tolerance(self):
        road = make_road([[0, 0, 0], [180, 0, 0]], width=8.)
        cfg = Settings(mark_at=.5, mark_offset=2.8, mark_tolerance=.1)
        with self.assertRaisesRegex(ValueError, 'camera mark'):
            plan(road, GT, cfg)
        p = plan(road, GT, replace(cfg, mark_tolerance=.5))
        actual = mark_value(road, p.offset, cfg.mark_at)
        self.assertGreaterEqual(actual, cfg.mark_offset - .5 - 1e-9)
        self.assertLess(actual, cfg.mark_offset)
        self.assertGreaterEqual(p.clearance.min(), cfg.margin)

    def test_invalid_mark_parameters(self):
        road = demo()
        for overrides in (dict(mode='CENTER'), dict(mode='RIGHT'), dict(mark_at=-.01),
                          dict(mark_at=1.1), dict(mark_at=np.nan), dict(mark_offset=np.inf),
                          dict(mark_tolerance=np.nan), dict(mark_tolerance=-.25)):
            with self.assertRaises(ValueError):
                plan(road, GT, replace(Settings(mark_at=.4), **overrides))


if __name__ == '__main__':
    unittest.main()
