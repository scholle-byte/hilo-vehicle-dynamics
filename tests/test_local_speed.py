"""Regression cases for local tire feedback and integrated suspension telemetry."""
import csv
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from hilo_vehicle_dynamics.api import run, write_csv
from hilo_vehicle_dynamics.model import Settings
from hilo_vehicle_dynamics.road import demo, make_road
from hilo_vehicle_dynamics.suspension import preset
from hilo_vehicle_dynamics.tires import G


class LocalSpeed(unittest.TestCase):
    def test_isolated_steering_peak_leaves_straights_fast(self):
        x = np.arange(501.)
        lateral = .012*np.sin(2*np.pi*x/8)*np.exp(-.5*((x-200)/19.)**2)
        road = make_road(np.column_stack((x, lateral, x*0.)), 8.)
        cfg = Settings(profile='SUV', mode='CENTER', tires=True, speed_kmh=75., pace=.92)
        _, _, original = run(road, cfg, 24.)
        p, s, result = run(road, replace(cfg, local_speed=True), 24.)
        first, last = result['tire_checks'][0], result['tire_checks'][-1]
        self.assertGreater(first['rate_fraction'], 1.)
        self.assertTrue(last['local'])
        self.assertLessEqual(last['rate_fraction'], .98)
        self.assertEqual(last['speed_kmh'], cfg.speed_kmh)
        np.testing.assert_allclose(p.speed[[0,-1]]*3.6, cfg.speed_kmh)
        self.assertLess(p.speed.min()*3.6, cfg.speed_kmh-1.)
        self.assertLess(result['duration'], original['duration'])
        self.assertFalse(s['tire_limited'].any())

    def test_mark_timing_and_fps_after_local_feedback(self):
        r = demo('CORKSCREW')
        cfg = Settings(mark_at=.41, mark_offset=1., mark_tolerance=0., pace=.92,
                       tires=True, start_kmh=90., end_kmh=80., align_mark=True, local_speed=True)
        p, s, a = run(r, cfg, 24.)
        q, t, b = run(r, cfg, 60., substeps=2)
        self.assertTrue(a['tire_checks'][-1]['local'])
        self.assertLess(a['tire_checks'][-1]['min_pace'], cfg.pace)
        self.assertEqual(a['tire_checks'], b['tire_checks'])
        np.testing.assert_array_equal(p.speed, q.speed)
        np.testing.assert_array_equal(p.xyz, q.xyz)
        self.assertFalse(s['tire_limited'].any())
        self.assertFalse(t['tire_limited'].any())
        self.assertLessEqual(p.utilization.max(), cfg.pace+1.e-5)
        self.assertAlmostEqual(p.candidates[p.label], a['duration'])
        self.assertAlmostEqual(a['mark']['offset'], cfg.mark_offset)
        self.assertEqual(a['mark'], b['mark'])
        frames = (s['t'][1:-1] - a['mark']['time'])*24
        np.testing.assert_allclose(frames, np.round(frames), atol=1.e-7)

    def test_aero_load_audit_and_120_hz_telemetry(self):
        road = make_road([[0,0,0],[90,0,0]])
        chassis = replace(preset('GT'), mass=1450., cg=.41, downforce=600.)
        cfg = Settings(tires=True, mode='CENTER', speed_kmh=100.,
                       suspension=chassis, local_speed=True)
        _, s, report = run(road, cfg, 120.)
        self.assertEqual(report['local_passes'], 0)
        np.testing.assert_allclose(s['load_front']+s['load_rear'], chassis.mass*G+600.)
        np.testing.assert_allclose(s['wheel_load'].sum(axis=1), chassis.mass*G+600.)
        self.assertAlmostEqual(report['suspension']['peak_aero_n'], 600.)
        with TemporaryDirectory() as tmp:
            out = Path(tmp)/'motion.csv'
            write_csv(out,s)
            with out.open() as stream:
                row = next(csv.DictReader(stream))
            for key in ('wheel_load', 'wheel_lift', 'suspension_travel', 'curb_rise'):
                self.assertAlmostEqual(float(row[key+'_rl']), s[key][0,2])
        with self.assertRaises(ValueError):
            run(road, replace(cfg,suspension=replace(chassis,mass=0.)),120.)


if __name__ == '__main__':
    unittest.main()
