"""Surface patches, split timing, and reporting."""
import unittest
from dataclasses import replace
import numpy as np
from hilo_vehicle_dynamics.model import Curb, Settings
from hilo_vehicle_dynamics.road import make_road
from hilo_vehicle_dynamics.suspension import preset
from hilo_vehicle_dynamics.surface import validate
from hilo_vehicle_dynamics.api import run


class SurfaceTests(unittest.TestCase):
    def setUp(self):
        self.road = make_road([[0,0,0],[90,0,0]],width=5.,bank=.06)
        self.patch = Curb(-1,.24,.43,2.1,.04)
        self.cfg = Settings(mode='CENTER',speed_kmh=70.,suspension=preset('GT'))

    def test_banked_right_and_cues(self):
        r = replace(self.road,curbs=(self.patch,))
        _,s,report = run(r,self.cfg,24.,substeps=4)
        self.assertAlmostEqual(report['suspension']['peak_curb_mm'],40.,places=5)
        np.testing.assert_allclose(s['curb_rise'].max(0),[0,.04,0,.04],atol=1.e-7)
        marks = {x['cue']:x for x in report['cues']}
        self.assertLess(marks['curb FR']['time'],marks['curb RR']['time'])
        self.assertNotIn('curb RL',marks)

    def test_invalid_shapes(self):
        for chg in [dict(start=.44),dict(side=0),dict(width=2.7),dict(height=.125),
                    dict(end=.25),dict(height=np.nan)]:
            with self.assertRaises(ValueError):
                validate(replace(self.road,curbs=(replace(self.patch,**chg),)))
        with self.assertRaises(ValueError):
            validate(replace(self.road,curbs=(self.patch,self.patch)))

    def test_off_line_and_fingerprint(self):
        quiet = replace(self.road,curbs=(replace(self.patch,width=.7),))
        _,u,a = run(quiet,self.cfg,24.)
        _,v,b = run(self.road,self.cfg,24.)
        self.assertNotEqual(a['run_id'],b['run_id'])
        for key in ('body_roll','body_pitch','wheel_z','suspension_travel'):
            np.testing.assert_array_equal(u[key],v[key])
