"""Integration regressions for shot direction, feasibility and feedback."""
from dataclasses import replace
import unittest

import numpy as np

from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.marks import locate
from hilo_vehicle_dynamics.model import Settings
from hilo_vehicle_dynamics.road import frame, make_road, demo


class ShotTests(unittest.TestCase):
    def test_world_space_projection(self):
        for name in ('CIRCUIT','COAST','CORKSCREW'):
            road = demo(name)
            points = road.xyz
            if road.closed:
                points = np.vstack((points, points[0]))
            d = np.r_[0.,np.linalg.norm(np.diff(points,axis=0),axis=1).cumsum()]
            left = frame(road)[1]
            for i in [0,1,len(road.xyz)//3,len(road.xyz)-1]:
                for offset in (-2.56,.00,1.3):
                    a,b,g = locate(road,road.xyz[i]+left[i]*offset)
                    self.assertAlmostEqual(a,d[i]/d[-1],places=7)
                    self.assertAlmostEqual(b,offset,places=6)
                    self.assertLess(g,.00001)

    def test_cursor_on_bank_and_invalid_targets(self):
        r = make_road([[0,0,0],[90,0,0]],8.,.17)
        left,up = frame(r)[1:]
        a,b,g = locate(r,np.array([22.3,0.,0.])+left[0]*2.1+up[0]*.15)
        np.testing.assert_allclose([a,b,g],[22.3/90.,2.1,.15],atol=1.e-6)
        for point in ([-1,0,0],[92,0,0],[6,0,2],[5,10,0],[0,np.nan,0],[1,2]):
            with self.assertRaises(ValueError):
                locate(r,point)

    def test_cap_limited_steer_rate_replans_speed(self):
        x = np.arange(101.)
        r = make_road(np.column_stack((x,.012*np.sin(2*np.pi*x/8),x*0.)),8.)
        cfg = Settings(profile='SUV',mode='CENTER',tires=True,speed_kmh=75.,pace=.92)
        p,s,r = run(r,cfg,24)
        first,last = r['tire_checks'][0],r['tire_checks'][-1]
        self.assertGreater(first['rate_fraction'],1.)
        self.assertLessEqual(last['rate_fraction'],1.00001)
        self.assertLess(last['speed_kmh'],75.)
        self.assertLessEqual(max(p.speed)*3.6,last['speed_kmh']+.0001)
        self.assertEqual(cfg.speed_kmh,75.)

    def test_feedback_independent_of_camera_and_grid(self):
        cfg = Settings(mark_at=.41,mark_offset=1.,mark_tolerance=0.,pace=.92,
                       tires=True,start_kmh=90.,end_kmh=80.,align_mark=True)
        r = demo()
        p,s,a = run(r,cfg,24.)
        q,t,b = run(r,replace(cfg,align_mark=False),60.)
        self.assertGreater(len(a['tire_checks']),1)
        self.assertEqual(a['tire_checks'],b['tire_checks'])
        self.assertFalse(a['tire_checks'][-1]['limited'])
        np.testing.assert_array_equal(p.xyz,q.xyz)
        np.testing.assert_array_equal(p.speed,q.speed)
        self.assertAlmostEqual(a['duration'],b['duration'])
        for report in (a,b):
            f,l,g=locate(r, report['mark']['xyz'])
            np.testing.assert_allclose([f,l,g],[.41,1.,0.],atol=.00001)
        shifted = (s['t'][1:-1]-a['mark']['time'])*24
        np.testing.assert_allclose(shifted,np.round(shifted),atol=1.e-8)
        self.assertGreater(np.ptp(s['load_front']),100.)
        self.assertTrue(np.all(s['load_rear']>0.))
        self.assertFalse(np.any(s['tire_limited']))

    def test_subframe_keys_preserve_scene_times_and_locked_mark(self):
        road = demo()
        cfg = Settings(mode='RACE',tires=True,mark_at=.41,mark_offset=.1,
                       mark_tolerance=0.,align_mark=True,pace=.88)
        fps = 24000./1001.
        p,base,original = run(road,cfg,fps)
        for steps in (2,4):
            q,dense,report = run(road,cfg,fps,substeps=steps)
            self.assertEqual(report['fps'],fps)
            self.assertEqual(report['key_hz'],fps*steps)
            self.assertNotEqual(report['run_id'],original['run_id'])
            self.assertEqual(report['mark'],original['mark'])
            self.assertEqual(report['tire_checks'],original['tire_checks'])
            np.testing.assert_array_equal(q.speed,p.speed)
            np.testing.assert_array_equal(q.xyz,p.xyz)
            idx = np.searchsorted(dense['t'],base['t'])
            for name in base:
                np.testing.assert_allclose(dense[name][idx],base[name],atol=1.e-10,err_msg=name)
            self.assertLessEqual(np.diff(dense['t']).max(),1./(steps*fps)+1.e-9)

    def test_subframe_limits(self):
        road = demo()
        for steps in (0,-1,3,True,1.5,4):
            with self.assertRaisesRegex(ValueError,'samples per frame'):
                run(road,fps=90.,substeps=steps)

    def test_midpoint_catches_low_fps_edge_cut(self):
        theta = np.linspace(0.,2*np.pi,320,endpoint=False)
        xyz = np.column_stack((30*np.cos(theta),30*np.sin(theta),theta*0))
        road = make_road(xyz,5.,closed=True)
        cfg = Settings(mode='CENTER',tires=True)
        with self.assertRaisesRegex(ValueError,'between keys'):
            run(road,cfg,1.)
        self.assertGreater(run(road,cfg,24.)[2]['checks']['midpoint_gap_m'],cfg.margin)

    def test_output_at_240_fps_respects_steering_limits(self):
        x = np.arange(42.)
        r = make_road(np.column_stack((x,.01095*np.sin(2*np.pi*x/8),x*0.)),8.)
        cfg = Settings(profile='SUV',mode='CENTER',tires=True,speed_kmh=75.,pace=.92)
        p,s,b = run(r,cfg,240.)
        self.assertLessEqual(b['max_steer_rate_deg_s'],45.001)
