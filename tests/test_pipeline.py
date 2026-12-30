import csv
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from hilo_vehicle_dynamics.api import run, write_csv
from hilo_vehicle_dynamics.audit import check_motion
from hilo_vehicle_dynamics.model import PROFILES, Settings
from hilo_vehicle_dynamics.road import frame, make_road, demo, from_strip


class Pipeline(unittest.TestCase):
    def test_strip_varying_width_and_bank(self):
        road = demo('CORKSCREW')
        t,l,z = frame(road)
        np.testing.assert_allclose(np.cross(t,l),z)
        edge = np.stack([road.xyz + 6*l,road.xyz - 6*l],axis=1)
        faces = [[i+1,i+3,i+2,i] for i in range(0,len(edge)*2-2,2)]
        both = [from_strip(v.reshape(-1,3),faces) for v in (edge,edge[:,::-1])]
        np.testing.assert_allclose(both[0].bank,both[1].bank)
        self.assertAlmostEqual(max(both[0].bank),max(road.bank),places=3)
        self.assertAlmostEqual(min(both[0].left),6.,places=3)
        with self.assertRaises(ValueError):
            from_strip(edge.reshape(-1,3),faces[:-1])

    def test_invalid_inputs(self):
        for points in ([[0,0,0],[10,0,0],[10,0,0]],[[0,0,0],[11,0,9]],
                       [[0,0,0],[np.nan,1,1]],[[0,0,0],[12,0,0],[0,0,0]]):
            with self.assertRaises(ValueError):
                make_road(points)
        for settings in (Settings(phase) for phase in ('???','track')):
            with self.assertRaises(ValueError):
                run(demo(),settings)
        for settings in (Settings(grip=0),Settings(margin=-1),Settings(speed_kmh=np.nan),
                         Settings(end_kmh=40),Settings(profile='N/A')):
            with self.assertRaises(ValueError):
                run(demo('CIRCUIT'),settings)

    def test_footprint_catches_bad_export(self):
        road = make_road([[0,0,0],[80,0,0]],width=8)
        cfg = Settings(mode='RIGHT',profile='SUV',speed_kmh=60)
        p,s,r = run(road,cfg)
        self.assertAlmostEqual(r['checks']['sampled_gap_m'],2-PROFILES['SUV'].width/2,6)
        s['xyz'][10,1] += 1.1
        with self.assertRaises(ValueError):
            check_motion(road,PROFILES['SUV'],cfg,p,s)

    def test_comparison_and_telemetry(self):
        cfg = Settings(start_kmh=90,end_kmh=80)
        r = demo()
        p,s,b = run(r,cfg,24)
        self.assertLess(b['duration'],run(r,replace(cfg,mode='CENTER'),24)[2]['duration'])
        self.assertGreater(run(r,replace(cfg,grip=.65),24)[2]['duration'],b['duration'])
        self.assertGreaterEqual(b['checks']['sampled_gap_m'],cfg.margin)
        self.assertEqual(b['run_id'],run(r,cfg,24)[2]['run_id'])
        self.assertNotEqual(b['run_id'],run(r,cfg,25)[2]['run_id'])
        self.assertAlmostEqual(p.candidates[p.label],s['t'][-1],places=6)
        json.dumps(b,allow_nan=False)
        with TemporaryDirectory() as tmp:
            f = Path(tmp)/'motion.csv'
            write_csv(f,s)
            with f.open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows),len(s['t']))
            self.assertAlmostEqual(float(rows[0]['speed'])*3.6,90.,places=6)
            self.assertEqual(float(rows[7]['spin_rr']),s['spin'][7,3])
            self.assertEqual(float(rows[-1]['xyz_z']),s['xyz'][-1,2])

    def test_circuit_closed_seam(self):
        r = demo('CIRCUIT')
        _,s,b = run(r,Settings(),23.976)
        self.assertTrue(b['closed'])
        self.assertGreater(b['checks']['sampled_gap_m'],.35)
        self.assertLess(b['checks']['max_chord_error_fraction'],.005)
        np.testing.assert_allclose(s['xyz'][0],s['xyz'][-1])
