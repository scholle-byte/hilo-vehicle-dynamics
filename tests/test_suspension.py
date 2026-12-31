"""Analytical and transient checks of the four rigid contacts in SI units."""
import unittest
from dataclasses import replace
import numpy as np
from numpy.testing import assert_allclose

from hilo_vehicle_dynamics.model import PROFILES, Settings
from hilo_vehicle_dynamics.suspension import preset, integrate
from hilo_vehicle_dynamics.tires import G, TUNES
from hilo_vehicle_dynamics.dynamics import sample
from hilo_vehicle_dynamics.road import demo
from hilo_vehicle_dynamics.planner import plan


GT = PROFILES["GT"]
S = preset("GT")
Y = .5*GT.track*np.array([1., -1., 1., -1.])
N = 320


def rig(s=S, floor=None, **values):
    state = {k: np.full(N, values.get(k, v)) for k, v in
             dict(sideslip=0., speed=0., ax=0., ay=0., normal_g=1.).items()}
    heights = floor if floor is not None else np.zeros((N, 4))
    return integrate(state, GT, s, heights, Y, 1./120., False)


def one_bump(count=12):
    heights = np.zeros((N, 4))
    heights[60:60+count, 0] = .035*np.sin(np.linspace(0., np.pi, count))**2
    return heights


class SuspensionTests(unittest.TestCase):
    def test_static_equilibrium(self):
        for k in ("GT", "SPORT", "SUV"):
            tune, v, s = TUNES[k], PROFILES[k], preset(k)
            state = {name: np.zeros(80) for name in ("speed","ax","ay","sideslip")}
            state["normal_g"] = np.ones(80)
            a = integrate(state, v, s, np.zeros((80, 4)), Y, 1./120., False)
            assert_allclose(a["wheel_load"].sum(axis=1), G*s.mass, atol=1e-6)
            assert_allclose(a["wheel_load"][:, :2].sum(axis=1), G*s.mass*tune.front_share)
            for name in ("body_heave","body_roll","body_pitch","wheel_lift","suspension_travel"):
                assert_allclose(a[name], 0., atol=1e-12)

    def test_braking_and_cornering_balance(self):
        ax, ay = -5., 7.
        r = rig(ax=ax, ay=ay)
        f = r["wheel_load"]
        assert_allclose(f.sum(axis=1), G*S.mass)
        front = G*S.mass*TUNES["GT"].front_share - S.mass*S.cg*ax / GT.wheelbase
        assert_allclose(f[:, :2].sum(axis=1), front)
        assert_allclose(f @ Y, -S.mass*S.cg*ay)
        self.assertGreater(min(r["body_pitch"]), 0.)
        self.assertGreater(min(r["body_roll"]), 0.)
        low = rig(replace(S, cg=.2), ax=ax, ay=ay)
        self.assertGreater(r["body_pitch"][0], low["body_pitch"][0])

    def test_aero_squared_and_compression(self):
        for v in (50., 100., 150.):
            r = rig(speed=v/3.6)
            load = S.downforce*(v/100.)**2
            assert_allclose(r["aero_load"], load)
            assert_allclose(r["wheel_load"].sum(axis=1), S.mass*G + load)
            assert_allclose(r["suspension_travel"].mean(axis=1), load / (4.*S.spring))

    def test_isolated_wheel_leaves_ground_and_returns(self):
        r = rig(floor=one_bump())
        clear = r["wheel_lift"] > 1e-8
        self.assertTrue(clear[:, 0].any())
        self.assertFalse(clear[:, 1:].any())
        self.assertTrue(np.all(r["wheel_load"] >= 0.))
        assert_allclose(r["wheel_load"][clear], 0.)
        self.assertGreater(r["body_roll"].max(), .004)
        self.assertLess(r["body_pitch"].min(), -.002)
        self.assertGreater(r["body_heave"].max(), .003)
        assert_allclose(r["suspension_travel"][-1], 0., atol=1.e-5)

    def test_left_right_symmetry_and_damping(self):
        floor = one_bump(36)
        a, b = rig(floor=floor), rig(floor=floor[:, [1,0,3,2]])
        for channel in ("wheel_load", "wheel_lift", "suspension_travel"):
            assert_allclose(a[channel], b[channel][:, [1,0,3,2]], atol=1.e-6)
        assert_allclose(a["body_roll"], -b["body_roll"], atol=1e-10)
        soft = rig(replace(S, damping=800.), floor=floor)
        self.assertGreater(np.std(soft["body_heave"][140:]), np.std(a["body_heave"][140:]))

    def test_progressive_stops(self):
        s = replace(S, spring=12000., downforce=5000.)
        a = rig(s, speed=160./3.6)
        self.assertLess(a["suspension_travel"].max(), .055)
        self.assertGreater(a["suspension_travel"].min(), .046)
        assert_allclose(a["wheel_load"].sum(axis=1), s.mass*G + 2.56*s.downforce)

    def test_invalid_settings(self):
        for name,val in dict(spring=0., cg=-1., downforce=np.nan, mass=0., damping=np.inf).items():
            with self.assertRaises(ValueError):
                rig(replace(S, **{name: val}))

    def test_fps_and_loop(self):
        r = demo("CIRCUIT")
        p = plan(r, GT, Settings(mode="CENTER"))
        a, b = [sample(r, GT, p, fps, suspension=S, tires=True) for fps in (24., 48.)]
        for k in ("wheel_z", "wheel_load", "wheel_lift", "curb_rise", "suspension_travel",
                  "body_heave", "body_pitch", "body_roll"):
            assert_allclose(a[k][:-1], b[k][:-1:2], atol=1.e-9, err_msg=k)
            assert_allclose(a[k][-1], a[k][0], atol=1.e-9)
            self.assertTrue(np.isfinite(a[k]).all())

    def test_patch_geometry_and_axle_lag(self):
        from hilo_vehicle_dynamics.model import Curb
        from hilo_vehicle_dynamics.road import make_road
        road = replace(make_road([[0,0,0],[100,0,0]], width=5.),
                       curbs=(Curb(+1,.3,.5,2.4,.035),))
        path = plan(road, GT, Settings(mode='CENTER', speed_kmh=84.))
        for tune in (None, S):
            a = sample(road, GT, path, 120., suspension=tune)
            rise = a["curb_rise"]
            assert_allclose(rise.max(axis=0), [.035,0.,.035,0.], atol=1e-8)
            assert_allclose(a["wheel_z"], GT.radius + rise + a.get("wheel_lift", 0.))
            # The rear tire reaches an edge one wheelbase after the front.
            indices = np.argmax(rise > .0175, axis=0)
            d = a["distance"][indices]
            self.assertAlmostEqual(d[2]-d[0], GT.wheelbase, delta=84./3.6/120.)
            if tune:
                self.assertGreater(a["body_roll"].max(), .015)
