"""Reproducible, generated-road smoke test. Run with python tests/stress.py."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.dynamics import _geometry
from hilo_vehicle_dynamics.model import PROFILES, Settings
from hilo_vehicle_dynamics.road import frame, make_road


def check(index):
    rng = np.random.default_rng(4130+index)
    s = np.arange(rng.integers(65,400))
    if index%5:
        heading = (rng.uniform(-.6,.6)*np.sin(s/rng.uniform(20,40))
                   + rng.uniform(-.42,.42)*np.cos(s/rng.uniform(19,45)))
        xyz = np.column_stack((np.cumsum(np.cos(heading)),np.cumsum(np.sin(heading)),
                               rng.uniform(-1.1,1.1)*np.sin(s/24)))
    else:
        s = np.linspace(0,2*np.pi,320,endpoint=False)
        xyz = np.column_stack((rng.uniform(43,74)*np.cos(s),rng.uniform(42,72)*np.sin(s),
                               rng.uniform(-1.3,1.3)*np.sin(2*s)))
    r = make_road(xyz,rng.uniform(7.,13.),rng.uniform(-.05,.05),index%5==0)
    key = list(PROFILES)[index%3]
    v = PROFILES[key]
    mode = ['RACE','CENTER','LEFT','RIGHT','CENTER','LEFT','RIGHT','CENTER'][index%8]
    cfg = Settings(mode=mode,profile=key,grip=rng.uniform(.66,1.),pace=rng.uniform(.4,1.),
                   speed_kmh=rng.uniform(55,225),margin=.25,
                   start_kmh=0. if index%7==0 and not r.closed else None,
                   end_kmh=0. if index%11==0 and not r.closed else None)
    p,s,summary = run(r,cfg,[24.,25.,30.,60.,23.976][index%5])
    ds,t,l,u,k,q = _geometry(p.xyz,frame(r)[1],r.closed)
    ix = np.arange(len(ds) if r.closed else len(ds)-1)
    jx = (ix+1)%len(ds)
    ax = (p.speed[jx]**2-p.speed[ix]**2)/(2*ds[ix])
    assert np.isfinite(p.speed).all() and p.speed.min()>=0, index
    assert p.speed.max()<=min(v.vmax,cfg.speed_kmh/3.6)+1e-6, index
    assert p.clearance.min()>=cfg.margin, index
    assert p.candidates[p.label] <= min(p.candidates.values())+1.01e-6, index
    assert summary['checks']['sampled_gap_m'] >= cfg.margin-1e-4, index
    assert abs(summary['duration']-p.candidates[p.label]) < 1e-5, index
    assert np.all(np.diff(s['distance'])>=-1e-6), index
    for j in [ix,jx]:
        gx,gy,gz = (9.80665*e[j,2] for e in [t,l,u])
        support = gz+p.speed[j]**2*q[j]
        assert (support>0).all(), index
        force = np.hypot(ax+gx,k[j]*p.speed[j]**2+gy)
        assert (force/(v.mu*cfg.grip*support)).max() <= cfg.pace+1.01e-5, index
        assert (ax+gx <= np.minimum(v.accel,24*v.accel/np.maximum(p.speed[j],1.))+1e-5).all(), index
        assert (ax+gx >= -v.brake-1e-5).all(), index
    return cfg.mode, tuple(summary['warnings'])


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Assertions must be enabled.')
    with ProcessPoolExecutor(max_workers=3) as pool:
        print(Counter(pool.map(check,range(1000))))
