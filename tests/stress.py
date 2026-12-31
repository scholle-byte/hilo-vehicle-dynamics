"""Reproducible generated-road tests.

python tests/stress.py                           # 1000 mixed-mode runs
python tests/stress.py --tires                   # 160 marked race runs
python tests/stress.py --tires --start 7 --count 1  # reproduce index 7
"""
import argparse
from dataclasses import replace
from functools import partial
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


def check(index, *, tires=False, subframes=False):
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
    if tires:
        cfg = replace(cfg, mode='RACE', tires=True, mark_at=rng.uniform(.0,1.),
                      mark_offset=rng.uniform(-1.3,1.3), mark_tolerance=0.)
    fps = [24.,25.,30.,60.,23.976][index%5]
    steps = (4 if fps<=30. else 2) if subframes else 1
    p,s,summary = run(r,cfg,fps,substeps=steps)
    assert summary['fps']==fps and summary['key_hz']==steps*fps, index
    assert np.diff(s['t']).max() <= 1./(steps*fps)+1.1e-6, index
    if tires:
        final = summary['tire_checks'][-1]
        assert final['peak_demand'] <= 1.00001 and not final['limited'], index
        assert max(final['steering_fraction'], final['rate_fraction']) <= 1.00001, index
        assert max(s['demand_front'].max(), s['demand_rear'].max()) <= 1.00001, index
        assert not np.any(s['tire_limited']), index
        assert p.utilization.max() <= final['pace'] + 1.01e-5, index
        mark = summary['mark']
        keyframe = np.argmin(abs(s['t'] - mark['time']))
        assert abs(s['t'][keyframe] - mark['time']) < 1.e-5, index
        assert abs(s['offset'][keyframe] - cfg.mark_offset) < 1.e-5, index
        assert mark['error'] <= 1.e-8, index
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


def _case(index, *, tires, subframes):
    try:
        return index, check(index, tires=tires, subframes=subframes), None
    except Exception as exc:
        return index, None, f"{type(exc).__name__}: {exc}"


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Assertions must be enabled.')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tires', action='store_true',
                        help='Use tire feedback and a random exact camera mark in RACE mode.')
    parser.add_argument('--subframes', action='store_true',
                        help='Use the denser Blender key grid at film and video rates.')
    parser.add_argument('--start', type=int, default=0, help='First test index, starting at zero.')
    parser.add_argument('--count', type=int, help='Number of runs, default 1000 or 160 with --tires.')
    parser.add_argument('--workers', type=int, default=3)
    args = parser.parse_args()
    count = args.count if args.count is not None else (160 if args.tires else 1000)
    if args.start < 0 or count < 1 or args.workers < 1:
        parser.error('Require nonnegative start and positive count and workers.')
    results = Counter()
    failures = 0
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        indices = range(args.start, args.start + count)
        for index, result, error in pool.map(partial(_case, tires=args.tires, subframes=args.subframes), indices):
            if error is not None:
                failures += 1
                print(f'FAILED index {index}, seed {4130 + index}: {error}', flush=True)
            else:
                results[result] += 1
    print(results)
    if failures:
        raise SystemExit(f'{failures} of {count} runs failed.')
