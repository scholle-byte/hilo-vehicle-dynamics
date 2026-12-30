"""Plan, inspect and export a take without depending on Blender."""
import csv
from dataclasses import asdict, replace
import hashlib
import json
import os
from pathlib import Path
import tempfile

import numpy as np
from .model import PROFILES, Settings
from .planner import plan
from .dynamics import sample
from .audit import check_motion

VERSION = '0.1.0'


def _check(road, settings, fps):
    if settings.profile not in PROFILES or settings.mode not in ('CENTER','RACE','LEFT','RIGHT'):
        raise ValueError('Choose a supported profile and drive mode.')
    for label, x, lo, hi in (
            ('Speed (km/h)',settings.speed_kmh,1,450), ('Margin (m)',settings.margin,0,20),
            ('Pace',settings.pace,.3,1),('Grip',settings.grip,.4,1),('FPS',fps,1,240)):
        if not lo <= x <= hi:
            raise ValueError(f'{label} must be between {lo} and {hi}.')
    for cap in (settings.start_kmh,settings.end_kmh):
        if cap is not None and (not 0 <= cap <= 450 or road.closed):
            raise ValueError('Start and end speed caps require an open road and 0–450 km/h.')
    n = len(road.xyz)
    if n < 12 or road.xyz.shape != (n,3) or any(x.shape!=(n,) for x in
                                                 (road.left,road.right,road.bank)):
        raise ValueError('Use make_road to prepare station samples.')
    if not all(np.isfinite(x).all() for x in (road.xyz,road.left,road.right,road.bank)):
        raise ValueError('Road data contains missing values.')
    if min(road.left.min(), road.right.min())<=0:
        raise ValueError('Road widths must be positive.')


def _identity(road, vehicle, settings, fps):
    h = hashlib.sha256()
    for a in (road.xyz, road.left, road.right, road.bank):
        h.update(np.asarray(a, dtype='<f8').tobytes())
    h.update(json.dumps([VERSION,bool(road.closed),asdict(vehicle),asdict(settings),float(fps)],
                        sort_keys=True).encode())
    return h.hexdigest()[:16]


def _events(s):
    """Practical editorial cues, derived from the motion, without retiming it."""
    out = []
    for key, name, sign in [('ax','braking',-1),('ay','left load',1),('ay','right load',-1),
                            ('speed','low speed',-1),('ax','drive',1),('speed','high speed',1)]:
        i = int(np.argmax(sign*s[key]))
        if key!='speed' and sign*s[key][i] < .25:
            continue
        out.append(dict(cue=name, time=float(s['t'][i]), distance=float(s['distance'][i]),
                        speed_kmh=float(s['speed'][i]*3.6), value=float(s[key][i])))
    return sorted(out, key=lambda x:x['time'])


def _section(s, key):
    return float(np.max(np.abs(s[key])))


def run(road, settings=Settings(), fps=30.):
    """Return a spatial plan, time series and a JSON-compatible diagnostic report."""
    _check(road, settings, fps)
    v = PROFILES[settings.profile]
    v = replace(v, mu=v.mu*settings.grip)
    p = plan(road,v,settings)
    if not all(np.all(np.isfinite(a)) for a in
               (p.xyz,p.speed,p.curvature,p.clearance,p.offset,p.utilization)):
        raise ValueError('Invalid spatial solution.')
    if p.clearance.min() < settings.margin-1e-4 or p.utilization.max() > 1.0001:
        raise ValueError('Line exceeds the requested clearance or tyre force budget.')
    a = np.diff(p.xyz,axis=0,append=p.xyz[:1] if road.closed else p.xyz[-1:])
    duration = np.sum(2*np.linalg.norm(a,axis=1)/np.maximum(p.speed+np.roll(p.speed,-1),1e-9))
    if duration*fps > 100000 or duration>1800:
        raise ValueError('Take is too long. Split into shots or reduce frame rate.')
    s = sample(road,v,p,fps)
    if not all(len(x)==len(s['t']) and np.isfinite(x).all() for x in s.values()):
        raise ValueError('Invalid motion sample.')
    if np.any(np.diff(s['t'])<=0) or abs(float(s['t'][-1])-duration)>.001:
        raise ValueError('Unexpected time mapping.')
    warnings = []
    checks = check_motion(road,v,settings,p,s)
    dt = np.diff(s['t'])
    steer_rate = np.max(abs(np.diff(s['steer'],axis=0))/dt[:,None])
    if steer_rate > v.steer_rate*1.01:
        warnings.append('Inspect steering rate. Smooth the input or lower speed.')
    if _section(s,'steer') > v.steer_limit*1.01:
        warnings.append('Steering angle exceeds the profile limit.')
    if np.max(abs(s['wheel_z']-v.radius)) > .10:
        warnings.append('Large wheel travel. Check the road surface and body clearance.')
    j = int(np.argmin(p.clearance))
    summary = dict(version=VERSION, checks=checks, run_id=_identity(road,v,settings,fps),
                   fidelity='Physics-informed CGI / generic parameters', settings=asdict(settings),
                   vehicle=asdict(v), selected=p.label, candidates={k:float(x) for k,x in p.candidates.items()},
                   fps=float(fps), closed=bool(road.closed), distance=float(s['distance'][-1]),
                   duration=float(s['t'][-1]), min_clearance=float(p.clearance[j]),
                   clearance_station=j, max_speed_kmh=float(np.max(p.speed)*3.6),
                   max_utilization=float(np.max(p.utilization)),
                   max_steer_rate_deg_s=float(np.degrees(steer_rate)),
                   peak_lateral_g=_section(s,'ay')/9.80665,
                   peak_body_roll_deg=float(np.degrees(_section(s,'body_roll'))),
                   cues=_events(s),warnings=warnings)
    return p,s,summary


def write_csv(path, samples):
    """Atomically export all scalar and per-wheel channels as numeric UTF-8 CSV."""
    path = Path(path)
    cols = {}
    for key, x in samples.items():
        x = np.asarray(x)
        if x.ndim==1:
            cols[key] = x
        else:
            labels = ('x','y','z') if x.shape[1]==3 else ('fl','fr','rl','rr')
            for label, values in zip(labels,x.T,strict=True):
                cols[f'{key}_{label}'] = values
    tmp = None
    try:
        with tempfile.NamedTemporaryFile('w',dir=path.parent,encoding='utf-8',
                                         newline='',delete=False) as handle:
            tmp = Path(handle.name)
            writer = csv.writer(handle)
            writer.writerow(cols)
            writer.writerows(zip(*cols.values(),strict=True))
        os.replace(tmp,path)
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)
