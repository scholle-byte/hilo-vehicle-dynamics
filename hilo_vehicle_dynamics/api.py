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
from .planner import plan, adjust_local
from .dynamics import sample
from .audit import check_motion

VERSION = '0.3.1'


def _check(road, settings, fps):
    if settings.suspension is not None:
        from .suspension import validate
        validate(settings.suspension)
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


def _identity(road, vehicle, settings, fps, substeps):
    h = hashlib.sha256()
    for a in (road.xyz, road.left, road.right, road.bank):
        h.update(np.asarray(a, dtype='<f8').tobytes())
    h.update(json.dumps([VERSION,bool(road.closed),asdict(vehicle),asdict(settings),
                         [asdict(c) for c in road.curbs],float(fps),substeps],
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
    for key,label in (('curb_rise','curb'),('wheel_lift','lift')):
        if key in s:
            for j,corner in enumerate(('FL','FR','RL','RR')):
                i = int(np.argmax(s[key][:,j]))
                if s[key][i,j] > .0005:
                    out.append(dict(cue=f'{label} {corner}',time=float(s['t'][i]),
                                    distance=float(s['distance'][i]),speed_kmh=float(s['speed'][i]*3.6),
                                    value=float(s[key][i,j])))
    return sorted(out, key=lambda x:x['time'])


def _section(s, key):
    return float(np.max(np.abs(s[key])))


def _trajectory(road, v, config, fps, p=None):
    if p is None:
        p = plan(road, v, config)
    if not all(np.all(np.isfinite(a)) for a in
               (p.xyz, p.speed, p.curvature, p.clearance, p.offset, p.utilization)):
        raise ValueError('Invalid spatial solution.')
    if p.clearance.min() < config.margin-1e-4 or p.utilization.max() > 1.0001:
        raise ValueError('Line exceeds the requested clearance or tyre force budget.')
    a = np.diff(p.xyz, axis=0, append=p.xyz[:1] if road.closed else p.xyz[-1:])
    duration = np.sum(2*np.linalg.norm(a, axis=1)/np.maximum(p.speed+np.roll(p.speed,-1),1e-9))
    if duration*fps > 100000:
        raise ValueError('Too many keys. Split the shot or disable Subframe keys.')
    if duration > 1800:
        raise ValueError('Take is too long. Split into shots or reduce frame rate.')
    mark = None
    if config.mark_at is not None:
        from .planner import mark_time, mark_value
        when = mark_time(road, v, p, config.mark_at)
        actual = mark_value(road, p.offset, config.mark_at)
        error = abs(actual - config.mark_offset)
        if error > config.mark_tolerance + 1.e-5:
            raise ValueError('The selected line missed the requested mark.')
        mark = dict(time=float(when), offset=float(actual), error=float(error))
    return p, duration, mark


def _sample(road, v, p, config, fps, duration, mark, *, audit=False):
    kwargs = {}
    if config.suspension is not None:
        kwargs.update(suspension=config.suspension, audit=audit)
    if config.tires:
        kwargs['tires'] = True
    if mark is not None:
        kwargs['key_time'] = mark['time']
        if config.align_mark and not audit:
            kwargs['align_key'] = True
    s = sample(road, v, p, fps, **kwargs)
    if not all(len(x)==len(s['t']) and np.isfinite(x).all() for x in s.values()):
        raise ValueError('Invalid motion sample.')
    if np.any(np.diff(s['t'])<=0) or abs(float(s['t'][-1])-duration)>.001:
        raise ValueError('Unexpected time mapping.')
    return s


def _steer_rate(s):
    return float(np.max(abs(np.diff(s['steer'],axis=0))/np.diff(s['t'])[:,None]))


def _evaluate(road, v, settings, fps):
    """Use a fixed audit cadence so changing shot FPS cannot pick another line."""
    attempts = []
    config = settings
    local, candidate = None, None
    local_count = 0
    global_count = 0
    # Reserve the original seven global attempts if re-timing the chosen
    # line is insufficient. Every trial, including local ones, is audited.
    local_budget = 4 if settings.local_speed else 0
    for _ in range(7+local_budget):
        if candidate is None:
            if global_count >= 7:
                break
            global_count += 1
        p, duration, mark = _trajectory(road, v, config, fps, candidate)
        if not settings.tires:
            return p, _sample(road,v,p,config,fps,duration,mark), mark, attempts
        # Always evaluate axle capacity at 120 Hz, even for a 24 fps shot.
        trial = _sample(road,v,p,config,120.,duration,mark,audit=True)
        peak = max(_section(trial,k) for k in ('demand_front','demand_rear'))
        steer = _section(trial,'steer')/v.steer_limit
        rate = _steer_rate(trial)/v.steer_rate
        limited = bool(np.any(trial['tire_limited']))
        from .audit import footprint
        gap = float(np.min(footprint(road,v,settings.mode,p,trial)))
        attempts.append(dict(pace=float(config.pace), margin=float(config.margin),
                             speed_kmh=float(config.speed_kmh), peak_demand=peak, steering_fraction=float(steer),
                             rate_fraction=float(rate), limited=limited, gap_m=gap,
                             duration=float(duration), local=local is not None,
                             min_pace=float(local[0].min()) if local is not None else float(config.pace)))
        short = settings.margin - gap
        # Retain a small rate reserve for subframes between audit samples.
        if short <= 1.e-4 and not limited and max(peak,steer) <= 1.00001 and rate<=.98:
            s = (trial if fps==120. and not config.align_mark and config.suspension is None
                 else _sample(road,v,p,config,fps,duration,mark))
            if np.any(s['tire_limited']) or max(_section(s,k) for k in
                                               ('demand_front','demand_rear')) > 1.00001:
                raise ValueError('Tire demand spikes between audit samples. Lower pace or grip demand.')
            if _steer_rate(s)>v.steer_rate*1.00001 or _section(s,'steer')>v.steer_limit*1.00001:
                raise ValueError('Steering spike between audit samples. Lower the speed cap.')
            return p,s,mark,attempts
        if short <= 1.e-4 and local_count < local_budget:
            local_count += 1
            try:
                candidate, local = adjust_local(road, v, config, p, trial, local)
            except ValueError:
                # A local grip cap on a steep bank may make even a stationary
                # car infeasible. Replan the full path using the global policy.
                local_count = local_budget
            else:
                continue
        local, candidate = None, None
        # Replan instead of clipping the output steering channel or forcing a wheel inside the road.
        margin = config.margin + (short+.04 if short>1.e-4 else 0.)
        pace, speed = config.pace, config.speed_kmh
        if limited or peak>1.00001:
            pace = max(.3, pace*np.clip(.96/max(peak,1.),.78,.93))
        # A speed-limited straight can still have short steering transients.
        # Reducing the force budget alone may leave every speed unchanged.
        if steer>1.00001 or rate>.98 or (limited and pace==config.pace):
            cap = 3.6*p.speed.max()*np.clip(.92/max(steer,rate,1.),.75,.90)
            speed = max(1., min(speed,cap))
        if (pace,margin,speed)==(config.pace,config.margin,config.speed_kmh):
            break
        config = replace(config, pace=float(pace), margin=float(margin), speed_kmh=float(speed))
    raise ValueError('No feasible tire response. Check road smoothness, lower speed or move the mark.')


def run(road, settings=Settings(), fps=30., *, vehicle=None, substeps=1):
    """Return a plan, physical key samples and a JSON-compatible report.

    fps is the scene rate. substeps only refines the linear bake grid.
    The fixed integration rate and tire feasibility checks do not change.
    """
    _check(road, settings, fps)
    if type(substeps) is not int or substeps not in (1,2,4) or fps*substeps>240.:
        raise ValueError('Use 1, 2 or 4 samples per frame, up to 240 Hz.')
    key_hz = fps*substeps
    v = vehicle if vehicle is not None else PROFILES[settings.profile]
    if v.axles is not None:
        axes = np.asarray(v.axles,dtype=float)
        if axes.shape != (2,3) or not np.isfinite(axes).all() or np.any(axes<=0):
            raise ValueError('Use positive (track, radius, width) for front and rear axles.')
        if np.any(axes[:,0]+axes[:,2] > v.width+.001):
            raise ValueError('Wheel extents exceed the vehicle width.')
    v = replace(v, mu=v.mu*settings.grip)
    p,s,mark,attempts = _evaluate(road, v, settings, key_hz)
    warnings = []
    checks = check_motion(road,v,settings,p,s)
    steer_rate = _steer_rate(s)
    if steer_rate > v.steer_rate*1.01:
        warnings.append('Inspect steering rate. Smooth the input or lower speed.')
    if _section(s,'steer') > v.steer_limit*1.01:
        warnings.append('Steering angle exceeds the profile limit.')
    radii = np.repeat(axes[:,1],2) if v.axles is not None else v.radius
    if np.max(abs(s['wheel_z']-radii)) > .10:
        warnings.append('Large wheel travel. Check the road surface and body clearance.')
    j = int(np.argmin(p.clearance))
    cues = _events(s)
    if mark is not None:
        i = int(np.argmin(abs(s['t']-mark['time'])))
        if abs(s['t'][i]-mark['time']) > 1.e-5:
            raise ValueError('Missing control key at camera mark.')
        mark['xyz'] = s['xyz'][i].tolist()
        cues.insert(0,dict(cue='camera mark',time=mark['time'],distance=float(s['distance'][i]),
                           speed_kmh=float(s['speed'][i]*3.6),value=mark['offset']))
    summary = dict(version=VERSION, checks=checks, run_id=_identity(road,v,settings,fps,substeps),
                   substeps=substeps, key_hz=float(key_hz),
                   curbs=[asdict(c) for c in road.curbs],
                   local_passes=sum(int(item['local']) for item in attempts),
                   fidelity='Physics-informed CGI / generic parameters', settings=asdict(settings),
                   vehicle=asdict(v), selected=p.label, candidates={k:float(x) for k,x in p.candidates.items()},
                   fps=float(fps), closed=bool(road.closed), distance=float(s['distance'][-1]),
                   duration=float(s['t'][-1]), min_clearance=float(p.clearance[j]),
                   clearance_station=j, max_speed_kmh=float(np.max(p.speed)*3.6),
                   max_utilization=float(np.max(p.utilization)),
                   max_steer_rate_deg_s=float(np.degrees(steer_rate)),
                   peak_lateral_g=_section(s,'ay')/9.80665,
                   peak_body_roll_deg=float(np.degrees(_section(s,'body_roll'))),
                   mark=mark,tire_checks=attempts,cues=cues,warnings=warnings)
    if 'wheel_load' in s:
        if s['wheel_lift'].max() >= .074999:
            warnings.append('Wheel lift reached the 75 mm rig limit. Inspect the landing.')
        if s['suspension_travel'].max() > .065:
            warnings.append('Compression exceeds 65 mm. Inspect wheel-arch clearance.')
        summary['suspension'] = dict(
            min_wheel_load_n=float(s['wheel_load'].min()),
            max_wheel_load_n=float(s['wheel_load'].max()),
            peak_lift_mm=1.e3*_section(s,'wheel_lift'),
            peak_travel_mm=1.e3*_section(s,'suspension_travel'),
            peak_curb_mm=1.e3*_section(s,'curb_rise'),
            peak_aero_n=_section(s,'aero_load'))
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
