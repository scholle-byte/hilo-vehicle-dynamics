"""Five portable motion checks, optionally plus two local road strips.

python tests/benchmark03.py > benchmark.json
python tests/benchmark03.py --baseline ../HILO-Vehicle-Dynamics-0.2.0.zip
python tests/benchmark03.py --strips /directory/with/both/edge/files

Use a trusted baseline archive or directory only. Each version runs in its own
Python process. Inputs are shared, output is sampled at 24 Hz, and the newer
solver enables local speed planning and the suspension preset. Both versions use
tire feedback. These checks do not replace contact measurements on a Blender mesh.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

import numpy as np


def road_strip(path):
    from hilo_vehicle_dynamics.road import from_strip
    a = np.load(path, allow_pickle=False)
    if a.ndim != 3 or a.shape[1:] != (2, 3):
        raise ValueError('Expected pairs of XYZ vertices.')
    # The demo creates Blender meshes from the same data in single precision.
    return from_strip(a.astype(np.float32).reshape(-1, 3),
                      [(i, i+1, i+3, i+2) for i in range(0, 2*len(a)-2, 2)])


def cases(strips):
    from hilo_vehicle_dynamics.road import demo, make_road
    coast = dict(mode='RIGHT', profile='SUV', speed_kmh=70., pace=.48)
    race = dict(mode='RACE', profile='GT', speed_kmh=180., start_kmh=90.,
                end_kmh=80., pace=.92)
    yield 'downhill_s', demo('CORKSCREW'), race
    yield 'coastal_road', demo('COAST'), coast
    x = np.arange(221.)
    slalom = np.column_stack((x, 2.4*np.sin(x*2*np.pi/72), x*0.))
    yield 'slalom', make_road(slalom), dict(
        mode='CENTER', profile='SPORT', speed_kmh=60., pace=.78)
    yield 'brake_to_stop', make_road([[0, 0, 0], [120, 0, 0]]), dict(
        mode='CENTER', profile='GT', speed_kmh=120., start_kmh=120., end_kmh=0., pace=.95)
    angle = np.linspace(0., 2*np.pi, 360, endpoint=False)
    points = np.column_stack((50*np.cos(angle), 50*np.sin(angle), 0*angle))
    yield 'radius_50m', make_road(points, closed=True), dict(
        mode='CENTER', profile='SPORT', speed_kmh=60., pace=.8)
    if strips:
        yield 'laguna_strip', road_strip(strips/'lag_edges.npy'), dict(
            **race, mark_at=.41, mark_offset=1., mark_tolerance=0., align_mark=True)
        yield 'norway_strip', road_strip(strips/'coast_edges.npy'), coast


def check(name, road, settings, samples, report):
    s = samples
    assert all(np.isfinite(v).all() for v in s.values())
    assert np.all(np.diff(s['t']) > 0) and np.all(np.diff(s['distance']) > 0)
    assert np.min(s['speed']) >= -1.e-8
    assert report['max_speed_kmh'] <= settings.speed_kmh+1.e-6
    assert report['min_clearance'] >= settings.margin-1.e-4
    for key in ('sampled_gap_m', 'midpoint_gap_m'):
        assert report['checks'][key] >= settings.margin-1.e-4
    assert report['tire_checks'][-1]['peak_demand'] <= 1.00001
    assert not np.any(s['tire_limited'])
    if settings.mark_at is not None:
        assert report['mark']['error'] < 1.e-5
        assert np.min(abs(s['t']-report['mark']['time'])) < 1.e-5
    if settings.mode == 'RIGHT':
        assert np.max(s['offset']) < 0.
    if name == 'slalom':
        assert np.min(s['steer'][:,0]) < -.01 and np.max(s['steer'][:,0]) > .01
        assert np.min(s['body_roll']) < -.005 and np.max(s['body_roll']) > .005
    if name == 'brake_to_stop':
        assert abs(s['speed'][0]*3.6 - 120.) < 1.e-6
        assert abs(s['speed'][-1]) < 1.e-6
        assert np.max(np.diff(s['speed'])) < 1.e-6
        assert np.min(s['ax']) < -7. and np.max(s['body_pitch']) > .005
    if name == 'radius_50m':
        assert road.closed
        np.testing.assert_allclose(s['speed'], 60./3.6, atol=1.e-6)
        np.testing.assert_allclose(s['ay'], (60./3.6)**2 / 50., atol=.02)
        np.testing.assert_allclose(s['yaw'][-1]-s['yaw'][0], 2*np.pi, atol=1.e-6)
        assert np.min(s['body_roll']) > 0.
        for key in ('xyz', 'body_pitch', 'body_roll', 'wheel_z', 'steer'):
            np.testing.assert_allclose(s[key][0], s[key][-1], atol=1.e-8)
    if getattr(settings, 'suspension', None) is not None:
        for key in ('wheel_lift','wheel_load','curb_rise','suspension_travel'):
            assert s[key].shape == (len(s['t']), 4), key
        assert s['wheel_load'].min() >= 0. and s['wheel_lift'].min() >= 0.
        assert np.all(s['wheel_load'][s['wheel_lift'] > 1.e-6] == 0.)
        assert np.all(s['curb_rise'] == 0.)  # No authored curb patches in the common fixtures.
    direct = ('duration', 'distance', 'max_speed_kmh', 'max_steer_rate_deg_s',
              'peak_body_roll_deg', 'peak_lateral_g', 'min_clearance', 'warnings', 'mark')
    return dict(**{k:report[k] for k in direct},
                suspension=report.get('suspension'),
                local_passes=report.get('local_passes', 0),
                local_accepted=bool(report['tire_checks'][-1].get('local', False)),
                min_pace=report['tire_checks'][-1].get('min_pace',report['tire_checks'][-1]['pace']),
                sampled_gap_m=report['checks']['sampled_gap_m'],
                peak_pitch_deg=float(np.degrees(np.max(abs(s['body_pitch'])))),
                peak_heave_mm=float(np.max(abs(s['body_heave']))*1000),
                min_ax_m_s2=float(np.min(s['ax'])),
                min_speed_kmh=float(np.min(s['speed'])*3.6),
                peak_axle_demand=report['tire_checks'][-1]['peak_demand'],
                final_pace=report['tire_checks'][-1]['pace'],
                p99_longitudinal_jerk_m_s3=report['checks']['p99_longitudinal_jerk_m_s3'])


def benchmark(strips, legacy):
    from hilo_vehicle_dynamics.api import run, VERSION
    from hilo_vehicle_dynamics.model import Settings
    if not legacy:
        from hilo_vehicle_dynamics.suspension import preset
    results = {}
    for name, road, options in cases(strips):
        common = dict(**options, tires=True, margin=.35)
        extra = {} if legacy else dict(local_speed=True, suspension=preset(options['profile']))
        cfg = Settings(**common, **extra)
        _, s, report = run(road, cfg, fps=24.)
        results[name] = dict(settings=common, **check(name, road, cfg, s, report))
    return dict(version=VERSION, fps=24, cases=results)


def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled.')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--strips', type=Path)
    parser.add_argument('--baseline', type=Path)
    parser.add_argument('--legacy-only', type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    result = {}
    if args.baseline:
        cmd = [sys.executable, __file__, '--legacy-only', str(args.baseline)]
        if args.strips:
            cmd.extend(['--strips', str(args.strips)])
        result['baseline'] = json.loads(subprocess.check_output(cmd, text=True))
    sys.path.insert(0, str((args.legacy_only or root).resolve(strict=True)))
    measured = benchmark(args.strips, args.legacy_only is not None)
    if args.legacy_only:
        print(json.dumps(measured, allow_nan=False))
        return
    result['current'] = measured
    if args.baseline:
        old, new = result['baseline']['cases'], measured['cases']
        assert old.keys() == new.keys()
        delta = {}
        for case in new:
            assert new[case]['settings'] == old[case]['settings']
            delta[case] = {k:v-old[case][k] for k,v in new[case].items() if isinstance(v, float)}
        result['current_minus_baseline'] = delta
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
