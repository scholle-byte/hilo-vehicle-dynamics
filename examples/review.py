"""Generate an offline, synchronized shot comparison from actual solver runs."""
from dataclasses import replace
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hilo_vehicle_dynamics.road import frame, demo
from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.dynamics import _Trajectory
from hilo_vehicle_dynamics.model import Settings, PROFILES


COLUMNS = [
    'time_s', 'x_m', 'y_m', 'z_m', 'yaw_rad', 'speed_kmh', 'ax_g', 'ay_g',
    'front_steer_deg', 'body_roll_deg', 'body_pitch_deg', 'utilization',
    'distance_m', 'clearance_m', 'offset_m', 'station_pct', 'sideslip_deg',
    'yaw_rate_deg_s', 'front_left_deg', 'front_right_deg'
]
TIRE_COLUMNS = [
    'front_demand_pct', 'rear_demand_pct', 'front_slip_deg', 'rear_slip_deg',
    'front_load_kN', 'rear_load_kN'
]


def review(title, subtitle, road, runs, *, mark_frame=None):
    """Compare takes on the same road, including exact fractional mark keys."""
    _, left, _ = frame(road)
    points = np.vstack([road.xyz, road.xyz[0]]) if road.closed else road.xyz
    length = np.r_[0., np.linalg.norm(np.diff(points, axis=0), axis=1).cumsum()]

    def xy(x):
        return np.round(x[:, :2], 3).tolist()

    record = dict(title=title, subtitle=subtitle, closed=road.closed,
                  left=xy(road.xyz+road.left[:, None]*left),
                  right=xy(road.xyz-road.right[:, None]*left),
                  center=xy(road.xyz), takes=[])
    for name, settings in runs:
        locked = mark_frame is not None and settings.mark_at is not None
        if locked:
            settings = replace(settings,align_mark=True)
        plan, s, report = run(road, settings, 24.)
        report['start_frame'] = mark_frame - report['mark']['time']*report['fps'] if locked else 1.
        # Use the actual station mapping, not arc length along a different line.
        path = _Trajectory(road, PROFILES[settings.profile], plan)
        station = path.state(s['t'])['_u']
        pct = np.interp(station, np.arange(len(length)), length) * 100 / length[-1]
        columns = list(COLUMNS)
        values = [s['t'], s['xyz'], s['yaw'], s['speed']*3.6, s['ax']/9.80665,
                  s['ay']/9.80665, np.degrees(s['steer'][:, :2].mean(1)),
                  np.degrees(s['body_roll']), np.degrees(s['body_pitch']),
                  s['utilization'], s['distance'], s['clearance'], s['offset'],
                  pct, np.degrees(s['sideslip']), np.degrees(s['yaw_rate']),
                  np.degrees(s['steer'][:, :2])]
        if settings.tires:
            columns += TIRE_COLUMNS
            values += [100*s['demand_front'], 100*s['demand_rear'],
                       np.degrees(s['tire_slip_front']), np.degrees(s['tire_slip_rear']),
                       s['load_front']/1000, s['load_rear']/1000]
        rows = np.column_stack(values).round(7)
        if rows.shape[1] != len(columns) or np.any(np.diff(rows[:, 0]) <= 0):
            raise ValueError('Invalid telemetry grid.')
        record['takes'].append(dict(name=name, report=report, rows=rows.tolist(),
                                    columns=columns, line=xy(plan.xyz)))
    return record


def race(closed=False):
    limits = {} if closed else dict(start_kmh=90., end_kmh=80.)
    mark = dict(mark_at=.41, mark_offset=1., mark_tolerance=.0)
    return [('Reifenmodell', Settings(tires=True, **mark, **limits)),
            ('Kinematik', Settings(**mark, **limits)),
            ('Freie Linie', Settings(**limits)),
            ('Mittellinie', Settings(mode='CENTER', **limits)),
            ('Grip 65 %', Settings(grip=.65, **limits))]


def street():
    return [('Reifenmodell', Settings('RIGHT', 'SUV', 70., pace=.48, tires=True)),
            ('Kinematik', Settings('RIGHT', 'SUV', 70., pace=.48)),
            ('Rechts 50', Settings('RIGHT', 'SUV', 50., pace=.48)),
            ('Links 70', Settings('LEFT', 'SUV', 70., pace=.48))]


def save(records, file):
    template = Path(__file__).with_name('review.html').read_text(encoding='utf-8')
    data = json.dumps(records, ensure_ascii=False, allow_nan=False,
                      separators=(',', ':')).replace('<', '\\u003c')
    Path(file).write_text(template.replace('/*DATA*/[]', data), encoding='utf-8')


if __name__ == '__main__':
    save([review('Corkscrew', 'GT · S-Kurve mit Gefälle', demo(), race()),
          review('Küstenstraße', 'SUV · Zweispurige Straße', demo('COAST'), street()),
          review('Club Circuit', 'GT · Geschlossener Kurs', demo('CIRCUIT'), race(True))],
         sys.argv[1] if len(sys.argv) > 1 else 'HILO-Review.html')
