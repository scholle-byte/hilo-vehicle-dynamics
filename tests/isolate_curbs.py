"""Reproduce the two Laguna 0.3 runs with only the curb geometry toggled."""
import json,sys
from pathlib import Path
from dataclasses import replace
import numpy as np
from benchmark03 import road_strip
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from hilo_vehicle_dynamics.model import Settings,Curb
from hilo_vehicle_dynamics.suspension import preset
from hilo_vehicle_dynamics.api import run


def study(path):
    road = road_strip(path)
    f = lambda n: float(np.float32(n))
    settings = Settings(tires=True,pace=f(.92),mark_at=.41,mark_offset=1.,align_mark=True,
                        start_kmh=90.,end_kmh=80.,mark_tolerance=0.,margin=f(.35),
                        suspension=preset('GT'),local_speed=True)
    physical = replace(road,curbs=(Curb(1,.65,.76,f(1.03),36*.001),
                                   Curb(-1,.48,.58,f(1.86),46*.001)))
    a,x,m = run(road,settings,24.,substeps=4)
    b,y,n = run(physical,settings,24.,substeps=4)
    for k in ('xyz','t','steer','speed','yaw','distance'):
        np.testing.assert_array_equal(x[k],y[k])
    assert not x['curb_rise'].any()
    assert y['curb_rise'].max()>.04 and y['wheel_lift'].max()>.005
    def results(s,r):
        return dict(duration=r['duration'],run_id=r['run_id'],peak_roll_deg=r['peak_body_roll_deg'],
                    **r['suspension'])
    delta=np.degrees(y['body_roll']-x['body_roll'])
    i=abs(delta).argmax()
    return dict(flat=results(x,m),curbs=results(y,n),max_roll_delta_deg=float(abs(delta[i])),
                max_delta_frame=float(150+(x['t'][i]-m['mark']['time'])*24),
                roll_flat_deg=float(np.degrees(x['body_roll'][i])),
                roll_raised_deg=float(np.degrees(y['body_roll'][i])))


if __name__=='__main__':
    print(json.dumps(study(Path(sys.argv[1])),indent=2))
