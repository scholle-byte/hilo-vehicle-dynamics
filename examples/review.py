"""Generate a self-contained take comparison with the same API as Blender."""
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from hilo_vehicle_dynamics.road import frame, demo
from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.model import Settings


def review(title,subtitle,road,runs):
    _,left,_ = frame(road)
    def xy(x):
        return np.round(x[:,:2],3).tolist()
    record = dict(title=title, subtitle=subtitle, closed=road.closed, left=xy(road.xyz+road.left[:,None]*left),
                  right=xy(road.xyz-road.right[:,None]*left), center=xy(road.xyz), takes=[])
    for name,settings in runs:
        plan,s,report = run(road,settings,24.)
        values = np.column_stack((s['t'],s['xyz'],s['yaw'],s['speed']*3.6,s['ax']/9.80665,s['ay']/9.80665,
                                  np.degrees(s['steer'][:,:2].mean(1)),np.degrees(s['body_roll']),
                                  np.degrees(s['body_pitch']),s['utilization'],s['distance'],s['clearance']))
        record['takes'].append(dict(name=name,report=report,rows=values.round(5).tolist(),line=xy(plan.xyz)))
    return record


def race(closed=False):
    limits = {} if closed else dict(start_kmh=90.,end_kmh=80.)
    return [('Rennlinie',Settings(**limits)),('Mittellinie',Settings(mode='CENTER',**limits)),
            ('Grip 65 %',Settings(grip=.65,**limits))]


def street():
    return [('Rechts 70', Settings('RIGHT','SUV',70.,pace=.48)),
            ('Rechts 50', Settings('RIGHT','SUV',50.,pace=.48)),
            ('Links 70', Settings('LEFT','SUV',70.,pace=.48))]


def save(records,file):
    template = Path(__file__).with_name('review.html').read_text(encoding='utf-8')
    data = json.dumps(records,ensure_ascii=False,allow_nan=False,separators=(',',':')).replace('<','\\u003c')
    Path(file).write_text(template.replace('/*DATA*/[]',data),encoding='utf-8')


if __name__=='__main__':
    save([review('Corkscrew','GT · S-Kurve mit Gefälle',demo(),race()),
          review('Küstenstraße','SUV · Zweispurige Straße',demo('COAST'),street()),
          review('Club Circuit','GT · Geschlossener Kurs',demo('CIRCUIT'),race(True))],
         sys.argv[1] if len(sys.argv)>1 else 'HILO-Review.html')
