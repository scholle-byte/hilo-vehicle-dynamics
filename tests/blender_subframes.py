"""Measure actual Blender interpolation against the solver at eighth frames."""
import json
import math
from pathlib import Path
import sys

import bpy
import numpy as np

root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'tests'))
from blender_contact import measure
source = Path(sys.argv[sys.argv.index('--')+1]).resolve(strict=True) if '--' in sys.argv else root
sys.path.insert(0,str(source))
import hilo_vehicle_dynamics as hilo
from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.blender_ui import motion_settings
from hilo_vehicle_dynamics.road import demo


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Test only in a fresh --factory-startup -b process.')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    hilo.register()
    scene = bpy.context.scene
    scene.render.fps,scene.render.fps_base = 24,1.
    o = scene.hilo
    bpy.ops.hilo.preset(style='RACE')
    assert o.subframe_keys
    cfg = motion_settings(o,False)
    _,ref,_ = run(demo(),cfg,192.)
    errors = []
    for dense in (False,True):
        o.subframe_keys = dense
        assert bpy.ops.hilo.generate()=={'FINISHED'}
        take = o.last_take
        report = json.loads(take['hilo_summary'])
        assert report['fps']==take['hilo_fps']==24
        assert report['substeps']==(4 if dense else 1)
        assert abs(take['hilo_end']-take['hilo_start']-ref['t'][-1]*24)<1.e-5
        roles = {ob['hilo_role']:ob for ob in take.objects}
        wheels = [roles['wheel_'+k] for k in ('FL','FR','RL','RR')]
        hubs = [roles['hub_FL'],roles['hub_FR']]
        xyz,spin,steer = [],[],[]
        frames = take['hilo_start']+ref['t']*24.
        for f in frames:
            scene.frame_set(math.floor(f),subframe=f%1.)
            xyz.append(tuple(roles['root'].matrix_world.translation))
            spin.append([w.rotation_euler.y for w in wheels])
            steer.append([h.rotation_euler.z for h in hubs])
        err = np.array([1000.*np.linalg.norm(xyz-ref['xyz'],axis=1).max(),
                        np.degrees(abs(spin-ref['spin']).max()),
                        np.degrees(abs(steer-ref['steer'][:,:2]).max())])
        print('Key Hz / probes / peak mm, spin deg, steer deg',report['key_hz'],len(frames),err,flush=True)
        errors.append(err)
        # One off-key instant per frame, even with quarter-frame keys.
        measure(scene,take,frames[1:-1:8])
    assert np.all(errors[1]<errors[0]*.2)
    assert np.all(errors[1]<[.35,.04,.008])
    print('PASS physical motion at subframes')
    o.route, o.mode, o.output = 'CORKSCREW','CENTER','RIG'
    for fps,steps in ((30,4),(48,2),(60,2),(120,1)):
        scene.render.fps = fps
        assert bpy.ops.hilo.generate()=={'FINISHED'}
        report = json.loads(o.last_take['hilo_summary'])
        assert report['fps']==fps and report['substeps']==steps
    scene.render.fps = 24
    scene.render.frame_map_old, scene.render.frame_map_new = 1,400
    before = o.last_take, len(bpy.data.actions)
    try:
        bpy.ops.hilo.generate()
    except RuntimeError as err:
        assert 'Key spacing' in str(err), str(err)
    else:
        raise AssertionError('Expected ambiguous action-key spacing to be rejected.')
    assert (o.last_take,len(bpy.data.actions))==before
    print('PASS key density and time-stretch guard')
    hilo.unregister()


if __name__=='__main__':
    main()
