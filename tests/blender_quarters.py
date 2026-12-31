"""Inject a single bad hub key into a disposable take, never a user scene."""
import json
from pathlib import Path
import sys
import bpy

if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
    raise RuntimeError('Run in a fresh background process.')
sys.path.insert(0,str(Path(sys.argv[-1]).resolve() if '--' in sys.argv else Path(__file__).resolve().parents[1]))
import hilo_vehicle_dynamics as hilo
from hilo_vehicle_dynamics.blender_contact import _frames

bpy.ops.wm.read_factory_settings(use_empty=True)
hilo.register()
scene = bpy.context.scene
bpy.ops.hilo.preset(style='RACE')
assert bpy.ops.hilo.generate()=={'FINISHED'}
take = scene.hilo.last_take
hub = next(ob for ob in take.objects if ob.get('hilo_role')=='hub_FL')
scene.frame_set(50,subframe=.25)
hub.location.z += .030
assert hub.keyframe_insert(data_path='location',index=2,frame=50.25)
scene.frame_set(68,subframe=.625)
for dense in (False,True):
    assert bpy.ops.hilo.contact(full=not dense,quarters=dense)=={'FINISHED'}
    assert scene.frame_current_final==68.625
    r = json.loads(take['hilo_contact'])
    assert r['quarters']==dense and r['missing']==0 and r['contacts']==4*r['frames']
    w = r.get('worst_residual',r['worst'])
    gap = w.get('residual_mm',w['mm'])
    print('Quarter grid',dense,r['contacts'],w)
    if dense:
        assert w['wheel']=='FL' and 28.<gap<32. and w['frame']==50.25
        assert bpy.ops.hilo.cue(frame=w['frame'])=={'FINISHED'}
        assert scene.frame_current_final==50.25
    else:
        assert abs(gap)<5.
sample = dict(hilo_start=-.32,hilo_end=.36,hilo_summary=json.dumps(dict(fps=24,cues=[dict(time=.01)])))
assert list(_frames(sample,False,True).round(5))==[-.32,-.25,-.08,0.,.25,.36]
sample['hilo_end']=3000
try:
    _frames(sample,False,True)
except ValueError as exc:
    assert '2,000' in str(exc)
else:
    raise AssertionError('Expected length guard')
print('PASS quarter-frame error localization, cue, endpoints, cap and restoration')
hilo.unregister()
