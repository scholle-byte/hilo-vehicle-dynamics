"""Installable Blender integration for custom chassis, paired curbs and residuals."""
from pathlib import Path
import sys
import json
import bpy

if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
    raise RuntimeError('Run in an empty Blender background process.')
sys.path.insert(0,str(Path(sys.argv[-1]).resolve() if '--' in sys.argv else Path(__file__).resolve().parents[1]))
import hilo_vehicle_dynamics as hilo

bpy.ops.wm.read_factory_settings(use_empty=True)
hilo.register()
scene = bpy.context.scene
o = scene.hilo
curve = bpy.data.curves.new('Route','CURVE')
curve.dimensions = '3D'
spline = curve.splines.new('POLY')
spline.points.add(1)
spline.points[0].co = (0,0,0,1)
spline.points[1].co = (90,0,0,1)
ob = bpy.data.objects.new('Centerline',curve)
scene.collection.objects.link(ob)
o.route, o.route_object, o.mode, o.width = 'ACTIVE',ob,'CENTER',5.
o.tires, o.local_speed, o.speed_kmh = True,True,70.
o.suspension, o.cg = 'CUSTOM',1.2
o.curb_left = o.curb_right = True
o.left_width = o.right_width = 2.2
assert not o.draw_road
assert bpy.ops.hilo.generate()=={'FINISHED'}
take = o.last_take
report = json.loads(take['hilo_summary'])
assert report['version']=='0.3.1' and len(report['curbs'])==2
assert report['settings']['suspension']['cg']==1.2
assert len([e for e in report['cues'] if e['cue'].startswith('curb')])==4
assert 'wheel_lift_fr' in take['hilo_csv'].as_string()
assert bpy.ops.hilo.contact(full=True)=={'FINISHED'}
contact = json.loads(take['hilo_contact'])
assert contact['missing']==0 and abs(contact['worst_residual']['residual_mm'])<4,contact
assert len(spline.points)==2 and not ob.hide_render
print('PASS paired curbs, custom CG bounds, cues, telemetry, source protection and contact error',contact)
