"""Integration test. Run in fresh Blender, optionally importing the ZIP directly.

blender --factory-startup -b --python-exit-code 1 --python tests/blender_smoke.py [-- /absolute/addon.zip]
"""
import csv
import json
import math
from pathlib import Path
import sys
import tempfile

import bpy
import numpy as np

source = Path(__file__).resolve().parents[1]
if '--' in sys.argv:
    source = Path(sys.argv[sys.argv.index('--')+1]).resolve(strict=True)
sys.path.insert(0,str(source))

import hilo_vehicle_dynamics as hilo
from hilo_vehicle_dynamics.blender_bake import generate, source_road


def close(x,y,atol=.0002):
    np.testing.assert_allclose(x,y,atol=atol,rtol=1.e-6)


def make_active(data):
    obj = bpy.data.objects.new('Test input',data)
    bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    return obj


def check_take(scene):
    opt = scene.hilo
    prior = bpy.context.active_object
    meta = (scene.frame_start,scene.frame_end,scene.frame_current,scene.camera)
    assert bpy.ops.hilo.generate() == {'FINISHED'}
    assert bpy.context.active_object == prior
    assert (scene.frame_start,scene.frame_end,scene.frame_current,scene.camera)==meta
    take = opt.last_take
    report = json.loads(take['hilo_summary'])
    roles = {obj['hilo_role']: obj for obj in take.objects}
    assert take['hilo_root']==roles['root']
    assert report['min_clearance'] >= opt.margin-1e-4
    if opt.output != 'SNAPSHOT':
        assert all(('wheel_'+k) in roles for k in ('FL','FR','RL','RR'))
        assert (roles['body'].data is None)==(opt.output == 'RIG')
        assert roles['wheel_FL'].parent == roles['hub_FL']
    if opt.route!='ACTIVE' or opt.draw_road:
        assert len(roles['surface'].data.polygons) > 50
    for ob in take.objects:
        if ob.type=='MESH':
            assert not ob.data.validate(), f'Invalid mesh {ob.name}'
    rows = list(csv.DictReader(take['hilo_csv'].as_string().splitlines()))
    check_frames = [0,len(rows)//3,len(rows)//2,len(rows)-1]
    unit = scene.unit_settings.scale_length
    for j in check_frames:
        row = rows[j]
        frame = take['hilo_start']+float(row['t'])*take['hilo_fps']
        scene.frame_set(math.floor(frame),subframe=frame%1.)
        close(np.array(roles['root'].matrix_world.translation)*unit,
              [float(row['xyz_'+a]) for a in 'xyz'])
        close(roles['root'].rotation_euler[:], [float(row[a]) for a in ('roll','pitch','yaw')])
        if opt.output == 'SNAPSHOT':
            continue
        close(roles['body'].rotation_euler[:2], [float(row[a]) for a in ('body_roll','body_pitch')])
        for tire in ('FL','FR','RL','RR'):
            close(roles['wheel_'+tire].rotation_euler.y, float(row['spin_'+tire.lower()]))
            close(roles['hub_'+tire].rotation_euler.z, float(row['steer_'+tire.lower()]))
            close(roles['hub_'+tire].location.z, float(row['wheel_z_'+tire.lower()]))
    if report['closed']:
        for key in ('xyz_x','xyz_y','xyz_z','body_roll','body_pitch','speed'):
            close(float(rows[0][key]),float(rows[-1][key]))
    print('PASS',opt.route,opt.mode,opt.profile,opt.output,len(rows),flush=True)
    return take


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Test only in a fresh --factory-startup -b process.')
    hilo.register()
    scene = bpy.context.scene
    owner = bpy.context.active_object
    original = owner.matrix_world.copy()
    opt = scene.hilo
    opt.line = True
    first = check_take(scene)
    assert bpy.ops.hilo.select_rig()=={'FINISHED'}
    assert bpy.context.active_object==first['hilo_root']
    assert bpy.ops.hilo.set_range()=={'FINISHED'}
    assert scene.frame_end==math.ceil(first['hilo_end']-1.e-5)
    assert bpy.ops.hilo.cue(frame=37.5)=={'FINISHED'}
    close(scene.frame_current_final,37.5)
    with tempfile.TemporaryDirectory() as tmp:
        target = Path(tmp)/'take.csv'
        assert bpy.ops.hilo.export_csv(filepath=str(target))=={'FINISHED'}
        assert target.read_text().strip()==first['hilo_csv'].as_string().strip()
    scene.render.fps = 30
    scene.render.fps_base = 1.001
    opt.route, opt.mode, opt.profile = 'COAST','RIGHT','SUV'
    opt.at_cursor = True
    opt.grip, opt.speed_kmh = .65, 75
    opt.limit_start, opt.limit_end = True, True
    opt.start_kmh, opt.end_kmh = 0, 0
    second = check_take(scene)
    assert first!=second and first.name in scene.collection.children
    assert second['hilo_start']==37
    opt.at_cursor = False
    opt.route, opt.mode, opt.profile = 'CIRCUIT','RACE','SPORT'
    opt.speed_kmh = 160
    check_take(scene)

    # Matrix, unit and bank handling. Input is centimeter-scaled.
    opt.route, opt.mode, opt.output = 'ACTIVE','CENTER','RIG'
    opt.draw_road = False
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = .01
    cu = bpy.data.curves.new('Bézier source','CURVE')
    cu.dimensions = '3D'
    sp = cu.splines.new('BEZIER')
    sp.bezier_points.add(1)
    for pt, x in zip(sp.bezier_points,(0,2500)):
        pt.co = (x,0,0)
        pt.handle_left,pt.handle_right = (x-700,0,0),(x+700,0,0)
    curve = make_active(cu)
    curve.location = (500,150,310)
    curve.rotation_euler.z = math.pi/2
    curve.scale = (2.,1.,1.)
    opt.bank = .05
    road = source_road(bpy.context,opt)
    close(road.xyz[[0,-1]], [[5,1.5,3.1],[5,51.5,3.1]])
    close(road.bank,.05)
    check_take(scene)
    assert curve.animation_data is None and curve.scale[:] == (2.,1.,1.)

    scene.unit_settings.scale_length = 1.
    poly = bpy.data.curves.new('Loop','CURVE')
    ring = poly.splines.new('POLY')
    ring.points.add(63)
    for i,pt in enumerate(ring.points):
        t = i*math.tau/64
        pt.co = (42.*math.cos(t),42.*math.sin(t),0.,1.)
    ring.use_cyclic_u = True
    make_active(poly)
    opt.mode = 'LEFT'
    check_take(scene)

    # Authored strip: paired, banked edges. Width comes from geometry.
    mesh = bpy.data.meshes.new('Road')
    mesh.from_pydata([(x,y,.04*y) for x in range(0,51,10) for y in (5,-5)],
                     [],[(i,i+1,i+3,i+2) for i in range(0,10,2)])
    strip = make_active(mesh)
    strip.location.y = 5.
    r = source_road(bpy.context,opt)
    close(r.bank,math.atan(.04))
    close(r.left,math.hypot(5.,.2))
    opt.output = 'SNAPSHOT'
    before = len(bpy.data.objects),len(bpy.data.collections),len(bpy.data.actions)
    earlier = opt.last_take
    try:
        generate(bpy.context)
    except ValueError as ex:
        assert 'Pick a mesh' in str(ex)
    else:
        raise AssertionError('Missing snapshot unexpectedly accepted')
    assert before==(len(bpy.data.objects),len(bpy.data.collections),len(bpy.data.actions))
    assert opt.last_take==earlier
    opt.car = owner
    base = bpy.data.materials.new('Base')
    paint = bpy.data.materials.new('Per-object paint')
    owner.data.materials.clear()
    owner.data.materials.append(base)
    owner.material_slots[0].link = 'OBJECT'
    owner.material_slots[0].material = paint
    owner.color = (.13,.37,.87,.82)
    owner.data.uv_layers.new(name='Secondary UV')
    copied = check_take(scene)
    shot = next(obj for obj in copied.objects if obj['hilo_role']=='snapshot')
    assert shot.data!=owner.data and shot.parent==copied['hilo_root']
    assert shot.material_slots[0].material==paint and owner.data.materials[0]==base
    assert shot.color[:]==owner.color[:] and 'Secondary UV' in shot.data.uv_layers
    assert owner.material_slots[0].link=='OBJECT' and owner.material_slots[0].material==paint
    assert owner.matrix_world==original and owner.animation_data is None
    assert bpy.context.active_object==strip and strip.data==mesh

    bpy.context.view_layer.objects.active = owner
    try:
        generate(bpy.context)
    except ValueError:
        pass
    else:
        raise AssertionError('Invalid strip unexpectedly accepted')
    assert opt.last_take==copied
    # A take can start and end mid-bend. Read the actual keyed wheel
    # angle, including the fractional last instant, on a sparse open arc.
    arc = bpy.data.curves.new('Open arc','CURVE')
    arc.dimensions = '3D'
    spline = arc.splines.new('POLY')
    spline.points.add(16)
    for pt,a in zip(spline.points,np.linspace(0.,2.,17)):
        pt.co = (40*math.sin(a),40*(1.-math.cos(a)),0.,1.)
    make_active(arc)
    scene.render.fps, scene.render.fps_base = 24,1.
    opt.profile, opt.mode, opt.output = 'GT','CENTER','PROXY'
    opt.limit_start, opt.limit_end = False,False
    opt.tires, opt.draw_road = True,True
    opt.speed_kmh, opt.grip, opt.bank = 60.,1.,0.
    take = check_take(scene)
    hub = next(obj for obj in take.objects if obj['hilo_role']=='hub_FL')
    angles = []
    for f in (take['hilo_start'],take['hilo_end']):
        scene.frame_set(math.floor(f),subframe=f%1.)
        angles.append(math.degrees(hub.rotation_euler.z))
    print('Open arc FL degrees',angles)
    assert all(3.8<angle<4.1 for angle in angles)
    assert bpy.ops.hilo.contact(full=True)=={'FINISHED'}
    contact = json.loads(take['hilo_contact'])
    assert contact['missing']==0 and abs(contact['worst']['mm'])<5
    print('PASS open arc contact',contact)
    hilo.unregister()
    assert not hasattr(bpy.types.Scene,'hilo')
    hilo.register()
    hilo.unregister()
    print('HILO Blender smoke test passed', bpy.app.version_string)


if __name__ == '__main__':
    main()
