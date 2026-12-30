"""Integration test: measured wheels, source preservation, camera mark and bad imports.

blender --factory-startup -b --python-exit-code 1 --python tests/blender_rig.py [-- /absolute/addon.zip]
"""
import json
import math
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils import Matrix

root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'examples'))
source = Path(sys.argv[sys.argv.index('--')+1]).resolve(strict=True) if '--' in sys.argv else root
sys.path.insert(0,str(source))
import hilo_vehicle_dynamics as hilo
from hilo_vehicle_dynamics.blender_rig import inspect_car, CORNERS
from hilo_vehicle_dynamics.blender_bake import generate
from auto_rig import make_car


def close(x,y,atol=.0002):
    np.testing.assert_allclose(x,y,atol=atol,rtol=1.e-6)


def unchanged(owner):
    """Snapshot mesh coordinates, hierarchy, transforms, visibility and data IDs."""
    return [(obj.as_pointer(),obj.parent.as_pointer() if obj.parent else None,
             obj.data.as_pointer() if obj.data else None,
             np.array(obj.matrix_world).tobytes(),obj.hide_render,obj.hide_viewport,
             obj.animation_data.action if obj.animation_data else None,
             np.array([v.co[:] for v in obj.data.vertices]).tobytes() if obj.type=='MESH' else None)
            for obj in [owner,*owner.children_recursive]]


def assert_rejected(o, message):
    bpy.context.view_layer.update()
    before = len(bpy.data.objects),len(bpy.data.collections),len(bpy.data.actions),o.last_take
    try:
        generate(bpy.context)
    except ValueError as ex:
        assert message.lower() in str(ex).lower(), str(ex)
    else:
        raise AssertionError('Expected rejection: '+message)
    assert before==(len(bpy.data.objects),len(bpy.data.collections),len(bpy.data.actions),o.last_take)


def select(obj,role):
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    assert bpy.ops.hilo.pin(role=role)=={'FINISHED'}


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Test only in a fresh --factory-startup -b process.')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    hilo.register()
    scene = bpy.context.scene
    o = scene.hilo
    owner, wheels = make_car(scene)
    # A mirrored child is common for the right side of an imported car.
    wheels['FR'].scale.y = -1.
    special = bpy.data.materials.new('Right wheel finish')
    wheels['FR'].material_slots[0].link = 'OBJECT'
    wheels['FR'].material_slots[0].material = special
    wheels['FR'].color = (.32,.48,.21,1.)
    # Only the parent assembly carries the caliper name in this import.
    caliper = bpy.data.objects['Caliper FL']
    assembly = bpy.data.objects.new('Brake Caliper FL',None)
    scene.collection.objects.link(assembly)
    assembly.parent = caliper.parent
    caliper.parent,caliper.name = assembly,'Mesh.1009'
    bpy.context.view_layer.update()
    # A pinned road must still work when the active object changes to the car.
    curve = bpy.data.curves.new('Route','CURVE')
    curve.dimensions = '3D'
    sp = curve.splines.new('POLY')
    sp.points.add(4)
    for pt,x in zip(sp.points,(0,20,40,60,80)):
        pt.co = (x,.001*x*x,0.,1.)
    road = bpy.data.objects.new('Test route',curve)
    scene.collection.objects.link(road)
    select(road,'ROAD')
    select(owner,'CAR')
    source_before = unchanged(owner)
    assert bpy.ops.hilo.inspect_car()=={'FINISHED'}
    assert all(w.name in o.rig_report for w in wheels.values())
    rig = inspect_car(bpy.context,o)
    close(rig.vehicle.wheelbase,2.73)
    close(np.array(rig.vehicle.axles)[:,:2],[[1.64,.333],[1.61,.346]])
    assert rig.vehicle.length >= 4.82 and rig.vehicle.length < 4.85
    assert rig.fit_error_mm<.05
    assert all(len(group)==2 for group in rig.wheels.values())
    o.speed_kmh, o.pace = 72., .63
    o.tires = True
    o.use_mark, o.mark_at, o.mark_offset, o.mark_tolerance = True,47.3,.52,.06
    o.lock_frame,o.mark_frame = True,142
    assert bpy.ops.hilo.generate()=={'FINISHED'}
    take = o.last_take
    assert take['hilo_source']==road.name
    assert set(json.loads(take['hilo_wheels']))==set(CORNERS)
    s = json.loads(take['hilo_summary'])
    assert s['settings']['tires'] and s['mark']['error']<.061
    close(take['hilo_start']+s['mark']['time']*take['hilo_fps'],142)
    roles = {ob['hilo_role']:ob for ob in take.objects}
    assert roles['brake_FL']['hilo_part']==caliper.name
    scene.frame_set(142)
    close(roles['root'].matrix_world.translation[:],s['mark']['xyz'])
    for i,k in enumerate(CORNERS):
        hub = roles['hub_'+k]
        close(hub.location.y, (.5 if i%2==0 else -.5)*rig.vehicle.axles[i//2][0])
        close(hub.location.z, rig.vehicle.axles[i//2][1])
        part = roles['spinning_'+k]
        assert part.data!=wheels[k].data and part.parent == roles['wheel_'+k]
        assert roles['brake_'+k].parent == hub and part.parent.parent == hub
        assert part.parent.rotation_euler.y>15.
    # A rim vertex rotates about axle Y, the brake housing must stay with
    # the steering hub. Check the reflected triangle winding independently.
    fr = roles['spinning_FR']
    assert fr.material_slots[0].material==special and not special.is_evaluated
    assert fr.color[:]==wheels['FR'].color[:]
    assert wheels['FL'].material_slots[0].material!=special
    input_mesh = wheels['FR'].data
    close(fr.data.vertices[0].co[:],np.array(input_mesh.vertices[0].co)*[1.,-1.,1.])
    close(fr.data.polygons[0].normal[:],np.array(input_mesh.polygons[0].normal)*[1.,-1.,1.])
    hub = roles['hub_FR']
    rel = hub.matrix_world.inverted() @ fr.matrix_world
    close(rel @ fr.data.vertices[0].co, Matrix.Rotation(roles['wheel_FR'].rotation_euler.y,4,'Y') @ fr.data.vertices[0].co)
    close(hub.matrix_world.inverted() @ roles['brake_FR'].matrix_world, np.eye(4))
    assert abs(roles['wheel_FL'].rotation_euler.y-roles['wheel_RL'].rotation_euler.y)>1.
    assert roles['body_part'].parent==roles['body']
    assert unchanged(owner)==source_before
    assert bpy.context.active_object==owner
    assert bpy.ops.hilo.set_range()=={'FINISHED'}
    print('PASS auto rig, distinct tires, source preservation, motion settings, pinned road, subframe offset')

    o.route,o.mode,o.use_mark,o.tires = 'COAST','RIGHT',False,False
    scene.unit_settings.system='METRIC'
    scene.unit_settings.scale_length=.01
    owner.scale=(100.,)*3
    wheels['FR'].scale.y=1.
    # Throw away all wheel name clues. Arbitrary pivots, object rotations, nonzero
    # origin and nontrivial unit scale must not change the measured wheelbase.
    for i,obj in enumerate(wheels.values()):
        obj.parent.name = 'Parent %d'%i
        obj.name = 'Mesh %d'%i
        obj.data = obj.data.copy()
        delta = np.array([.15*i, 1.2, -.68])
        obj.data.transform(Matrix.Translation(delta))
        obj.location = -delta
    for axis,angle in (('X',0.),('Y',math.pi/2),('-X',math.pi),('-Y',-math.pi/2)):
        o.forward = axis
        for child in owner.children:
            child.matrix_basis=Matrix.Rotation(angle,4,'Z')
            if child.type=='EMPTY':
                key = next(k for k,v in wheels.items() if v.parent==child)
                i = CORNERS.index(key)
                track,rad,_ = rig.vehicle.axles[i//2]
                child.matrix_basis = child.matrix_basis @ Matrix.Translation(
                    ((.5 if i<2 else -.5)*2.73,(.5 if i%2==0 else -.5)*track,rad))
        bpy.context.view_layer.update()
        r = inspect_car(bpy.context,o)
        close(r.vehicle.wheelbase,2.73)
        close(r.vehicle.axles,rig.vehicle.axles)
        assert all(wheels[k] in r.wheels[k] for k in CORNERS)
    # Test the copy after rotating -Y. Individual hubs remain in local SI dimensions.
    o.wheel_fl = wheels['FL'].parent
    o.wheel_fr = wheels['FR']
    before = unchanged(owner)
    take = generate(bpy.context)
    assert unchanged(owner)==before
    roles = {ob['hilo_role']:ob for ob in take.objects}
    close(roles['root'].scale[:],[100.]*3)
    vtx = np.array([v.co[:] for v in roles['spinning_RR'].data.vertices])
    close((vtx.min(axis=0)+vtx.max(axis=0))*.5,[0.,0.,0.])
    print('PASS geometry-only wheels, four forward axes, arbitrary origins, centimeter scale, overrides')

    o.wheel_fr = wheels['FL']
    assert_rejected(o,'overlap')
    o.wheel_fl = wheels['FR']
    o.wheel_fr = None
    assert_rejected(o,'geometrically')
    o.wheel_fl = road
    assert_rejected(o,'below the chosen')
    o.wheel_fl = None
    wheels['FR'].hide_render = True
    assert_rejected(o,'missing FR')
    wheels['FR'].hide_render = False
    wheels['RR'].location.z += .14
    assert_rejected(o,'Hub fit')
    wheels['RR'].location.z -= .14
    spare = wheels['FL'].copy()
    scene.collection.objects.link(spare)
    spare.location.x += .44
    assert_rejected(o, 'Multiple candidates')
    o.wheel_fl = wheels['FL']
    assert wheels['FL'] in inspect_car(bpy.context,o).wheels['FL']
    o.car = road
    assert_rejected(o,'Need a body')
    print('PASS overlapping, swapped, external, hidden, tilted, ambiguous and missing wheels')
    hilo.unregister()


if __name__ == '__main__':
    main()
