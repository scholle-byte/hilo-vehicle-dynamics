"""Find a named car from its mesh, with four orientations and safe failures."""
from pathlib import Path
import json
import math
import sys
import bpy
from mathutils import Matrix

root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'tests'))
from blender_rig import hilo, make_car, unchanged, close, CORNERS, inspect_car, select


def activate(obj):
    for ob in bpy.context.selected_objects:
        ob.select_set(False)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.context.view_layer.update()


def reject(obj, message):
    activate(obj)
    o = bpy.context.scene.hilo
    def snapshot():
        return (o.car,o.route_object,o.route,o.forward,o.output,o.last_take,o.rig_report,
                *(getattr(o,'wheel_'+key.lower()) for key in CORNERS),
                len(bpy.data.objects),len(bpy.data.meshes),len(bpy.data.actions))
    before = snapshot()
    try:
        bpy.ops.hilo.find_car()
    except RuntimeError as err:
        assert message.lower() in str(err).lower(), str(err)
    else:
        raise AssertionError('Expected refusal: '+message)
    assert snapshot()==before
    assert bpy.context.active_object==obj


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Test only in a fresh --factory-startup -b process.')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    hilo.register()
    s = bpy.context.scene
    o = s.hilo
    s.unit_settings.system = 'METRIC'
    s.unit_settings.scale_length = .01
    owner,wheels = make_car(s)
    owner.scale = (100.,)*3
    # Real-world imports often have off-center mesh origins.
    for i,ob in enumerate(wheels.values()):
        delta = (2.+i,3.,.5)
        ob.data = ob.data.copy()
        ob.data.transform(Matrix.Translation(delta))
        ob.location = tuple(-x for x in delta)
    road = bpy.data.objects.new('Road',bpy.data.curves.new('Route','CURVE'))
    s.collection.objects.link(road)
    points = road.data.splines.new('POLY').points
    points.add(1)
    points[0].co,points[1].co = (0,0,0,1),(8500,0,0,1)
    select(road,'ROAD')
    group = bpy.data.objects.new('Scene group',None)
    s.collection.objects.link(group)
    owner.parent = group
    body = bpy.data.objects['Paint & glass']
    parts = [body,wheels['FL'],bpy.data.objects['Caliper RR'],owner]
    original = {ob:ob.matrix_basis.copy() for ob in owner.children}
    for axis,angle in (('X',0.),('Y',math.pi/2),('-X',math.pi),('-Y',-math.pi/2)):
        for ob,mat in original.items():
            ob.matrix_basis = Matrix.Rotation(angle,4,'Z') @ mat
        for part in parts:
            o.car, o.forward, o.output = None,'X','PROXY'
            activate(part)
            before = unchanged(owner)
            assert bpy.ops.hilo.find_car()=={'FINISHED'}
            assert (o.car,o.forward,o.output)==(owner,axis,'AUTO')
            assert o.route_object==road and o.route=='ACTIVE' and o.last_take is None
            assert bpy.context.active_object==part and bpy.context.selected_objects==[part]
            assert unchanged(owner)==before
            rig = inspect_car(bpy.context,o)
            close(rig.vehicle.wheelbase,2.73)
            assert all(rig.wheels[k][0]==wheels[k] and wheels[k].name in o.rig_report for k in CORNERS)
    print('PASS 16 selections, four directions, off-center pivots, cm scale, source and pinned road')
    # No help from the calipers. Check common import labels and a hierarchy
    # where only the parent has the axle and only the mesh has the side.
    calipers = {k:bpy.data.objects['Caliper '+k] for k in CORNERS}
    for ob in calipers.values():
        ob.name = 'Brake'
    for labels,parents in (
            (('Front LH','Front RH','Rear LH','Rear RH'),('Wheel',)*4),
            (('Vorderrad Links','Vorderrad Rechts','Hinterrad Links','Hinterrad Rechts'),('Wheel',)*4),
            (('Wheel Left','Wheel Right')*2,('Front','Front','Rear','Rear')),
            (('VL','VR','LH','RH'),('Wheel',)*4)):
        for k,label,parent in zip(CORNERS,labels,parents):
            wheels[k].name, wheels[k].parent.name = label, parent
        activate(body)
        before = unchanged(owner)
        assert bpy.ops.hilo.find_car()=={'FINISHED'}
        assert (o.car,o.forward,o.route_object)==(owner,'-Y',road)
        assert unchanged(owner)==before
        rig = inspect_car(bpy.context,o)
        assert all(rig.wheels[k][0]==wheels[k] for k in CORNERS)
    wheels['FL'].name = 'Front LH RH'
    reject(body,'named wheel')
    wheels['FL'].name = 'Wheel Left'
    wheels['FL'].parent.name = 'Front Right'
    reject(body,'named wheel')
    for k,ob in calipers.items():
        ob.name = 'Caliper '+k
    print('PASS four import conventions and two ambiguous side refusals')
    # Only wheel parents carry corner labels.
    for i,k in enumerate(CORNERS):
        wheels[k].name = 'Mesh '+str(i)
        wheels[k].parent.name = 'Rad '+('VL','VR','HL','HR')[i]
    activate(body)
    assert bpy.ops.hilo.find_car()=={'FINISHED'}
    assert o.forward=='-Y'
    o.mode, o.speed_kmh, o.draw_road, o.tires = 'CENTER',75.,True,True
    assert bpy.ops.hilo.generate()=={'FINISHED'}
    assert o.last_take['hilo_source']==road.name
    assert bpy.ops.hilo.contact(full=True)=={'FINISHED'}
    contact = json.loads(o.last_take['hilo_contact'])
    assert contact['missing']==0 and abs(contact['worst']['mm'])<5
    print('PASS German labels and contact',contact)
    reject(o.last_take['hilo_root'],'baked')
    reject(road,'road')
    o.wheel_fl = wheels['FL']
    reject(body,'Manual wheels')
    o.wheel_fl = None
    wheels['FR'].hide_render = True
    reject(body,'Missing')
    wheels['FR'].hide_render = False
    wheels['FR'].name = 'Tire FL'
    reject(body,'lies at FR')
    wheels['FR'].name = 'Front Left Right'
    reject(body,'disagree')
    wheels['FR'].name = 'Generic'
    extra = body.copy()
    extra.parent = group
    s.collection.objects.link(extra)
    reject(extra,'nested')
    cluster = bpy.data.objects.new('Wheels',None)
    s.collection.objects.link(cluster)
    cluster.parent = owner
    for ob in wheels.values():
        ob.parent.parent = cluster
    tiny = body.copy()
    s.collection.objects.link(tiny)
    tiny.parent = cluster
    tiny.scale = (.05,)*3
    tiny.location.z = .4
    reject(wheels['FL'],'Incomplete body')
    for k in CORNERS:
        wheels[k].parent.parent = owner
        wheels[k].parent.name = 'Generic parent'
        bpy.data.objects['Caliper '+k].name = 'Brake'
    reject(body,'named wheel')
    # Geometry-only setups still have the explicit parent + Forward workflow.
    select(owner,'CAR')
    assert bpy.ops.hilo.inspect_car()=={'FINISHED'}
    print('PASS rejection preserves prior setup and manual fallback')
    hilo.unregister()


if __name__=='__main__':
    main()
