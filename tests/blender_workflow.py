"""Blender sidebar workflow on a pinned, rotated and banked route.

blender --factory-startup -b --python-exit-code 1 --python tests/blender_workflow.py [-- /absolute/addon.zip]
The test creates and reopens only a temporary .blend in a fresh background process.
"""
import csv
import json
import math
from pathlib import Path
import sys
import tempfile

import bpy
import numpy as np
from mathutils import Vector

root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'examples'))
source = Path(sys.argv[sys.argv.index('--')+1]).resolve(strict=True) if '--' in sys.argv else root
sys.path.insert(0,str(source))
import hilo_vehicle_dynamics as hilo
from auto_rig import make_car

LENGTH = 137.
BANK = .08
UNIT = .01


def close(x,y,atol=2.e-5):
    np.testing.assert_allclose(x,y,atol=atol,rtol=0.)


def select(item,role):
    for obj in bpy.context.selected_objects:
        obj.select_set(False)
    item.select_set(True)
    bpy.context.view_layer.objects.active = item
    assert bpy.ops.hilo.pin(role=role)=={'FINISHED'}


def setup(scene):
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = UNIT
    scene.render.fps,scene.render.fps_base = 24,1.001
    car,_ = make_car(scene)
    car.scale = (1./UNIT,)*3
    data = bpy.data.curves.new('Centerline','CURVE')
    data.dimensions = '3D'
    points = data.splines.new('POLY').points
    points.add(2)
    for p,x in zip(points,(0.,39.,LENGTH)):
        p.co = (x,0,0,1)
    road = bpy.data.objects.new('Road',data)
    scene.collection.objects.link(road)
    road.location = (1300,-400,840)
    road.scale = (1./UNIT,)*3
    road.rotation_euler.z = .42
    bpy.context.view_layer.update()
    select(road,'ROAD')
    select(car,'CAR')
    o = scene.hilo
    o.width,o.bank = 11., BANK
    assert o.output=='AUTO' and o.route=='ACTIVE' and o.route_object==road and o.car==car
    assert bpy.ops.hilo.inspect_car()=={'FINISHED'}
    for style,profile,mode,speed in [('TOUR','SUV','RIGHT',70.),
                                     ('CHASE','SPORT','RIGHT',105.),('RACE','GT','RACE',180.)]:
        assert bpy.ops.hilo.preset(style=style)=={'FINISHED'}
        assert (o.profile,o.mode,o.speed_kmh,o.tires)==(profile,mode,speed,True)
        assert o.route_object==road and o.car==car
    return o


def original(o):
    """Stable identifiers and geometry, independent of Python handles across a reload."""
    def record(ob):
        xyz = np.array([v.co[:] for v in ob.data.vertices]) if ob.type=='MESH' else None
        return (ob.name,ob.parent.name if ob.parent else None,
                ob.data.name if ob.data else None,
                np.array(ob.matrix_basis).round(5).tolist(),
                xyz.tobytes() if xyz is not None else None,
                ob.hide_render,ob.hide_viewport,ob.animation_data is None)
    curve = tuple(p.co[:] for p in o.route_object.data.splines[0].points)
    objects = [o.route_object,o.car,*o.car.children_recursive]
    return curve,sorted(record(ob) for ob in objects)


def motion(take):
    """Capture stored key values, metadata and embedded telemetry for a complete take."""
    actions = {}
    for ob in take.objects:
        ad = ob.animation_data
        if not ad or not ad.action:
            continue
        action = ad.action
        if bpy.app.version >= (4,4,0):
            curves = action.layers[0].strips[0].channelbag(ad.action_slot).fcurves
        else:
            curves = action.fcurves
        for c in curves:
            values = np.empty(2*len(c.keyframe_points),dtype='f')
            c.keyframe_points.foreach_get('co',values)
            actions[(ob.name,c.data_path,c.array_index)] = values.tobytes()
    return actions,take['hilo_summary'],take['hilo_csv'].as_string()


def check_range(scene,take):
    assert scene.frame_start==max(0,math.floor(take['hilo_start']))
    assert scene.frame_end==math.ceil(take['hilo_end']-1.e-5)


def verify_hit(scene,take,target,expected):
    report = json.loads(take['hilo_summary'])
    mark = report['mark']
    assert take['hilo_source']=='Road'
    assert report['settings']['tires'] and report['settings']['profile']=='GT'
    assert report['cues'][0]['cue']=='camera mark'
    close(take['hilo_start']+mark['time']*report['fps'],target)
    close(mark['xyz'],expected)
    rows = list(csv.DictReader(take['hilo_csv'].as_string().splitlines()))
    hits = [row for row in rows if abs(float(row['t'])-mark['time'])<1.e-6]
    assert len(hits)==1
    close([float(hits[0]['xyz_'+key]) for key in 'xyz'],expected)
    scene.frame_set(target)
    root = take['hilo_root']
    close(np.array(root.matrix_world.translation)*UNIT,expected)
    channels = motion(take)[0]
    assert report['settings']['align_mark']
    # Preserve the physical end keys, with every interior render frame on-grid.
    frame_grid = take['hilo_start'] + take['hilo_fps'] * np.array([float(r['t']) for r in rows])
    close(frame_grid[[0,-1]],[take['hilo_start'],take['hilo_end']])
    steps = report['substeps']
    assert steps==4 and report['key_hz']==steps*report['fps']
    grid = frame_grid*steps
    close(frame_grid[1:-1],np.arange(math.floor(grid[0])+1,math.ceil(grid[-1]))/steps)
    whole = frame_grid[1:-1][np.abs(frame_grid[1:-1]-np.round(frame_grid[1:-1]))<1.e-6]
    close(whole,np.arange(math.floor(frame_grid[0])+1,math.ceil(frame_grid[-1])))
    for channel in channels.values():
        stored = np.frombuffer(channel,dtype='f').reshape(-1,2)
        close(stored[:,0],frame_grid)
    for axis in range(3):
        keys = np.frombuffer(channels[(root.name,'location',axis)],dtype='f').reshape(-1,2)
        assert np.count_nonzero(keys[:,0]==target)==1


def shoot(scene,at,offset,target):
    o = scene.hilo
    # Construct a world-space cursor independently of the solver's projection.
    local = Vector((at*LENGTH,offset*math.cos(BANK),offset*math.sin(BANK)))
    cursor = o.route_object.matrix_world @ local
    scene.cursor.location = cursor
    expected = np.array(cursor)*UNIT
    assert bpy.ops.hilo.mark()=={'FINISHED'}
    close(o.mark_at/100.,at)
    close(o.mark_offset,offset)
    assert o.mode=='RACE' and o.use_mark
    o.lock_frame,o.mark_frame,o.mark_tolerance = True,target,0.
    # Run the viewport-specific branch even in a headless integration process.
    area = next(a for a in bpy.context.screen.areas if a.type=='VIEW_3D')
    region = next(r for r in area.regions if r.type=='WINDOW')
    view = area.spaces.active.region_3d
    view.view_perspective = 'PERSP'
    with bpy.context.temp_override(area=area,region=region):
        assert bpy.ops.hilo.preview()=={'FINISHED'}
    take = o.last_take
    close(scene.frame_current_final,target)
    close(np.array(view.view_location)*UNIT,expected)
    close(view.view_distance*UNIT,11.)
    check_range(scene,take)
    verify_hit(scene,take,target,expected)
    print(f'PASS frame {target} • {at:.3%} • {offset:+.2f} m • {take.name}',flush=True)
    return take,expected


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Test only in a fresh --factory-startup -b process.')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    hilo.register()
    scene = bpy.context.scene
    o = setup(scene)
    before = original(o)
    first,point_a = shoot(scene,.37432,-1.23,143)
    baseline = motion(first)
    assert bpy.ops.hilo.select_rig()=={'FINISHED'}
    assert bpy.context.active_object==first['hilo_root']
    o.speed_kmh,o.grip = 63.,.73
    second,point_b = shoot(scene,.61527,.65,223)
    assert second!=first and first.name in scene.collection.children
    changed = motion(second)
    assert json.loads(changed[1])['duration']>json.loads(baseline[1])['duration']
    assert original(o)==before and motion(first)==baseline
    o.last_take = first
    assert bpy.ops.hilo.set_range()=={'FINISHED'}
    check_range(scene,first)
    verify_hit(scene,first,143,point_a)
    first_name,second_name = first.name,second.name
    print('PASS repeated bake and independent take range, previous animation and input preserved')
    with tempfile.TemporaryDirectory() as tmp:
        path = str(Path(tmp)/'workflow.blend')
        assert bpy.ops.wm.save_as_mainfile(filepath=path,compress=True)=={'FINISHED'}
        assert bpy.ops.wm.open_mainfile(filepath=path,load_ui=False,use_scripts=False)=={'FINISHED'}
        scene = bpy.context.scene
        assert original(scene.hilo)==before
        assert scene.hilo.last_take.name==first_name
        for name,reference,frame,point in [(first_name,baseline,143,point_a),
                                          (second_name,changed,223,point_b)]:
            take = scene.collection.children[name]
            assert motion(take)==reference
            verify_hit(scene,take,frame,point)
            scene.hilo.last_take = take
            assert bpy.ops.hilo.set_range()=={'FINISHED'}
            check_range(scene,take)
        path = Path(tmp)/'last.csv'
        assert bpy.ops.hilo.export_csv(filepath=str(path))=={'FINISHED'}
        assert path.read_text().strip()==changed[2].strip()
    print('PASS save, reload, two exact marks, source geometry, selection pointers, CSV')
    for stretch in (200,50):
        scene.render.frame_map_old = 100
        scene.render.frame_map_new = stretch
        scene.hilo.mark_frame = 119
        assert bpy.ops.hilo.preview()=={'FINISHED'}
        take = scene.hilo.last_take
        assert scene.frame_current==119
        close(scene.frame_current_final,119*100/stretch)
        close(np.array(take['hilo_root'].matrix_world.translation)*UNIT,point_b)
        close(take['hilo_time_map'],100/stretch)
    print('PASS frame lock after scene time stretching at 0.5x and 2x')
    hilo.unregister()


if __name__=='__main__':
    main()
