"""Non-destructive scene adapter and linear, subframe-accurate transform bake."""
from dataclasses import asdict
import json
import math
from pathlib import Path
import tempfile

import bpy
import numpy as np
from mathutils import Matrix

from . import api
from . import blender_mesh as geo
from . import road as roads
from .dynamics import tire_width
from .model import PROFILES, Settings


def metres(scene):
    """Treat unitless projects as 1 m per Blender unit."""
    u = scene.unit_settings
    return 1. if u.system == 'NONE' else u.scale_length


def source_road(context, opt):
    """Read the original control structure at its evaluated world transform."""
    if opt.route != 'ACTIVE':
        return roads.demo(opt.route)
    ob = context.active_object
    if ob is None or ob.type not in {'MESH','CURVE'}:
        raise ValueError('Select a Bézier or poly centerline, or a one-quad-wide road mesh.')
    if ob.mode != 'OBJECT':
        raise ValueError('Return to Object Mode before baking.')
    scale = metres(context.scene)
    world = np.array(ob.evaluated_get(context.evaluated_depsgraph_get()).matrix_world)
    if not np.all(np.isfinite(world)) or abs(np.linalg.det(world[:3, :3])) < 1e-14:
        raise ValueError('Source transform cannot contain a zero scale.')

    def transform(points):
        return (np.asarray(points) @ world[:3,:3].T + world[:3,3]) * scale
    if ob.type == 'MESH':
        if len(ob.data.vertices) > 250000:
            raise ValueError('Select a simplified strip with at most 125,000 road stations.')
        p = transform([v.co[:] for v in ob.data.vertices]) if ob.data.vertices else []
        return roads.from_strip(p, [tuple(f.vertices) for f in ob.data.polygons])
    if len(ob.data.splines) != 1:
        raise ValueError('Choose a curve with exactly one centerline spline.')
    s = ob.data.splines[0]
    closed = s.use_cyclic_u
    if s.type == 'POLY':
        pts = transform([q.co[:3] for q in s.points])
    elif s.type == 'BEZIER':
        points = s.bezier_points
        if len(points)<2:
            raise ValueError('Add at least two Bézier control points.')
        segments = []
        count = 0
        for i in range(len(points) if closed else len(points)-1):
            start, end = points[i], points[(i+1) % len(points)]
            ctrl = transform([start.co, start.handle_right, end.handle_left, end.co])
            length = np.linalg.norm(np.diff(ctrl, axis=0), axis=1).sum()
            steps = max(8, math.ceil(length / .75))
            count += steps
            if count > 180000:
                raise ValueError('Bézier source too dense or large. Check units and handles.')
            t = np.arange(steps)[:,None] / steps
            q = 1-t
            segments.append((q**3)*ctrl[0]+3*(q*q*t)*ctrl[1]+3*(q*t*t)*ctrl[2]+(t**3)*ctrl[3])
        if not closed:
            segments.append(ctrl[3:])
        pts = np.vstack(segments)
    else:
        raise ValueError('Convert NURBS to a Bézier or poly centerline first.')
    return roads.make_road(pts, opt.width, opt.bank, closed)


def _animate(ob, frames, channels):
    """Create one object action using Blender's version-specific curve container."""
    ad = ob.animation_data_create()
    action = bpy.data.actions.new(ob.name + ' • Drive')
    if bpy.app.version >= (4,4,0):
        slot = action.slots.new(id_type='OBJECT', name=ob.name)
        layer = action.layers.new('HILO')
        strip = layer.strips.new(type='KEYFRAME')
        curves = strip.channelbag(slot, ensure=True).fcurves
        ad.action = action
        ad.action_slot = slot
    else:
        ad.action = action
        curves = action.fcurves
    for path, index, values in channels:
        curve = curves.new(data_path=path, index=index)
        keys = curve.keyframe_points
        keys.add(len(frames))
        keys.foreach_set('co', np.column_stack((frames, values)).astype('f').ravel())
        for key in keys:
            key.interpolation = 'LINEAR'
        curve.update()
        getattr(ob, path)[index] = values[0]


def _snapshot(context, opt, vehicle, root, add, allocated):
    """Freeze a user hierarchy as new evaluated meshes. No link to source rigs."""
    owner = opt.car
    if owner is None or owner.name not in context.scene.objects:
        raise ValueError('Pick a mesh or parent of a mesh hierarchy in this scene.')
    deps = context.evaluated_depsgraph_get()
    heading = {'X':0., '-X':math.pi, 'Y':-math.pi/2, '-Y':math.pi/2}[opt.forward]
    basis = owner.evaluated_get(deps).matrix_world
    inv = Matrix.LocRotScale(basis.translation, basis.to_quaternion(), None).inverted()
    align = Matrix.Rotation(heading,4,'Z') @ inv
    children = []
    for src in [owner, *owner.children_recursive]:
        if src.type != 'MESH' or src.hide_render:
            continue
        ev = src.evaluated_get(deps)
        me = bpy.data.meshes.new_from_object(ev, depsgraph=deps)
        allocated.append(me)
        if not me.vertices:
            bpy.data.meshes.remove(me)
            allocated.pop()
            continue
        tf = align @ ev.matrix_world
        me.transform(tf)
        if tf.determinant()<0:
            me.flip_normals()
        item = add('Snapshot • ' + src.name, 'snapshot', me, root)
        children.append(item)
    if not children:
        raise ValueError('Snapshot requires at least one render-enabled mesh.')
    corners = np.array([corner[:] for obj in children for corner in obj.bound_box])
    lo, hi = corners.min(axis=0), corners.max(axis=0)
    dx,dy,dz = hi-lo
    if min(dx,dy,dz) < 1e-5:
        raise ValueError('Degenerate model. Check mesh dimensions.')
    factor = min(vehicle.length/dx, vehicle.width/dy)
    origin = (lo + hi) / 2
    origin[2] = lo[2]
    for item in children:
        item.location = -factor*origin
        item.scale = (factor,)*3
    root['snapshot_scale'] = float(factor/metres(context.scene))


def generate(context):
    """Return a new take. No selection, frame range, render or source edits."""
    scene = context.scene
    o = scene.hilo
    road = source_road(context, o)
    vehicle = PROFILES[o.profile]
    fps = scene.render.fps / scene.render.fps_base
    config = Settings(mode=o.mode, profile=o.profile, speed_kmh=o.speed_kmh,
                      margin=o.margin, pace=o.pace, grip=o.grip,
                      start_kmh=o.start_kmh if o.limit_start and not road.closed else None,
                      end_kmh=o.end_kmh if o.limit_end and not road.closed else None)
    plan, data, report = api.run(road, config, fps)
    unit = metres(scene)
    first = scene.frame_current if o.at_cursor else scene.frame_start
    frames = first + fps * data['t']
    if abs(frames[-1]) > 1048574 or len(frames) > 200000:
        raise ValueError('Drive is too long to bake. Split the shot or reduce render FPS.')
    if np.min(np.diff(frames.astype('f'))) <= 0.0001:
        # Blender cannot represent subframes closer than its floating-point precision.
        keep = np.r_[True, np.diff(frames.astype('f')) > .0001]
        keep[-2:] = [False, True]
        frames = frames[keep]
        data = {k:v[keep] for k,v in data.items()}
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'telemetry.csv'
        api.write_csv(path, data)
        csv_data = path.read_text(encoding='utf-8')
    materials, allocated = {}, []
    take = bpy.data.collections.new('HILO • %s • %s' % (o.profile, o.mode.title()))
    csv_text = None

    def add(name, role, mesh=None, parent=None):
        obj = bpy.data.objects.new('HILO • ' + name, mesh)
        take.objects.link(obj)
        obj['hilo_role'] = role
        if parent:
            obj.parent = parent
        if mesh is None:
            obj.empty_display_size = .085
        return obj

    try:
        root = add('Ground rig', 'root')
        root.scale = (1/unit,)*3
        _animate(root, frames,
                 [('location', i, data['xyz'][:,i]/unit) for i in range(3)] +
                 [('rotation_euler', i, data[a]) for i,a in enumerate(('roll','pitch','yaw'))])
        if o.output == 'SNAPSHOT':
            _snapshot(context, o, vehicle, root, add, allocated)
        else:
            body, wheel = None, None
            if o.output == 'PROXY':
                body = geo.shell(vehicle, materials)
                allocated.append(body)
                wheel = geo.tire(vehicle.radius, tire_width(vehicle), materials)
                allocated.append(wheel)
            sprung = add('Sprung body','body', body,root)
            _animate(sprung,frames,[('rotation_euler',0,data['body_roll']),
                                    ('rotation_euler',1,data['body_pitch']),
                                    ('location',2,data['body_heave'])])
            for i, key in enumerate(('FL','FR','RL','RR')):
                pivot = add('Hub ' + key, 'hub_'+key, None, root)
                pivot.location.x = vehicle.wheelbase*(.5 if i<2 else -.5)
                pivot.location.y = vehicle.track*(.5 if i%2==0 else -.5)
                _animate(pivot,frames,[('rotation_euler',2,data['steer'][:,i]),
                                      ('location',2,data['wheel_z'][:,i])])
                rim = add('Wheel ' + key, 'wheel_'+key, wheel,pivot)
                _animate(rim,frames,[('rotation_euler',1,data['spin'][:,i])])

        if o.route != 'ACTIVE' or o.draw_road:
            mesh = geo.ribbon(road, o.mode not in {'LEFT','RIGHT'}, materials)
            allocated.append(mesh)
            track = add('Surface', 'surface', mesh)
            track.scale = (1/unit,)*3
        if o.line:
            line = bpy.data.meshes.new('HILO • Line')
            allocated.append(line)
            n = len(plan.xyz)
            _, _, up = roads.frame(road)
            line.from_pydata(plan.xyz+.028*up,[(i,(i+1)%n) for i in range(n if road.closed else n-1)],[])
            guide = add('Guide • viewport only','guide',line)
            guide.scale = (1/unit,)*3
            guide.hide_render = True
            guide.color = (1.,.24,.05,1.)
        csv_text = bpy.data.texts.new(take.name + '.csv')
        csv_text.write(csv_data)
        take['hilo_csv'] = csv_text
        take['hilo_root'] = root
        take['hilo_start'] = int(first)
        take['hilo_end'] = float(frames[-1])
        take['hilo_fps'] = float(fps)
        take['hilo_source'] = context.active_object.name if o.route == 'ACTIVE' else o.route
        take['hilo_settings'] = json.dumps(asdict(config))
        take['hilo_summary'] = json.dumps(report, default=lambda x:x.tolist())
        take['hilo_label'] = plan.label
        scene.collection.children.link(take)
        o.last_take = take
    except Exception:
        actions = [ob.animation_data.action for ob in take.objects
                   if ob.animation_data and ob.animation_data.action]
        for ob in list(take.objects):
            bpy.data.objects.remove(ob, do_unlink=True)
        bpy.data.collections.remove(take)
        for group, items in ((bpy.data.actions, actions), (bpy.data.meshes, allocated),
                             (bpy.data.materials, materials.values())):
            for item in items:
                if item.users == 0:
                    group.remove(item)
        if csv_text:
            bpy.data.texts.remove(csv_text)
        raise
    context.view_layer.update()
    return take
