"""Measure a baked wheel's visible tread against a static render surface.

Queries are along the rig's local up. The evaluated road is frozen at the
current frame, wheel vertices are sampled from the baked, rigid mesh.
"""
import json
import csv
import io
import math
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from .blender_bake import metres
from .blender_rig import CORNERS


def _surface(context, take, mesh):
    default = next((o for o in take.objects if o.get('hilo_role')=='surface'),None)
    if mesh is None:
        mesh = default
    if mesh is None:
        raise ValueError('Pick a static asphalt mesh or bake with Add road preview enabled.')
    if mesh.type!='MESH' or context.scene.objects.get(mesh.name)!=mesh:
        raise ValueError('Choose an asphalt mesh in this scene.')
    # Freeze the surface in metres so ray limits are independent of object
    # scale, scene units and nonuniform or negative scale transforms.
    obj = mesh.evaluated_get(context.evaluated_depsgraph_get())
    me = obj.data
    me.calc_loop_triangles()
    faces = me.loop_triangles
    if not faces:
        raise ValueError('No triangles on the selected surface.')
    if len(faces)>2000000:
        raise ValueError('Use a smaller strip with at most two million triangles.')
    tri = np.empty(len(faces)*3,dtype=np.int32)
    faces.foreach_get('vertices',tri)
    tri = tri.reshape(-1,3)
    if mesh==default:
        # Only the actual tread surface. Exclude painted stripes and barriers.
        slots = [i for i,m in enumerate(me.materials) if m and m.name.startswith(('HILO • Asphalt','HILO • Curb '))]
        if not slots:
            raise ValueError('Preview asphalt material missing. Choose a separate road mesh.')
        ids = np.empty(len(faces),dtype=np.int32)
        faces.foreach_get('material_index',ids)
        tri = tri[np.isin(ids,slots)]
    if not len(tri):
        raise ValueError('No asphalt triangles found.')
    vertices = _points(me)
    world = vertices @ np.asarray(obj.matrix_world)[:3].T * metres(context.scene)
    return mesh.name,BVHTree.FromPolygons(world,tri,all_triangles=True)


def _points(me):
    coords = np.empty(len(me.vertices)*3,dtype='f')
    me.vertices.foreach_get('co',coords)
    return np.column_stack((coords.reshape(-1,3), np.ones(len(me.vertices))))


def _tires(take):
    for corner in CORNERS:
        choices = []
        for obj in take.objects:
            if obj.type!='MESH' or obj.get('hilo_role') not in ('wheel_'+corner, 'spinning_'+corner):
                continue
            pts = _points(obj.data)
            if not len(pts):
                continue
            radii = np.hypot(pts[:,0],pts[:,2])
            choices.append((float(radii.max()), obj, pts[radii>.8*radii.max()]))
        if not choices:
            raise ValueError('Check contact requires an animated proxy or an auto rig with tire meshes.')
        yield corner, max(choices,key=lambda item:item[0])


def _frames(take, full, quarters=False):
    first, last = take['hilo_start'], take['hilo_end']
    if quarters:
        # Keep the shutter grid on the timeline even for a fractional start.
        # Also inspect exact events such as a short lift or a locked mark.
        lo, hi = math.ceil(first*4), math.ceil(last*4)
        if hi-lo>8000:
            raise ValueError('Quarter frames supports 2,000 frames. Use Quick or split the take.')
        report = json.loads(take['hilo_summary'])
        grid = {i/4 for i in range(lo,hi)} | {first,last}
        for cue in report['cues']:
            f = first+cue['time']*report['fps']
            if first < f < last and abs(f*4-round(f*4))>1.e-5:
                grid.add(f)
        return np.asarray(sorted(grid))
    frames = np.asarray(sorted({first,*range(math.ceil(first),math.ceil(last)),last}))
    if full and len(frames)>2000:
        raise ValueError('Full check supports 2,000 frames. Use Quick or split the take.')
    if not full and len(frames)>48:
        report = json.loads(take['hilo_summary'])
        picked = frames[np.linspace(0,len(frames)-1,48).round().astype(int)]
        events = [first+c['time']*report['fps'] for c in report['cues']]
        # A cue often lands within a tiny fraction of an integer frame.
        frames = sorted({round(float(f),5) for f in [*picked,*events]})
    return frames


def _measure(tree, up, points):
    # A thin lower band also captures contacts near the tire shoulder.
    height = points @ up
    ids = np.flatnonzero(height < height.min()+.085)
    if len(ids)>256:
        # Preserve the lowest point and spread the rest across the tread.
        ids = ids[np.argsort(height[ids])[np.linspace(0,len(ids)-1,256).astype(int)]]
    direction = Vector(-up)
    clearance = math.inf
    for p in points[ids]+.50*up:
        _,normal,_,distance = tree.ray_cast(Vector(p),direction,1.)
        if distance is not None and abs(normal.dot(direction))>.50:
            clearance = min(clearance,distance-.50)
    return clearance


def _planned_lift(take,frames):
    """Match mesh probes against the bake's original lift telemetry in mm."""
    if not take.get('hilo_csv') or not json.loads(take['hilo_summary']).get('suspension'):
        return None
    cols = ('t',)+tuple('wheel_lift_'+k.lower() for k in CORNERS)
    try:
        table = csv.reader(io.StringIO(take['hilo_csv'].as_string()))
        names = next(table)
        idx = [names.index(k) for k in cols]
        a = np.array([[float(r[j]) for j in idx] for r in table if r])
        if len(a)<2 or not np.isfinite(a).all() or np.any(np.diff(a[:,0])<=0.):
            return None
    except (ValueError, StopIteration, IndexError, csv.Error):
        return None
    grid = take['hilo_start']+take['hilo_fps']*a[:,0]
    return {key:np.interp(frames,grid,v)*1000. for key,v in zip(CORNERS,a.T[1:])}


def inspect_contact(context, take, mesh=None, full=False, quarters=False):
    """Report signed gap in millimetres. Positive means floating above the road."""
    sc = context.scene
    rig = take.get('hilo_root')
    if not rig or context.view_layer.objects.get(rig.name)!=rig or not rig.visible_get():
        raise ValueError('Show the take and its rig in this view layer.')
    unit = metres(sc)
    wheels = list(_tires(take))
    name, tree = _surface(context,take,mesh)
    frames = _frames(take,full,quarters)
    prior = sc.frame_current, sc.frame_subframe, sc.camera
    target = _planned_lift(take,frames)
    results, missing = [],[]
    try:
        for j,f in enumerate(frames):
            f = float(f)
            sc.frame_set(math.floor(f),subframe=f%1.)
            up = np.asarray(rig.matrix_world)[:3,2]
            up = up / np.linalg.norm(up)
            for corner, (_, obj, pts) in wheels:
                p = (pts @ np.asarray(obj.matrix_world)[:3].T)*unit
                gap = _measure(tree,up,p)
                if math.isfinite(gap):
                    point = dict(frame=f,wheel=corner,mm=gap*1000.)
                    if target is not None:
                        point.update(lift_mm=float(target[corner][j]),
                                     residual_mm=float(gap*1000.-target[corner][j]))
                    results.append(point)
                else:
                    missing.append(dict(frame=f,wheel=corner))
    finally:
        sc.frame_set(prior[0],subframe=prior[1])
        if sc.camera!=prior[2]:
            sc.camera=prior[2]
    if not results:
        raise ValueError('No asphalt within 0.5 m of the tires. Check the target and units.')
    worst = max(results,key=lambda r:abs(r['mm']))
    values = np.array([r['mm'] for r in results])
    stats = dict(surface=name, full=full or quarters, quarters=quarters, frames=len(frames), contacts=len(results),
                missing=len(missing), first_missing=missing[0] if missing else None,
                min_mm=float(values.min()),max_mm=float(values.max()),
                p95_mm=float(np.percentile(abs(values),95)),worst=worst)
    if target is not None:
        stats['worst_residual'] = max(results,key=lambda r:abs(r['residual_mm']))
        stats['p95_residual_mm'] = float(np.percentile([abs(r['residual_mm']) for r in results],95))
    return stats
