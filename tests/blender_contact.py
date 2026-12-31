"""Measure proxy clearance against its actual triangulated preview asphalt.

blender --factory-startup -b --python-exit-code 1 --python tests/blender_contact.py
blender -b demo.blend --disable-autoexec --python-exit-code 1 --python tests/blender_contact.py

For every integer frame and the physical endpoint, measure signed nearest-face
distance on the generated surface. This checks sampled tire and low body vertices.
It is not a continuous collision guarantee or a test of a separate source mesh.
"""
import json
import math
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree


def measure(scene, take, frames=None):
    roles = {obj['hilo_role']: obj for obj in take.objects if 'hilo_role' in obj}
    surface = roles['surface']
    mesh = surface.data
    mesh.calc_loop_triangles()
    faces = [tuple(t.vertices) for t in mesh.loop_triangles
             if mesh.materials[t.material_index].name.startswith('HILO • Asphalt')]
    assert faces, 'Need a HILO preview surface.'
    tree = BVHTree.FromPolygons([v.co for v in mesh.vertices],faces,all_triangles=True)
    inv = surface.matrix_world.inverted()
    wheels = ['wheel_'+key for key in ('FL','FR','RL','RR')]
    names = wheels + ['body']
    local = {}
    for key in names:
        obj = roles[key]
        pts = np.array([v.co[:] for v in obj.data.vertices])
        if key == 'body':
            pts = pts[pts[:,2]<.30]
        else:
            radii = np.linalg.norm(pts[:,[0,2]],axis=1)
            pts = pts[radii>.81*radii.max()]
        local[key] = np.c_[pts, np.ones(len(pts))]

    def gap(x):
        p,n,_,d = tree.find_nearest(x)
        return math.copysign(d,(Vector(x)-p).dot(n))

    samples = []
    end = take['hilo_end']
    start = take['hilo_start']
    if frames is None:
        frames = sorted({start, *range(math.ceil(start), math.ceil(end)), end})
    for f in frames:
        scene.frame_set(math.floor(f),subframe=f%1.)
        row = []
        for key in names:
            vertices = (local[key] @ np.array(inv@roles[key].matrix_world).T)[:,:3]
            if key != 'body':
                vertices = vertices[vertices[:,2]<vertices[:,2].min()+.095]
            row.append(min(map(gap,vertices)))
        samples.append(row)
    samples = np.asarray(samples)*1000.
    tires = samples[:,:4]
    body = samples[:,-1]
    result = dict(take=take.name, frames=len(frames), wheel_contacts=int(tires.size),
                  min_tire_mm=float(tires.min()),max_tire_mm=float(tires.max()),
                  p95_abs_tire_mm=float(np.percentile(abs(tires),95)),
                  min_body_mm=float(body.min()))
    print(json.dumps(result), flush=True)
    assert np.abs(tires).max()<5., 'Inspect discrepancies above 5 mm.'
    assert body.min()>0., 'Body below the asphalt.'


def main():
    if not bpy.app.background:
        raise RuntimeError('Run in background only.')
    scene = bpy.context.scene
    if bpy.data.filepath:
        take = next(c for c in scene.collection.children if 'hilo_summary' in c)
    else:
        if '--factory-startup' not in sys.argv:
            raise RuntimeError('Use --factory-startup to generate the default demo.')
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
        import hilo_vehicle_dynamics as hilo
        hilo.register()
        bpy.ops.hilo.generate()
        take = scene.hilo.last_take
    measure(scene,take)


if __name__ == '__main__':
    main()
