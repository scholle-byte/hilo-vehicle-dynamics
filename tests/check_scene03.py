"""Measure tread and lower body mesh clearances on a saved HILO proxy scene.

blender --background --disable-autoexec Shot.blend --python-exit-code 1 \
    --python tests/check_scene03.py

Measures all rendered road faces (including paint, curbs) on the generated proxy
surface, independently of the motion model. Uses every whole animation frame and
both endpoints, plus all recorded keys during curb interaction or wheel lift.
Append -- --eighths to sample every eighth frame instead.
This is a finite geometric sample, not a continuous mesh collision test.
"""
import io
import json
import math
import sys

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree


def measure(scene, take):
    roles = {o['hilo_role']: o for o in take.objects if 'hilo_role' in o}
    surface = roles['surface']
    mesh = surface.data
    mesh.calc_loop_triangles()
    faces = [tuple(t.vertices) for t in mesh.loop_triangles]
    tree = BVHTree.FromPolygons([v.co for v in mesh.vertices], faces, all_triangles=True)
    inv = surface.matrix_world.inverted()
    wheels = ('FL','FR','RL','RR')
    keys = ['wheel_'+name for name in wheels] + ['body']
    points = {}
    for key in keys:
        v = np.array([vertex.co[:] for vertex in roles[key].data.vertices])
        if key == 'body':
            v = v[v[:,2] < .32]
        else:
            r = np.hypot(v[:,0], v[:,2])
            v = v[r > .8*np.max(r)]
        points[key] = np.c_[v, np.ones(len(v))]

    s = np.genfromtxt(io.StringIO(take['hilo_csv'].as_string()), names=True, delimiter=',')
    def column(name):
        return np.stack([s[name+'_'+k.lower()] if name+'_'+k.lower() in s.dtype.names
                         else np.zeros(len(s)) for k in wheels], axis=1)
    lift = column('wheel_lift')
    rise = column('curb_rise')
    active = np.max(lift+rise, axis=1) > 1.e-6
    start, end = take['hilo_start'], take['hilo_end']
    grid = start + take['hilo_fps']*s['t']
    frames = np.asarray(sorted({start, *range(math.ceil(start), math.ceil(end)), end,
                                *np.round(grid[active], 5)}))
    if '--eighths' in sys.argv:
        frames = np.r_[start, np.arange(math.floor(start*8)+1, math.ceil(end*8))*.125, end]
    expected = np.stack([np.interp(frames, grid, y) for y in lift.T],axis=1)*1000.
    results = []
    for frame in frames:
        scene.frame_set(math.floor(frame), subframe=frame%1.)
        up = np.asarray((inv @ roles['root'].matrix_world))[:3,2]
        up = up / np.linalg.norm(up)
        direction = Vector(-up)
        row = []
        for key in keys:
            v = points[key] @ np.asarray(inv @ roles[key].matrix_world)[:3].T
            if key != 'body':
                z = v @ up
                v = v[z < z.min()+.100]
            gap = math.inf
            for source in v+.45*up:
                _, _, _, dist = tree.ray_cast(Vector(source), direction, 1.)
                if dist is not None:
                    gap = min(gap, dist-.45)
            row.append(gap*1000.)
        results.append(row)
    samples = np.asarray(results)
    assert np.isfinite(samples).all(), 'Missing road samples.'
    tires = samples[:,:4]
    body = samples[:,4]
    error = tires-expected
    worst = np.unravel_index(abs(error).argmax(),error.shape)
    data = dict(frames=len(frames), wheel_probes=int(tires.size),
                rise_keys_per_wheel=dict(zip(wheels,(rise>1.e-5).sum(axis=0).tolist())),
                max_rise_mm=float(rise.max()*1000.), max_lift_mm=float(lift.max()*1000.),
                min_tire_mm=float(tires.min()), max_tire_mm=float(tires.max()),
                worst_error_mm=float(error[worst]), worst_wheel=wheels[worst[1]],
                worst_frame=float(frames[worst[0]]),
                p95_abs_error_mm=float(np.percentile(abs(error),95)),
                min_body_mm=float(body.min()), low_body_frame=float(frames[body.argmin()]))
    print('HILO_SCENE_PROBES', json.dumps(data), flush=True)
    assert data['min_body_mm'] > 0., 'Body below road surface.'
    assert abs(data['worst_error_mm']) < 5., 'Inspect contact errors above 5 mm.'


if __name__ == '__main__':
    if not __debug__ or not bpy.app.background or not bpy.data.filepath:
        raise RuntimeError('Open a saved proxy scene in background mode.')
    measure(bpy.context.scene, next(c for c in bpy.data.collections if 'hilo_summary' in c))
