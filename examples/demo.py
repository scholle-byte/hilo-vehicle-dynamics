"""Generate a standalone demo.

blender --factory-startup -b --python-exit-code 1 --python examples/demo.py -- /tmp/drive.blend
Optional second argument: a local .npy strip of shape (N, 2, 3) in metres.
"""
import json
import math
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

import hilo_vehicle_dynamics as hilo


def add(scene, name, data):
    obj = bpy.data.objects.new(name, data)
    scene.collection.objects.link(obj)
    return obj


def camera(scene, name, position, target, lens, parent=None):
    cam = add(scene, name, bpy.data.cameras.new(name))
    cam.parent = parent
    cam.data.lens = lens
    cam.data.clip_start = .05
    cam.data.clip_end = 2000.
    cam.location = position
    cam.rotation_euler = (Vector(target)-cam.location).to_track_quat('-Z','Y').to_euler()
    return cam


def lights(scene):
    scene.world = bpy.data.worlds.new("HILO • daylight")
    scene.world.color = (.72,.793,.88)
    sun = add(scene,'HILO • key',bpy.data.lights.new('Key','SUN'))
    sun.data.energy = 3.2
    sun.data.angle = .12
    sun.rotation_euler = (.46,-.71,-.25)
    sun.data.color = (1.,.88,.75)
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.look = 'AgX - Medium High Contrast'
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 24
    scene.cycles.max_bounces = 3
    scene.cycles.use_denoising = False
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 804
    scene.render.resolution_percentage = 100
    scene.render.fps = 24
    scene.render.fps_base = 1.


def source_strip(scene, path):
    xyz = np.load(path,allow_pickle=False)
    if xyz.ndim != 3 or xyz.shape[1:] != (2,3):
        raise ValueError('The strip must have shape (N, 2, 3).')
    me = bpy.data.meshes.new("Input strip")
    quads = [[i,i+1,i+3,i+2] for i in range(0,2*len(xyz)-2,2)]
    me.from_pydata(xyz.reshape(-1,3).tolist(),[],quads)
    strip = add(scene,'Original • read only',me)
    bpy.context.view_layer.objects.active = strip
    strip.select_set(True)
    strip.hide_render = True
    strip.display_type = 'WIRE'
    scene.hilo.route = 'ACTIVE'
    scene.hilo.draw_road = True
    return strip


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Run in a fresh --factory-startup -b process only.')
    args = sys.argv[sys.argv.index('--')+1:]
    destination = Path(args[0]).resolve()
    if destination.suffix != '.blend' or destination.exists():
        raise ValueError('Choose a new, unused .blend path.')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    hilo.register()
    scene = bpy.context.scene
    lights(scene)
    strip = source_strip(scene,args[1]) if len(args)>1 else None
    bpy.ops.hilo.generate()
    bpy.ops.hilo.set_range()
    if strip:
        strip.hide_set(True)
    take = scene.hilo.last_take
    root = take['hilo_root']
    scene.camera = camera(scene,'01 • Pursuit',(-8.,-3.85,3.75),(.20,0,.395),36,root)
    camera(scene,'02 • Reverse',(7.5,4.0,2.4),(.05,0,.54),39,root)
    camera(scene,'03 • Overhead',(0,0,57.),(0,0,0),40,root)
    track = next(o for o in take.objects if o.get('hilo_role') == 'surface')
    bb = np.array([corner[:] for corner in track.bound_box])
    cx,cy,cz = bb.mean(axis=0)
    view = camera(scene,'04 • Layout',(cx,cy,cz+500),(cx,cy,cz),50)
    view.data.type = 'ORTHO'
    view.data.ortho_scale = float(max(np.ptp(bb[:,0]),np.ptp(bb[:,1])*2.4)*1.06)
    report = json.loads(take['hilo_summary'])
    focus = next((cue['time'] for cue in report['cues'] if cue['cue']=='low speed'),
                 report['duration']*.5)
    scene.frame_set(scene.frame_start + round(focus*report['fps']))
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == 'VIEW_3D':
                space = area.spaces.active
                space.overlay.show_overlays = False
                space.shading.type = 'SOLID'
                space.shading.color_type = 'MATERIAL'
                space.shading.show_cavity = True
                space.shading.show_shadows = True
                space.region_3d.view_perspective = 'CAMERA'
                space.region_3d.view_camera_zoom = 18
    print(json.dumps({k:report[k] for k in ('duration','fps','cues','warnings','run_id')}))
    bpy.ops.wm.save_as_mainfile(filepath=str(destination),compress=True)


if __name__ == '__main__':
    main()
