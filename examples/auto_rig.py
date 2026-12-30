"""Generate an auto-rig example with separate wheels and brake calipers.

blender --factory-startup -b --python-exit-code 1 --python examples/auto_rig.py -- /tmp/auto.blend
"""
import json
from pathlib import Path
import sys

import bpy

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
sys.path.insert(0,str(Path(__file__).resolve().parent))
import hilo_vehicle_dynamics as hilo
from hilo_vehicle_dynamics import blender_mesh as geo
from hilo_vehicle_dynamics.model import PROFILES
from hilo_vehicle_dynamics.blender_rig import inspect_car
import demo


def make_car(scene):
    """One parent with an asymmetric body and distinct front/rear tire sizes."""
    source = bpy.data.collections.new('01 • Parked source')
    scene.collection.children.link(source)

    def obj(name, mesh=None, parent=None):
        out = bpy.data.objects.new(name,mesh)
        source.objects.link(out)
        if parent:
            out.parent = parent
        return out

    owner = obj('Touring • master')
    owner.location = (-21.,12.,0.)
    owner.rotation_euler.z = -.37
    cache = {}
    vehicle = PROFILES['GT']
    obj('Paint & glass',geo.shell(vehicle,cache),owner)
    paint = cache['Lava']
    paint.name = 'Indigo'
    paint.diffuse_color = (.035,.125,.79,1.)
    shader = next(n for n in paint.node_tree.nodes if n.type=='BSDF_PRINCIPLED')
    shader.inputs['Base Color'].default_value = paint.diffuse_color
    wheels = {}
    for axle,track,rad,width in [('F',1.64,.333,.242),('R',1.61,.346,.286)]:
        tire = geo.tire(rad,width,cache)
        bracket = geo.Geometry()
        bracket.block('Vermilion',-.15,0.,0.,.069,.08,.157)
        caliper = bracket.mesh('Caliper',cache)
        for side in ('L','R'):
            key = axle + side
            group = obj('Wheel '+key,None,owner)
            group.location = (vehicle.wheelbase*(.5 if axle=='F' else -.5),
                              track*(.5 if side=='L' else -.5),rad)
            wheels[key] = obj('Tire '+key,tire,group)
            obj('Caliper '+key,caliper,group)
    bpy.context.view_layer.update()
    return owner,wheels


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Use a fresh --factory-startup -b process.')
    out = Path(sys.argv[sys.argv.index('--')+1]).resolve()
    if out.exists() or out.suffix!='.blend':
        raise ValueError('Choose an unused .blend path.')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    hilo.register()
    scene = bpy.context.scene
    demo.lights(scene)
    bpy.ops.hilo.preset(style='RACE')
    scene.hilo.output = 'AUTO'
    scene.hilo.car,_ = make_car(scene)
    rig = inspect_car(bpy.context,scene.hilo)
    print(*rig.diagnostics,sep='\n')
    bpy.ops.hilo.inspect_car()
    bpy.ops.hilo.generate()
    bpy.ops.hilo.set_range()
    bpy.ops.hilo.contact(full=True)
    take = scene.hilo.last_take
    root = take['hilo_root']
    scene.camera = demo.camera(scene,'Pursuit',(-8,-3.85,3.75),(.2,0,.395),36,root)
    demo.camera(scene,'Reverse',(7.5,4.,2.4),(.05,0,.54),39,root)
    demo.camera(scene,'Overhead',(0,0,57.),(0,0,0),40,root)
    summary = json.loads(take['hilo_summary'])
    t = next(c['time'] for c in summary['cues'] if c['cue']=='low speed')
    scene.frame_set(round(take['hilo_start']+t*summary['fps']))
    for area in bpy.context.screen.areas:
        if area.type == 'VIEW_3D':
            view = area.spaces.active
            view.overlay.show_overlays = False
            view.shading.color_type = 'MATERIAL'
            view.shading.show_cavity = True
            view.shading.show_shadows = True
            view.region_3d.view_perspective = 'CAMERA'
            view.region_3d.view_camera_zoom = 18
    bpy.ops.wm.save_as_mainfile(filepath=str(out),compress=True)


if __name__ == '__main__':
    main()
