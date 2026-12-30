"""Regression checks for take isolation, migration and mesh-based contact.

blender --factory-startup -b --python-exit-code 1 -P tests/blender_inspection.py [-- /path/to/installer.zip]
"""
import json
from pathlib import Path
import sys
import bpy

root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'examples'))
source = Path(sys.argv[sys.argv.index('--')+1]).resolve(strict=True) if '--' in sys.argv else root
sys.path.insert(0,str(source))
import hilo_vehicle_dynamics as hilo
from auto_rig import make_car


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Test only in a fresh --factory-startup -b process.')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    hilo.register()
    s = bpy.context.scene
    o = s.hilo
    o['output'] = 2
    assert o.output=='SNAPSHOT'  # 0.1.0 stored value
    o.output = 'PROXY'
    assert bpy.ops.hilo.generate()=={'FINISHED'}
    first = o.last_take
    s.frame_set(53,subframe=.625)
    assert bpy.ops.hilo.contact()=={'FINISHED'}
    r = json.loads(first['hilo_contact'])
    assert r['missing']==0 and abs(r['worst']['mm'])<5
    assert r['frames'] < 60
    assert s.frame_current_final==53.625
    print('PASS preview contact', r)
    o.car, _ = make_car(s)
    o.output='AUTO'
    o.tires=True
    assert bpy.ops.hilo.generate()=={'FINISHED'}
    second = o.last_take
    layer = bpy.context.view_layer.layer_collection.children
    other = next(c for c in layer if c.collection not in (first,second))
    layer[first.name].exclude = True
    assert bpy.ops.hilo.solo()=={'FINISHED'}
    assert not layer[second.name].exclude and layer[first.name].exclude and not other.exclude
    o.last_take = first
    assert bpy.ops.hilo.solo()=={'FINISHED'}
    assert layer[second.name].exclude and not layer[first.name].exclude and not other.exclude
    assert bpy.ops.hilo.solo(restore=True)=={'FINISHED'}
    assert not layer[second.name].exclude and layer[first.name].exclude and not other.exclude
    assert not o.layer_states
    print('PASS take isolation changes only generated collections, restores initial state')
    o.last_take = second
    assert bpy.ops.hilo.contact(full=True)=={'FINISHED'}
    r = json.loads(second['hilo_contact'])
    assert r['missing']==0 and abs(r['worst']['mm'])<5 and r['contacts']==4*r['frames']
    print('PASS auto rig contact', r)
    # A separate static, transformed render mesh can reveal errors that
    # a measurement against the planning surface cannot detect.
    surface = next(ob for ob in second.objects if ob.get('hilo_role')=='surface')
    asphalt = surface.copy()
    asphalt.data = surface.data.copy()
    s.collection.objects.link(asphalt)
    o.contact_mesh=asphalt
    for z in [.036,-.02]:
        asphalt.location.z=z
        bpy.context.view_layer.update()
        assert bpy.ops.hilo.contact()=={'FINISHED'}
        r = json.loads(second['hilo_contact'])
        assert r['surface']==asphalt.name
        assert abs(r['worst']['mm']+z*1000.)<5, r
        assert s.frame_current_final==53.625
        print('PASS known height offset', z, r['worst'])
    asphalt.location.z=20.
    bpy.context.view_layer.update()
    try:
        bpy.ops.hilo.contact()
    except RuntimeError as err:
        assert 'No asphalt' in str(err)
    else:
        raise AssertionError('Expected missing asphalt diagnosis')
    assert s.frame_current_final==53.625
    hilo.unregister()


if __name__=='__main__':
    main()
