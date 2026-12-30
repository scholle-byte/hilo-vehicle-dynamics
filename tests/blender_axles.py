"""Check nested wheel assemblies on a baked downhill take, including tread contact."""
import json
import sys
from pathlib import Path

import bpy
from mathutils import Matrix

root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'tests'))
from blender_rig import hilo, make_car, unchanged, close, CORNERS, inspect_car


def main():
    if not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
        raise RuntimeError('Test only in a fresh --factory-startup -b process.')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    hilo.register()
    s = bpy.context.scene
    o = s.hilo
    bpy.ops.hilo.preset(style='RACE')
    owner, wheels = make_car(s)
    o.car, o.output = owner, 'AUTO'
    expected = {}
    for key, label in zip(CORNERS, ('Rim','BrakeDisc','Rotor','Bremsscheibe')):
        group = wheels[key].parent
        group.name = 'Knuckle_'+key
        # Imported disc/rim centred at the axle, separate from the tire.
        disc = wheels[key].copy()
        s.collection.objects.link(disc)
        disc.name = label+'_'+key
        disc.scale = (.55,.32,.55)
        caliper = bpy.data.objects['Caliper '+key]
        assembly = bpy.data.objects.new('Bremssattel_'+key,None)
        s.collection.objects.link(assembly)
        assembly.parent = group
        caliper.parent = assembly
        caliper.name = 'Trim.001' if key=='FL' else 'Mesh_fixed_'+key
        if key in ('FR','RL'):
            wheels[key].name = 'Mesh_outer_'+key
        for ob in (disc,wheels[key]):
            expected[ob.name] = 'wheel_'+key
        expected[caliper.name] = 'hub_'+key
    bpy.context.view_layer.update()
    before = unchanged(owner)
    assert bpy.ops.hilo.generate()=={'FINISHED'}
    take = o.last_take
    copies = {ob['hilo_part']:ob for ob in take.objects if 'hilo_part' in ob}
    actual = {name:copies[name].parent['hilo_role'] for name in expected}
    print('Correct pivot assignments',sum(actual[k]==v for k,v in expected.items()),'of',len(expected),actual)
    assert actual==expected
    for frame in (18, 83, 146):
        s.frame_set(frame)
        for name, target in expected.items():
            ob = copies[name]
            hub = ob.parent if target.startswith('hub_') else ob.parent.parent
            assert hub['hilo_role']=='hub_'+target[-2:]
            angle = 0. if hub==ob.parent else ob.parent.rotation_euler.y
            if hub!=ob.parent:
                assert abs(angle)>1.
            close(hub.matrix_world.inverted() @ ob.matrix_world,Matrix.Rotation(angle,4,'Y'))
    assert bpy.ops.hilo.contact(full=True)=={'FINISHED'}
    result = json.loads(take['hilo_contact'])
    assert result['missing']==0 and abs(result['worst']['mm'])<5
    assert result['contacts']==4*result['frames']
    assert before==unchanged(owner)
    print('PASS nested assemblies',result)
    for k in CORNERS:
        wheels[k].parent.name = 'Steering_Knuckle_'+k
    bpy.context.view_layer.update()
    rig = inspect_car(bpy.context,o)
    assert all(rig.wheels[k][0]==wheels[k] for k in CORNERS)
    assert all(len(rig.wheels[k])==3 for k in CORNERS)
    # A thin, standalone disc has no circular volume or corner name clue.
    disc = bpy.data.objects['Bremsscheibe_RR']
    matrix = disc.matrix_world.copy()
    disc.parent = owner
    disc.matrix_world = matrix
    disc.scale.y = .02
    disc.name = 'Bremsscheibe'
    bpy.context.view_layer.update()
    assert disc in inspect_car(bpy.context,o).wheels['RR']
    print('PASS steering knuckle anchors and standalone brake disc')
    hilo.unregister()


if __name__=='__main__':
    main()
