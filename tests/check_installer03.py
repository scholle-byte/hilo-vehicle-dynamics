"""Install a local ZIP in disposable Blender preferences, bake and remove it.
Launched by verify03.py. Never run this script in a regular Blender session.
"""
from pathlib import Path
import sys
import bpy

if not __debug__ or not bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
    raise RuntimeError('Use verify03.py with an isolated background process.')
source = Path(sys.argv[-1]).resolve(strict=True)
for resource in ('SCRIPTS', 'CONFIG', 'DATAFILES'):
    if Path(bpy.utils.user_resource(resource)).resolve().parent != source.parent:
        raise RuntimeError('Expected isolated user paths in the disposable test directory.')
name = 'hilo_vehicle_dynamics'
assert bpy.ops.preferences.addon_install(filepath=str(source), overwrite=False) == {'FINISHED'}
assert bpy.ops.preferences.addon_enable(module=name) == {'FINISHED'}
module = sys.modules[name]
assert Path(module.__file__).resolve().is_relative_to(source.parent)
assert tuple(module.bl_info['version']) == (0, 3, 1)
assert bpy.ops.hilo.generate() == {'FINISHED'}
assert bpy.ops.preferences.addon_disable(module=name) == {'FINISHED'}
with bpy.context.temp_override(area=bpy.context.screen.areas[0]):
    assert bpy.ops.preferences.addon_remove(module=name) == {'FINISHED'}
print('PASS isolated ZIP install, enable, bake, disable, uninstall')
