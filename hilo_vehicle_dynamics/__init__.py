"""HILO Vehicle Dynamics. Solver imports remain usable outside Blender."""

bl_info = {
    "name": "HILO Vehicle Dynamics",
    "author": "HILO",
    "version": (0, 2, 3),
    "blender": (4, 3, 0),
    "location": "3D View > Sidebar > HILO",
    "description": "Plan a racing line or lane drive, then bake an editable take",
    "category": "Animation",
}


def register():
    from . import blender_ui
    blender_ui.register()


def unregister():
    from . import blender_ui
    blender_ui.unregister()
