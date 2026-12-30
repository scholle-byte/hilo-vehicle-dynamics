"""Blender sidebar. Only explicit actions change the shot or write to disk."""
import json
import math
from pathlib import Path
import traceback

import bpy
from bpy.props import BoolProperty, EnumProperty, FloatProperty, PointerProperty, StringProperty
from bpy.types import Operator, Panel, PropertyGroup
from bpy_extras.io_utils import ExportHelper

from .blender_bake import generate, metres


class HILO_Settings(PropertyGroup):
    route: EnumProperty(name="Route", items=[
        ('CORKSCREW', 'Downhill S', 'Synthetic downhill test, 12 m road'),
        ('COAST', 'Coastal road', 'Synthetic rolling hills, 8.5 m road'),
        ('CIRCUIT', 'Closed circuit', 'Synthetic lap with a continuous seam'),
        ('ACTIVE', 'Active object', 'Read an original control spline or quad strip in world space')])
    mode: EnumProperty(name="Line", items=[
        ('RACE', 'Race', 'Evaluate alternative lines across a closed course'),
        ('CENTER', 'Center', 'Follow the supplied centerline'),
        ('RIGHT', 'Right lane', 'Stay on the right half looking in the travel direction'),
        ('LEFT', 'Left lane', 'Stay on the left half looking in the travel direction')])
    profile: EnumProperty(name="Vehicle", items=[
        ('GT','GT','Generic track car'), ('SPORT','Sport','Generic sports car'),
        ('SUV','SUV','Generic SUV')])
    width: FloatProperty(name="Full width (m)", default=12, min=1., max=150., precision=2)
    bank: FloatProperty(name="Bank", default=0, subtype='ANGLE',
                        min=-math.radians(42),max=math.radians(42),
                        description="Constant crossfall. Positive raises the left edge")
    speed_kmh: FloatProperty(name="Cap (km/h)", default=180, min=1, max=450, precision=1)
    margin: FloatProperty(name="Margin (m)", default=.35, min=0, max=20, precision=2,
                         description="Minimum body clearance inside lane or road")
    pace: FloatProperty(name="Pace", default=.92, min=.3, max=1, precision=2)
    grip: FloatProperty(name="Grip", default=1., min=.4, max=1, precision=2,
                       description="Scale available tire grip. Try 0.65 for a wet look")
    limit_start: BoolProperty(name="Entry cap", default=False)
    limit_end: BoolProperty(name="Exit cap", default=False)
    start_kmh: FloatProperty(name="Entry (km/h)",default=0, min=0,max=450,precision=1)
    end_kmh: FloatProperty(name="Exit (km/h)",default=0, min=0,max=450,precision=1)
    at_cursor: BoolProperty(name="Start at current frame", default=False)
    draw_road: BoolProperty(name="Add road preview", default=False,
                            description="Generate a reference surface over the selected route")
    line: BoolProperty(name="Show guide in viewport", default=False)
    output: EnumProperty(name="Rig", items=[
        ('PROXY', 'Animated proxy', 'Body, hubs and four spinning wheels'),
        ('RIG', 'Controls only', 'Empty controls. +X forward, +Y left, +Z up'),
        ('SNAPSHOT', 'Rigid vehicle copy', 'Freeze and fit a render-enabled hierarchy without articulating wheels')])
    car: PointerProperty(type=bpy.types.Object, name="Source car",
                         description="Root in local +Z up. Mesh descendants are included")
    forward: EnumProperty(name="Forward", items=[
        ('X','+X',''), ('-X','−X',''), ('Y','+Y',''), ('-Y','−Y','')])
    last_take: PointerProperty(type=bpy.types.Collection, name="Take",
                               poll=lambda self,col: 'hilo_summary' in col)


class HILO_OT_generate(Operator):
    bl_idname = 'hilo.generate'
    bl_label = 'Generate Drive'
    bl_description = 'Solve and bake a fresh take with embedded telemetry'
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT'

    def execute(self, context):
        try:
            take = generate(context)
        except (ValueError, OSError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        except Exception as exc:
            traceback.print_exc()
            self.report({'ERROR'}, f'Bake failed. {exc}')
            return {'CANCELLED'}
        summary = json.loads(take['hilo_summary'])
        warnings = summary['warnings']
        self.report({'WARNING'} if warnings else {'INFO'},
                    f"{take.name} • {summary['duration']:.2f} s  " + ' '.join(warnings))
        return {'FINISHED'}


class HILO_OT_range(Operator):
    bl_idname = 'hilo.set_range'
    bl_label = 'Set range'
    bl_description = 'Set scene start and end to this take'
    bl_options = {'UNDO'}

    def execute(self, context):
        sc = context.scene
        take = sc.hilo.last_take
        if not take or 'hilo_end' not in take:
            return {'CANCELLED'}
        if take['hilo_start'] < 0:
            self.report({'ERROR'},'Use a nonnegative start frame for a scene range.')
            return {'CANCELLED'}
        sc.frame_start = take['hilo_start']
        sc.frame_end = math.ceil(take['hilo_end'] - 1e-5)
        return {'FINISHED'}


class HILO_OT_select(Operator):
    bl_idname = 'hilo.select_rig'
    bl_label = 'Select rig'
    bl_description = 'Select the ground rig. Press Numpad Period to frame it'
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT'

    def execute(self, context):
        take = context.scene.hilo.last_take
        root = take and take.get('hilo_root')
        if not root or root.name not in context.view_layer.objects or not root.visible_get():
            self.report({'ERROR'}, 'Unhide the take and its rig in this view layer.')
            return {'CANCELLED'}
        for obj in context.selected_objects:
            obj.select_set(False)
        root.select_set(True)
        context.view_layer.objects.active = root
        return {'FINISHED'}


class HILO_OT_cue(Operator):
    bl_idname = 'hilo.cue'
    bl_label = 'Go to cue'
    bl_description = 'Jump to the event with subframe precision'
    frame: FloatProperty(name="Frame")

    def execute(self, context):
        base = math.floor(self.frame)
        context.scene.frame_set(base, subframe=self.frame-base)
        return {'FINISHED'}


class HILO_OT_csv(Operator, ExportHelper):
    bl_idname = 'hilo.export_csv'
    bl_label = 'Export telemetry'
    bl_description = 'Write this take’s embedded motion data in SI units'
    filename_ext = '.csv'
    filter_glob: StringProperty(default='*.csv', options={'HIDDEN'})

    def execute(self, context):
        take = context.scene.hilo.last_take
        data = take and take.get('hilo_csv')
        if not data:
            self.report({'ERROR'}, 'Telemetry text no longer available.')
            return {'CANCELLED'}
        dest = Path(bpy.path.abspath(self.filepath))
        if dest.suffix.lower() != '.csv':
            self.report({'ERROR'}, 'Select a .csv filename.')
            return {'CANCELLED'}
        try:
            dest.write_text(data.as_string(), encoding='utf-8')
        except OSError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class HILO_PT_drive(Panel):
    bl_label = 'Vehicle Dynamics'
    bl_idname = 'HILO_PT_drive'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'HILO'

    def draw(self, context):
        ui, sc = self.layout, context.scene
        o = sc.hilo
        ui.use_property_split = True
        ui.use_property_decorate = False
        box = ui.box()
        box.label(text='01   Route', icon='CURVE_PATH')
        box.prop(o, 'route', text='')
        active, closed = context.active_object, o.route == 'CIRCUIT'
        if o.route == 'ACTIVE':
            box.label(text=f'1 BU = {metres(sc):g} m  ·  base geometry')
            if active and active.type in {'MESH','CURVE'}:
                box.label(text=active.name)
                if active.type == 'CURVE':
                    box.prop(o, 'width')
                    box.prop(o, 'bank')
                    closed = bool(active.data.splines and active.data.splines[0].use_cyclic_u)
                else:
                    box.label(text='One open strip  ·  paired edges')
                box.prop(o, 'draw_road')
            else:
                box.label(text='Select a curve or strip', icon='INFO')
        box.prop(o, 'mode')
        box.prop(o, 'line')

        box = ui.box()
        box.label(text='02   Motion', icon='DRIVER')
        box.row(align=True).prop(o, 'profile', expand=True)
        for key in ('speed_kmh','margin','pace','grip'):
            box.prop(o,key,slider=key in ('pace','grip'))
        if not closed:
            row = box.row(align=True)
            row.prop(o, 'limit_start', toggle=1)
            row.prop(o, 'limit_end', toggle=1)
            if o.limit_start:
                box.prop(o, 'start_kmh')
            if o.limit_end:
                box.prop(o, 'end_kmh')
        box = ui.box()
        box.label(text='03   Bake', icon='ACTION')
        box.prop(o, 'output')
        if o.output == 'SNAPSHOT':
            box.prop(o,'car')
            box.prop(o,'forward')
            box.label(text='Auto-fit  ·  fixed wheels',icon='INFO')
        box.prop(o, 'at_cursor')
        row = box.row()
        row.scale_y = 1.45
        row.operator('hilo.generate',icon='PLAY')
        ui.prop(o, 'last_take')
        take = o.last_take
        if not take or 'hilo_summary' not in take:
            return
        try:
            s = json.loads(take['hilo_summary'])
        except (ValueError,TypeError):
            return
        box = ui.box()
        box.label(text=f"{s['duration']:.2f} s   /   {s['distance']:.0f} m   /   {s['fps']:.2f} fps")
        box.label(text=f"Frames {take['hilo_start']} – {take['hilo_end']:.2f}")
        box.label(text=f"Peak {s['max_speed_kmh']:.1f} km/h   ·   {s['max_utilization']:.0%} grip")
        box.label(text=f"Min. clearance   {s['min_clearance']:.2f} m")
        if abs(sc.render.fps/sc.render.fps_base-s['fps']) > .0001:
            box.label(text='FPS changed. Re-bake to match.',icon='ERROR')
        for warning in s['warnings']:
            import textwrap
            for line in textwrap.wrap(warning, 31):
                box.label(text=line, icon='ERROR')
        row=box.row(align=True)
        row.operator('hilo.select_rig')
        row.operator('hilo.set_range')
        box.operator('hilo.export_csv', icon='EXPORT')
        if s.get('cues'):
            cues = ui.box()
            cues.label(text='Shot cues  ·  frame',icon='MARKER')
            for cue in s['cues']:
                row = cues.row()
                row.label(text=cue['cue'].capitalize())
                frame = take['hilo_start'] + s['fps'] * cue['time']
                row.operator('hilo.cue', text=f"{frame:.1f}", icon='PLAY').frame = frame


_CLASSES = (HILO_Settings,HILO_OT_generate,HILO_OT_range,HILO_OT_select,HILO_OT_cue,HILO_OT_csv,HILO_PT_drive)


def register():
    for cls in _CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.Scene.hilo = PointerProperty(type=HILO_Settings)


def unregister():
    del bpy.types.Scene.hilo
    for cls in reversed(_CLASSES):
        bpy.utils.unregister_class(cls)
