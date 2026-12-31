"""Blender sidebar. Only explicit actions change the shot or write to disk."""
import json
import math
from pathlib import Path
import traceback
import textwrap

import bpy
from bpy.props import CollectionProperty, BoolProperty, EnumProperty, FloatProperty, IntProperty, PointerProperty, StringProperty
from bpy.types import Operator, Panel, PropertyGroup
from bpy_extras.io_utils import ExportHelper

from .blender_bake import generate, metres


def _clear_inspection(self, context):
    self.rig_report = ''


class HILO_LayerState(PropertyGroup):
    layer: StringProperty()
    take: PointerProperty(type=bpy.types.Collection)
    excluded: BoolProperty()


class HILO_Settings(PropertyGroup):
    layer_states: CollectionProperty(type=HILO_LayerState)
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
    subframe_keys: BoolProperty(name="Subframe keys", default=True,
        description="Sample motion 4 times per frame up to 30 fps and twice up to 60 fps. Disable for a lighter edit and CSV")
    at_cursor: BoolProperty(name="Start at current frame", default=False)
    draw_road: BoolProperty(name="Add road preview", default=False,
                            description="Generate a reference surface over the selected route")
    line: BoolProperty(name="Show guide in viewport", default=False)
    output: EnumProperty(name="Rig", items=[
        ('PROXY', 'Animated proxy', 'Body, hubs and four spinning wheels'),
        ('RIG', 'Controls only', 'Empty controls. +X forward, +Y left, +Z up'),
        ('SNAPSHOT', 'Rigid vehicle copy', 'Freeze and fit a render-enabled hierarchy without articulating wheels'),
        ('AUTO', 'Auto rig • four wheels', 'Measure and animate a copy of the car and wheel meshes')])
    car: PointerProperty(type=bpy.types.Object, name="Source car", update=_clear_inspection,
                         description="Root in local +Z up. Mesh descendants are included")
    forward: EnumProperty(name="Forward", update=_clear_inspection, items=[
        ('X','+X',''), ('-X','−X',''), ('Y','+Y',''), ('-Y','−Y','')])
    contact_mesh: PointerProperty(type=bpy.types.Object, name='Asphalt',
                                  description='Static surface. Leave blank for the preview road',
                                  poll=lambda self,obj: obj.type=='MESH')
    route_object: PointerProperty(type=bpy.types.Object, name='Pinned road',
                                 poll=lambda self,obj: obj.type in {'MESH','CURVE'})
    wheel_fl: PointerProperty(type=bpy.types.Object, name='Front left', update=_clear_inspection)
    wheel_fr: PointerProperty(type=bpy.types.Object, name='Front right', update=_clear_inspection)
    wheel_rl: PointerProperty(type=bpy.types.Object, name='Rear left', update=_clear_inspection)
    wheel_rr: PointerProperty(type=bpy.types.Object, name='Rear right', update=_clear_inspection)
    rig_report: StringProperty(options={'SKIP_SAVE'})
    show_wheels: BoolProperty(name='Wheel overrides',default=False)
    tires: BoolProperty(name='Tire response',default=False,
                        description='Estimate axle loads and slip. Allow a slower pace for a feasible take')
    local_speed: BoolProperty(name='Local speed limits', default=True,
        description='Correct overloaded sectors first, then test the complete trajectory')
    suspension: EnumProperty(name='Suspension',items=[
        ('PROFILE','Four corners','Independent wheel travel and sprung mass from vehicle preset'),
        ('CUSTOM','Custom','Specify the mass, damping, springs and downforce'),
        ('LEGACY','Classic','Use the simple body response from 0.2')])
    mass: FloatProperty(name='Mass (kg)',default=1330.,min=500.,max=4000.)
    cg: FloatProperty(name='CG height (m)',default=.34,min=.1,max=1.2)
    spring: FloatProperty(name='Rate (N/mm)',default=62.,min=12.,max=220.)
    damping: FloatProperty(name='Damping (Ns/m)',default=3000.,min=500.,max=18000.)
    downforce: FloatProperty(name='Aero N at 100 km/h',default=870.,min=0.,max=5000.)
    curb_left: BoolProperty(name='Left curb',default=False)
    curb_right: BoolProperty(name='Right curb',default=False)
    left_start: FloatProperty(name='From (%)',default=65.,min=0.,max=100.)
    left_end: FloatProperty(name='To (%)',default=76.,min=0.,max=100.)
    left_width: FloatProperty(name='Width (m)',default=1.03,min=.3,max=3.)
    left_height: FloatProperty(name='Height (mm)',default=36.,min=5.,max=80.)
    right_start: FloatProperty(name='From (%)',default=48.,min=0.,max=100.)
    right_end: FloatProperty(name='To (%)',default=58.,min=0.,max=100.)
    right_width: FloatProperty(name='Width (m)',default=1.86,min=.3,max=3.)
    right_height: FloatProperty(name='Height (mm)',default=46.,min=5.,max=80.)
    use_mark: BoolProperty(name='Camera mark',default=False)
    mark_at: FloatProperty(name='Road position (%)',min=0,max=100,default=50.,precision=3)
    mark_offset: FloatProperty(name='Offset (m)',min=-75,max=75,precision=3,
                               description='Signed distance from centerline. Positive is driver left')
    mark_tolerance: FloatProperty(name='Tolerance (m)',min=0,max=5,default=.10,precision=3)
    lock_frame: BoolProperty(name='Hit at frame',default=False)
    mark_frame: IntProperty(name='Target frame',min=0,max=1048574,default=150,
                            description='Shift the complete take in time without retiming it')
    last_take: PointerProperty(type=bpy.types.Collection, name="Take",
                               poll=lambda self,col: 'hilo_summary' in col)



def motion_settings(o, closed):
    """Map the current Blender sidebar to the dependency-free solver."""
    from .model import Settings, Suspension
    from .suspension import preset
    chassis = None
    if o.suspension=='PROFILE':
        chassis = preset(o.profile)
    elif o.suspension=='CUSTOM':
        chassis = Suspension(o.mass,round(o.cg,6),1000.*o.spring,o.damping,o.downforce)
    mark = o.mode=='RACE' and o.use_mark
    return Settings(suspension=chassis,local_speed=o.local_speed,mode=o.mode, profile=o.profile, speed_kmh=o.speed_kmh,
                    pace=o.pace, margin=o.margin, grip=o.grip, tires=o.tires,
                    start_kmh=o.start_kmh if o.limit_start and not closed else None,
                    end_kmh=o.end_kmh if o.limit_end and not closed else None,
                    mark_at=o.mark_at/100. if mark else None,
                    align_mark=bool(mark and o.lock_frame),
                    mark_offset=o.mark_offset if mark else 0.,
                    mark_tolerance=o.mark_tolerance if mark else .25)


class HILO_OT_preset(Operator):
    bl_idname = 'hilo.preset'
    bl_label = 'Apply driving preset'
    bl_description = 'Set profile, line, pace, speed, grip and tires. Keep your route and car'
    bl_options = {'UNDO'}
    style: EnumProperty(items=[('TOUR','Tour',''),('CHASE','Chase',''),('RACE','Race','')])

    def execute(self, context):
        o = context.scene.hilo
        presets = {'TOUR': ('SUV','RIGHT',70.,.48),
                   'CHASE': ('SPORT','RIGHT',105.,.70),
                   'RACE': ('GT','RACE',180.,.88)}
        o.profile, o.mode, o.speed_kmh, o.pace = presets[self.style]
        o.grip, o.margin, o.tires = 1.,.35,True
        o.limit_start = o.limit_end = o.use_mark = o.lock_frame = False
        return {'FINISHED'}


class HILO_OT_pin(Operator):
    bl_idname = 'hilo.pin'
    bl_label = 'Use selected'
    bl_description = 'Keep this selection as the road or the source car while you edit other objects'
    bl_options = {'UNDO'}
    role: EnumProperty(items=[('ROAD','Road',''),('CAR','Car','')])

    def execute(self, context):
        ob = context.active_object
        o = context.scene.hilo
        if not ob or ob not in context.selected_objects:
            self.report({'ERROR'},'Select one active object.')
            return {'CANCELLED'}
        if self.role=='ROAD':
            if ob.type not in {'MESH','CURVE'} or ob==o.car:
                self.report({'ERROR'},'Select the road curve or quad strip.')
                return {'CANCELLED'}
            o.route_object, o.route = ob, 'ACTIVE'
        else:
            if ob==o.route_object:
                self.report({'ERROR'},'The car and road must be separate objects.')
                return {'CANCELLED'}
            o.car, o.output = ob, 'AUTO'
            for key in ('wheel_fl','wheel_fr','wheel_rl','wheel_rr'):
                setattr(o,key,None)
            o.rig_report = ''
        return {'FINISHED'}


class HILO_OT_find_car(Operator):
    bl_idname = 'hilo.find_car'
    bl_label = 'Find car from selection'
    bl_description = 'Select a car mesh. Detect the parent and forward axis from four named wheels and verify their geometry'
    bl_options = {'UNDO'}

    def execute(self, context):
        from .blender_rig import find_car
        o = context.scene.hilo
        try:
            owner, forward, rig = find_car(context,o)
        except ValueError as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        o.car, o.forward, o.output = owner, forward, 'AUTO'
        o.rig_report = '\n'.join(rig.diagnostics)
        self.report({'INFO'},f'{owner.name} · Forward {forward} · Four wheels verified')
        return {'FINISHED'}


class HILO_OT_inspect(Operator):
    bl_idname = 'hilo.inspect_car'
    bl_label = 'Check wheels'
    bl_description = 'Measure the original vehicle and show the detected wheel meshes without baking'

    def execute(self, context):
        from .blender_rig import inspect_car
        o = context.scene.hilo
        try:
            result = inspect_car(context, o)
        except ValueError as exc:
            o.rig_report = str(exc)
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        o.rig_report = '\n'.join(result.diagnostics)
        self.report({'INFO'},'Four wheel groups detected. Review the names before baking.')
        return {'FINISHED'}


class HILO_OT_mark(Operator):
    bl_idname = 'hilo.mark'
    bl_label = 'Use 3D cursor'
    bl_description = 'Pick a point on the road for the ground control midway between the axles'
    bl_options = {'UNDO'}

    def execute(self, context):
        from .marks import locate
        from .blender_bake import source_road
        sc = context.scene
        o = sc.hilo
        try:
            road = source_road(context,o)
            station, offset, residual = locate(road, sc.cursor.location * metres(sc))
        except ValueError as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        o.mark_at, o.mark_offset, o.use_mark, o.mode = 100*station,offset,True,'RACE'
        self.report({'INFO'},f'Projected to road at {station:.1%}, {offset:+.2f} m. Gap {residual:.3f} m.')
        return {'FINISHED'}


def _fit_take(scene, take):
    start, end = take['hilo_start'], take['hilo_end']
    if end < 0:
        raise ValueError('This take ends before frame 0. Choose a later camera frame.')
    scene.frame_start = max(0, math.floor(start))
    scene.frame_end = math.ceil(end - 1e-5)


class HILO_OT_preview(Operator):
    bl_idname = 'hilo.preview'
    bl_label = 'Bake & frame'
    bl_description = 'Generate a new take, set its range and frame the car at the mark or low-speed point'
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode=='OBJECT'

    def execute(self, context):
        sc = context.scene
        try:
            take = generate(context)
        except Exception as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        summary = json.loads(take['hilo_summary'])
        if take['hilo_end']>=0:
            _fit_take(sc,take)
        target = next((cue['time'] for cue in summary['cues']
                       if cue['cue'] in ('camera mark','low speed')),0.)
        frame = take['hilo_start']+target*take['hilo_fps']
        if abs(frame-round(frame))<1e-5:
            frame = round(frame)
        sc.frame_set(math.floor(frame),subframe=frame-math.floor(frame))
        if context.area and context.area.type=='VIEW_3D':
            view = context.space_data.region_3d
            if view and view.view_perspective!='CAMERA':
                view.view_location = take['hilo_root'].matrix_world.translation
                view.view_distance = 11./metres(sc)
        if summary['warnings']:
            self.report({'WARNING'},' '.join(summary['warnings']))
        return {'FINISHED'}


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
        try:
            _fit_take(sc,take)
        except ValueError as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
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


class HILO_OT_solo(Operator):
    bl_idname = 'hilo.solo'
    bl_label = 'Solo take'
    bl_description = 'Isolate HILO take collections for this view layer, including its renders'
    bl_options = {'UNDO'}
    restore: BoolProperty(default=False)

    def execute(self, context):
        o, layer = context.scene.hilo, context.view_layer
        states = o.layer_states
        children = layer.layer_collection.children
        if self.restore:
            for i in reversed(range(len(states))):
                saved = states[i]
                if saved.layer==layer.name:
                    if saved.take and saved.take.name in children:
                        children[saved.take.name].exclude = saved.excluded
                    states.remove(i)
            return {'FINISHED'}
        take = o.last_take
        if not take or take.name not in children or 'hilo_summary' not in take:
            self.report({'ERROR'},'Choose a HILO take at the top level of the scene.')
            return {'CANCELLED'}
        known = {s.take for s in states if s.layer==layer.name}
        # Only change the active view layer. Leave other collections, source
        # objects, object visibility and global render switches untouched.
        takes = [c.collection for c in children if 'hilo_summary' in c.collection
                 and 'hilo_root' in c.collection and not c.collection.children]
        if take not in takes:
            self.report({'ERROR'},'Use a take without nested collections.')
            return {'CANCELLED'}
        for item in takes:
            child = children[item.name]
            if item not in known:
                saved = states.add()
                saved.layer, saved.take, saved.excluded = layer.name,item,child.exclude
            child.exclude = item!=take
        context.view_layer.update()
        return {'FINISHED'}


class HILO_OT_contact(Operator):
    bl_idname = 'hilo.contact'
    bl_label = 'Check tire contact'
    bl_description = 'Sample baked tread on a static mesh. Positive gap means the tire floats'
    bl_options = {'UNDO'}
    full: BoolProperty(name='Every frame',default=False)
    quarters: BoolProperty(name='Quarter frames',default=False,options={'SKIP_SAVE'})

    def execute(self, context):
        from .blender_contact import inspect_contact
        o = context.scene.hilo
        take = o.last_take
        if not take or 'hilo_summary' not in take:
            return {'CANCELLED'}
        try:
            result = inspect_contact(context,take,o.contact_mesh,self.full,self.quarters)
        except ValueError as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        take['hilo_contact'] = json.dumps(result)
        w = result['worst']
        maximum = result.get('worst_residual',{}).get('residual_mm', w['mm'])
        level = 'WARNING' if abs(maximum)>5. or result['missing'] else 'INFO'
        self.report({level}, f"{result['contacts']} contacts, {result['missing']} misses. "
                             f"Raw gap {w['wheel']} {w['mm']:+.1f} mm at {w['frame']:.2f}")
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
        row = ui.row(align=True)
        for style,label in (('TOUR','Tour'),('CHASE','Chase'),('RACE','Race')):
            row.operator('hilo.preset',text=label).style = style
        box = ui.box()
        box.label(text='01   Route', icon='CURVE_PATH')
        box.prop(o, 'route', text='')
        active, closed = o.route_object or context.active_object, o.route == 'CIRCUIT'
        row = box.row(align=True)
        row.operator('hilo.pin',text='Pin road').role = 'ROAD'
        row.operator('hilo.pin',text='Pin car').role = 'CAR'
        box.operator('hilo.find_car',icon='VIEWZOOM')
        if o.route == 'ACTIVE':
            box.prop(o,'route_object')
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
        if o.mode=='RACE':
            box.prop(o,'use_mark')
            if o.use_mark:
                box.operator('hilo.mark',icon='PIVOT_CURSOR')
                box.prop(o,'mark_at',slider=True)
                box.prop(o,'mark_offset')
                box.prop(o,'mark_tolerance')
                box.prop(o,'lock_frame')
                if o.lock_frame:
                    box.prop(o,'mark_frame')


        box = ui.box()
        box.label(text='02   Motion', icon='DRIVER')
        box.row(align=True).prop(o, 'profile', expand=True)
        for key in ('speed_kmh','margin','pace','grip'):
            box.prop(o,key,slider=key in ('pace','grip'))
        box.prop(o,'tires')
        if o.tires:
            box.prop(o,'local_speed')
        if not closed:
            row = box.row(align=True)
            row.prop(o, 'limit_start', toggle=1)
            row.prop(o, 'limit_end', toggle=1)
            if o.limit_start:
                box.prop(o, 'start_kmh')
            if o.limit_end:
                box.prop(o, 'end_kmh')
        box = ui.box()
        box.label(text='03   Chassis & surface', icon='MOD_PHYSICS')
        if o.output=='SNAPSHOT':
            box.label(text='Fixed mesh · no wheel travel',icon='INFO')
        box.prop(o,'suspension')
        if o.suspension=='CUSTOM':
            for key in ('mass','cg','spring','damping','downforce'):
                box.prop(o,key)
        elif o.suspension=='PROFILE':
            from .suspension import preset
            setup = preset(o.profile)
            box.label(text=f'{setup.mass:.0f} kg    ·    {setup.spring/1000:.0f} N/mm    ·    {setup.damping:.0f} Ns/m')
        row=box.row(align=True)
        for side in ('left','right'):
            row.prop(o,'curb_'+side,toggle=True)
        if o.curb_left or o.curb_right:
            box.label(text='Width measured inward from edge')
        for side in ('left','right'):
            if getattr(o,'curb_'+side):
                group=box.box()
                group.label(text=side.title()+' curb')
                for keys in (('start','end'),('width','height')):
                    row=group.row(align=True)
                    for key in keys:
                        row.prop(o,side+'_'+key)
        box = ui.box()
        box.label(text='04   Bake', icon='ACTION')
        box.prop(o, 'output')
        if o.output in {'SNAPSHOT','AUTO'}:
            box.prop(o,'car')
            box.prop(o,'forward')
            if o.output=='SNAPSHOT':
                box.label(text='Auto-fit  ·  fixed wheels',icon='INFO')
            else:
                box.prop(o,'show_wheels')
                if o.show_wheels:
                    for key in ('wheel_fl','wheel_fr','wheel_rl','wheel_rr'):
                        box.prop(o,key)
                box.operator('hilo.inspect_car',icon='VIEWZOOM')
                if o.rig_report:
                    box.label(text='Last inspection')
                    for line in o.rig_report.splitlines():
                        for short in textwrap.wrap(line,32):
                            box.label(text=short)
        if sc.render.fps/sc.render.fps_base<=60.:
            box.prop(o,'subframe_keys')
        if not (o.mode=='RACE' and o.use_mark and o.lock_frame):
            box.prop(o, 'at_cursor')
        row = box.row()
        row.scale_y = 1.45
        row.operator('hilo.generate',icon='PLAY')
        box.operator('hilo.preview',icon='VIEWZOOM')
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
        if s.get('substeps',1)>1:
            box.label(text=f"{s['substeps']} samples/frame  ·  {s['key_hz']:.2f} Hz")
        box.label(text=f"Frames {take['hilo_start']:.2f} – {take['hilo_end']:.2f}")
        box.label(text=f"Peak {s['max_speed_kmh']:.1f} km/h   ·   {s['max_utilization']:.0%} grip")
        gap = min(s['min_clearance'], s['checks']['sampled_gap_m'],
                  s['checks'].get('midpoint_gap_m',math.inf))
        box.label(text=f"Min. clearance   {gap:.2f} m")
        if s.get('suspension'):
            ch=s['suspension']
            box.label(text=f"Travel {ch['peak_travel_mm']:.1f} mm  ·  Lift {ch['peak_lift_mm']:.1f} mm")
            if s.get('curbs'):
                box.label(text=f"Peak curb input {ch['peak_curb_mm']:.1f} mm")
        if s.get('local_passes'):
            box.label(text=f"Local speed passes   {s['local_passes']}")
        if s.get('mark'):
            m = s['mark']
            hit = take['hilo_start'] + m['time']*s['fps']
            box.label(text=f"Mark F{hit:.2f}  ·  error {m['error']*100:.2f} cm")
            if take['hilo_start']<0:
                box.label(text='Preroll before frame 0',icon='INFO')
        if s.get('tire_checks'):
            final = s['tire_checks'][-1]
            box.label(text=f"Axle demand {final['peak_demand']:.0%}  ·  pace {final['pace']:.2f}")
            if final.get('speed_kmh',math.inf) < s['settings']['speed_kmh']-1.e-4:
                box.label(text=f"Adjusted cap {final['speed_kmh']:.1f} km/h")
            if len(s['tire_checks'])>1:
                box.label(text=f"Replanned {len(s['tire_checks'])-1}× to fit limits",icon='INFO')
        if abs(sc.render.fps/sc.render.fps_base-s['fps']) > .0001:
            box.label(text='FPS changed. Re-bake to match.',icon='ERROR')
        mapping = sc.render.frame_map_old / sc.render.frame_map_new
        if abs(mapping-take.get('hilo_time_map',1.)) > 1.e-6:
            box.label(text='Time stretching changed. Re-bake.',icon='ERROR')
        for warning in s['warnings']:
            for line in textwrap.wrap(warning, 31):
                box.label(text=line, icon='ERROR')
        row=box.row(align=True)
        row.operator('hilo.select_rig')
        row.operator('hilo.set_range')
        row=box.row(align=True)
        row.operator('hilo.solo')
        if any(s.layer==context.view_layer.name for s in o.layer_states):
            row.operator('hilo.solo',text='Restore all').restore = True
        box.operator('hilo.export_csv', icon='EXPORT')
        if any(o.type=='MESH' and o.get('hilo_role') in ('wheel_FL','spinning_FL')
               for o in take.objects):
            test = ui.box()
            test.label(text='Tire contact  ·  static mesh',icon='VIEWZOOM')
            test.prop(o,'contact_mesh')
            ready = bool(o.contact_mesh) or any(ob.get('hilo_role')=='surface' for ob in take.objects)
            if not o.contact_mesh:
                test.label(text='Using take preview asphalt' if ready else 'Select a static asphalt mesh')
            row = test.row(align=True)
            row.enabled = ready
            row.operator('hilo.contact',text='Quick check').full = False
            row.operator('hilo.contact',text='Every frame').full = True
            dense = test.row()
            dense.enabled = ready
            dense.operator('hilo.contact',text='Quarter frames + cues').quarters = True
            if 'hilo_contact' in take:
                r = json.loads(take['hilo_contact'])
                test.label(text=f"Last check  ·  {r['surface']}")
                mode = '¼ frame' if r.get('quarters') else 'Full' if r['full'] else 'Quick'
                test.label(text=f"{mode}  ·  {r['frames']} poses  ·  {r['contacts']} contacts")
                test.label(text=f"Raw gap · 95% within {r['p95_mm']:.2f} mm")
                w = r['worst']
                test.operator('hilo.cue',text=f"Raw gap {w['wheel']} {w['mm']:+.2f} mm  ·  F{w['frame']:.2f}",
                              icon='PLAY').frame = w['frame']
                if 'worst_residual' in r:
                    delta = r['worst_residual']
                    test.label(text=f"Less lift · 95% within {r['p95_residual_mm']:.2f} mm")
                    test.operator('hilo.cue',text=f"Error {delta['wheel']} {delta['residual_mm']:+.2f} mm  ·  F{delta['frame']:.2f}",
                                  icon='ERROR' if abs(delta['residual_mm'])>5. else 'PLAY').frame = delta['frame']
                if r['missing']:
                    test.operator('hilo.cue',text=f"{r['missing']} missed  ·  Show first",
                                  icon='ERROR').frame = r['first_missing']['frame']
        if s.get('cues'):
            cues = ui.box()
            cues.label(text='Shot cues  ·  frame',icon='MARKER')
            for cue in s['cues']:
                row = cues.row()
                row.label(text=cue['cue'].capitalize())
                frame = take['hilo_start'] + s['fps'] * cue['time']
                row.operator('hilo.cue', text=f"{frame:.1f}", icon='PLAY').frame = frame


_CLASSES = (HILO_LayerState,HILO_Settings,HILO_OT_solo,HILO_OT_preset,HILO_OT_pin,HILO_OT_find_car,HILO_OT_inspect,HILO_OT_mark,HILO_OT_preview,
            HILO_OT_generate,HILO_OT_range,HILO_OT_select,HILO_OT_cue,HILO_OT_contact,HILO_OT_csv,HILO_PT_drive)


def register():
    for cls in _CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.Scene.hilo = PointerProperty(type=HILO_Settings)


def unregister():
    del bpy.types.Scene.hilo
    for cls in reversed(_CLASSES):
        bpy.utils.unregister_class(cls)
