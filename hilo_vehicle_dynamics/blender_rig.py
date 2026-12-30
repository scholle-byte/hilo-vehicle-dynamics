"""Measure and duplicate a four-wheel mesh hierarchy at its current pose.

Work in the owner's upright axes, in metres. The new origin is the ground
point midway between axles. Original object origins may be anywhere, including
at the vehicle center. Node names help identify parts but never set positions.
"""
from dataclasses import dataclass, replace
import math
import re

import bpy
import numpy as np
from mathutils import Matrix

from .model import PROFILES, Vehicle

CORNERS = ('FL','FR','RL','RR')
_TIRE = re.compile(r't[iy]re|reifen|pneu|rubber')
_SPIN = re.compile(r'wheel|felge|spoke|speiche|(?<![a-z])rim|hubcap|lugnut|rotor|disc|disk|bremsscheibe|radschraube')
_HUB = re.compile(r'caliper|sattel|upright|knuckle|achsschenkel|radträger|radtraeger')
_WHEEL = re.compile(r'rad\b|nabe|brake|bremse')
_BODY = re.compile(r'wheel.?arch|radlauf|fender|steering(?![ ._-]*knuckle)|lenkrad|wheel.?well|wheel.?house')


@dataclass
class _Part:
    obj: object
    matrix: Matrix
    lo: np.ndarray
    hi: np.ndarray
    radius: float
    tags: tuple

    @property
    def label(self):
        return ' '.join(self.tags)

    def fixed_to_hub(self):
        # Names run from mesh to root. A named disc under an upright spins,
        # while an anonymous mesh under a caliper stays on the steering hub.
        for tag in self.tags:
            if _HUB.search(tag) or 'bracket' in tag:
                return True
            if _TIRE.search(tag) or _SPIN.search(tag):
                return False
        return False

    @property
    def center(self):
        return (self.lo + self.hi) * .5

    @property
    def width(self):
        return float(self.hi[1] - self.lo[1])


@dataclass
class Inspection:
    vehicle: Vehicle
    wheels: dict
    diagnostics: list
    origin: np.ndarray
    centers: dict
    parts: list
    fit_error_mm: float


def _corner(label):
    """Recognize common LF, Front.Left and German VL-style corner names."""
    tokens = re.sub(r'(tyre|tire|rad|wheel|rim|felge|reifen)', ' ',label)
    tokens = set(re.findall('[a-z]+',tokens))
    for k,names in zip(CORNERS,(('fl','lf','vl','lv','frontleft','leftfront'),
                                ('fr','rf','vr','rv','frontright','rightfront'),
                                ('rl','lr','hl','lh','rearleft','leftrear'),
                                ('rr','hr','rh','rearright','rightrear'))):
        if tokens.intersection(names):
            return k
    a = 'F' if tokens & {'front','vorne'} else 'R' if tokens & {'rear','hinten','back'} else ''
    b = 'L' if tokens & {'left','links','l'} else 'R' if tokens & {'right','rechts','r'} else ''
    return a+b if a and b else None


def _radius(pts,lo,hi):
    """Accept near-circular XZ profiles with a substantial outer ring."""
    dx,dy,dz = hi-lo
    if not (.30 < dz < 1.65 and .88*dz < dx < 1.12*dz and .018 < dy < .91*dz):
        return 0.
    x,z = (pts[:,[0,2]] - ((lo+hi)*.5)[[0,2]]).T
    r = np.hypot(x,z)
    outer = float(np.max(r))
    if not (.15 < outer < .83 and outer < .555 * min(dx,dz)):
        return 0.
    band = r > outer*.938
    # Reject boxes, trim and pieces that cover only a partial arc.
    theta = np.sort(np.arctan2(z[band],x[band]))
    if len(theta)<8 or np.diff(theta,append=theta[0]+math.tau).max()>math.radians(49):
        return 0.
    return outer


def _read(context, opt):
    scene, owner = context.scene, opt.car
    if owner is None or scene.objects.get(owner.name) != owner:
        raise ValueError('Pick a body or parent containing four separate wheel meshes.')
    if owner.mode!='OBJECT':
        raise ValueError('Switch the vehicle to Object Mode.')
    graph = context.evaluated_depsgraph_get()
    basis = owner.evaluated_get(graph).matrix_world
    if basis.determinant()<=0:
        raise ValueError('Apply negative scale on the car root or use an upright parent.')
    scale = 1. if scene.unit_settings.system=='NONE' else scene.unit_settings.scale_length
    heading = {'X':0., '-X':math.pi, 'Y':-math.pi/2, '-Y':math.pi/2}[opt.forward]
    inv = Matrix.LocRotScale(basis.translation,basis.to_quaternion(),None).inverted()
    align = Matrix.Scale(scale,4) @ Matrix.Rotation(heading,4,'Z') @ inv
    group = {owner,*owner.children_recursive}
    parts = []
    for src in sorted(group,key=lambda ob:ob.name):
        if src.type != 'MESH' or src.hide_render or scene.objects.get(src.name) != src:
            continue
        ev = src.evaluated_get(graph)
        transform = align @ ev.matrix_world
        # The evaluated mesh includes the current modifier stack. Read only.
        verts = ev.data.vertices
        if not verts:
            continue
        coords = np.empty(3*len(verts),dtype='f')
        verts.foreach_get('co',coords)
        mat = np.array(transform)
        xyz = coords.reshape((-1,3)) @ mat[:3,:3].T + mat[:3,3]
        lo,hi = xyz.min(axis=0),xyz.max(axis=0)
        if not np.all(np.isfinite(lo+hi)):
            raise ValueError(f'Invalid geometry in {src.name}.')
        tags = [src.name]
        par = src.parent
        while par and par != owner and src != owner:
            tags.append(par.name)
            par = par.parent
        parts.append(_Part(src,transform,lo,hi,_radius(xyz,lo,hi),tuple(tag.lower() for tag in tags)))
    return parts,group


def _attachments(parts, group, opt):
    manual, claimed = {},set()
    for key in CORNERS:
        ob = getattr(opt,'wheel_'+key.lower(),None)
        if ob is None:
            continue
        if ob not in group or ob == opt.car:
            raise ValueError(f'{key} must be a wheel below the chosen car root.')
        members = {ob,*ob.children_recursive} & {p.obj for p in parts}
        if members & claimed:
            raise ValueError('Wheel selections overlap. Pick four distinct wheel groups.')
        if not members:
            raise ValueError(f'{key} has no render-enabled tire mesh.')
        claimed |= members
        manual[key] = members
    return manual


def _same_hub(a,b):
    d = abs(a.center-b.center)
    return max(d[0],d[2]) < .16*max(a.radius,b.radius) and d[1] < .88*max(a.width,b.width)


def _classify(parts, manual, mid):
    candidates = {key:[] for key in CORNERS}
    for p in parts:
        if not p.radius:
            continue
        x,y,_ = p.center-mid
        key = ('F' if x>0 else 'R') + ('L' if y>0 else 'R')
        if any(p.obj in members for members in manual.values()):
            if p.obj not in manual.get(key,set()):
                raise ValueError(f'{p.obj.name} is geometrically {key}. Check Forward and manual corners.')
            candidates[key].append(p)
        elif abs(x)>.39 and abs(y)>.30 and not _BODY.search(p.label):
            candidates[key].append(p)

    anchors = {}
    for key, choices in candidates.items():
        explicit = manual.get(key)
        if explicit:
            picked = [p for p in choices if p.obj in explicit]
            if not picked:
                raise ValueError(f'{key} needs a circular tire in the local XZ plane. Check Forward.')
            main = max(picked,key=lambda p:p.radius)
            choices = [p for p in choices if _same_hub(p,main)]
        if not choices:
            raise ValueError(f'Missing {key} tire. Check scale, Forward and separate wheel meshes.')
        choices.sort(key=lambda p:(p.radius, bool(_TIRE.search(p.label)), p.width),reverse=True)
        anchor = choices[0]
        if not explicit:
            named = _corner(anchor.label)
            if named and named!=key:
                raise ValueError(f'{anchor.obj.name} lies at {key}. Check Forward or override {key}.')
            for other in choices[1:]:
                if other.radius > .73*anchor.radius and not _same_hub(other,anchor):
                    raise ValueError(f'Multiple candidates at {key}. Set a manual wheel override.')
        anchors[key] = anchor

    wheels = {key:[a.obj] for key,a in anchors.items()}
    descendants = {key:set(a.obj.children_recursive) for key,a in anchors.items()}
    for part in parts:
        if part.obj in {a.obj for a in anchors.values()}:
            continue
        for key,a in anchors.items():
            direct = part.obj in manual.get(key,set())
            center = a.center
            bounds = np.maximum(abs(part.lo-center),abs(part.hi-center))
            near = max(bounds[0],bounds[2]) < 1.14*a.radius and bounds[1] < .63*a.width+.065
            if direct and not near:
                raise ValueError(f'{key} includes distant geometry. Pick the tire or its local parent.')
            if not near:
                continue
            inherited = part.obj in descendants[key]
            label = part.label
            known = (any(pattern.search(label) for pattern in (_TIRE,_SPIN,_HUB,_WHEEL))
                     or _corner(label)==key)
            if direct or inherited or (not _BODY.search(label) and (
                    known or (part.radius and _same_hub(a,part)))):
                wheels[key].append(part.obj)
                break
    return anchors,wheels


def inspect_car(context,opt):
    """Read the selected vehicle without allocating persistent datablocks."""
    parts, group = _read(context,opt)
    if len(parts)<5:
        raise ValueError('Need a body plus four separate, visible tire meshes under one parent.')
    manual = _attachments(parts,group,opt)
    lo = np.min([p.lo for p in parts],axis=0)
    hi = np.max([p.hi for p in parts],axis=0)
    anchors,wheels = _classify(parts,manual,(lo+hi)*.5)
    body = [p for p in parts if all(p.obj not in members for members in wheels.values())]
    if not body:
        raise ValueError('No body mesh outside the wheel groups.')
    axles,centers,ground = [],{},[]
    for left,right in (('FL','FR'),('RL','RR')):
        l,r = anchors[left],anchors[right]
        if abs(l.radius-r.radius)>.004:
            raise ValueError(f'{left} and {right} radii differ by over 4 mm. Check tire assignment.')
        if abs(l.width-r.width)>.05:
            raise ValueError(f'{left} and {right} widths differ. Check the rest pose.')
        rad = max(l.radius,r.radius)
        width = .5*(l.width+r.width)
        track = float(l.center[1]-r.center[1])
        if not (.8<track<3.4 and .06<width<.64 and width<.82*2*rad):
            raise ValueError('Check wheel spacing, width, scale and straight-ahead rest pose.')
        axles.append((track,rad,width))
        for key,wheel in ((left,l),(right,r)):
            centers[key] = wheel.center
            ground.append(wheel.center[2]-wheel.radius)
    front = .5*(centers['FL']+centers['FR'])
    rear = .5*(centers['RL']+centers['RR'])
    origin = (front+rear)*.5
    origin[2] = np.mean(ground)
    wb = float(front[0]-rear[0])
    error = 0.
    for i,k in enumerate(CORNERS):
        track,radius,_ = axles[i//2]
        hub = origin + np.array([wb*(.5 if i<2 else -.5),track*(.5 if i%2==0 else -.5),radius])
        error = max(error,float(np.linalg.norm(hub-centers[k])))
    if error > .024:
        raise ValueError(f'Hub fit differs by {error*1000:.0f} mm. Use a level, straight rest pose.')
    dx,dy,_ = 2*np.maximum(hi-origin,origin-lo)
    if not (1.3<wb<6.5 and wb+.3<dx<10. and max(a[0] for a in axles)<dy<4.2):
        raise ValueError('Unexpected dimensions. Check Forward, scene units and unrelated child meshes.')
    if min(p.lo[2] for p in body) < origin[2]-.01:
        raise ValueError('Body extends below tire contact. Inspect tires and hidden helpers.')
    v = replace(PROFILES[opt.profile],width=float(dy),length=float(dx),wheelbase=wb,
                track=.5*(axles[0][0]+axles[1][0]),radius=.5*(axles[0][1]+axles[1][1]),
                axles=tuple(axles))
    details = [
        f'Wheelbase {wb:.3f} m · {len(parts)} meshes',
        f'Envelope {dx:.2f} × {dy:.2f} m',
        *(f'{label} track {a[0]:.3f} · R {a[1]:.3f} m' for label,a in zip(('F','R'),axles)),
        f'Max hub correction {error*1000:.1f} mm']
    if manual:
        details.append('Manual • ' + ' '.join(manual))
    details.extend(f"{k} · {', '.join(ob.name for ob in objs)}" for k,objs in wheels.items())
    return Inspection(v,wheels,details,origin,centers,parts,error*1000)


def copy_appearance(evaluated, item):
    """Freeze object-specific look on a new mesh. Material IDs stay shared."""
    for idx, slot in enumerate(evaluated.material_slots):
        if slot.link == 'OBJECT' and idx < len(item.data.materials):
            # Persistent meshes must not point into the temporary depsgraph.
            item.data.materials[idx] = slot.material.original if slot.material else None
    item.color = evaluated.color


def duplicate(context, rig, sprung, hubs, rotors, add, allocated):
    """Freeze source deformation and rebuild each piece in its new pivot frame."""
    graph = context.evaluated_depsgraph_get()
    wheel_ids = {ob:k for k,parts in rig.wheels.items() for ob in parts}
    for part in rig.parts:
        src = part.obj
        k = wheel_ids.get(src)
        target,origin,role = sprung,rig.origin,'body_part'
        if k:
            # Geometry wins for the measured tire, even under a knuckle.
            fixed = src != rig.wheels[k][0] and part.fixed_to_hub()
            target = hubs[k] if fixed else rotors[k]
            origin,role = rig.centers[k],('brake_' if fixed else 'spinning_')+k
        ev = src.evaluated_get(graph)
        me = bpy.data.meshes.new_from_object(ev,preserve_all_data_layers=True,depsgraph=graph)
        allocated.append(me)
        matrix = Matrix.Translation(-origin) @ part.matrix
        me.transform(matrix)
        if matrix.determinant()<0:
            me.flip_normals()
        item = add(src.name,role,me,target)
        copy_appearance(ev,item)
        item['hilo_part'] = src.name
