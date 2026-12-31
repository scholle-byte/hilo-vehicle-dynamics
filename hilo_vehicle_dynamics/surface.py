"""Finite, bank-following curb patches, shared by contact and preview geometry.

Curbs lie inside the authored road width. A bounded height field affects
wheel and sprung movement. It never silently widens the planning corridor.
"""
import numpy as np
from .dynamics import _dot, _wheel_geometry, TIRE_PROFILE, _Spline
from .road import frame


def _station(road):
    xyz = road.xyz
    if road.closed:
        xyz = np.vstack((xyz,xyz[0]))
    return np.r_[0.,np.linalg.norm(np.diff(xyz,axis=0),axis=1).cumsum()]


def validate(road):
    length = _station(road)[-1]
    for i, patch in enumerate(road.curbs):
        if patch.side not in (-1, 1) or not 0 <= patch.start < patch.end <= 1:
            raise ValueError('Choose a side and increasing curb limits from 0 to 100%.')
        widths = road.left if patch.side==1 else road.right
        if not (.30 <= patch.width <= min(3., float(np.min(widths))) and
                .005 <= patch.height <= .08 and (patch.end-patch.start)*length >= 3.):
            raise ValueError('Use a curb at least 3 m long, 0.3–3 m wide inside the road half and 5–80 mm high.')
        for other in road.curbs[:i]:
            if (patch.side==other.side and max(patch.start,other.start)<min(patch.end,other.end)):
                raise ValueError('Separate overlapping curbs on the same road edge.')


def _smooth(x):
    x = np.clip(x,0.,1.)
    return x*x*(3.-2.*x)


def height(patch, distance, inward, length):
    """Metres along the road normal, with C1 ramps and a rounded outer edge."""
    along = np.minimum(distance-patch.start*length,patch.end*length-distance)
    ramp = _smooth(along/min(2.4,.42*(patch.end-patch.start)*length))
    inner = _smooth((patch.width-inward)/min(.46,patch.width*.55))
    outer = _smooth(inward/min(.24,patch.width*.32))
    return patch.height*ramp*inner*outer


def wheel_rise(road, vehicle, state):
    """Project the tread crown and both shoulders onto the local height field.

    wheel_height has already intersected the wheel axes with the smooth
    reference road. Use its local first derivatives to offset the samples.
    The input is constrained to gradual ramps, not square-edged steps.
    """
    validate(road)
    u,d,across,tangent,normal,axle,up = state['_contact']
    station = _station(road)
    length = station[-1]
    grid = np.arange(len(station))
    coord = u%len(road.xyz) if road.closed else u
    distance = np.interp(coord,grid,station)
    _,radii,widths = _wheel_geometry(vehicle)
    side = _dot(axle,normal)
    radial = np.sqrt(np.maximum(0.,1.-side**2))
    du = _dot(np.cross(axle,across),normal)/_dot(np.cross(tangent,across),normal)
    dd = _dot(axle,across) - du*_dot(tangent,across)
    ds = du*np.median(np.diff(station))
    base = np.zeros_like(u)
    best = np.zeros_like(u)
    for transverse, r in [(0.,1.)]+[(sign*w,r) for w,r in TIRE_PROFILE[:3] for sign in (-1,1)]:
        shift = transverse*widths
        level = r*radii*radial - shift*side
        base = np.maximum(base,level)
        support = np.zeros_like(u)
        for patch in road.curbs:
            edge = road.left if patch.side==1 else road.right
            if road.closed:
                edge = np.r_[edge,edge[0]]
            inward = np.interp(coord+du*shift,grid,edge) - patch.side*(d+dd*shift)
            h = height(patch,distance+ds*shift,inward,length)
            support = np.maximum(support,h)
        best = np.maximum(best,level+support)
    return (best-base)/_dot(up,normal)


def add_patches(geometry, road):
    """Add the same height field to the visual road and contact-check mesh."""
    validate(road)
    station = _station(road)
    spline = _Spline(road.xyz,road.closed)
    cross = _Spline(frame(road)[1],road.closed)
    for patch in road.curbs:
        a,b = patch.start*station[-1],patch.end*station[-1]
        rows = int(np.ceil((b-a)/.19))+1
        cols = int(np.ceil(patch.width/.055))+1
        if rows*cols>500000:
            raise ValueError('Shorten the curb. Split very long drives into sections.')
        ss = np.linspace(a,b,rows)
        coord = np.interp(ss,station,np.arange(len(station)))
        c,dc = spline.evaluate(coord)
        l,dl = cross.evaluate(coord)
        edge = road.left if patch.side==1 else road.right
        if road.closed:
            edge = np.r_[edge,edge[0]]
        edge = np.interp(ss,station,edge)
        # Increasing driver-left ordinate keeps top-face winding consistent.
        offsets = np.linspace(0.,patch.width,cols)
        if patch.side>0:
            offsets = offsets[::-1]
        prior = None
        for inside in offsets:
            y = patch.side*(edge-inside)[:,None]
            normal = np.cross(dc+y*dl,l)
            normal /= np.linalg.norm(normal,axis=1)[:,None]
            h = height(patch,ss,inside,station[-1])
            ids = geometry.verts(c+y*l+normal*(h[:,None]+.00018))
            if prior is not None:
                for i in range(rows-1):
                    color = 'Curb Red' if int((ss[i]-a)/1.55)%2==0 else 'Curb White'
                    geometry.face([prior[i],prior[i+1],ids[i+1],ids[i]],color,True)
            prior = ids
