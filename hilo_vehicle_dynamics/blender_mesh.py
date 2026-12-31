"""Original low-poly proxy, tire and road meshes. All dimensions in metres."""
import math

import bpy
import numpy as np

from .road import frame
from .dynamics import TIRE_PROFILE

# sRGB, roughness, metallic, emission
_PALETTE = {
    'Curb Red': ('de3420', .75, .00, 0),
    'Curb White': ('f5f2e7', .74, .00, 0),
    'Lava': ('ff4816', .26, .24, 0),
    'Carbon': ('191e24', .38, .20, 0),
    'Glass': ('1c3038', .14, .44, 0),
    'Rubber': ('202126', .82, .00, 0),
    'Alloy': ('8996a0', .32, .83, 0),
    'Bronze': ('e5b678', .30, .67, 0),
    'LED': ('effdff', .27, .05, 2.8),
    'Tail': ('ff1306', .28, .10, 1.5),
    'Chalk': ('f5f2e7', .74, .00, 0),
    'Vermilion': ('de3420', .65, .00, 0),
    'Asphalt': ('484e52', .92, .00, 0),
    'Shoulder': ('939c8a', .92, .00, 0),
    'Concrete': ('c4c6bc', .87, .00, 0),
}


def _linear(h):
    def channel(x):
        return x / 12.92 if x < .04045 else ((x + .055) / 1.055) ** 2.4
    return tuple(channel(i / 255.) for i in bytes.fromhex(h)) + (1.,)


def material(key, cache):
    if key not in cache:
        h, rough, metal, emit = _PALETTE[key]
        m = bpy.data.materials.new("HILO • " + key)
        cache[key] = m
        m.diffuse_color, m.metallic, m.roughness = _linear(h), metal, rough
        m.use_nodes = True
        p = next(node for node in m.node_tree.nodes if node.type == 'BSDF_PRINCIPLED')
        p.inputs['Base Color'].default_value = _linear(h)
        p.inputs['Metallic'].default_value = metal
        p.inputs['Roughness'].default_value = rough
        if emit:
            p.inputs['Emission Color'].default_value = _linear(h)
            p.inputs['Emission Strength'].default_value = emit
    return cache[key]


class Geometry:
    """Small loft builder. Rings advance along the loft axis counterclockwise."""
    def __init__(self):
        self.v, self.f, self.mats, self.indices, self.smooth = [], [], {}, [], []

    def verts(self, points):
        first = len(self.v)
        self.v.extend(points)
        return list(range(first, len(self.v)))

    def face(self, ids, key, smooth=False):
        self.f.append(ids)
        self.indices.append(self.mats.setdefault(key, len(self.mats)))
        self.smooth.append(smooth)

    def loft(self, rings, key, smooth=False, caps=True):
        first = prev = self.verts(rings[0])
        for i, ring in enumerate(rings[1:]):
            curr = self.verts(ring)
            for j in range(len(curr)):
                mat = key(i, j) if callable(key) else key
                self.face([prev[j-1], prev[j], curr[j], curr[j-1]], mat, smooth)
            prev = curr
        if caps:
            mat = key(0, 0) if callable(key) else key
            self.face(first[::-1], mat)
            self.face(prev, mat)

    def block(self, key, x, y, z, dx, dy, dz, tilt=0., shear=0.):
        rings = [[(x+a*dx/2, y+b*dy/2+shear*a, z+c*dz/2+tilt*a)
                  for b, c in ((-1,-1),(1,-1),(1,1),(-1,1))] for a in (-1,1)]
        self.loft(rings, key)

    def mesh(self, name, cache):
        me = bpy.data.meshes.new("HILO • " + name)
        me.from_pydata(self.v, [], self.f)
        for key in self.mats:
            me.materials.append(material(key, cache))
        me.polygons.foreach_set('material_index', np.asarray(self.indices, dtype=np.int32))
        me.polygons.foreach_set('use_smooth', np.asarray(self.smooth, dtype=bool))
        me.update()
        return me


def shell(vehicle, cache):
    """Single watertight main shell, recessed wheel arches and separate trim."""
    g = Geometry()
    long = vehicle.length / 2
    wide = vehicle.width / 2
    axle = vehicle.wheelbase / 2
    r = vehicle.radius
    suv = vehicle.name.upper().find("SUV") >= 0
    gt = vehicle.name.upper().find("GT") >= 0
    base = .225 if suv else (.14 if gt else .17)
    fender = 2*r + (.19 if suv else .125)
    arch = r + .067
    # Width stations and shoulder heights, with a precise arc above each tire.
    xs = [-long, -long+.07, -long+.20, -axle-.5, -axle, -axle+.55,
          0, axle-.55, axle, axle+.50, long-.16, long-.05, long]
    widths = [.82,.93,.97, .988, 1.,.959, .937, .954, 1., .99,.951,.879,.805]
    heights = [.02,.04,.05,.05,.025,.004,-.03,-.05,-.005,-.05,-.16,-.254,-.27]
    stations = list(xs)
    for x in (-axle, axle):
        stations.extend(x + arch * math.cos(a) for a in np.linspace(0, math.pi, 17))
        stations.extend((x-arch-.015, x+arch+.015))
    rings = []
    for x in sorted(set(round(q, 6) for q in stations)):
        y = wide * np.interp(x, xs, widths)
        z = fender + np.interp(x, xs, heights)
        dist = abs(abs(x) - axle)
        low = r + math.sqrt(max(0., arch**2 - dist**2)) if dist <= arch + 1e-5 else base
        half = [(.56*wide,base), (.602*wide,base+.022), (.61*wide,low+.014),
                (y*.952,low+.002), (y*.987, low+.011), (y, .75*z+.25*low),
                (y*.991,z-.025), (y*.93,z+.001), (y*.81,z+.012), (y*.66,z-.029)]
        rings.append([(x,b,c) for b,c in half] + [(x,-b,c) for b,c in reversed(half)])
    g.loft(rings, lambda i,j: 'Carbon' if j in (1,2,3,17,18,19) else 'Lava', True)
    # Panoramic cockpit loft. Counterclockwise in the YZ plane.
    top = fender + (.75 if suv else .45)
    glass = [
        (-1.42,.70,fender+.048), (-1.35,.72,fender+.086),
        (-.74,.725,top-.038), (-.64,.72,top-.006),
        (-.20,.702,top), (.18,.69,top-.032), (.27,.686,top-.055),
        (.88,.712,fender+.003), (.96,.702,fender-.042),
    ]
    if suv:
        glass = [(-1.93,.77,fender+.087),(-1.86,.78,fender+.21),
                 (-1.61,.76,top-.035),(-1.52,.75,top-.007),(-.33,.75,top),
                 (.35,.73,top-.033),(.43,.73,top-.088),(.98,.75,fender+.01),
                 (1.03,.754,fender-.04)]
    cabin = []
    for x, w, h in glass:
        w *= wide
        cabin.append([(x,b,c) for b,c in [
            (w, fender-.148), (w, fender-.014), (.821*w,h-.045),
            (.76*w,h-.012), (.45*w,h),(0,h+.006),(-.45*w,h),
            (-.76*w,h-.012),(-.821*w,h-.045),(-w, fender-.014),
            (-w, fender-.148)]])
    def canopy(i, j):
        if i in (0, 2, 5, 7) or j in (0, 1, 3, 8, 10):
            return 'Lava'
        return 'Lava' if i in (3,4) and j in (4,5,6,7) else 'Glass'
    g.loft(cabin, canopy, True)
    # Lower aero, grille, light bars, corner intakes and mirrors.
    g.block('Carbon',long-.126,0,base,.294,1.688*wide,.043)
    g.block('Carbon',long+.006,0,base+.148,.033,1.52*wide,.209)
    g.block('Carbon',-long-.009,0,fender-.14,.035,1.60*wide,.178)
    g.block('Tail',-long-.032,0,fender-.109,.012,1.49*wide,.026)
    g.block('Carbon',-long-.012,0,base+.107,.067,1.45*wide,.183)
    g.block('Carbon',long-.007,0,fender-.352,.047,1.51*wide,.079)
    for side in (-1.,1.):
        g.block('LED',long+.021,side*.541*wide,fender-.341,.019,.415*wide,.030)
        g.block('LED',long+.021,side*.657*wide,fender-.389,.019,.125*wide,.018)
        g.block('Lava',long+.028,side*.402*wide,base+.154,.036,.048,.221)
        g.block('Carbon',.57,side*.786*wide,fender+.082,.054,.21*wide,.039)
        g.block('Carbon',.545,side*.893*wide,fender+.117,.104,.159*wide,.071)
        g.block('Lava',.58,side*.893*wide,fender+.146,.067,.153*wide,.039)
        g.block('Carbon',0,side*.927*wide,base+.021,2*(axle-arch-.017),.106,.084)
        g.block('Carbon',-.55,side*.953*wide,.365,.255,.029,.223,.048,-side*.009)
        for j in range(3):
            g.block('Carbon',axle-.075*j,side*.467*wide,fender-.037-j*.006,
                    .04,.222,.019)
    for y in np.linspace(-.60,.60,7):
        g.block('Carbon',-long+.075,y,base+.06,.273,.018,.16)
    if gt:
        for side in (-1,1):
            g.block('Carbon',-long+.316,side*.372,fender+.225,.118,.026,.394)
            g.block('Carbon',-long+.273,side*.92*wide,fender+.441,.303,.026,.144)
        g.block('Carbon',-long+.273,0,fender+.437,.275,1.846*wide,.049,-.021)
        # Narrow twin ivory bands follow the center panels of the body.
        def bands(stations):
            for side in (-1,1):
                ids = [g.verts([(x,side*.018,z+.004),(x,side*.148,z+.004)]) for x,z in stations]
                for a,b in zip(ids,ids[1:]):
                    face = [a[0],b[0],b[1],a[1]]
                    g.face(face if side > 0 else face[::-1], 'Chalk')
        bands([(r[9][0],r[9][2]) for r in rings if r[9][0]>=.94])
        bands([(r[9][0],r[9][2]) for r in rings if r[9][0]<-1.42])
        bands([(r[5][0],r[5][2]) for r in cabin[2:7]])
    return g.mesh('Coachwork', cache)


def tire(radius, width, cache):
    """Axis +Y. Torus-like tire section, annular rim, ten-spoke wheel."""
    g = Geometry()
    angles = np.arange(48) * math.tau / 48

    def turn(profile, mat, caps=True):
        rings = [[(r*radius*math.cos(a), b*width, -r*radius*math.sin(a))
                  for a in angles] for b, r in profile]
        g.loft(rings, mat, True, caps)

    left = [(-y,r) for y,r in reversed(TIRE_PROFILE)]
    turn([(-.49,.74), *left, *TIRE_PROFILE, (.49,.74), (-.49,.74)], 'Rubber', False)
    turn([(-.482,.66),(-.482,.75),(.482,.75),(.482,.66),(-.482,.66)],
         'Alloy', False)
    turn([(-.341,.594),(.341,.594)], 'Carbon')
    turn([(-.350,.551),(.350,.551)], 'Alloy')
    turn([(-.496,.153),(.496,.153)], 'Carbon')
    turn([(-.507,.074),(.507,.074)], 'Bronze')
    for s in (-1,1):
        for a in np.arange(10)*math.tau/10:
            b = s * .435*width
            rings = []
            for d, angle in ((.112, a), (.696,a+.073)):
                rings.append([(radius*(d*math.cos(angle)-z*math.sin(angle)), b+y,
                               radius*(d*math.sin(angle)+z*math.cos(angle)))
                              for y,z in ((-.011,-.034),(.011,-.034),
                                          (.011,.034),(-.011,.034))])
            g.loft(rings, 'Bronze')
    return g.mesh('Tire', cache)


def ribbon(road, race, cache):
    """Banked road with flush markings. Pattern lengths follow distance."""
    g = Geometry()
    tangent, left, up = frame(road)
    xyz = road.xyz
    widths = road.left,road.right
    if not road.closed:
        # Straight visual runouts keep both axles on the preview at entry/exit.
        # These extensions are never fed back into the planner.
        margin = 20
        d = np.arange(1,margin+1)[:,None]
        xyz = np.vstack((xyz[0]-d[::-1]*tangent[0],xyz,xyz[-1]+d*tangent[-1]))
        left,up = [np.pad(x, ((margin,margin),(0,0)),mode='edge') for x in (left,up)]
        widths = tuple(np.pad(x,margin,mode='edge') for x in widths)
    n = len(xyz)
    distance = np.r_[0., np.linalg.norm(np.diff(xyz,axis=0),axis=1).cumsum()]

    def stripe(a,b,z,key,z_end=None):
        low = g.verts(xyz + left*np.broadcast_to(a,n)[:,None] + up*z)
        high = g.verts(xyz + left*np.broadcast_to(b,n)[:,None] +
                       up*(z if z_end is None else z_end))
        for i in range(n if road.closed else n-1):
            color = key(distance[i]) if callable(key) else key
            if color:
                j = (i+1) % n
                g.face([low[i],low[j],high[j],high[i]], color, color == "Asphalt")
    # One wide quad twists over a bank transition. Split laterally as well
    # as longitudinally so the rendered mesh follows the analytic road.
    cols = min(32, max(4,math.ceil(np.max(widths[0]+widths[1])/.6)))
    previous = None
    for lateral in np.linspace(-widths[1],widths[0],cols+1):
        next_col = g.verts(xyz + left*lateral[:,None])
        if previous is not None:
            for i in range(n if road.closed else n-1):
                j=(i+1)%n
                g.face([previous[i],previous[j],next_col[j],next_col[i]],'Asphalt',True)
        previous = next_col
    if not race:
        stripe(-.055,.055,.006,lambda d: 'Chalk' if d % 9 < 3.5 else None)
    for side, width in ((1,widths[0]),(-1,widths[1])):
        def edge(a,b,z,key,dz=0.):
            if side > 0:
                stripe(width+a,width+b,z,key,z+dz)
            else:
                stripe(-width-b,-width-a,z+dz,key,z)
        edge(-.214,-.089,.005,'Chalk')
        if race:
            edge(0,.68,0,lambda d: 'Vermilion' if int(d/2) % 2 else 'Chalk')
        else:
            edge(0,.68,0,'Concrete')
        edge(.68,2.1,0,'Shoulder')
        edge(2.1,2.185,0,'Concrete',.46)
        edge(2.185,2.205,.46,lambda d: 'Vermilion' if d % 30. < 6 else 'Carbon', .10)
        edge(2.205,2.23,.56,'Concrete',.11)
        edge(2.23,2.49,.67,'Concrete')
        edge(2.49,2.60,.67,'Concrete',-1.10)
        edge(.00,2.60,-.43,'Concrete')
    if road.curbs:
        from .surface import add_patches
        add_patches(g,road)
    return g.mesh('Road', cache)
