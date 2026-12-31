"""A bounded road ribbon. Bank is positive when the left edge rises."""
import numpy as np
from .model import Road


def _unit(a):
    mag = np.linalg.norm(a, axis=1, keepdims=True)
    if np.min(mag) < 1e-8:
        raise ValueError('Undefined road direction. Inspect duplicate points or a vertical tangent.')
    return a / mag


def _derivative(x, closed):
    if closed:
        return (np.roll(x, -1, 0) - np.roll(x, 1, 0)) * .5
    return np.gradient(x, axis=0, edge_order=2)


def frame(road):
    """Return vectorized right-handed road axes (forward, driver left, up)."""
    t = _unit(_derivative(road.xyz, road.closed))
    side = _unit(np.cross([0., 0., 1.], t))
    b = road.bank[:, None]
    left = np.cos(b) * side + np.sin(b) * np.cross(t, side)
    return t, left, np.cross(t, left)


def _smooth(a, sigma, closed):
    k = int(np.ceil(3 * sigma))
    weights = np.exp(-.5 * (np.arange(-k, k+1) / sigma)**2)
    weights /= weights.sum()
    # An odd reflection alone flips the bend outside an open shot.
    if closed:
        pad = np.pad(a, ((k, k), (0, 0)), mode='wrap')
    else:
        pad = np.pad(a, ((k, k), (0, 0)), mode='reflect', reflect_type='odd')
        # Continue endpoint curvature through the ghost samples. For
        # quadratic data, a[j]+a[-j]-2*a[0] = j² times the second difference.
        q = np.arange(1, k+1)[:, None]**2
        pad[:k] += q[::-1] * (a[2]-2*a[1]+a[0])
        pad[-k:] += q * (a[-3]-2*a[-2]+a[-1])
    out = np.stack([np.convolve(row, weights, mode='valid') for row in pad.T], axis=1)
    if not closed:
        # Keep the shot endpoints pinned. Confine the small filter bias
        # correction to the ends, with zero slope and curvature at the join.
        n = min(len(a), 8*k+1)
        u = np.linspace(1., 0., n)[:, None]
        fade = u if n == len(a) else u**3 * (10. - 15.*u + 6.*u**2)
        out[:n] += fade * (a[0]-out[0])
        out[-n:] += fade[::-1] * (a[-1]-out[-1])
    return out


def _arc(x):
    return np.r_[0., np.cumsum(np.linalg.norm(np.diff(x, axis=0), axis=1))]


def make_road(points, width=12., bank=0., closed=False):
    """Resample chord-length Hermite segments. Width and bank can vary per input."""
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < (4 if closed else 2):
        raise ValueError('Supply at least two XYZ points (four on a circuit).')
    w, b = [np.broadcast_to(np.asarray(x, dtype=float), (len(p),)) for x in (width, bank)]
    if not (np.all(np.isfinite(p)) and np.all(np.isfinite(w)) and np.all(np.isfinite(b))):
        raise ValueError('The road has missing or non-finite numbers.')
    if np.any((w < 1.) | (w > 150.)) or np.max(abs(b)) > np.radians(42):
        raise ValueError('Road width must be 1–150 metres and bank within ±42 degrees.')
    if closed and np.linalg.norm(p[0] - p[-1]) < 1e-5:
        if not (np.isclose(w[0],w[-1]) and np.isclose(b[0],b[-1])):
            raise ValueError('Different width or bank at the same circuit seam.')
        p,w,b = p[:-1],w[:-1],b[:-1]
    if closed:
        if len(p)<4:
            raise ValueError('Provide at least four distinct points on a circuit.')
        p,w,b = np.vstack((p,p[0])),np.r_[w,w[0]],np.r_[b,b[0]]
    d = _arc(p)
    if np.any(np.diff(d)<1e-5):
        raise ValueError('Duplicate road point. Merge coincident vertices.')
    if d[-1] < (24. if closed else 10.) or d[-1]>25000.:
        raise ValueError('Check scale. Expected 10 m (24 m for a lap) to 25 km.')
    slope = np.diff(p,axis=0) / np.diff(d)[:,None]
    pairs = np.vstack([slope[-1],slope]) if closed else slope
    if np.any(np.sum(pairs[:-1]*pairs[1:],axis=1)<-.05):
        raise ValueError('Road has a sharp reversal. Supply smoothly spaced bend samples.')
    # Nonuniform central differences for irregularly sampled source curves.
    m = np.gradient(p,d,axis=0)
    if not closed and len(p)>2:
        # One-sided quadratic tangents on the nonuniform chord grid.
        # A secant here can reverse the bend in the last Hermite segment.
        # For a quadratic span the maximum deviation from its chord is
        # h*|m_secant - m_inner|/4. Avoid inventing a sweeping bend from
        # a long straight followed by a short, angled control segment.
        bow = np.diff(d)[[0,-1]] * np.linalg.norm(slope[[0,-1]]-m[[1,-2]], axis=1) / 4.
        if np.any(bow > .25*np.minimum(w[[0,-1]], w[[1,-2]])):
            raise ValueError('Ambiguous road end. Add points near the first or last bend.')
        m[0] = 2*slope[0]-m[1]
        m[-1] = 2*slope[-1]-m[-2]
    if closed:
        first,last = d[1],d[-1]-d[-2]
        m[0]=m[-1]=(slope[-1]*first+slope[0]*last)/(first+last)
    n = max(12, int(np.ceil(d[-1])))
    u = np.linspace(0., d[-1], 3*n+1)
    i = np.clip(np.searchsorted(d,u,side='right')-1,0,len(d)-2)
    h = (d[i+1]-d[i])[:,None]
    q = (u-d[i])[:,None] / h
    dense = (p[i] + q*q*(3-2*q)*(p[i+1]-p[i]) +
             h*q*(1-q)*((1-q)*m[i]-q*m[i+1]))
    a = _arc(dense)
    if np.any(np.diff(a)<1e-6):
        raise ValueError('Collapsed road segment.')
    s = np.linspace(0.,a[-1],n+1)
    xyz = np.stack([np.interp(s,a,row) for row in dense.T], axis=1)
    at = np.interp(s,a,u)
    if closed:
        xyz,at = xyz[:-1],at[:-1]
    # Sub-metre low pass removes tiny vertex jitter without cutting across a turn.
    filtered = _smooth(xyz, .82*n/a[-1], closed)
    if np.max(np.linalg.norm(filtered-xyz, axis=1)) > .13:
        raise ValueError('Abrupt curve or height step. Smooth the input road before baking.')
    half = .5*np.interp(at,d,w)
    road = Road(filtered, half, half.copy(), np.interp(at,d,b), bool(closed))
    t,left,_ = frame(road)
    if np.any(abs(t[:,2])>.50):
        raise ValueError('Grade exceeds 30 degrees. Inspect Z scale and steps.')
    for side in (-1,1):
        edge = filtered + side*half[:,None]*left
        if np.any(np.sum(_derivative(edge,closed)*t,axis=1)<.12):
            raise ValueError('Road folds inside a turn. Reduce the width or increase the radius.')
    return road


def from_strip(vertices, faces):
    """Read paired edges of a single, ordered, one-quad-wide, open road mesh."""
    v = np.asarray(vertices, dtype=float)
    if v.ndim!=2 or v.shape[1]!=3 or len(v)%2 or len(v)<6:
        raise ValueError('Expected paired left/right road vertices.')
    n = len(v)//2
    expected = {tuple(range(j,j+4)) for j in range(0,len(v)-2,2)}
    if len(faces)!=n-1 or {tuple(sorted(face)) for face in faces}!=expected:
        raise ValueError('Use a single open quad strip with consecutive edge pairs.')
    c = (v[::2]+v[1::2])/2
    x = v[::2]-v[1::2]
    t = _unit(_derivative(c,False))
    side = _unit(np.cross([0.,0.,1.],t))
    if (side[0] @ x[0])<0:
        x = -x
    if np.max(abs(np.sum(_unit(x)*t,axis=1)))>.12:
        raise ValueError('Road cross sections are skewed. Use aligned edge pairs.')
    across = np.sum(x*side,axis=1)
    up = np.sum(x*np.cross(t,side),axis=1)
    return make_road(c, np.hypot(across,up), np.arctan2(up,across))


def _integrate(s, heading, z):
    ds = np.diff(s)
    k = (heading[:-1]+heading[1:])*.5
    return np.column_stack((np.r_[0., np.cumsum(ds*np.cos(k))],
                            np.r_[0., np.cumsum(ds*np.sin(k))], z))


def demo(name='CORKSCREW'):
    """Original synthetic fixtures. Dimensions do not represent a surveyed circuit."""
    if name == 'CORKSCREW':
        s = np.arange(341.)
        def bend(mid, length):
            return .5 + .5*np.tanh((s-mid)/length)
        heading = np.radians(-18*bend(55,20)+115*bend(136,16)-102*bend(191,19)+27*bend(280,30))
        z = 2*np.sin(s/56.) - 23*bend(195,68)
        bank = np.radians(-3*np.exp(-((s-136)/25)**2)+4*np.exp(-((s-191)/31)**2))
        return make_road(_integrate(s,heading,z), 12., bank)
    if name == 'COAST':
        s = np.arange(481.)
        heading = .47*np.sin(s/48.) - .28*np.cos(s/27.)
        z = 4.*np.sin(s/83.) - 1.4*np.cos(s/35.)
        return make_road(_integrate(s,heading,z), 8.5, .024*np.sin(s/72))
    if name == 'CIRCUIT':
        u = np.linspace(0.,2*np.pi,400,endpoint=False)
        return make_road(np.column_stack((138*np.cos(u)+17*np.cos(2*u),
                                        75*np.sin(u)+19*np.sin(3*u+.2),
                                        5*np.sin(2*u+.4))), 12., -.045+.045*np.cos(3*u), True)
    raise ValueError('Unknown demo.')
