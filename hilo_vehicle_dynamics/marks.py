"""Translate an artist's point on the visible road to stable shot settings."""
import numpy as np
from .dynamics import _Spline
from .road import frame


def locate(road, point):
    """Project a world-space point (metres) onto the continuous road ribbon.

    Returns centreline progression, signed lateral metres and distance from
    the ribbon. A bridge and the surface beneath it are resolved in 3D.
    """
    p = np.asarray(point, dtype=float)
    if p.shape!=(3,) or not np.isfinite(p).all():
        raise ValueError('Place a finite point on the road.')
    xyz = road.xyz
    _, sides, _ = frame(road)
    u = float(np.argmin(np.sum((xyz-p)**2, axis=1)))
    center = _Spline(xyz,road.closed)
    cross = _Spline(sides,road.closed)
    lateral = 0.
    for _ in range(12):
        c, dc = center.evaluate(np.array([u]))
        side, dl = cross.evaluate(np.array([u]))
        err = p-c[0]-lateral*side[0]
        if np.linalg.norm(err)<1.e-7:
            break
        jac = np.column_stack((dc[0]+lateral*dl[0], side[0]))
        step, _, rank, _ = np.linalg.lstsq(jac, err, rcond=None)
        if rank < 2:
            raise ValueError('Road direction is ambiguous under the cursor.')
        u += step[0]
        lateral += step[1]
        if road.closed:
            u %= len(xyz)
        elif u < -.05 or u > len(xyz)-.95:
            raise ValueError('Place the cursor between the start and end of the road.')
        else:
            u = np.clip(u,0.,len(xyz)-1.)
        if np.linalg.norm(step)<1.e-7:
            break
    c = center.evaluate(np.array([u]))[0][0]
    side = cross.evaluate(np.array([u]))[0][0]
    residual = float(np.linalg.norm(p-c-lateral*side))
    edges = [np.interp(u, np.arange(len(a)), a, period=len(a) if road.closed else None)
             for a in (road.left, road.right)]
    if not -edges[1] <= lateral <= edges[0] or residual>.5:
        raise ValueError('Place the 3D cursor on the road, within 0.5 m of its surface.')
    points = np.vstack((xyz,xyz[0])) if road.closed else xyz
    stations = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    fraction = np.interp(u,np.arange(len(stations)),stations)/stations[-1]
    # A cursor at the start/finish line means the first crossing. Tiny
    # negative Newton steps wrap to the last floating-point station.
    if road.closed and (1.-fraction)*stations[-1] < 1.e-4:
        fraction = 0.
    return float(fraction), float(lateral), residual
