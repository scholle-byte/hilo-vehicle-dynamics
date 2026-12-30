"""A second clearance check on output poses, independent of the planner bound."""
import numpy as np
from .road import frame


def _dot(x, y):
    return np.einsum('...i,...i->...', x, y)


def axes(samples):
    """First two columns of Rz(yaw) Ry(pitch) Rx(roll), in world coordinates."""
    y, p, r = (samples[k] for k in ('yaw','pitch','roll'))
    cy,sy,cp,sp,cr,sr = np.cos(y),np.sin(y),np.cos(p),np.sin(p),np.cos(r),np.sin(r)
    forward = np.column_stack((cy*cp,sy*cp,-sp))
    left = np.column_stack((cy*sp*sr-sy*cr, sy*sp*sr+cy*cr, cp*sr))
    return forward,left


def footprint(road, vehicle, mode, plan, samples):
    """Project both sides of the footprint at rear, mid and front onto the ribbon.

    Use the plan only to initialize the station search. Reconstruct the vehicle
    axes from exported Euler angles. At open ends extend the terminal tangent.
    This checks sampled poses and lateral clearance, not 3D mesh collisions.
    """
    t,l,_ = frame(road)
    right = np.zeros_like(road.right) if mode=='LEFT' else road.right
    left = np.zeros_like(road.left) if mode=='RIGHT' else road.left
    p = road.xyz
    n = len(p)
    chord = np.diff(np.vstack((plan.xyz,plan.xyz[0])) if road.closed else plan.xyz,axis=0)
    stations = np.r_[0.,np.cumsum(np.linalg.norm(chord,axis=1))]
    roots = np.interp(samples['distance'],stations,np.arange(len(stations)))
    f,b = axes(samples)
    x = vehicle.length*.5*np.array([-1.,-1.,0.,0.,1.,1.])[:,None]
    y = vehicle.width*.5*np.array([-1.,1.]*3)[:,None]
    clearance = np.empty(len(roots))
    for k in range(0,len(roots),4096):
        sl = slice(k,k+4096)
        pts = samples['xyz'][sl,None,:] + x*f[sl,None,:] + y*b[sl,None,:]
        u = np.broadcast_to(roots[sl,None],pts.shape[:2]).copy()
        for iteration in range(8):
            i = np.floor(u).astype(int)
            i = i % n if road.closed else np.clip(i,0,n-2)
            j = (i+1) % n
            q = (u-i) if not road.closed else (u-np.floor(u))
            mix = np.clip(q,0.,1.)[...,None]
            dc = p[j]-p[i]
            rel = pts-(p[i]+q[...,None]*dc)
            tangent = t[i]+mix*(t[j]-t[i])
            residual = _dot(rel,tangent)
            if np.max(abs(residual)) < 1e-5:
                break
            step = _dot(dc,tangent)-_dot(rel,t[j]-t[i])*((q>=0)&(q<=1))
            if np.any(step<=.08):
                raise ValueError('Ambiguous road cross section under vehicle.')
            u += residual/step
        else:
            raise ValueError('Could not project the body onto the road.')
        cross = l[i]+mix*(l[j]-l[i])
        offset = _dot(rel,cross)/np.linalg.norm(cross,axis=-1)
        low = right[i]+mix[...,0]*(right[j]-right[i])
        high = left[i]+mix[...,0]*(left[j]-left[i])
        clearance[sl] = np.min(np.minimum(high-offset,low+offset),axis=1)
    return clearance


def check_motion(road, vehicle, settings, plan, samples):
    """Summarize sampled errors separately from the conservative station limits."""
    gap = footprint(road,vehicle,settings.mode,plan,samples)
    if np.min(gap) < settings.margin-1e-4:
        raise ValueError('An animated body edge crossed the safety margin. Increase the road width.')
    # Blender interpolates the baked Euler angles and Cartesian positions
    # linearly. On tight bends a chord can cross the edge between valid keys.
    mid = {k:.5*(samples[k][1:]+samples[k][:-1])
           for k in ('xyz','distance','yaw','pitch','roll')}
    mid_gap = float(footprint(road,vehicle,settings.mode,plan,mid).min())
    if mid_gap < settings.margin-1e-4:
        raise ValueError('The car cuts a corner between keys. Increase the bake frame rate.')
    t = samples['t']
    a = np.linalg.norm(np.diff(samples['xyz'],axis=0),axis=1)
    ds = np.diff(samples['distance'])
    rel = abs(a-ds)/np.maximum(ds,1.e-5)
    j = int(np.argmin(gap))
    jerk = np.diff(samples['ax'])/np.diff(t)
    return dict(midpoint_gap_m=mid_gap,sampled_gap_m=float(gap[j]), sampled_gap_time=float(t[j]),
                max_chord_error_fraction=float(rel.max()),
                p99_longitudinal_jerk_m_s3=float(np.quantile(abs(jerk),.99)))
