"""Path-constrained inverse yaw dynamics, small slip, SI units.

The path specifies acceleration at mid-wheelbase. Solve for a transient yaw
response to rear tire compliance, then infer the steering and axle demands
required to hold this path. Infeasible demands must be replanned upstream.
"""

from dataclasses import dataclass
import math
import numpy as np


G = 9.80665


@dataclass(frozen=True)
class Tune:
    mass: float           # kg
    front_share: float    # static fraction
    height: float         # CG above road, m
    gyration: float       # yaw radius of gyration / wheelbase
    front: float          # cornering stiffness / nominal load, 1/rad
    rear: float
    relaxation: float     # lateral force relaxation length, m
    drive_front: float    # fraction of positive longitudinal demand at front


# Generic CGI assumptions only. These are deliberately independent of the
# visible car's branding and mesh dimensions.
TUNES = {
    "GT": Tune(1330., .47, .34, .46, 30., 30., .26, .0),
    "SPORT": Tune(1560., .51, .49, .47, 21., 24., .33, .3),
    "SUV": Tune(2090., .55, .63, .49, 16., 21., .37, .55),
}


def _smooth(x, dt, half_span, closed):
    """Zero-phase conditioning for offline inverse steering."""
    n = max(2, round(half_span / dt))
    w = np.hanning(2*n+1)
    signal = x[:-1] if closed else x
    values = np.convolve(np.pad(signal, n, mode="wrap" if closed else "edge"),
                         w/w.sum(), mode="valid")
    return np.append(values, values[0]) if closed else values


def _deriv(x, dt, closed):
    if not closed:
        return np.gradient(x, dt)
    d = (np.roll(x[:-1], -1)-np.roll(x[:-1], 1)) / (2.*dt)
    return np.append(d, d[0])


def _solve(dt, closed, A, E, K, C, D, rate, gain):
    """Implicit trapezoid for [heading correction, extra yaw, rear force/m].

    x' = -gain * w
    w' = A + E x - K f
    f' = rate * (C * (D w - x) - f)
    Per-sample elimination leaves one scalar division. A closed run uses a
    three-state periodic shooting solve, not a reset at the finish line.
    """
    half = .5 * dt
    c = C * rate * half
    b = half * rate
    single = 1. / (1. + b)
    angle_factor = half * gain
    w_factor = c * (D + angle_factor) * single
    denom = 1. + half * angle_factor * E + half * K * w_factor
    if np.min(denom) < .1:
        raise ValueError("Inverse yaw model ill conditioned. Reduce speed or grade.")
    rows = list(zip(E.tolist(), b.tolist(), c.tolist(), D.tolist(), single.tolist(),
                    w_factor.tolist(), denom.tolist(), A.tolist(), angle_factor.tolist()))

    def integrate(x, w, f, output=None):
        e, h, k, d, _, _, _, a, j = rows[0]
        if output is not None:
            output[0] = x, w, f
        for i in range(1, len(rows)):
            rx = x - j * w
            rw = w + half * (a + e*x - K*f)
            rf = (1.-h)*f + k*(d*w-x)
            e, h, k, d, z, wf, div, a, j = rows[i]
            offset = (rf - k*rx)*z
            w = (rw + half * (a + e*rx - K*offset)) / div
            x = rx - j*w
            f = offset + wf*w
            if output is not None:
                output[i] = x, w, f
        return np.array([x, w, f])

    if closed:
        end = integrate(0., 0., 0.)
        phi = np.column_stack([integrate(*u)-end for u in np.eye(3)])
        try:
            start = np.linalg.solve(np.eye(3)-phi, end)
        except np.linalg.LinAlgError as error:
            raise ValueError("Unable to find periodic tire response.") from error
    else:
        x = -A[0] / (E[0] + K*C[0])
        start = (x, 0., -C[0]*x)
    out = np.empty((len(A), 3))
    integrate(*start, output=out)
    return out.T


def inverse(state, vehicle, dt, closed, suspension=None):
    """Return corrections and diagnostic channels on a fixed time mesh."""
    tune = TUNES.get(vehicle.name.upper(), TUNES["SPORT"])
    # The uncalibrated axle model splits aerodynamic load in proportion
    # to static axle weight, so its resultant acts through the CG.
    mass = tune.mass if suspension is None else suspension.mass
    height = tune.height if suspension is None else suspension.cg
    L = vehicle.wheelbase
    mid = .5*L
    b = tune.front_share * L
    a = L-b
    d = b-mid
    J = (L*tune.gyration)**2 - a*d
    speed = state["speed"]
    beta = state["sideslip"]
    r0 = state["yaw_rate"]
    # Fade out the inverse velocity terms through parking speeds. Apply
    # gravity compensation before turning the course demands into body axes.
    u = np.clip((speed-1.)/3., 0., 1.)
    blend = u*u*(3.-2.*u)
    v = np.maximum(3., speed)
    ca, sa = np.cos(beta), np.sin(beta)
    xx = ca*state["ax"] - sa*state["ay"]
    yy = sa*state["ax"] + ca*state["ay"]
    total = state["normal_g"]*G
    if suspension is not None:
        total = total + suspension.downforce / mass * (speed / (100./3.6))**2
    rear0 = a/L*total + height/L*(xx - d*r0**2)
    rz = np.maximum(.1*G, rear0)
    # A softer effective spring at high utilization models loss of local
    # cornering stiffness. This bounded law has no post-peak branch.
    softness = 1. - .18 * np.minimum(1., state["utilization"])**2
    # A heavily driven axle has less lateral stiffness in reserve. The
    # floor keeps rejected takes diagnosable near full longitudinal traction.
    xr = np.where(xx > 0., (1.-tune.drive_front)*xx, xx*rz/np.maximum(G*.1,total))
    combined_r = np.sqrt(1.-.45*np.minimum(1., (xr/(vehicle.mu*rz))**2))
    cr = tune.rear * (a/L*G)**.15 * rz**.85 * softness * combined_r
    D = mid / (v*np.maximum(ca, .7))
    lag = v / tune.relaxation
    rdot = _deriv(r0, dt, closed)
    A = (a/J*yy - rdot)*blend
    E = a/J*xx*blend
    K = L/J
    gain = speed / v
    x, w, force = _solve(dt, closed, A, E, K, cr, D, lag, gain)
    correction = x
    # The low-speed state w is scaled by gain. This freezes the heading
    # at a standstill while keeping the velocity-normalized yaw finite.
    yaw_acc = rdot + gain*(A + E*x - K*force) + _deriv(gain,dt,closed)*w
    yaw = r0 + gain*w
    # Keep axle demands unbounded so a caller can replan a failed take.
    longitudinal = xx - yy*correction - d*yaw**2
    lateral = yy + xx*correction
    load_front = (b*total - height*longitudinal)/L
    load_rear = total-load_front
    fz = np.maximum(.05*G, load_front)
    rz = np.maximum(.05*G, load_rear)
    drive_share = np.where(longitudinal > 0., tune.drive_front, fz/(fz+rz))
    fxf = drive_share*longitudinal
    fxr = longitudinal-fxf
    fyr = (a*lateral-J*yaw_acc)/L
    fyf = lateral + d*yaw_acc - fyr
    demand_f = np.hypot(fxf, fyf)/(vehicle.mu*fz)
    demand_r = np.hypot(fxr, fyr)/(vehicle.mu*rz)

    # Invert the front tire response including the force needed to build
    # lateral load over the relaxation length. Resolve the steer-axis rotation.
    q = np.sin(beta)/mid + w / v
    xvel, yvel = np.cos(beta+correction), np.sin(beta+correction)
    geometric = np.arctan2(yvel + mid*q, xvel)
    rear = np.arctan2(mid*q-yvel, xvel)
    combined_f = np.sqrt(1.-.45*np.minimum(1., (fxf/(vehicle.mu*fz))**2))
    cf = tune.front * (b/L*G)**.15 * fz**.85 * softness * combined_f
    alpha = np.zeros_like(geometric)
    for _ in range(3):
        delta = geometric + alpha
        target = fyf*np.cos(delta) - fxf*np.sin(delta)
        request = _smooth(target, dt, .055, closed)
        alpha = (request + _deriv(request, dt, closed)/lag) / cf * blend
        alpha = _smooth(alpha, dt, .045, closed)
    maximum = math.radians(8.)
    bad = ((np.maximum(demand_f, demand_r) > 1.00001) |
           (np.minimum(load_front, load_rear) <= .05*G) |
           (np.maximum(abs(alpha), abs(rear)) > maximum) |
           (abs(correction) > maximum))
    return dict(_correction=correction, _dyaw=w,
                tire_slip_front=alpha, tire_slip_rear=rear,
                load_front=load_front*mass, load_rear=load_rear*mass,
                force_x_front=fxf*mass, force_x_rear=fxr*mass,
                force_y_front=fyf*mass, force_y_rear=fyr*mass,
                demand_front=demand_f, demand_rear=demand_r, tire_limited=bad.astype(float))


def apply(state, path, response):
    """Rotate the root, update steering and project velocity onto wheel planes."""
    correction = response["_correction"]
    state["sideslip"] += correction
    q = np.sin(state["sideslip"]-correction)/path.halfbase + (
        response["_dyaw"]/np.maximum(3., state["speed"]))
    state["yaw_rate"] = q*state["speed"]
    ca, sa = np.cos(correction)[:, None], np.sin(correction)[:, None]
    forward = ca*state["_forward"] - sa*state["_left"]
    left = np.cross(state["_up"], forward)
    state["_forward"], state["_left"] = forward, left
    state["yaw"] = np.arctan2(forward[:, 1], forward[:, 0])
    state["pitch"] = -np.arcsin(np.clip(forward[:, 2], -1., 1.))
    state["roll"] = np.arctan2(left[:, 2], state["_up"][:, 2])
    s, c = np.sin(state["sideslip"]), np.cos(state["sideslip"])
    fwd = c[:, None] - q[:, None] * path.wheel_y
    lat = s + q*path.halfbase
    steer = state["steer"][:, :2]
    steer[:] = (np.arctan2(lat[:, None], fwd[:, :2]) +
                response["tire_slip_front"][:, None])
    fwd[:, :2] = fwd[:, :2]*np.cos(steer) + lat[:, None]*np.sin(steer)
    state["_spin_per_m"] = fwd / path.radii
    state.update({k: v for k,v in response.items() if not k.startswith("_")})
    state["tire_limited"] = (state["tire_limited"] > 0.).astype(float)
