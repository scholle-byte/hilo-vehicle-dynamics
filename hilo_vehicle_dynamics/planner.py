"""Distance-domain line search and a quasi-steady 3-D point-mass speed planner.

Inputs use SI units. The optimization is local. It compares travel times of
feasible candidates, without claiming minimum lap time or tyre calibration.
"""
from dataclasses import replace
import numpy as np

from .model import Plan, Road, Settings, Vehicle
from .road import frame
from .dynamics import bicycle, _geometry, _Spline, _Trajectory

G = 9.80665


def _dot(a, b):
    return np.einsum("...i,...i->...", a, b)


def _norm(a):
    return np.sqrt(_dot(a, a))


def _blur(a, radius, loop):
    """Zero-phase Hann filter. The seam of a closed circuit is interior."""
    if radius <= 1:
        return a.copy()
    w = np.hanning(2 * radius + 1)
    pad = np.pad(a, radius, mode='wrap' if loop else 'edge')
    return np.convolve(pad, w / w.sum(), mode='valid')


def _polish(xyz, left, radius, loop):
    # Correct only the component normal to the road centerline. Two zero-
    # phase passes cancel the leading curvature bias of a smoothing filter.
    def delta(a):
        if not loop:
            # Quadratic continuation avoids injecting a false straight at
            # open segment ends, even when the shot starts midway through a bend.
            w = min(radius, (len(a)-1)//2)
            loc = np.arange(2*radius, 0, -1)
            def extend(b):
                f = b[2*w] - 2*b[w] + b[0]
                u = loc / w
                return b[0] - u*(b[w]-b[0]) + .5*u*(1+u)*f
            a = np.r_[extend(a), a, extend(a[::-1])[::-1]]
        high = a - _blur(a, radius, loop)
        delta = _blur(high, radius, loop) - high
        return delta if loop else delta[2*radius:-2*radius]

    return _dot(np.column_stack([delta(a) for a in xyz.T]), left)


def _smooth_speed(x, ds, loop, cap):
    """Bound changes of longitudinal acceleration in distance, not frames.

    With x = v² we have ax = x'/2. Take the lower envelope of parabolas
    through (s_i, x_i) to round valleys, then a lower convex hull after
    adding k*s²/2 to round peaks. Both operations only *reduce* speed.
    The gain k is fixed over a take to avoid jerk where the budget changes.
    This is a soft target. The feasibility projection, clipping near a stop
    and grade gradients may exceed it. Do not equate it with peak frame jerk.
    """
    top = max(np.sqrt(np.max(x)), 1.)
    k = 2 * cap / top
    reach = 10 if cap <= 6 else 40  # shorter braking envelope in lane modes
    width = min(len(x)-1, int(np.ceil(reach / (k*np.mean(ds))))+3)
    if loop:
        x = np.pad(x, width, mode='wrap')
        ds = np.pad(ds, width, mode='wrap')
    s = np.r_[0., np.cumsum(ds[:-1])]
    slope = np.gradient(x, s)
    g = _blur(slope, max(2, round(.35*width)), False)
    # A tangent is useful on long braking ramps. Dampen it near a local
    # minimum to avoid crossing zero; allow takeoff from rest on open ends.
    bound = np.sqrt(1.7 * k * x)
    if cap > 6:
        # Keep a steep incoming braking slope from pulling the entire
        # outgoing profile below a hard local speed bottleneck.
        local = np.lib.stride_tricks.sliding_window_view(
            np.pad(x, width, mode='edge'), 2*width+1).min(axis=1)
        bound = np.minimum(bound, np.sqrt(2*k*(x-local)))
    if not loop:
        g = np.where((g > 0) & (s < g/k), g, np.minimum(g, bound))
        g = np.where((g < 0) & (s[-1]-s < -g/k), g, np.maximum(g, -bound))
    else:
        g = np.clip(g, -bound, bound)
    # All parabolas share curvature k. Subtract the common quadratic,
    # take the lower hull of the tangent lines, then restore the quadratic.
    # This avoids a Python loop over every station in the look-ahead window.
    bias = .5*k*s*s
    m = g - k*s
    intercept = x - g*s + bias
    nodes = np.lexsort((intercept, -m))
    nodes = nodes[np.r_[True, np.diff(m[nodes]) < -1e-12]]
    while True:
        transition = np.diff(intercept[nodes]) / -np.diff(m[nodes])
        bad = np.diff(transition) <= 0.
        if not bad.any():
            break
        nodes = nodes[np.r_[True, ~bad, True]]
    source = nodes[np.searchsorted(transition, s)]
    d = s - s[source]
    y = np.minimum(x, x[source] + g[source]*d + .5*k*d*d)
    h = y + bias
    nodes = np.arange(len(s))
    while len(nodes) > 2:
        m = np.diff(h[nodes]) / np.diff(s[nodes])
        bad = np.diff(m) < 0.
        if not bad.any():
            break
        nodes = nodes[np.r_[True, ~bad, True]]
    y = np.clip(np.interp(s, s[nodes], h[nodes]) - bias, .55*x, x)
    return y[width:-width] if loop else y


def _seed(kappa, ds, bound, loop, span=10.):
    """Projected cubic B-spline solve for a low-curvature starting line.

    Small-offset approximation: k_new ~ k + d'' + k² d. A slight penalty
    on slope and displacement discourages unnecessary weaving on straights.
    The actual (nonlinear) geometry is recomputed for every trial below.
    """
    s = np.r_[0., np.cumsum(ds[:-1])]
    n = max(4, round(ds.sum() / span))
    h = ds.sum() / n
    u = s / h
    knot = np.floor(u).astype(int)
    t = u - knot
    idx = knot[:, None] + np.arange(-1, 3)
    idx = idx % n if loop else np.clip(idx, 0, n)
    cols = n if loop else n + 1
    # Cubic cardinal basis and first two derivatives per metre.
    B = np.column_stack(((1-t)**3, 4-6*t*t+3*t**3,
                         1+3*t+3*t*t-3*t**3, t**3)) / 6.
    D = np.column_stack((-(1-t)**2, 3*t*t-4*t, 1+2*t-3*t*t, t*t)) / (2*h)
    DD = np.column_stack((1-t, 3*t-2, 1-3*t, t)) / h**2
    M = DD + kappa[:, None]**2 * B

    def scatter(a):
        return np.bincount(idx.ravel(), weights=a.ravel(), minlength=cols)

    # Matrix-free projected accelerated gradient, O(n) memory even on long laps.
    # A row-sum bound on the Hessian fixes the step without a dense eigensolve.
    H = (M, D / 38., B / 30.**2)
    L = max(1e-10, max(scatter(sum(abs(x) * abs(x).sum(axis=1)[:, None] for x in H))))
    rhs = scatter(M * kappa[:, None])
    x = y = np.zeros(cols)
    for it in range(72):
        z = y[idx]
        grad = rhs + scatter(sum(r * _dot(r, z)[:, None] for r in H))
        new = np.clip(y - grad / L, -bound, bound)
        y = new + it / (it + 3.) * (new - x)
        x = new
    return _dot(B, x[idx])


def _envelope(sq, forward, backward, loop):
    """Forward/backward sweeps in v². Each segment supplies nonnegative
    allowances in m²/s². Prefix minima propagate braking across the lap seam.
    """
    def sweep(x, limit):
        path = np.r_[0., np.cumsum(limit[:-1])]
        start = x - path
        out = np.minimum.accumulate(start)
        if loop:
            out = np.minimum(out, start.min() + path[-1] + limit[-1])
        return np.maximum(out + path, 0.)

    reverse = np.r_[backward[-2::-1], backward[-1]]
    return np.minimum(sq, sweep(sweep(sq, forward)[::-1], reverse)[::-1])


def _speed(geometry, beta, v, config, loop, local=None):
    ds, tangent, left, up, ky, kz = geometry
    street = config.mode in ('LEFT', 'RIGHT')
    # Restrict the inside front wheel's Ackermann angle and angular rate.
    half = .5 * v.wheelbase
    if np.max(abs(half * ky)) >= 1:
        raise ValueError("Curve is too tight for this wheelbase.")
    kr = np.tan(beta) / half
    front_track = v.axles[0][0] if v.axles is not None else v.track
    steer = np.arctan2(v.wheelbase * kr, 1 - .5 * front_track * abs(kr))
    if np.max(abs(steer)) > v.steer_limit:
        raise ValueError("Path exceeds the inside front wheel steering limit.")
    steer_delta = abs(np.roll(steer, -1) - steer)
    if not loop:
        steer_delta[-1] = 0.
    rate_limit = np.where(steer_delta > 1e-8,
                          .92 * v.steer_rate * ds / np.maximum(steer_delta, 1e-8),
                          np.inf)
    speed = np.minimum(min(v.vmax, config.speed_kmh / 3.6),
                       np.minimum(rate_limit, np.roll(rate_limit, 1)))

    # At a station tyre accelerations are ax + gx, ky*v² + gy. Normal
    # support per mass is gz + kz*v², with less grip over the top of a crest.
    # Solve the constant-speed force circle as a quadratic in x = v².
    gx, gy, gz = (G * e[:, 2] for e in (tangent, left, up))
    mu = config.pace * v.mu
    if local is not None:
        # Keep vehicle friction physical. Only the budget used to choose
        # speed is derated; utilization below is relative to the real mu.
        pace, speed_bound = local
        mu = pace * v.mu
        speed = np.minimum(speed, speed_bound)
    m = .965 * mu
    aa = ky**2 - (m*kz)**2
    bb = 2 * (ky*gy - m*m*gz*kz)
    longitudinal = abs(gx)
    # Reserve room for comfort braking even when a lane bends over a crest.
    if street:
        excess = np.sqrt(np.maximum(0., (m * gz)**2 - gy**2)) - longitudinal
        longitudinal += np.minimum(3.6 * config.pace, np.maximum(0., .6*excess))
    cc = longitudinal**2 + gy**2 - (m*gz)**2
    if np.any(cc >= 0):
        raise ValueError("Grade or banking exceeds the available grip at this pace.")
    if np.any(gx >= v.accel) or np.any(-gx >= v.brake):
        raise ValueError("The grade exceeds this vehicle's drive or brake envelope.")
    # Keep a normal-load reserve and cap modeled compression at 1.65 g.
    sq = np.minimum(speed**2, (.83 * gz) / np.maximum(-kz, 1e-9))
    sq = np.minimum(sq, (1.65 * G - gz) / np.maximum(kz, 1e-9))
    exceeds = (aa * sq + bb) * sq + cc > 0
    discriminant = np.maximum(0., bb*bb - 4*aa*cc)
    sq[exceeds] = (-2*cc / np.maximum(1e-20, bb + np.sqrt(discriminant)))[exceeds]
    # Generic constant-force / constant-power approximation beyond 24 m/s.
    power = v.accel * 24.
    sq = np.minimum(sq, (power / np.maximum(gx, 1e-8))**2)
    if not loop:
        for i, cap in ((0, config.start_kmh), (-1, config.end_kmh)):
            if cap is not None:
                sq[i] = min(sq[i], (cap / 3.6)**2)

    def sweep(x, friction=True, bounds=None):
        drive = np.minimum(v.accel, power / np.sqrt(np.maximum(x, 1.)))
        if friction:
            reserve = np.sqrt(np.maximum(0., (mu * (gz + x*kz))**2 - (gy + x*ky)**2))
        else:
            reserve = np.inf
        # The edge acceleration must be feasible at BOTH endpoint samples.
        a = np.maximum(0., np.minimum(drive, reserve) - gx)
        b = np.maximum(0., np.minimum(v.brake, reserve) + gx)
        if street:
            a = np.minimum(a, 2.5 * config.pace)
            b = np.minimum(b, 3.6 * config.pace)
        return _envelope(x if bounds is None else bounds, 2 * ds * np.minimum(a, np.roll(a, -1)),
                         2 * ds * np.minimum(b, np.roll(b, -1)), loop)

    caps = sq
    sq = sweep(sq, False)
    if not street:
        # A speed cap is only an upper bound. Recompute the power and grip
        # left over at the speeds the car can reach before the corner. Blend
        # the updates so the next acceleration run can recover unused grip.
        for _ in range(6):
            sq = .4*sq + .6*sweep(sq, bounds=caps)
    for it in range(11):
        y = sweep(sq)
        soften = it < (9 if street else 4)
        if not street and 4 <= it < 6:
            gradient = (np.roll(y, -1) - y) / np.maximum(ds, 1.e-9)
            turns = abs(gradient - np.roll(gradient,1))
            if not loop:
                turns[[0,-1]] = 0.
            jerk = turns * np.sqrt(y) / (ds + np.roll(ds,1))
            soften = jerk.max() > 30.
        if soften:
            # Round brake/drive transitions for CGI, then project back into
            # the feasible set to preserve all speed, force and endpoint caps.
            y = _smooth_speed(y, ds, loop, 3. if street else 26.)
        elif np.max(abs(sq - y)) < 1e-7:
            sq = y
            break
        sq = y
    speed = np.sqrt(sq)
    total_speed = speed + np.roll(speed, -1)
    if np.any((total_speed < 1e-5) & (ds > 0.)):
        raise ValueError("No feasible speed between two successive stations.")
    ax = (np.roll(sq, -1) - sq) / (2*np.maximum(ds, 1e-9))
    before = np.roll(ax, 1)
    if not loop:
        before[0] = ax[0]
        ax[-1] = before[-1]
    longitudinal = np.maximum(abs(ax + gx), abs(before + gx))
    utilization = np.hypot(longitudinal, ky * sq + gy) / (v.mu * (gz + kz * sq))
    if np.max(utilization) > config.pace + 1e-5:
        raise ValueError("Combined grip envelope failed to converge.")
    duration = float(np.sum(2 * ds / np.maximum(total_speed, 1e-9)))
    return duration, speed, utilization


def adjust_local(road, vehicle, config, p, audit, prior=None):
    """Feed sampled inverse axle/rate violations back to spatial constraints.

    Retain the winning geometry and mark. Deposit each violation onto the
    two stations bracketing its arc length. Two linear sweeps taper the
    restriction in distance rather than in camera frames. For a closed lap
    pad by a full period to give the seam identical treatment. Recompute
    both acceleration and braking, never clip the final speed or yaw keys.
    """
    loop = road.closed
    geo = _geometry(p.xyz, frame(road)[1], loop)
    ds = geo[0]
    beta = bicycle(geo[4], ds if loop else ds[:-1], vehicle.wheelbase, loop)
    station = np.r_[0., np.cumsum(ds)]
    idx = np.clip(np.searchsorted(station, audit['distance']) - 1, 0,
                  len(ds) - (1 if loop else 2))
    ratio = np.maximum(audit['demand_front'], audit['demand_rear'])
    load = np.where(audit['tire_limited'] > 0., np.maximum(ratio, 1.01), 0.)
    steering = abs(audit['steer']).max(axis=1)/vehicle.steer_limit
    rate = abs(np.diff(audit['steer'], axis=0)).max(axis=1)
    rate /= np.diff(audit['t'])*vehicle.steer_rate
    rate = np.maximum(np.r_[0., rate], np.r_[rate, 0.])
    control = np.maximum(steering, rate/.98)
    control = np.where(control>1., control, 0.)
    # A speed-limited straight may be insensitive to a lower grip budget.
    # Impose an explicit local speed limit for steering and repeated overload.
    overload = np.clip(1.-.955/np.maximum(load,.955), 0., .24)
    slow = np.clip(1.-.94/np.maximum(control,.94), 0., .25)
    if prior is not None:
        slow = np.maximum(slow, .55*overload)

    def spread(values, gradient):
        limits = np.zeros(len(ds))
        np.maximum.at(limits, idx, values)
        np.maximum.at(limits, (idx+1) % len(ds), values)
        if loop:
            limits = np.tile(limits, 3)
            x = np.r_[0.,np.cumsum(np.tile(ds,3)[:-1])]
        else:
            x = station[:-1]
        left = np.maximum.accumulate(limits + gradient*x) - gradient*x
        right = np.maximum.accumulate((limits - gradient*x)[::-1])[::-1] + gradient*x
        out = np.maximum(left, right)
        return out[len(ds):2*len(ds)] if loop else out

    if prior is None:
        prior = (np.full(len(ds), config.pace), np.full(len(ds), np.inf))
    pace = np.maximum(.3, prior[0]*(1.-spread(overload,.014)))
    cut = spread(slow,.016)
    bound = np.where(cut>1.e-6, np.minimum(prior[1],p.speed*(1.-cut)), prior[1])
    local = (pace,bound)
    duration, speed, utilization = _speed(geo, beta, vehicle, config, loop, local)
    label = p.label if p.label.startswith('Local · ') else 'Local · ' + p.label
    # Initial search times used the pre-audit constraints. They are no
    # longer feasible comparisons. Prior times remain in the audit report.
    return replace(p, speed=speed, utilization=utilization, label=label,
                   candidates={label: duration}), local


def _footprint(road, tangent, cross, vehicle, lo, hi):
    """Conservative local support function for an oriented rectangle.

    Shrink against narrow sections within reach. Reserve extra clearance
    for the road bending away from the rectangle's tangent overhang.
    This is a sampled ribbon check, not a continuous mesh collision test.
    """
    half_w = .5 * vehicle.width
    half_l = .5 * vehicle.length
    steps = _norm(np.diff(road.xyz, axis=0))
    reach = np.hypot(half_l, half_w)
    radius = int(np.ceil(1.5 * reach / steps.min()))
    if radius > 1000:
        raise ValueError("Resample path and check scene scale in metres.")
    bend = _norm(np.diff(tangent, axis=0)) / steps
    if road.closed:
        k = _norm(tangent[-1] - tangent[0]) / _norm(road.xyz[-1] - road.xyz[0])
        bend = np.r_[bend, k]
    else:
        bend = np.r_[bend, bend[-1]]

    def window(x):
        pad = np.pad(x, radius, mode='wrap' if road.closed else 'edge')
        return np.lib.stride_tricks.sliding_window_view(pad, 2 * radius + 1)

    lower = window(lo).max(axis=1)
    upper = window(hi).min(axis=1)
    bend = window(bend).max(axis=1)

    def evaluate(offset, geometry, beta):
        _, forward, left, _, _, _ = geometry
        c, s = np.cos(beta)[:, None], np.sin(beta)[:, None]
        body_x = c*forward - s*left
        body_y = s*forward + c*left
        extent = half_l * abs(_dot(body_x, cross)) + half_w * abs(_dot(body_y, cross))
        # Local parallel-curve radius correction for the inside of a turn.
        den = 1 - bend * (abs(offset) + extent)
        if np.any(den < .45):
            raise ValueError("Path too close to a local road-normal intersection.")
        sagitta = .5 * reach**2 * bend / den
        return np.minimum(offset - lower, upper - offset) - extent - sagitta - .025

    return evaluate


def mark_location(road, mark_at):
    """Continuous road station at a fraction of 3D centreline length.

    On a circuit, 0 and 1 address the same place at opposite ends of a lap.
    """
    if not 0 <= mark_at <= 1:
        raise ValueError("Camera mark position must be within 0–100% of the road.")
    points = np.vstack((road.xyz, road.xyz[0])) if road.closed else road.xyz
    length = np.r_[0., np.cumsum(_norm(np.diff(points, axis=0)))]
    return float(np.interp(mark_at * length[-1], length, np.arange(len(length))))


def mark_value(road, offset, mark_at):
    """Signed bank-relative metres, using playback's continuous station spline."""
    u = mark_location(road, mark_at)
    value, _ = _Spline(offset[:, None], road.closed).evaluate(np.array([u]))
    return float(value[0, 0])


def mark_time(road, vehicle, plan, mark_at):
    """Time when the midpoint between axles crosses the chosen road section."""
    u = mark_location(road, mark_at)
    if mark_at in (0., 1.):
        return float(mark_at * plan.candidates[plan.label])
    drive = _Trajectory(road, vehicle, plan)
    i = min(int(u), len(drive.times)-2)
    low, high = drive.times[i:i+2]
    # Invert the same metric correction as playback, independent of render FPS.
    for _ in range(35):
        mid = .5 * (low + high)
        if drive.state(np.array([mid]))['_u'][0] < u:
            low = mid
        else:
            high = mid
    return float(.5 * (low + high))


def _mark(road, config, ds, target):
    """Project any line onto a lateral mark through a smooth spatial basis.

    The spline ordinate is a linear functional. Evaluate it once on a local
    identity matrix, including all 32 derivative iterations and neighbours.
    A periodic extension keeps the join as smooth as the rest of the circuit.
    """
    u = mark_location(road, config.mark_at)
    i = int(u)
    n = len(ds)
    left, right = i - 36, i + 38
    if not road.closed:
        left, right = max(0, left), min(n, right)
    idx = np.arange(left, right) % n
    weights = _Spline(np.eye(len(idx)), False).evaluate(np.array([u - left]))[0][0]
    distance = np.r_[0., np.cumsum(ds[:-1])] - config.mark_at * ds.sum()
    if road.closed:
        # Chord on a circle has no cusp at the far end after squaring.
        distance = np.sin(np.pi * distance / ds.sum()) * ds.sum() / np.pi

    def value(x):
        return float(weights @ x[idx])

    def project(x, radius):
        bump = np.exp(-.5 * (distance / radius)**2)
        bump /= value(bump)
        return x + (target - value(x)) * bump, target * bump

    return value, project


def _validate(road, v, config):
    if config.mark_at is not None:
        if config.mode != 'RACE':
            raise ValueError("Camera marks require RACE mode.")
        if not (0 <= config.mark_at <= 1 and np.isfinite(config.mark_offset)
                and 0 <= config.mark_tolerance < np.inf):
            raise ValueError("Use a camera mark at 0–100%, finite offset and nonnegative tolerance.")
    if config.mode not in ('LEFT', 'RIGHT', 'RACE', 'CENTER'):
        raise ValueError("Choose RACE, CENTER, RIGHT or LEFT.")
    if not .3 <= config.pace <= 1 or not 0 <= config.margin < np.inf:
        raise ValueError("Pace must be 0.3–1 and margin nonnegative.")
    if not 0 < config.speed_kmh < np.inf:
        raise ValueError("Specify a positive finite speed cap.")
    for cap in (config.start_kmh, config.end_kmh):
        if cap is not None and (road.closed or not 0 <= cap < np.inf):
            raise ValueError("Endpoint caps must be nonnegative and only apply to open roads.")
    if not all(0 < x < np.inf for x in (v.width, v.length, v.wheelbase, v.track, v.mu,
                                        v.accel, v.brake, v.vmax, v.steer_limit, v.steer_rate)):
        raise ValueError("Invalid vehicle dimensions or limits.")
    n = len(road.xyz)
    if n < 12 or road.xyz.shape != (n, 3) or not np.isfinite(road.xyz).all():
        raise ValueError("Provide at least 12 finite 3D road samples.")
    for a in (road.bank, road.left, road.right):
        if a.shape != (n,) or not np.isfinite(a).all():
            raise ValueError("Road widths and bank must be finite per station.")
    if min(np.min(road.left), np.min(road.right)) <= 0:
        raise ValueError("Left and right road widths must be positive.")


def plan(road: Road, vehicle: Vehicle, settings: Settings) -> Plan:
    """Choose the quickest admissible line, or follow a designated lane.

    The caller supplies the effective tyre coefficient in vehicle.mu.
    api.run applies Settings.grip to the selected base profile before entry.
    """
    _validate(road, vehicle, settings)
    if settings.mark_at is None:
        return _search(road, vehicle, settings, None)
    # Aim for the requested value first. Only use the stated tolerance if no
    # tested line can hit the exact offset while respecting the vehicle limits.
    target = settings.mark_offset
    near = np.sign(target) * max(0., abs(target) - settings.mark_tolerance)
    for goal in dict.fromkeys((target, .5*target + .5*near, near)):
        if goal > max(road.left) or -goal > max(road.right):
            continue
        try:
            result = _search(road, vehicle, settings, goal)
        except ValueError:
            continue
        actual = mark_value(road, result.offset, settings.mark_at)
        if abs(actual - target) <= settings.mark_tolerance + 1e-8:
            return result
    raise ValueError("No feasible line through the camera mark. Move the mark inward "
                     "or increase the tolerance and check the road and vehicle limits.")


def _search(road, vehicle, settings, target):
    loop = road.closed
    t, l, _ = frame(road)
    ds, _, _, _, kappa, _ = _geometry(road.xyz, l, loop)
    step = ds.mean()
    zero = np.zeros_like(ds)
    lo = zero if settings.mode == 'LEFT' else -road.right
    hi = zero if settings.mode == 'RIGHT' else road.left
    space = (hi - lo - vehicle.width) / 2 - settings.margin
    if space.min() <= 0.:
        raise ValueError("Road or chosen lane too narrow for vehicle and margin.")
    clearance = _footprint(road, t, l, vehicle, lo, hi)
    times = {}
    winner = None
    issues = []

    if target is not None:
        mark, project = _mark(road, settings, ds, target)

    def attempt(label, offset, fit=False, radius=23.):
        nonlocal winner
        try:
            if fit:
                offset = offset + _polish(road.xyz + l*offset[:, None], l, round(7/step), loop)
            anchor = 0.
            if target is not None:
                label = 'Mark · ' + label
                offset, anchor = project(offset, radius)
            for _ in range(4):
                xyz = road.xyz + l * offset[:, None]
                geo = _geometry(xyz, l, loop)
                beta = bicycle(geo[4], geo[0] if loop else geo[0][:-1],
                               vehicle.wheelbase, loop)
                gap = clearance(offset, geo, beta)
                deficit = settings.margin - gap.min()
                if deficit <= 0:
                    break
                if not fit:
                    raise ValueError("Body clearance falls below the requested margin.")
                # Scale in one piece. Pointwise clipping creates steering kinks.
                amplitude = max(abs(offset).max(), .01)
                offset = anchor + (offset - anchor) * max(.2, 1 - 1.15*(deficit + .025) / amplitude)
            else:
                raise ValueError("Unable to keep the vehicle footprint in bounds.")
            if target is not None and abs(mark(offset) - target) > 1e-8:
                raise ValueError("Camera mark missed after checking the body envelope.")
            duration, speed, utilization = _speed(geo, beta, vehicle, settings, loop)
        except ValueError as exc:
            issues.append(str(exc))
            return
        times[label] = duration
        if winner is None or duration < times[winner.label] - 1e-6:
            winner = Plan(xyz, offset, speed, geo[4], gap, utilization, label, times)

    if settings.mode in ('LEFT', 'RIGHT'):
        middle = (lo + hi) / 2
        attempt(settings.mode.title() + ' lane', _blur(middle, round(7 / step), loop))
    elif target is None:
        attempt('Center', zero)
    else:
        attempt('Parallel', zero+target)
        attempt('Approach', zero)
        attempt('Wide approach', zero, radius=42.)
        attempt('Short approach', zero, radius=13.)

    if settings.mode == 'RACE':
        limit = float(np.median(space)) * .96
        base = _seed(kappa, ds, limit, loop)
        if abs(base).max() > .001:
            attempt('Low curvature', base, True)
            if target is not None:
                attempt('Early setup', base, True, 38.)
                attempt('Late setup', base, True, 15.)
            # On long constant-radius turns a short inside line can win
            # even if it carries less speed than a wide, low-curvature arc.
            short = _blur(np.tanh(kappa * 280), round(21 / step), loop)
            attempt('Inside', limit * short, True)
            attempt('Reduced width', base * .72, True)
            attempt('Long arc', _seed(kappa, ds, limit, loop, span=16.), True)
            s = np.r_[0., np.cumsum(ds[:-1])]
            period = ds.sum() if loop else None
            for label, shift in [('Late apex', 2.), ('Early apex', -2.)]:
                attempt(label, np.interp(s - shift, s, base, period=period), True)

            def refine(weights, fine):
                # Search one bend at a time. The odd perturbation advances
                # or delays the apex. The even one tightens or widens it.
                count, spacing, floor = (2, 30, 1.e-6) if fine else (6, 38, .002)
                label = 'Exit' if fine else 'Refine'
                step_size = min(.55, limit*.22) if fine else min(1.1, limit*.35)
                for j in range(count):
                    i = int(np.argmax(weights))
                    if weights[i] < floor:
                        break
                    d = s - s[i]
                    if loop:
                        d = (d + period / 2) % period - period / 2
                    weights[abs(d) < spacing] = 0.
                    if fine:
                        span = np.clip(winner.speed[i] * .58, 9., 19.)
                    else:
                        span = np.clip(1 / max(.001, abs(kappa[i])) * .4, 12., 32.)
                    if loop:
                        phase = d * (2*np.pi / period)
                        x = np.sin(phase/2) * period / (np.pi*span)
                        y = np.sin(phase) * period / (2*np.pi*span)
                    else:
                        x = y = d / span
                    bump = np.exp(-.5 * x*x)
                    prior = winner.offset
                    for k, shift in enumerate((bump, -bump, y*bump, -y*bump)):
                        trial = prior + step_size * shift
                        attempt(f'{label} {j+1}.{k+1}', trial, True)

            if winner is not None:
                refine(_blur(abs(kappa), round(10 / step), loop), False)
                # Revisit two high-curvature bottlenecks identified by the
                # resulting speeds. Every trial recomputes all braking zones.
                weights = _blur(1. / np.maximum(winner.speed, 4.)**2, round(7/step), loop)
                weights *= abs(winner.curvature) / (.015 + abs(winner.curvature))
                refine(weights, True)
    if winner is None:
        raise ValueError(issues[0] if issues else 'No admissible line found.')
    return replace(winner, candidates=times.copy())
