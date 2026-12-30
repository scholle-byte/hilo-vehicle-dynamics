"""Distance-domain line search and a quasi-steady 3-D point-mass speed planner.

Inputs use SI units. The optimization is local. It compares travel times of
feasible candidates, without claiming minimum lap time or tyre calibration.
"""
from dataclasses import replace
import numpy as np

from .model import Plan, Road, Settings, Vehicle
from .road import frame
from .dynamics import bicycle, _geometry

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
    if not loop:
        g = np.where((g > 0) & (s < g/k), g, np.minimum(g, bound))
        g = np.where((g < 0) & (s[-1]-s < -g/k), g, np.maximum(g, -bound))
    else:
        g = np.clip(g, -bound, bound)
    y = x.copy()
    for j in range(1, width+1):
        d = s[j:] - s[:-j]
        q = .5 * k * d*d
        y[j:] = np.minimum(y[j:], x[:-j] + g[:-j]*d + q)
        y[:-j] = np.minimum(y[:-j], x[j:] - g[j:]*d + q)
    bias = .5*k*s*s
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


def _speed(geometry, beta, v, config, loop):
    ds, tangent, left, up, ky, kz = geometry
    street = config.mode in ('LEFT', 'RIGHT')
    # Restrict the inside front wheel's Ackermann angle and angular rate.
    half = .5 * v.wheelbase
    if np.max(abs(half * ky)) >= 1:
        raise ValueError("Curve is too tight for this wheelbase.")
    kr = np.tan(beta) / half
    steer = np.arctan2(v.wheelbase * kr, 1 - .5 * v.track * abs(kr))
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

    def sweep(x, friction=True):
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
        return _envelope(x, 2 * ds * np.minimum(a, np.roll(a, -1)),
                         2 * ds * np.minimum(b, np.roll(b, -1)), loop)

    sq = sweep(sq, False)
    for it in range(10):
        y = sweep(sq)
        if it < (9 if street else 4):
            # Round brake/drive transitions for CGI, then project back into
            # the feasible set to preserve all speed, force and endpoint caps.
            y = _smooth_speed(y, ds, loop, 3. if street else 29.)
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


def _validate(road, v, config):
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

    def attempt(label, offset, fit=False):
        nonlocal winner
        try:
            if fit:
                offset = offset + _polish(road.xyz + l*offset[:, None], l, round(7/step), loop)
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
                offset = offset * max(.2, 1 - 1.15*(deficit + .025) / amplitude)
            else:
                raise ValueError("Unable to keep the vehicle footprint in bounds.")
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
    else:
        attempt('Center', zero)

    if settings.mode == 'RACE':
        limit = float(np.median(space)) * .96
        base = _seed(kappa, ds, limit, loop)
        if abs(base).max() > .001:
            attempt('Low curvature', base, True)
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

            # Local direct search. Shift or tighten one turn at a time,
            # recalculating the entire speed trace, including downstream exits.
            if winner is not None:
                strength = _blur(abs(kappa), round(10 / step), loop)
                for j in range(6):
                    i = int(np.argmax(strength))
                    if strength[i] < .002:
                        break
                    d = s - s[i]
                    if loop:
                        d = (d + period / 2) % period - period / 2
                    strength[abs(d) < 38] = 0.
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
                        trial = prior + min(1.1, limit * .35) * shift
                        attempt(f'Refine {j+1}.{k+1}', trial, True)
    if winner is None:
        raise ValueError(issues[0] if issues else 'No admissible line found.')
    return replace(winner, candidates=times.copy())
