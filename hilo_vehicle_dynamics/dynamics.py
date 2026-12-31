"""Frame-independent, inverse kinematic bicycle and sprung-body animation.

The ground reference is midway between axles. Local +X is forward, +Y left,
+Z up. This is path-constrained playback on a smooth road ribbon, not a
forward tire-force simulation or a collision solver. Units are SI and radians.
"""

import math

import numpy as np


_G = 9.80665


def _response(z, start, end):
    """Exact exponential response coefficients for a linearly varying input."""
    remain = np.exp(-z)
    q = np.divide(-np.expm1(-z), z, out=np.ones_like(z), where=z > 0)
    return remain, (q - remain) * start + (1.0 - q) * end


def bicycle(curvature, ds, wheelbase, closed):
    """Course minus heading, in radians at the planning stations.

    Zero rear lateral velocity gives d(beta)/ds = kappa - sin(beta) / a
    where a is half the wheelbase. Linearize around local equilibrium, then
    solve each segment with a linear ramp of that equilibrium. This preserves
    constant-radius motion and introduces a spatial, not frame-based, lag.
    A periodic run is initialized at the fixed point of the full-lap map.
    """
    a = 0.5 * wheelbase
    target = np.arcsin(np.clip(np.asarray(curvature) * a, -1.0, 1.0))
    if closed:
        target = np.append(target, target[0])
    z = np.asarray(ds) * np.cos((target[1:] + target[:-1]) * 0.5) / a
    decay, drive = _response(z, target[:-1], target[1:])
    state = float(target[0])
    if closed:
        state = 0.0
        for r, u in zip(decay.tolist(), drive.tolist()):
            state = r * state + u
        state /= max(-math.expm1(-float(z.sum())), 1.0e-12)

    beta = np.empty(len(curvature))
    beta[0] = state
    for i, (r, u) in enumerate(zip(decay.tolist(), drive.tolist()), 1):
        if i < len(beta):
            state = r * state + u
            beta[i] = state
    return beta


TIRE_PROFILE = ((.37, 1.), (.435, .978), (.49, .919), (.50, .81))


def tire_width(vehicle):
    return .88 * (vehicle.width - vehicle.track)


def _wheel_geometry(vehicle):
    if vehicle.axles is None:
        axes = [(vehicle.track, vehicle.radius, tire_width(vehicle))] * 2
    else:
        axes = vehicle.axles
    data = np.asarray(axes, dtype=float)
    if data.shape != (2, 3) or not np.isfinite(data).all() or np.any(data <= 0.):
        raise ValueError("Both axles require positive track, tire radius and tire width.")
    track, radius, width = np.repeat(data, 2, axis=0).T
    return .5 * track * np.array([1., -1., 1., -1.]), radius, width


def _dot(a, b):
    return np.einsum("...i,...i->...", a, b)


def _unit(a):
    norms = np.linalg.norm(a, axis=-1, keepdims=True)
    if np.any(norms < 1.e-6):
        raise ValueError("Degenerate road frame. Check for folded or repeated points.")
    return a / norms


def _geometry(xyz, cross, loop):
    """Common gravity basis and curvature vector for planning and playback."""
    edges = np.diff(xyz, axis=0, append=xyz[:1] if loop else xyz[-1:])
    if not loop:
        edges[-1] = edges[-2]
    ds = np.sqrt(_dot(edges, edges))
    segment = _unit(edges)
    incoming = np.roll(segment, 1, axis=0)
    tangent = _unit(segment + incoming)
    acceleration = 2 * (segment - incoming) / (ds + np.roll(ds, 1))[:, None]
    if not loop:
        tangent[0], tangent[-1] = _unit(np.stack([2 * segment[0] - tangent[1],
                                                2 * segment[-1] - tangent[-2]]))
        acceleration[[0, -1]] = acceleration[[1, -2]]
        ds[-1] = 0.
    # Reconstruct the local road plane along a crossing racing line. This
    # rotates both gravity and v² dT/ds, including changes in normal load.
    left = _unit(cross - _dot(cross, tangent)[:, None] * tangent)
    up = np.cross(tangent, left)
    return ds, tangent, left, up, _dot(acceleration, left), _dot(acceleration, up)


class _Spline:
    """C2 station interpolation. Open ends continue along their tangents."""

    def __init__(self, values, closed):
        self.p = np.asarray(values, dtype=float)
        self.closed = closed
        if closed:
            self.m = .5 * (np.roll(self.p, -1, axis=0) - np.roll(self.p, 1, axis=0))
        else:
            self.m = np.gradient(self.p, axis=0, edge_order=2)
        # Uniform cubic spline boundary derivatives. The tridiagonal
        # Jacobi operator contracts by 1/2 per pass, including cyclic seams.
        rhs = 1.5 * self.m
        for _ in range(32):
            m = self.m
            self.m = rhs - .25 * (np.roll(m, 1, 0) + np.roll(m, -1, 0))
            if not closed:
                self.m[0], self.m[-1] = m[0], m[-1]

    def evaluate(self, u):
        n = len(self.p)
        coord = u if self.closed else np.clip(u, 0., n - 1.)
        i = np.floor(coord).astype(int)
        f = (coord - i)[..., None]
        if self.closed:
            i %= n
        j = (i + 1) % n
        m = self.m[i]
        # At open endpoint u=n-1, f=0, so no opposite-end information is used.
        p = self.p[i]
        q = self.p[j] - p
        r = self.m[j]
        b, c = 3. * q - 2. * m - r, m + r - 2. * q
        point = p + f * (m + f * (b + f * c))
        deriv = m + f * (2. * b + 3. * f * c)
        if not self.closed:
            point += (u - coord)[..., None] * deriv
        return point, deriv


def _spring(target, dt, hz, damping, closed):
    """Causal damped spring with an exact sampled step response.

    The inputs are held over a full sample centred at each time. The kernel
    is truncated after 30 decay constants, then normalized for unity DC gain.
    Wrap the history before filtering a lap so it starts in a periodic state.
    """
    w = 2.0 * math.pi * hz
    d = math.sqrt(1.0 - damping**2)
    n = math.ceil(30.0 / (damping * w * dt)) + 1
    t = (np.arange(n) + .5) * dt * w
    step = 1. - np.exp(-damping * t) * (np.cos(d*t) + damping / d * np.sin(d*t))
    response = np.diff(step, prepend=0.) / step[-1]
    source = target[:-1] if closed else target
    padded = np.pad(source, (n - 1, 0), mode="wrap" if closed else "edge")
    result = np.convolve(padded, response, mode="valid")
    if closed:
        return np.append(result, result[0])
    return result


class _Trajectory:
    """Evaluate t -> s -> pose with exact endpoint speeds on each segment."""

    def __init__(self, road, vehicle, plan):
        from .road import frame

        self.closed = road.closed
        self.curbs = road.curbs
        self.vehicle = vehicle
        self.wheel_y, self.radii, self.widths = _wheel_geometry(vehicle)
        self.plan = plan
        self.halfbase = .5 * vehicle.wheelbase
        nxt = np.roll(np.arange(len(plan.speed)), -1)
        self.next = nxt if road.closed else nxt[:-1]
        delta = plan.xyz[self.next] - plan.xyz[:len(self.next)]
        self.ds = np.linalg.norm(delta, axis=1)
        v = plan.speed
        sums = v[:len(self.next)] + v[self.next]
        if (not np.isfinite(v).all() or np.any(v < 0.) or np.any(sums <= 0.)
                or np.any(self.ds <= 1.e-8)):
            raise ValueError("Invalid motion. Check duplicate stations or two consecutive stops.")
        self.s = np.r_[0., self.ds.cumsum()]
        self.times = np.r_[0., np.cumsum(2. * self.ds / sums)]
        self.acc = (v[self.next]**2 - v[:len(self.next)]**2) / (2. * self.ds)
        self.beta = bicycle(plan.curvature, self.ds, vehicle.wheelbase, road.closed)
        self.eq = np.arcsin(np.clip(plan.curvature * self.halfbase, -1., 1.))

        self.center = _Spline(road.xyz, road.closed)
        across = frame(road)[1]
        self.across = _Spline(across, road.closed)
        self.offset = _Spline(plan.offset[:, None], road.closed)
        self.metric = np.linalg.norm(self.center.m + self.offset.m * across +
                                     self.across.m * plan.offset[:, None], axis=1)
        self.station_step = np.median(np.linalg.norm(np.diff(road.xyz, axis=0), axis=1))
        _, tangent, left, up, _, self.crest = _geometry(plan.xyz, across, road.closed)
        self.grade_z = tangent[:, 2]
        self.left_z = left[:, 2]
        self.up_z = up[:, 2]

    def basis(self, u):
        c, dc = self.center.evaluate(u)
        left, dl = self.across.evaluate(u)
        offset, do = self.offset.evaluate(u)
        xyz = c + offset * left
        course = _unit(dc + offset * dl + do * left)
        up = _unit(np.cross(course, left))
        return xyz, course, np.cross(up, course), up

    def _speed(self, t):
        i = np.clip(np.searchsorted(self.times, t, side="right") - 1, 0, len(self.next)-1)
        return self.plan.speed[i] + (t - self.times[i]) * self.acc[i]

    def state(self, t, force_dt=None):
        p = self.plan
        i = np.searchsorted(self.times, t, side="right") - 1
        i = np.clip(i, 0, len(self.next) - 1)
        j = self.next[i]
        elapsed = t - self.times[i]
        speed = np.maximum(0., p.speed[i] + elapsed * self.acc[i])
        ds = np.clip(.5 * elapsed * (p.speed[i] + speed), 0., self.ds[i])
        f = ds / self.ds[i]

        def interp(y):
            return y[i] + f * (y[j] - y[i])

        z = ds * np.cos(.5 * (self.eq[i] + self.eq[j])) / self.halfbase
        decay, drive = _response(z, self.eq[i], interp(self.eq))
        beta = decay * self.beta[i] + drive
        # Continuous speed across unequal chord lengths in a crossing line.
        a = self.ds[i] / self.metric[i] - 1.
        b = self.ds[i] / self.metric[j] - 1.
        u = i + f + f*(1. - f)*((1. - f)*a - f*b)
        xyz, course, across, up = self.basis(u)
        x = np.cos(beta)
        y = np.sin(beta)
        forward = x[:, None] * course - y[:, None] * across
        left = np.cross(up, forward)

        # Yaw about the surface normal divided by midpoint speed. This form
        # stays finite at a stop and avoids a tangent/atan branch cut.
        yaw_per_m = y / self.halfbase
        v_left = y + self.halfbase * yaw_per_m
        v_forward = x[:, None] - yaw_per_m[:, None] * self.wheel_y
        steer = np.zeros((len(t), 4))
        steer[:, :2] = np.arctan2(v_left[:, None], v_forward[:, :2])
        roll_rate = v_forward.copy()
        roll_rate[:, :2] = np.hypot(v_forward[:, :2], v_left[:, None])
        # Ax/ay are tire demand per mass in the direction of travel and its
        # in-plane left normal. Uphill and adverse camber require more force.
        acceleration = self.acc[i]
        if force_dt is not None:
            # Account for an acceleration change partway through a held
            # suspension input. Only the modal excitation is integrated
            # here, the output telemetry keeps the actual segment value.
            lo, hi = t - .5 * force_dt, t + .5 * force_dt
            if self.closed:
                lo, hi = lo % self.times[-1], hi % self.times[-1]
            acceleration = (self._speed(hi) - self._speed(lo)) / force_dt
        along = acceleration + _G * interp(self.grade_z)
        lateral = interp(p.curvature) * speed**2 + _G * interp(self.left_z)
        normal_acc = interp(self.crest) * speed**2
        return dict(t=t, distance=self.s[i] + ds, speed=speed, xyz=xyz,
                    yaw=np.arctan2(forward[:, 1], forward[:, 0]),
                    pitch=-np.arcsin(np.clip(forward[:, 2], -1., 1.)),
                    roll=np.arctan2(left[:, 2], up[:, 2]), steer=steer,
                    sideslip=beta, yaw_rate=yaw_per_m * speed, ax=along, ay=lateral,
                    normal_g=interp(self.up_z) + normal_acc / _G, clearance=interp(p.clearance),
                    utilization=interp(p.utilization), offset=self.offset.evaluate(u)[0][:, 0],
                    _forward=forward, _left=left, _up=up, _u=u,
                    _normal_acc=normal_acc, _spin_per_m=roll_rate / self.radii)

    def wheel_height(self, state):
        """Intersect four suspension axes with the smooth banked ribbon.

        Find the local cross-section using Newton's method in station space.
        Project the rounded tire cross section onto its local tangent plane.
        This resolves camber and pitch differences within the footprint on a
        continuous surface. No jump, curb or arbitrary mesh collision model.
        """
        forward = state["_forward"][:, None, :]
        left = state["_left"][:, None, :]
        up = state["_up"][:, None, :]
        x = self.halfbase * np.array([1., 1., -1., -1.])
        y = self.wheel_y
        anchor = state["xyz"][:, None, :] + x[:, None] * forward + y[:, None] * left
        u = state["_u"][:, None] + x / self.station_step
        for _ in range(6):
            center, dc = self.center.evaluate(u)
            across, dl = self.across.evaluate(u)
            rel = anchor - center
            # Find the lateral coordinate along the cross section, ignoring
            # any component parallel to the suspension axis.
            horiz = across - _dot(across, up)[..., None] * up
            d = _dot(rel, horiz) / np.maximum(_dot(horiz, horiz), 1.e-10)
            tangent = dc + d[..., None] * dl
            normal = np.cross(tangent, across)
            den = _dot(normal, up)
            if np.any(den < .05):
                raise ValueError("Folded road under a wheel. Inspect grade and bank transitions.")
            residual = _dot(rel, np.cross(across, up))
            if np.max(abs(residual)) < 1.e-6:
                break
            u += residual / den
        else:
            raise ValueError("Wheel contact did not converge. Smooth the road near a tight turn.")

        normal = _unit(normal)
        steer = state["steer"][..., None]
        axle = np.cos(steer) * left - np.sin(steer) * forward
        side = abs(_dot(axle, normal))
        radial = np.sqrt(np.maximum(0., 1. - side**2))
        width, radius = self.widths, self.radii
        support = np.maximum.reduce([side * y0 * width + radial * r * radius
                                     for y0, r in TIRE_PROFILE])
        if self.curbs:
            state["_contact"] = (u, d, across, tangent, normal, axle, up)
        return (support - _dot(normal, rel)) / _dot(normal, up)


def _body(fixed, vehicle, dt, closed):
    """Accelerations feed a small set of uncalibrated modal responses."""
    # Project into the body frame for load transfer during combined maneuvers.
    x, y = np.cos(fixed["sideslip"]), np.sin(fixed["sideslip"])
    ax = x * fixed["ax"] - y * fixed["ay"]
    ay = y * fixed["ax"] + x * fixed["ay"]
    # Firmer cars with lower roll gain get a quicker response.
    hz = np.clip(2.6 * math.sqrt(math.radians(1.35) / max(vehicle.roll_gain, 1.e-6)),
                 1.25, 3.)
    pitch = _spring(-vehicle.pitch_gain * ax / _G, dt, hz * 1.12, .76, closed)
    roll = _spring(vehicle.roll_gain * ay / _G, dt, hz, .73, closed)
    heave = _spring(-fixed["_normal_acc"] / (2 * math.pi * hz)**2, dt, hz, .8, closed)
    # Soft travel limit only. This is not a bump-stop force law.
    return {"body_pitch": pitch, "body_roll": roll, "body_heave": .06 * np.tanh(heave / .06)}


def sample(road, vehicle, plan, fps, *, hz=120., tires=False, key_time=None, align_key=False,
           suspension=None, audit=False):
    """Return a timestamped rig cache. Includes the physical end instant.

    Frame times sample the same trajectory regardless of output FPS. The body
    modes and wheel spin use a separate time mesh (120 Hz by default).
    Set tires=True for inverse yaw dynamics, or key_time for a camera mark.
    With align_key=True the frame lattice is anchored to the mark.
    For a closed lap the seam repeats pose and speed, with accumulated spin
    and unwrapped yaw. A final key may need a fractional frame in Blender.
    """
    if not (math.isfinite(fps) and fps > 0. and math.isfinite(hz) and hz >= 60.):
        raise ValueError("Use a positive frame rate and a physics rate of at least 60 Hz.")
    if not (0. < vehicle.radius < np.inf and 0. < vehicle.track < vehicle.width):
        raise ValueError("Check tire radius and track width.")
    path = _Trajectory(road, vehicle, plan)
    end = float(path.times[-1])
    if end * hz > 750_000 or end * fps > 250_000:
        raise ValueError("Long bake. Split this shot into shorter sections or increase speed.")
    n = max(1, math.ceil(end * hz))
    t = np.linspace(0., end, n + 1)
    dt = end / n
    fixed = path.state(t, force_dt=dt)
    if tires:
        from .tires import inverse, apply
        response = inverse(fixed, vehicle, dt, road.closed, suspension=suspension)
        apply(fixed, path, response)
    def rise(state):
        if road.curbs:
            from .surface import wheel_rise
            heights = wheel_rise(road, vehicle, state)
            state.pop("_contact", None)
            return heights
        return np.zeros((len(state["t"]), 4))

    detailed = suspension is not None and not audit
    if detailed:
        from .suspension import integrate
        floor = path.wheel_height(fixed) - path.radii + rise(fixed)
        channels = integrate(fixed, vehicle, suspension, floor, path.wheel_y, dt, road.closed)
    else:
        channels = _body(fixed, vehicle, dt, road.closed)
    frame_count = max(1, math.ceil(end * fps - 1.e-8))
    times = np.r_[np.arange(frame_count) / fps, end]
    if key_time is not None:
        if not math.isfinite(key_time) or not -1.e-6 <= key_time <= end + 1.e-6:
            raise ValueError("Timing mark must lie within the take.")
        if align_key:
            # Neither endpoint moves to reach the camera mark. Fractional
            # preroll and postroll keys preserve the original duration.
            anchor = 0. if key_time <= 1.e-6 else end if end-key_time <= 1.e-6 else key_time
            before, after = math.floor(anchor*fps), math.floor((end-anchor)*fps)
            grid = anchor + np.arange(-before, after+1)/fps
            times = np.r_[0., grid[(grid > 1.e-6) & (grid < end-1.e-6)], end]
        else:
            nearest = int(np.argmin(abs(times - key_time)))
            if abs(times[nearest] - key_time) > 1.e-6:
                times = np.insert(times, np.searchsorted(times, key_time), key_time)
            elif 0 < nearest < len(times)-1:
                times[nearest] = key_time
    pose = path.state(times)
    if tires:
        apply(pose, path, {k: np.interp(times, t, v) for k, v in response.items()})
    for name, value in channels.items():
        if value.ndim == 2:
            pose[name] = np.column_stack([np.interp(times, t, a) for a in value.T])
        else:
            pose[name] = np.interp(times, t, value)
    pose["wheel_z"] = path.wheel_height(pose)
    if detailed or road.curbs:
        pose["curb_rise"] = rise(pose)
        pose["wheel_z"] += pose["curb_rise"]
    if detailed:
        pose["wheel_z"] += pose["wheel_lift"]
        pose["wheel_load"][pose["wheel_lift"] > 1.e-6] = 0.

    # Count full revolutions even when viewing a lap at very low FPS.
    turns = np.interp(times, t, np.unwrap(fixed["yaw"]))
    pose["yaw"] += 2. * np.pi * np.rint((turns - pose["yaw"]) / (2. * np.pi))

    # Integrate each wheel's own distance. Piecewise linear angular advance
    # per metre gives the exact straight-line result even at a standing start.
    s = fixed["distance"]
    q = fixed["_spin_per_m"]
    spin = .5 * (q[1:] + q[:-1]) * np.diff(s)[:, None]
    spin = np.vstack((np.zeros((1, 4)), spin.cumsum(axis=0)))
    j = np.clip(np.searchsorted(t, times, side="right") - 1, 0, n-1)
    ds = (pose["distance"] - s[j])[:, None]
    f = ds / np.maximum((s[j+1] - s[j])[:, None], 1.e-12)
    pose["spin"] = spin[j] + ds * (q[j] + .5 * f * (q[j+1] - q[j]))
    result = {k: v for k, v in pose.items() if not k.startswith("_")}
    if road.closed:
        for name, arr in result.items():
            if name not in ("t", "distance", "yaw", "spin"):
                arr[-1] = arr[0]
    if not all(np.isfinite(a).all() for a in result.values()):
        raise ValueError("Non-finite pose. Check the road and vehicle profile.")
    return result
