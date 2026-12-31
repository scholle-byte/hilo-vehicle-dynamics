"""Small-angle vertical dynamics in the moving ground rig, SI units.

Four rigid wheel masses and a sprung rigid body (heave, pitch, roll).
Reference for the corner geometry: Review on LPV Approaches for Suspension
Systems, Fig. 6, doi:10.3390/electronics10172120. Here the tires have
unilateral rigid contact, the vertical dynamics do not change the path, and
inertias, mass split, droop safety limit and rates are generic CGI estimates.
"""
import numpy as np

from .model import Suspension
from .tires import TUNES, G


def preset(profile):
    """Illustrative wheel rates and dampers per corner, aero at 100 km/h."""
    tune = TUNES[profile]
    rates = {'GT': (62000., 3000., 870.), 'SPORT': (46000., 3150., 130.),
             'SUV': (37000., 3500., 0.)}
    return Suspension(tune.mass, tune.height, *rates[profile])


def validate(s):
    if not (500. <= s.mass <= 4000. and .1 <= s.cg <= 1.2 and
            12000. <= s.spring <= 220000. and 500. <= s.damping <= 18000.
            and 0. <= s.downforce <= 5000.):
        raise ValueError('Check suspension mass, CG height, wheel rate, damping and aero load.')


def _release(force, effective):
    """Solve unilateral contact for four wheels by projected Gauss-Seidel.

    The response matrix is a Schur complement of the positive definite
    implicit step. Zero clearance permits positive support. A free wheel
    carries no road load. Bound separation to 75 mm for this playback rig.
    """
    lift = np.zeros(4)
    for _ in range(24):
        before = lift.copy()
        for i in range(4):
            correction = (force[i] + effective[i] @ lift) / effective[i, i]
            lift[i] = min(.075, max(0., lift[i] - correction))
        if max(abs(before-lift)) < 1.e-10:
            break
    return lift


def integrate(state, vehicle, s, floor, wheel_y, dt, closed):
    """Backward Euler with contact constraints, initialized at static trim.

    floor is the local wheel-center support offset from the static radius.
    Body motion is measured at CG, then translated back to mid-wheelbase.
    Positive pitch lowers the nose, positive roll raises the left side.
    Wheel travel is positive in compression. Loads include static preload.
    """
    validate(s)
    n = len(floor)
    L = vehicle.wheelbase
    tune = TUNES.get(vehicle.name.upper(), TUNES['SPORT'])
    share = tune.front_share
    dx = (share - .5) * L
    x = .5 * L * np.array([1., 1., -1., -1.]) - dx
    corner = np.column_stack((np.ones(4), -x, wheel_y))
    # q = [CG heave, pitch, roll, FL, FR, RL, RR].  Compression = B q.
    B = np.column_stack((-corner, np.eye(4)))
    sprung = .88 * s.mass
    wheel_mass = (s.mass-sprung) / 4.
    inertia = np.array([sprung, sprung*(.435*L)**2, sprung*(.35*vehicle.track)**2,
                        *([wheel_mass]*4)])
    # Symmetric anti-roll bars on the two axles. Opposed wheel travel
    # stiffens roll; uniform heave sees only the specified spring rate.
    diff = np.array([[1.,-1.,0.,0.], [0.,0.,1.,-1.]])
    K = B.T @ (np.eye(4) + .17*diff.T@diff) @ B * s.spring
    C = B.T @ B * s.damping
    M = inertia / dt**2
    A = np.diag(M) + C/dt + K
    H = np.diag(2.*M) + C/dt
    # Progressive end stops. Solve the extra piecewise-linear spring
    # inside each step so its force acts back on the body and the wheel.
    stops = 1.1e6
    bump, droop = .046, -.078
    systems = {}

    def system(active, static=False):
        key = (active, static)
        if key not in systems:
            matrix = K if static else A
            bias = 0.
            if any(active):
                rows = B[np.flatnonzero(active)]
                limits = np.array([bump if sign > 0 else droop for sign in active if sign])
                matrix = matrix + stops*rows.T@rows
                bias = stops*rows.T@limits
            inv = np.linalg.inv(matrix[:3, :3])
            coupling = -inv @ matrix[:3, 3:]
            effective = matrix[3:, 3:] + matrix[3:, :3] @ coupling
            systems[key] = (matrix, inv, coupling, effective, bias)
        return systems[key]

    def limits(row):
        return tuple(1 if z > bump else -1 if z < droop else 0 for z in B @ row)

    ca, sa = np.cos(state['sideslip']), np.sin(state['sideslip'])
    ax = ca*state['ax'] - sa*state['ay']
    ay = sa*state['ax'] + ca*state['ay']
    aero = s.downforce * (state['speed'] / (100./3.6))**2
    normal = (state['normal_g'] - 1.) * G
    force = np.empty((n, 7))
    force[:, 0] = -sprung*normal - aero
    force[:, 1] = -s.mass*s.cg*ax
    force[:, 2] = s.mass*s.cg*ay
    static = .5*G*s.mass*np.array([share, share, 1.-share, 1.-share])
    force[:, 3:] = -static - wheel_mass*normal[:, None]

    # Repeated terminal history settles the suspension before a lap seam.
    period = n-1 if closed else n
    history = min(period*32, int(np.ceil(24.*sprung/(4.*s.damping*dt)))) if closed else 0
    start = (-history) % period
    active = (0, 0, 0, 0)
    for _ in range(12):
        _, inv, coupling, _, bias = system(active, static=True)
        init = inv @ (force[start] + bias)[:3] + coupling @ floor[start]
        prev = prev2 = np.r_[init, floor[start]]
        new = limits(prev)
        if active == new:
            break
        active = new
    q = np.empty((n, 7))
    loads = np.empty((n, 4))
    for j in range(-history, n):
        i = j % period
        rhs = H @ prev - M*prev2 + force[i]
        row = q[j] if j >= 0 else np.empty(7)
        for _ in range(12):
            matrix, inv, coupling, effective, bias = system(active)
            drive = rhs + bias
            row[3:] = floor[i]
            row[:3] = inv @ drive[:3] + coupling @ floor[i]
            reaction = matrix[3:] @ row - drive[3:]
            if reaction.min() < -1.e-6:
                lift = _release(reaction, effective)
                row[3:] += lift
                row[:3] += coupling @ lift
                reaction = reaction + effective @ lift
                reaction[lift > 0.] = 0.
            new = limits(row)
            if active == new:
                break
            active = new
        else:
            raise ValueError('Suspension stops did not settle. Check the curb and vehicle settings.')
        if j >= 0:
            loads[j] = np.maximum(0., reaction)
        prev2, prev = prev, row

    return dict(body_heave=q[:, 0] + dx*q[:, 1], body_pitch=q[:, 1],
                body_roll=q[:, 2], wheel_lift=np.maximum(0., q[:, 3:]-floor),
                suspension_travel=q @ B.T, wheel_load=loads, aero_load=aero)
