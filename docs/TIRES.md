> Archiv der Version 0.2. Die [Dokumentation für Version 0.3](../START.md) beschreibt die Änderungen an Fahrwerk, Reifenlast, Curbs und Geschwindigkeitsplanung.

# Inverse tire response for CGI

The optional tire mode changes how the car turns relative to its direction of travel. At turn-in, watch the front wheels, the angle of the sill relative to the line and the release of steering at exit. The path planner supplies a line and a speed trace. The inverse model estimates the axle demands and steering required to hold them. If a candidate exceeds the model limits, the public API can replan at a lower pace.

To compare both passes, run the following from the repository root.

```python
from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.model import Settings, PROFILES
from hilo_vehicle_dynamics.road import demo
from hilo_vehicle_dynamics.dynamics import sample

road = demo("CORKSCREW")
p, motion, report = run(road, Settings(profile="GT", tires=True), 24.)
reference = sample(road, PROFILES["GT"], p, 24.)
print(report["tire_checks"])
print("Largest change in yaw, rad", abs(motion["yaw"] - reference["yaw"]).max())
```

This comparison reuses the accepted plan for the kinematic reference so timing and line choice cannot confound the yaw difference. For normal use, prefer `api.run`. Calling `sample` directly bypasses replanning and can return a deliberately flagged, infeasible trajectory for analysis.

## Model

The [kinematic model](ENGINE_NOTES.md) remains the default. The optional mode uses a single-track model with one equivalent tire per axle. Positive lateral force acts toward vehicle left. Tire slip angles here are heading of the wheel minus direction of its contact-point velocity. A positive angle produces positive lateral force in the linear region.

Let `L` be wheelbase, `h = L/2`, `a` and `b` the distances from the centre of mass to the front and rear axles, and `d = b - h` the forward offset of the centre of mass from the path reference. The reference stays midway between axles even with uneven static weight distribution. Let `J = Iz/m - a*d`. The inputs include grade, banking, normal acceleration over crests and speed changes. Aerodynamic loads are absent.

1. Project the planned tire demands onto the kinematic body's longitudinal and lateral directions, giving accelerations `X` and `Y`. The kinematic yaw rate about the road normal is `r0`.
2. Let `x` be the small change to course minus heading, `w` the extra yaw rate, and `f` the rear lateral force divided by mass. At driving speeds the model solves the following linearized equations.

   ```text
   dx/dt = -w
   dw/dt = a (Y + X x) / J - dr0/dt - L f / J
   df/dt = (v / relaxation_length) [ (Cr/m) (h w / (v cos(beta0)) - x) - f ]
   ```

   The second equation follows from eliminating front lateral force between the lateral and yaw balances. The acceleration of the centre of mass differs from that of the path reference by the angular acceleration times `d` laterally and by `-d r²` longitudinally. The third equation adds finite rear force build-up over distance. An implicit trapezoidal update runs at approximately 120 Hz independently of rendering. A three-state periodic solve closes a full lap. Open shots start in local equilibrium. Below 4 m/s the transient excitation fades. The speed divisor has a 3 m/s floor and the yaw correction is scaled accordingly so heading stops changing at rest.
3. Compute front normal force as `(b Fz - height Fx) / L`, rear as the remainder. This is quasi-static longitudinal transfer. Braking is distributed by estimated load, while positive longitudinal demand follows the profile's axle split. Calculate the required lateral force at each axle from the yaw and lateral balances. Combined demand is `hypot(Fx, Fy)/(mu Fz)` per axle.
4. Use a linearized cornering stiffness with a load exponent of 0.85 and bounded reductions for combined longitudinal and lateral use. These are engineering assumptions. Invert the front tire's first-order force response with a short, symmetric conditioning window. This uses future samples and is suitable for an offline bake. The resulting slip angle is added to the velocity angle of each front wheel. Spin integrates the component of velocity along each wheel's rolling direction.

## Assumptions by profile

| Profile | Mass (kg) | Static front | CG height (m) | Yaw radius / L | Front / rear stiffness per nominal load (1/rad) | Relaxation (m) | Driven front |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| GT | 1,330 | 47% | 0.34 | 0.46 | 30 / 30 | 0.26 | 0% |
| Sport | 1,560 | 51% | 0.49 | 0.47 | 21 / 24 | 0.33 | 30% |
| SUV | 2,090 | 55% | 0.63 | 0.49 | 16 / 21 | 0.37 | 55% |

These are generic values in `tires.TUNES`. The default GT aims at near-neutral balance, with less rear cornering reserve during hard acceleration. Sport and SUV progressively increase the steady-state steering demand for the same turn. Unknown profile names use Sport assumptions. Mesh measurement can recover dimensions, but it does not identify mass distribution or tire stiffness.

## Extra CSV channels

| Field | Unit | Interpretation |
| --- | --- | --- |
| `tire_slip_front`, `tire_slip_rear` | rad | Equivalent front and rear slip angles. The front value includes the inverse force response. |
| `load_front`, `load_rear` | N | Estimated total normal force on each axle. |
| `force_x_front`, `force_x_rear` | N | Longitudinal force along the body on each axle. |
| `force_y_front`, `force_y_rear` | N | Lateral force across the body on each axle. |
| `demand_front`, `demand_rear` | ratio | Estimated combined demand per axle. A value above 1 exceeds the grip model. |
| `tire_limited` | flag | A demand exceeds tolerance, one axle carries at most 5% of static weight, or an equivalent slip or heading correction exceeds the 8° small-angle guard. |

Forces and ratios are evaluated on the fixed time grid and resampled individually. Expect small discrepancies if recomputing a ratio from the exported samples. The original `utilization` channel still describes the planner's total point-mass estimate. A feasible total does not guarantee both axles are feasible. Check the attempted and accepted paces in `report["tire_checks"]`.

## Limits and checks

This inverse construction cannot predict the free path after a disturbance or drift. It has no closed-loop driver, measured tire curves, longitudinal slip dynamics, differential, individual wheel unloading or airborne state. Yaw and tire-force response are coupled under small-slip assumptions. The steering inversion uses smoothed signals, so it is an approximation to the exact required input. Using a different front/rear track or rolling radius changes wheel transforms and spin. It does not convert the tire model into a four-corner solver.

Run `python -m unittest discover -s tests -p test_tires.py -v` for straight-line transfer, steady-state yaw moment balance, mirror symmetry, profile ordering, exceeded grip, closed-loop seam continuity, frame-rate invariance, 120/240 Hz convergence, camera timing and differing wheel sizes. These checks cover model consistency, not physical calibration.

### Background

- [Bobier, Stanford University, vehicle models and testbeds](https://ddl.stanford.edu/sites/g/files/sbiybj25996/files/media/file/2012_thesis_bobier_a_phase_portrait_approach_to_vehicle_stabilization_and_envelope_control_0.pdf#page=42) covers bicycle-model force and yaw equations and slip conventions.
- [Zhang et al., Stanford University, single-track dynamics along a path](https://ddl.stanford.edu/sites/g/files/sbiybj25996/files/media/file/zhang_2018_avec_0.pdf#page=2) gives context for using known path curvature in a lateral dynamics problem.
- [Chrono tire models](https://api.projectchrono.org/wheeled_tire.html) explains the distinction between handling tires, rigid tires and finite elements. HILO uses its own reduced model without a Chrono runtime.
