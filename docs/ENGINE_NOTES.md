> Archiv der Version 0.2. Die [Dokumentation für Version 0.3](../START.md) beschreibt die Änderungen an Fahrwerk, Reifenlast, Curbs und Geschwindigkeitsplanung.

# From a planned line to a CGI take

A good test for a vehicle shot is to move the camera from the roof to the inside front wheel. The braking point, body response, inner wheel angle and contact with the road should still tell the same story. A deterministic recording lets editorial change the camera and rendering frame rate without changing the drive.

## Choices informed by vehicle engines

These are design references. The add-on uses its own NumPy calculations. No binary from these engines is bundled or required, and this comparison is based on documentation, without running a benchmark of those engines.

| Reference | What matters for a shot | HILO decision |
| --- | --- | --- |
| [Epic, Chaos vehicle setup](https://dev.epicgames.com/documentation/unreal-engine/how-to-set-up-vehicles-in-unreal-engine) and [wheel snapshot](https://dev.epicgames.com/documentation/en-us/unreal-engine/BlueprintAPI/Vehicles/MakeWheelSnapshot) | The animation rig can consume separate wheel, steering and suspension channels. | Bake independent wheel heights, steering angles and continuous rotation. Keep the sprung body separate so the wheels stay planted as the body rolls. |
| [NVIDIA, PhysX 5.4 Vehicles](https://nvidia-omniverse.github.io/PhysX/physx/5.4.0/docs/Vehicles.html) | Per-wheel geometry, Ackermann correction, suspension travel and substeps matter independently of display cadence. | Use wheelbase and track width for inner/outer steering. Derive spin separately per corner. Integrate the body and wheel phases on a fixed grid before sampling frame times. |
| [Unity 6, wheel collider contact](https://docs.unity3d.com/6000.0/Documentation/Manual/wheel-colliders-introduction.html) | A centre ray can miss a step until the wheel is already intersecting it. | Query the continuous road under each wheel and resolve tire shoulder support on its tangent plane. A hard curb still requires a wheel sweep or an envelope calculation before it can be driven over reliably. |
| [Project Chrono, tire and terrain compatibility](https://api.projectchrono.org/wheeled_tire.html) | Handling tires, rigid tires and finite elements have different terrain requirements. | Keep smooth hard-surface animation explicit. A deformable dirt stage would need contact geometry, identified tire data and an independently tested backend. |

For a close-up pass over a serrated curb, the next engineering priority is a finite rolling footprint over the actual curb mesh. For a corner entry in which the rear steps out, the next priority is a forward-integrated tire and yaw model. Making the current roll gain larger cannot produce either effect.

## Time, orientation and wheel contact

The equations below describe the kinematic baseline. With **Tire response** enabled, the [inverse tire solver](TIRES.md) modifies sideslip, steering, axle loads, yaw and the wheel rolling rate. It checks feasibility before a take is accepted.

The add-on uses metres, seconds and radians. Forward is local +X, left is +Y and up is +Z. Positive steering turns left. Positive body roll raises the left side in a left turn. Positive pitch lowers the nose. Wheels are always ordered **front left, front right, rear left, rear right**.

1. **Time.** For a segment of length `ds` with endpoint speeds `v0` and `v1`, the interval is `2 ds / (v0 + v1)`. The sampler uses the corresponding constant acceleration inside the interval. This keeps a standing start and a complete stop well defined. Two adjacent zero speeds require a separate hold.
2. **Continuous position.** Evaluate centre, cross-road direction and line offset with cubic splines having continuous first and second derivatives in station space. The racing line can have very different segment lengths on opposite sides of a bend. A local inverse-distance cubic matches the metric at both ends of each interval to suppress speed ripple. Chord distance remains an approximation of arc length.
3. **Heading.** In a no-slip bicycle approximation with the path at mid-wheelbase, let `a = wheelbase / 2` and `beta = course − heading`. Zero lateral velocity at the rear axle gives `d beta / ds = curvature − sin(beta) / a`. Each interval uses the exponential response of a local linearization to a ramp in the equilibrium angle. A lap starts at the fixed point of the full-lap recurrence. The CSV's `sideslip` is this kinematic angle, **not** a tire-slip measurement.
4. **Steering and spin.** The angular change per metre about the road normal is `q = sin(beta) / a`. At each wheel location `(x, y)`, the velocity per unit midpoint speed is approximately `(cos(beta) − q y, sin(beta) + q x)`. This gives the two front steering angles and the distances rolled at all four corners. Phase accumulates through full revolutions. There is no modeled lock-up or wheelspin under power.
5. **Body motion.** The suspension input includes gravity projected onto the grade and bank. Pitch and roll gains vary by profile. A damped step-response kernel filters the input at 120 Hz by default, with the interval adjusted to close exactly at the end of the take. Longitudinal excitation accounts for acceleration changes within each integration step. Vertical curvature drives a bounded heave response. Spring frequencies and damping are animation assumptions.
6. **Contact.** At each corner the sampler solves for the nearby cross section under the suspension axis, follows its local bank and projects the proxy tire's rounded section onto that tangent plane. At open ends, the surface continues along its end tangents for the wheels beyond the last cross section. On a closed lap the body filters wrap their history through the seam. The final pose is repeated with continuous yaw and accumulated wheel phases. Arbitrary wheel-spoke patterns can still need a phase match for a seamless picture loop.

## Reading the signals

| Channel | Meaning |
| --- | --- |
| `distance`, `speed`, `offset` | Metres along the planned line, m/s and lateral offset in metres. Positive offset is left. |
| `ax`, `ay` | Tire acceleration demand in m/s² along and across the **course**, including gravity compensation. Segment acceleration can change at planning stations. A derivative of frame-sampled `ax` depends on the frame interval. |
| `normal_g` | Estimated normal support per unit weight, including vertical curvature. No aero or individual tire loads. |
| `utilization`, `clearance` | Interpolated planning-station estimates. The planner considers onset and exit longitudinal demand. Use its station maxima and minima when comparing runs. |
| `yaw_rate` | Rotation about the road normal in rad/s. On a bank or hill this differs from the derivative of global Euler yaw. |
| `wheel_z`, `body_heave` | Wheel centre height relative to the ground root and sprung body displacement, both in metres. |
| `pitch`, `roll`, `yaw`, `body_pitch`, `body_roll` | Road-aligned root Euler angles and additional sprung body angles. The root sits between the axles on the road. |
| `steer`, `spin` | Four steering and four continuous rolling angles in radians. A forward-running wheel has positive spin around local +Y. |

## Checks and boundaries

Run `python -m unittest discover -s tests -p test_dynamics.py -v` from the repository root. The tests cover straight acceleration, a full stop, left and right circles, steering asymmetry, wheel circumference, gravity on banked grades, convex and concave road contact, the periodic seam, 24/48 fps agreement, 120/240 Hz convergence, sub-frame ripple and invalid inputs. The crossed-line regression compares rendered-sample travel from 3D positions with planned travel every 1/120 s. Its tolerance is a software regression threshold on one fixture, not a measured real-world error bound.

This is inverse path-constrained animation. A vehicle cannot depart from its planned line under a disturbance. There is no tire-force feedback controller, differential, individual wheel load solution, flight state or mesh collision pass. Check imported car alignment and visible tire clearance from a low camera before final rendering. A measured lap or validated tire simulation is needed before claiming calibrated handling.
