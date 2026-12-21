# Vehicle Dynamics Guideline v5 — project synopsis

> **This is a synopsis, not the complete 697-line research manuscript.** Original: `Fahrzeugbewegung_Blender_Richtlinie_v5.md` in the BLENDER_RENDER ChatGPT Library.

## Target
A prompt-driven, nondestructive Blender vehicle animation workflow that interprets the scene, asks only high-impact questions and generates physically plausible trajectories, baked animation and diagnostics. Realism is always limited by vehicle, tire and road data; generically inferred parameters must be flagged as assumptions.

## Vehicle and driving scenarios
- Track racing: racing line plus coupled speed profile; tire limits, curbs, banking and aero.
- Street: stay in lane, obey represented limits, traffic and visibility; safe margins rather than a racing line.
- Rally: asphalt/gravel, variable grip, jumps, suspension and controlled oversteer.
- Off-road: contact, wheel travel, terrain and roll stability.
- Showcase, classic, sports, SUV, trucks and buses need distinct balance and driver presets.
- Motorcycles and articulated vehicles must not silently reuse the car model.

## Fidelity levels
1. Geometric blocking, speed profile and comfortable motion.
2. Quasi-steady grip-constrained longitudinal/lateral trajectory.
3. Closed-loop 3-DOF bicycle model with yaw, sideslip, engine/brake constraints.
4. Four-wheel tire slip and combined forces, load transfer, relaxation and suspension.
5. High-fidelity transients, wheel contact and terrain interactions when parameter identification supports them.

## Core mechanics
- MKS/SI units; explicit scale and coordinate conversion.
- 3D road ribbon, normals, width, left/right boundaries, surface, camber and grade.
- Curvature-dependent speed limits, forward/backward acceleration and braking passes.
- Lateral path optimization with body-envelope and grip constraints.
- Dynamic car controller with finite steering/brake/throttle rates.
- Combined tire friction, longitudinal/lateral load transfer, wheel contact and suspension state.
- Ballistic flight and explicit landings when tires lose contact; no keyframe-only jumps.
- Car body yaw is dynamic, not always tangent to the movement path.

## Mandatory Blender workflow
Inspect scene read-only -> resolve material ambiguity -> preserve source -> determine scene/vehicle/driver profiles -> validate road geometry -> solve -> bake in independent collection -> export telemetry -> verify -> preview and report.

## Acceptance checks
Lane/track margins, contact penetration, speed/acceleration/force utilization, steering and yaw continuity, wheel spin and suspension travel, determinism, convergence and honest uncertainty labeling. Camera cannot conceal or override physical flaws.

## Known source limitations
This version discusses public GT3 references with explicit provenance (real instrumented values versus simulation and video-derived traces). Sim telemetry must not be relabeled as real measured data; unverified wheel/tire data cannot be presented as a vehicle-calibrated result.

**To publish the full manuscript verbatim:** copy the original Library Markdown into this file in a future commit. The full source has not yet been transferred into GitHub by this synopsis commit.
