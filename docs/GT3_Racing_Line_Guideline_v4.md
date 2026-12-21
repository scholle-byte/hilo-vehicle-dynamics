# GT3 Racing Line Guideline v4 — project synopsis

> **This is a synopsis, not the complete original v4 document.** Original: `GT3_Racing_Line_Blender_Richtlinie_v4.md` in the BLENDER_RENDER ChatGPT Library.

The original v4 guidance covers physically informed GT3 racing-line generation and speed profile calculation based on a measured, drivable 3D road/track ribbon.

## Main principles
- A smoothed path, a racing line and a time-optimal trajectory are different outputs.
- Minimize estimated lap time by jointly considering path, speed, tire limits, engine/brake limits and corner sequences, subject to track bounds and vehicle footprint.
- Maintain track centerline, separate track boundaries, road elevation/normal/camber, local grip/curb classifications and explicit SI units.
- Use forward/backward speed planning, then closed-loop steering and vehicle dynamics rather than forcing each frame onto a path.
- Model combined longitudinal/lateral tire utilization, vehicle yaw and sideslip, axle/wheel loads, aero and powertrain.
- Evaluate braking zones, apex/exit compromise, kerb use, contact and stability on 3D track geometry.
- Save versioned runs with diagnostic telemetry, assumptions and repeatable test cases.

## Reference provenance
The original researched real AMG GT3 Evo Valencia telemetry as a limited external benchmark, simulator telemetry including Laguna Seca Audi R8 LMS, and example single-lap Sim topspeeds. These are different evidence classes and must not be merged into fabricated universal GT3 specifications. Inconsistent source vehicle metadata are a blocker for parameter calibration until verified.

## Laguna Seca regression
The Laguna Seca Corkscrew scene (T7/T8/T8A) is a target validation scenario for elevation drop, kerb contact, braking/rotation, corner exit, wheel-surface contact and lane compliance. It still requires a runnable compatible Blender environment and a known-good reference animation.

**To publish the full manuscript verbatim:** copy the original Library Markdown into this file in a future commit. The full source has not yet been transferred into GitHub by this synopsis commit.
