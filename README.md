# HILO Vehicle Dynamics

Physics-informed autonomous vehicle animation for Blender — a research-stage open-source project.

## Status

**Research and architecture only.** No working Blender add-on, vehicle solver, or validated vehicle profiles are published yet. Do not treat this repository as a ready-to-install product or a validated vehicle simulator.

## Goal

Generate credible vehicle motion in Blender from short natural-language instructions. Support road cars, SUVs, GT3, rally, off-road, and later more vehicle classes through distinct physical profiles. Preserve source scenes, produce reproducible animation bakes, and expose diagnostics and uncertainty rather than inventing physical accuracy.

## Technical direction

- **Blender extension:** scene inspection, road and vehicle rigging, user choices, preview, bake, and diagnostic UI.
- **Default deterministic solver:** path planning, speed profiles, tire-force constraints, closed-loop steering and vehicle pose.
- **Optional expert physics:** evaluate Project Chrono/Chrono::Vehicle via an isolated compatibility proof of concept, not as an assumed working dependency.
- **Validation:** repeatable road, rally, and Laguna Seca test scenes with measured checks for steering, slip, ride height, wheel contact, lane/track limits, and animation continuity.

## Documentation

- [Vehicle Dynamics Guideline v5](docs/Vehicle_Dynamics_Guideline_v5.md) — physics models, vehicle and driving scenarios, prompt-to-animation workflow.
- [Physics Engine Deep Research v1](docs/Physics_Engine_Deep_Research_v1.md) — engine comparison, architecture, integration constraints, and validation strategy.
- [GT3 Racing Line Guideline v4](docs/GT3_Racing_Line_Guideline_v4.md) — racing-line and GT3-specific foundation.
- [Roadmap](docs/ROADMAP.md) — implementation sequence and acceptance gates.

## Important constraints

Project Chrono and PyChrono have **not** been tested in the target Blender 5.3/macOS setup. The referenced Laguna Seca `.blend` scene could not be opened in an older Linux Blender environment. The successful SUV demonstration is not yet available as a versioned regression fixture. Documentation contains approximations and third-party data; published numbers are not universal calibration parameters.

## Contributing / license

Feedback and reproducible test scenes are welcome. **No open-source license has been selected yet.** Public visibility does not, by itself, grant reuse or redistribution rights. A license and contribution policy should be selected before accepting substantive external contributions.
