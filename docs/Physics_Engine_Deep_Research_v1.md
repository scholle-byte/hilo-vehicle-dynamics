# Physics Engine Deep Research v1 — project synopsis

> **This is a synopsis, not the complete 33.5 kB manuscript.** Original: `Blender_Car_Physics_Engine_Deep_Research_v1.md` in the BLENDER_RENDER ChatGPT Library.

## Recommendation: hybrid backend
Build a Blender extension as scene inspector, configuration UI, vehicle/road rig mapper, preview/bake and diagnostics front end. Run a deterministic vehicle-motion solver independent of Blender timeline FPS and use versioned scene and profile schemas.

Evaluate **Project Chrono / Chrono::Vehicle** for an optional advanced physics backend, but only after a proof of concept on the actual Blender 5.3/macOS target environment. Do **not** make PyChrono a mandatory add-on import before compatibility has been established. A separable process/backend adapter is preferable to depending on Blender's bundled Python ABI.

Chrono's vehicle, driver, tire, powertrain and terrain modules are promising because they replace the need to implement every specialized mechanic from scratch. However, supported tire/terrain combinations, model fidelity, actual vehicle data, numerical stability, performance and binary compatibility are specific to the setup. Engine sophistication never substitutes for calibration.

## Three explicit quality promises
- **Animation Ready:** verified clear geometry and coherent movement.
- **Physics Informed:** force-limited car movement with documented approximate parameters.
- **Data Calibrated:** matching reference telemetry with quantified error over the calibrated scenarios, not a universal reality guarantee.

## Priority engineering tests
- Target macOS arm64/x86_64, supported Python and Blender extension packaging.
- Driver and tire model interfaces, reproducible fixed stepping, external simulation-to-Blender bake.
- Straight-line launch/shift, controlled braking, skidpad, slalom, combined-slip braking in a turn, bump/curb, airborne state and landing.
- 3D asphalt/terrain conversion, units and body/wheel transform consistency.
- Export time, XYZ, yaw, speed, lateral/longitudinal G, steering, brake, throttle, tire/wheel forces and contacts.
- Compare uncertainty bands and reference traces rather than tuning only for lap time.

## Current blockers
The available original research runtime ran Blender 4.3.2 Linux, not Blender 5.3/macOS, and did not have PyChrono installed. The newer Laguna Seca scene could not be opened there. The successful SUV demonstration was reported by the user but not available as a versioned test fixture. Therefore neither end-to-end Blender integration nor engine compatibility was confirmed.

## Engineering principle
Ship a stable baseline before selecting an expert engine, and separate Blender scenes/rigging, vehicle physics, driver behavior and visualization with explicit interfaces.

**To publish the full manuscript verbatim:** copy the original Library Markdown into this file in a future commit. The full source has not yet been transferred into GitHub by this synopsis commit.
