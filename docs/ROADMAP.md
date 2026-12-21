# Roadmap — HILO Vehicle Dynamics

## Milestone 0 — engineering baseline

- Select a license deliberately; document external dependencies and third-party data provenance.
- Establish supported Blender/Python/OS matrix and a clean local development setup.
- Define the vehicle/road scene schema, SI units, model coordinate conventions, input checks, and run metadata.
- Add continuous tests for deterministic trajectory generation and diagnostics.

**Gate:** same inputs produce identical simulation samples; invalid scales/road meshes are rejected clearly.

## Milestone 1 — installation and one simple vehicle

- Package a minimal Blender extension with scene inspector, a vehicle rig wizard, preview, and nondestructive bake.
- Build the default speed planner with finite acceleration/deceleration, curvature and lane/track constraints.
- Write CSV/JSON diagnostics and a test animation with wheel spin, suspension cues, steering and pitch/roll.

**Gate:** install/uninstall without changing the source scene; no geometry penetration, animation jumps, or lane departure on a known fixture.

## Milestone 2 — physics-informed closed-loop driving

- Couple a dynamic bicycle / four-wheel model to longitudinal and lateral controllers.
- Implement combined tire-force limits, axle loads, brake and powertrain profiles, and robust low-speed behavior.
- Add proper 3D surface queries, road camber/grade, tire contact and curb response.
- Compare frames, slip angles, speed, yaw, steering, and wheel contact against reference traces.

**Gate:** dry/wet, mass, tire grip, drivetrain, and setup changes cause physically consistent differences, without control oscillation.

## Milestone 3 — engine feasibility gate

- Test Project Chrono as a separately executed backend using a pinned environment, on the user's actual Blender 5.3/macOS hardware.
- Test supported Python, macOS architecture, tire/terrain/driver models, numerical stability, determinism and data exchange.
- Compare against the default solver on standardized straight-line, braking, skidpad, slalom and bump tests.

**Gate:** documented working integration and repeatable results; otherwise retain optional/backend-neutral architecture.

## Milestone 4 — production scenarios

- **Street:** road lane following, speed limits, sight distance, traffic interactions, comfort.
- **GT3:** racing line, banking, curbs, brake/throttle management, calibrated telemetry comparisons.
- **Rally:** mixed surface grip, realistic suspension travel, airborne states and landing contact.
- **Utility:** SUV, van and heavy vehicle presets based on distinct models; unsupported classes explicitly flagged.

**Gate:** approved regression scenes for each class; no claim of model accuracy without corresponding identification data.

## Milestone 5 — release quality

- Installer, UI/UX tests, API and file-format versioning, crash-safe backup, example scenes, CI, release packaging and clear error handling.
- Public user documentation, versioned parameter sets, provenance, benchmarks and known limitations.

## Current evidence / blockers

The project currently provides specifications, not runnable code. The referenced Laguna Seca file could not be inspected with the older available Blender binary; a target-machine test is required. PyChrono was not installed in the original research environment, and the macOS binary/dependency compatibility is unknown. A reproducible fixture for the reported successful SUV drive must still be collected.
