# Prototype checks and priorities

## 0.1.0 · Offline motion for paved roads

This release turns a centerline or an ordered quad strip into a repeatable Blender take. The renderer consumes keyframes. A new camera or a different render sample count cannot change the car's line. Changing the scene FPS after baking requires a new bake to preserve timing.

| Check | Result and scope |
| --- | --- |
| Numerical suite | 26 passing tests covering geometry, dynamics, seam continuity, caps, clearance, determinism and export. |
| Seeded stress suite | 1,000 synthetic drives. 800 open and 200 closed. 125 race searches, 375 center runs and 250 per lane. The test includes trajectory, sampled pose, footprint, speed and force checks. |
| Blender 4.3.2 on Linux | ZIP installation and removal plus six integration scenarios. These include curve transforms, lane driving, a cyclic course, controls, a rigid copy and failure cleanup. |
| Default downhill demo | 1,116 wheel measurements on the generated asphalt. Worst sampled absolute tire gap under 1.5 mm. Minimum low-body clearance over 27 mm. |

The contact test checks a proxy against triangles on the generated preview road at integer frames and the last physical key. It cannot certify a third-party rig, the original source mesh or the time between frames. The lateral footprint uses nominal profile dimensions. Decorative parts of a model may protrude. Generic grip and acceleration limits have no vehicle-specific calibration.

## Next experiments in priority order

1. **Test Blender 5.x on macOS.** Exercise the Action slots, enable and remove the ZIP, reopen a saved take and compare keyed wheel transforms with the embedded CSV. Verify an existing production rig before making a compatibility claim.
2. **Fit a real rig and measured road.** Map local wheel axes and pivot offsets explicitly. Compare all four tire shoulders with the original render mesh, then add a swept tire envelope for raised and serrated curbs. Keep the current contact check as a baseline.
3. **Move from planned motion to feedback.** Add a forward-integrated bicycle model with identified axle parameters, steering and throttle controllers. Measure deviations after a steering perturbation, combined braking and a change of grip. Preserve the deterministic path model for shot blocking.
4. **Calibrate on held-out traces.** Import real and simulator telemetry separately. Compare speed, brake location, lateral acceleration, yaw and steering by distance. Report residuals and parameter provenance for each car and surface. Reserve validation laps before tuning.
5. **Evaluate optional backends.** Benchmark a separate Chrono process against the same braking, skidpad and bump inputs. Require repeatable trajectories, stable wheel transforms and a documented platform matrix. Add mixed surfaces, jumps or drift only when the tire and contact assumptions support them.

This project currently has no calibrated tire-slip model, aerodynamic map, collision solver or autonomous traffic system. No license has been selected.
