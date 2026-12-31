> Archiv der Version 0.2. Die [Dokumentation für Version 0.3](../START.md) beschreibt die Änderungen an Fahrwerk, Reifenlast, Curbs und Geschwindigkeitsplanung.

# Prototype checks and priorities

## 0.2.4 · Subframe motion · 2026-12-31

The Blender bake now samples the trajectory four times per frame up to 30 fps and twice through 60 fps. Disable **Subframe keys** for one regular key per frame as in `af57f26`. The duration, timeline FPS, road, camera mark and 120 Hz tire audit stay independent of key density. The CSV includes all baked samples. Larger takes use more memory and reach the key budget earlier.

- `tests/blender_subframes.py`, Blender 4.3.2 Linux, Downhill S, GT Race preset, tire response on, 24 fps. Measured Blender transforms at 2,243 instants against the same solver sampled at 192 Hz. Switching from 24 to 96 keys/s reduced peak 3D position error from 3.693 to 0.236 mm, wheel rotation error from 0.4313° to 0.0270° and steering error from 0.0351° to 0.0030°. This measures interpolation fidelity, not real vehicle calibration or rendered blur.
- At one eighth of a frame past each whole frame, 1,124 tire samples per bake, peak absolute mesh gap increased from 1.650 to 1.940 mm. Minimum low-body clearance stayed above 34 mm. Denser keys alone do not repair tread or surface geometry. The separate default proxy check at whole frames and endpoints remained below 1.517 mm across 1,072 samples.
- 51 Python tests, 100 mixed and 100 marked tire stress runs with `--subframes`, isolated ZIP installation and all eight Blender scripts passed. Locked marks, scene time scaling, save/reload and CSV alignment passed. Extreme time stretching that would collapse regular keys is rejected before creating a take. The panel contact check still uses timeline frames.

## 0.2.3 · Find car from selection · 2026-12-31

One action locates the nearest assembly with four named corners, estimates its forward axis from evaluated bounds, then checks the actual tire geometry and body before changing the setup. The original Pin car action remains available. No solver changes.

- Blender 4.3.2 Linux ZIP comparison on the synthetic example. Starting at default +X with no corrections, Pin car on `903c285` followed by inspection worked in 1/16 combinations. Find car from selection worked in 16/16. The matrix covers a root, body mesh, tire and caliper across +X, −X, +Y and −Y. This measures a shortcut on one fixture, not general import accuracy.
- `tests/blender_find_car.py` also exercises shifted origins, centimeter scale, source preservation, German group names, a pinned road and nine refusal cases. The resulting straight drive had 396 wheel samples, zero misses and maximum absolute gap below 0.736 mm.
- Clean ZIP install, enable, bake and removal, seven Blender scripts, 49 Python tests and 200 stress runs (100 mixed, 100 marked tire cases, indices 0–99) passed. No macOS or Blender 5 test.
- The shortcut requires four unambiguous corner labels and a plausible body. It declines shared wheels-only branches and manual overrides. Consistently mislabeled models can still point backward. Confirm Forward before baking.

## 0.2.2 · Steering at open road ends · 2026-12-31

On `b42ee4d` a constant left arc could produce right steering at both ends. Endpoint secants distorted the first and last Hermite spans. Odd reflection in the road filter also inverted the bend. Open roads now use one-sided quadratic tangents and continue the second difference into the filter padding. A tapered correction keeps the authored endpoints fixed. Closed circuits retain their periodic rules.

- Blender 4.3.2 Linux, both ZIPs, 17-point open poly curve, 40 m radius, 2 radians, GT Center with tire response, 60 km/h, 24 fps. Keyed front-left steer at start/end changed from −0.455° / −1.057° to +3.917° / +3.906°. Peak sampled steering rate over the shot fell from 40.38°/s to 0.44°/s. These are fixture results, not steering limits.
- On that arc, 468 sampled tread contacts, zero misses and maximum absolute gap below 0.723 mm. Independent downhill proxy test measured 1,072 contacts, maximum absolute gap below 1.517 mm and at least 29.88 mm low-body clearance.
- Clean ZIP install, bake and removal, all six Blender scripts and 49 Python tests passed. Regressions cover both bend directions, three point densities, uneven spacing and ambiguous ends. 200 mixed and 200 marked tire runs (indices 0–199 each) passed without warnings.
- If the inferred terminal quadratic bows more than a quarter of the narrower local road width from its chord, the importer now asks for more points. This is a geometry safeguard. Re-bake older shots to update steering and recheck timing because the path length and speed plan can change.

## 0.2.1 · Nested wheel assemblies · 2026-12-31

On baseline `98f45f4`, four Knuckle parents made a successful bake with no spinning tires. The measured tire now always rotates. For attachments the closest recognized part label takes precedence. A steering knuckle no longer triggers the steering wheel exclusion.

- `tests/blender_axles.py` on Blender 4.3.2 Linux, synthetic downhill Race take. Correct parents increased from 4/12 to 12/12 for four tires, four rim/disc meshes and four caliper parts. Checked hub-relative transforms at frames 18, 83 and 146 and verified unchanged source geometry. Across 282 sampled poses, 1,128 contacts, zero misses, range −1.790 to +1.403 mm (rounded outwards).
- Isolated ZIP install, enable, bake and removal passed. All six Blender scripts passed, including save/reload and the independent proxy check (1,072 wheel samples, maximum absolute gap 1.502 mm rounded up).
- 47 Python tests passed. 100 mixed drives and 100 marked tire runs (indices 0–99 each) completed without warnings. No solver changes.
- Remaining risk: ambiguous or unnamed accessories under fixed assemblies. Inspect a real production hierarchy and make the assignment visible before baking. No macOS or Blender 5 test.

## 0.2.0 · Vehicle setup, marked takes and tire checks

The vehicle can now be measured from four separate tires and an upright parent. A marked shot can change the line and shift the take on the timeline. The optional [tire response](TIRES.md) feeds estimated axle demand back into planning. The default unmarked kinematic mode remains available for blocking. See the [German walkthrough](SCHNELLSTART.md).

| Check | Result and scope |
| --- | --- |
| Python / NumPy | 47 passing unit and integration tests. Regression cases include steering on a speed-limited straight, a 240 fps bake, an unsafe low-fps interpolation chord, and a cursor exactly on the circuit seam. |
| Seeded stress suite | 1,000 mixed-mode runs and 1,000 race runs with tire response and an exact random mark. Both runs use the same family of 800 open and 200 closed synthetic roads. No warnings in these tests. |
| Blender 4.3.2 on Linux | Clean ZIP install and removal, six bake scenarios, imported geometry, four forward axes, mirrored meshes, caliper behavior, per-object materials, unit scaling, save/reload and CSV export. |
| Camera timing | Two marks were hit at frames 143 and 223 on a transformed, banked road at 24/1.001 fps. Keys and CSV survived reopening. Separate 0.5× and 2× scene time mappings hit frame 119. |
| Mesh checks | Automatically rigged example in the inspection test, 1,160 sampled wheel contacts, no misses, largest absolute gap below 1.6 mm. Deliberate surface height errors of +36 and −20 mm were found with the expected signs. The panel test uses rays. |
| Independent proxy check | Signed nearest-triangle distances over 1,072 wheel samples, maximum absolute gap below 1.51 mm and minimum low-body clearance above 29 mm on the unmodified synthetic downhill demo. |

The two contact checks use different measurements. The panel samples lower tread vertices along the suspension axis. The standalone script finds the nearest asphalt triangle at low wheel and body vertices. Both check sampled poses on a static mesh. Their results describe only these fixtures.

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
2. **Test production hierarchies.** Exercise more rim, caliper and tire naming conventions and visualise the four detected pivots before baking. Extend the new static contact inspector to a swept tire envelope for raised and serrated curbs. Keep the current contact check as a baseline.
3. **Test forward dynamics against the new inverse model.** Add a forward-integrated bicycle model with identified axle parameters, steering and throttle controllers. Measure deviations after a steering perturbation, combined braking and a change of grip. Preserve the deterministic path model for shot blocking.
4. **Calibrate on held-out traces.** Import real and simulator telemetry separately. Compare speed, brake location, lateral acceleration, yaw and steering by distance. Report residuals and parameter provenance for each car and surface. Reserve validation laps before tuning.
5. **Evaluate optional backends.** Benchmark a separate Chrono process against the same braking, skidpad and bump inputs. Require repeatable trajectories, stable wheel transforms and a documented platform matrix. Add mixed surfaces, jumps or drift only when the tire and contact assumptions support them.

This project currently has no calibrated tire-slip model, aerodynamic map, collision solver or autonomous traffic system. No license has been selected.
