# HILO Vehicle Dynamics

[Version 0.3 · Fahrwerk, Ergebnisse und Grenzen](START.md)

Generate an editable vehicle shot in Blender. Choose a road, a car and a line, then bake motion, wheel articulation and telemetry into a new take. **0.3.1 is a CGI prototype** for continuous paved surfaces. The profiles are generic and the vehicle is constrained to its planned path.

[Deutscher Schnellstart mit eigenem Fahrzeug und Kameramarke](docs/SCHNELLSTART.md)

## First drive

1. Build the installer with `python build_addon.py` from the repository root. This step only needs Python. Use the resulting **HILO-Vehicle-Dynamics-0.3.1.zip** directly if you already have it. The entire GitHub source archive has a different structure.
2. In Blender, open Preferences → Add-ons → Install from Disk, select the ZIP and enable **HILO Vehicle Dynamics**. This is a legacy add-on.
3. In Object Mode, open the 3D Viewport sidebar with **N**, then select **HILO**. Click the **Race** preset and leave **Downhill S** and **Animated proxy** selected. Choose **Bake & frame** and press Space. The original **Generate Drive** action still leaves your timeline and viewport unchanged.
4. Use **Shot cues** to inspect peak braking, peak lateral load and minimum speed. Change the line to **Center** to bake a reference. Use **Solo take** to isolate one take on the active view layer, including its renders. **Restore all** restores the saved exclusions.

The add-on does not contact a server. It uses Blender's bundled Python and NumPy. Installation, bake, export and removal were exercised in Blender 4.3.2 on Linux. Support for later Action APIs is implemented but remains unverified on Blender 5.x and macOS. No third-party physics engine is required.

## Work with your own scene

| Input | What to provide |
| --- | --- |
| Active object · Curve | A single poly or Bézier centerline in travel order, open or cyclic. Set full road width in metres and bank in the panel. |
| Active object · Mesh | One open strip of quads. Vertices must be successive edge pairs in travel order. Width and banking come from the pairs. |
| Animated proxy | A stylized placeholder with four articulated wheels and a sprung body. |
| Controls only | Parent your model parts to the generated body and wheel controls. Local +X is forward, +Y left and +Z up. |
| Auto rig • four wheels | Select a body panel or tire and click **Find car from selection**. The four separate tires or their parents need FL, FR, RL, RR or VL, VR, HL, HR labels. Use a straight rest pose and local +Z up. Review the measured wheels and Forward before baking. |
| Rigid vehicle copy | A one-time auto-fitted copy of an existing mesh hierarchy. Its wheels remain fixed. |

**Pin road** keeps the route while you select a car. **Find car from selection** checks the nearest named assembly and sets Source car, Forward and Auto rig together. It leaves existing settings untouched on failure. For anonymous tires, a shared wheels-only subtree, or an unusual body shape, select the common vehicle parent, click **Pin car**, set **Forward** and run **Check wheels**. Use **Wheel overrides** as needed.

Auto rig freezes the evaluated mesh hierarchy at the current frame. The take keeps shared material references, preserves object-linked overrides and fits axle dimensions from the source. Name calipers explicitly so they steer without spinning. Measured tires spin even under an upright. For other nearby parts the nearest recognized name controls rotation, so name discs and rims separately from the caliper. The baked copy and source can both appear at render time. Park the source out of shot. A single merged mesh, dual wheels, rig deformation transfer and arbitrary initial steering are outside auto-rig scope.

The route reader uses the original control structure at its world transform. Apply any required road deformation to a working copy first. Use a simple, smooth ribbon without forks or abrupt height changes. Self-crossings, traffic, arbitrary collisions and sharp steps are outside the model. The ribbon supports explicit ramped curb patches. Check alignment against your original asphalt, especially when using a low wheel camera.

For a road shot, try **Coastal road → Right → SUV**, a 70 km/h cap and pace 0.48. The lane modes include the center divider in the clearance check. For a track shot, try **Closed circuit → Race**. Change **Grip** to 0.65 to study a lower-grip run. It is a scalar sensitivity test, without a weather model. Entry and exit values are speed caps on open sections. The solver can go slower when required.

## Hit a camera mark

Apply a preset first. **Tour**, **Chase** and **Race** set pace, grip, profile and speed limits, enable tire response and clear any camera mark. In Race line mode enable **Camera mark**, place the 3D cursor on the road and click **Use 3D cursor**. Alternatively enter centerline progress and lateral offset in metres, positive to driver left. The reference is the road point midway between axles. Use zero tolerance to require the requested offset. With a tolerance the solver can try two offsets closer to center if necessary.

Enable **Hit at frame** and set a timeline frame. The planner recomputes the permitted line and braking points, then shifts the start of the take. Render frames stay on the sample grid and the physical endpoints keep their fractional keys. Negative preroll is retained even when the playback range starts at frame zero. Scene time stretching is compensated at bake time. Bake again after changing FPS or time mapping.

### Motion between frames

**Subframe keys** is on by default in Blender. At 24 fps it bakes 96 physical poses per second, including the quarter-frame times used by a centered 180° shutter. The rate is four samples per frame up to 30 fps, two through 60 fps and one above that. The scene FPS, shutter and motion blur settings stay untouched. The sampler uses the planned trajectory and the same 120 Hz response model. To keep the animation and CSV smaller, turn this option off before baking. Long shots may reach the 100,000 interval limit earlier.

The CSV includes subframes. Use `hilo_start + t * fps` for timeline positions. The report separates timeline `fps`, `substeps` per frame and nominal `key_hz`. The Python API keeps one sample per frame unless called with `run(road, settings, fps=24, substeps=4)`. Exact mark and endpoint keys may be off-grid.

## Check the tires from a low camera

After baking an animated proxy or auto rig, select a separate static **Asphalt** mesh or leave it empty to check the generated preview. **Quick check** tests up to 48 evenly spaced poses plus shot cues. **Every frame** tests integer frames and physical endpoints up to 2,000 instants. **Quarter frames + cues** adds quarter-frame samples and shot cues for up to 2,000 frames. **Error** subtracts planned wheel lift when telemetry is available. Click the worst discrepancy to inspect the wheel. Positive millimetres mean floating. A warning appears above 5 mm absolute error or if a wheel has no valid hit. Recheck after edits.

The check casts rays along the local suspension axes against the road evaluated at the current frame. It samples up to 256 low tread vertices per wheel, within ±0.5 m of the surface. It cannot certify moving roads, intervening subframes, tire deformation or a collision-free shot. It does not adjust the animation.

## How a take is built

- **Geometry.** Resample the 3D centerline at approximately one metre, resolve road frames and reject collapsed sections. Estimate the lateral footprint using vehicle dimensions and heading.
- **Line and speed.** Search up to 39 candidates per unmarked race search or 44 with a camera mark, including the centerline, low-curvature offsets, a shorter inside path, apex timing changes and local refinements. Recompute the speed profile and travel time for each feasible candidate. The selected line is the quickest one found in this search. There is no global optimality guarantee.
- **Force budget.** Project gravity, grade, banking and normal acceleration into a local road frame. Sweep the speed envelope in both directions, share tire capacity between braking and cornering and smooth acceleration transitions.
- **Animation.** Use an inverse bicycle model, dual front steering angles, individual wheel travel and rotation, damped pitch, roll and heave. Compute body response and wheel phase on a grid of at least 120 Hz before sampling the shot.
- **Verification.** Reproject six footprint samples at each exported pose and between consecutive keys. The optional [tire model](docs/TIRES.md) checks both axle demands and steering at 120 Hz, with up to four local corrections and seven global attempts. Actual accepted pace, cap and margin are in the take’s tire checks. Store the conservative clearance, measured sample clearance, candidate times, run ID and cues on the take. The CSV is embedded as a Blender text block and can also be exported. A run ID fingerprints numerical inputs and package version. It is not a unique identifier for different edits of the same version.

## Reproduce the checks

For standalone use, install NumPy in Python 3.11 or newer. The test scripts use synthetic roads. Run the Blender scripts with a clean startup.

```sh
python tests/verify03.py
python tests/stress_local_speed.py
python -m unittest discover -s tests -v
python tests/stress.py
python tests/stress.py --tires --count 1000
python tests/stress.py --subframes --count 100
python tests/stress.py --subframes --tires --count 100
python examples/review.py
python build_addon.py
blender -b --factory-startup --python-exit-code 1 -P tests/blender_smoke.py -- HILO-Vehicle-Dynamics-0.3.1.zip
blender -b --factory-startup --python-exit-code 1 -P tests/blender_subframes.py -- HILO-Vehicle-Dynamics-0.3.1.zip
blender -b --factory-startup --python-exit-code 1 -P tests/blender_contact.py
blender -b --factory-startup --python-exit-code 1 -P tests/blender_rig.py -- HILO-Vehicle-Dynamics-0.3.1.zip
blender -b --factory-startup --python-exit-code 1 -P tests/blender_find_car.py -- HILO-Vehicle-Dynamics-0.3.1.zip
blender -b --factory-startup --python-exit-code 1 -P tests/blender_axles.py -- HILO-Vehicle-Dynamics-0.3.1.zip
blender -b --factory-startup --python-exit-code 1 -P tests/blender_workflow.py -- HILO-Vehicle-Dynamics-0.3.1.zip
blender -b --factory-startup --python-exit-code 1 -P tests/blender_inspection.py -- HILO-Vehicle-Dynamics-0.3.1.zip
blender -b --factory-startup --python-exit-code 1 -P examples/auto_rig.py -- auto.blend
blender -b --factory-startup --python-exit-code 1 -P examples/demo.py -- drive.blend
```

Open the generated **HILO-Review.html** offline to compare marked tire and kinematic runs, line options and lane drives. It uses the same solver as Blender. The demo script requires a fresh output filename and creates a standalone shot with four cameras. Playback of the baked shot works without the add-on.

## Technical reading

- [Engine comparisons, camera checks and signal definitions](docs/ENGINE_NOTES.md)
- [Measured prototype checks and development priorities](docs/ROADMAP.md)
- Earlier design summaries for [vehicle motion](docs/Vehicle_Dynamics_Guideline_v5.md), [engine selection](docs/Physics_Engine_Deep_Research_v1.md) and [GT racing lines](docs/GT3_Racing_Line_Guideline_v4.md) describe the broader research goals.

The candidate search draws on the distinction between path length, curvature and elapsed time in [TUM's racing trajectory work](https://github.com/TUMFTM/global_racetrajectory_optimization). The road-frame model is informed by [Rowold et al. on three-dimensional race tracks](https://arxiv.org/abs/2304.10954). The NumPy implementation was written for this project.

## License

No license has been selected for this repository.
