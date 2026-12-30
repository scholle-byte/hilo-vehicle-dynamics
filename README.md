# HILO Vehicle Dynamics

Generate an editable vehicle shot in Blender. Choose a road, a car and a line, then bake motion, wheel articulation and telemetry into a new take. **0.1.0 is a CGI prototype** for continuous paved surfaces. The profiles are generic and the vehicle is constrained to its planned path.

## First drive

1. Build the installer with `python build_addon.py` from the repository root. This step only needs Python. Use the resulting **HILO-Vehicle-Dynamics-0.1.0.zip** directly if you already have it. The entire GitHub source archive has a different structure.
2. In Blender, open Preferences → Add-ons → Install from Disk, select the ZIP and enable **HILO Vehicle Dynamics**. This is a legacy add-on.
3. In Object Mode, open the 3D Viewport sidebar with **N**, then select **HILO**. Leave **Downhill S**, **Race**, **GT** and **Animated proxy** selected. Click **Generate Drive**, then **Set range** and **Select rig**. Frame the selection with Numpad Period and press Space.
4. Use **Shot cues** to inspect peak braking, peak lateral load and minimum speed. Change the line to **Center** to bake a reference. Hide the previous collection when comparing overlapping takes.

The add-on does not contact a server. It uses Blender's bundled Python and NumPy. Installation, bake, export and removal were exercised in Blender 4.3.2 on Linux. Support for later Action APIs is implemented but remains unverified on Blender 5.x and macOS. No third-party physics engine is required.

## Work with your own scene

| Input | What to provide |
| --- | --- |
| Active object · Curve | A single poly or Bézier centerline in travel order, open or cyclic. Set full road width in metres and bank in the panel. |
| Active object · Mesh | One open strip of quads. Vertices must be successive edge pairs in travel order. Width and banking come from the pairs. |
| Animated proxy | A stylized placeholder with four articulated wheels and a sprung body. |
| Controls only | Parent your model parts to the generated body and wheel controls. Local +X is forward, +Y left and +Z up. |
| Rigid vehicle copy | A one-time auto-fitted copy of an existing mesh hierarchy. Its wheels remain fixed. |

The route reader uses the original control structure at its world transform. Apply any required road deformation to a working copy first. Use a simple, smooth ribbon without forks or abrupt height changes. Self-crossings, traffic, collisions and curb impact are outside the model. Check alignment against your original asphalt, especially when using a low wheel camera.

For a road shot, try **Coastal road → Right → SUV**, a 70 km/h cap and pace 0.48. The lane modes include the center divider in the clearance check. For a track shot, try **Closed circuit → Race**. Change **Grip** to 0.65 to study a lower-grip run. It is a scalar sensitivity test, without a weather model. Entry and exit values are speed caps on open sections. The solver can go slower when required.

## How a take is built

- **Geometry.** Resample the 3D centerline at approximately one metre, resolve road frames and reject collapsed sections. Estimate the lateral footprint using vehicle dimensions and heading.
- **Line and speed.** Search up to 31 candidates, including the centerline, low-curvature offsets, a shorter inside path, apex timing changes and local refinements. Recompute the speed profile and travel time for each feasible candidate. The selected line is the quickest one found in this search. There is no global optimality guarantee.
- **Force budget.** Project gravity, grade, banking and normal acceleration into a local road frame. Sweep the speed envelope in both directions, share tire capacity between braking and cornering and smooth acceleration transitions.
- **Animation.** Use an inverse bicycle model, dual front steering angles, individual wheel travel and rotation, damped pitch, roll and heave. Compute body response and wheel phase on a grid of at least 120 Hz before sampling the shot.
- **Verification.** Reproject six footprint samples per exported pose. Store the conservative clearance, measured sample clearance, candidate times, run ID and cues on the take. The CSV is embedded as a Blender text block and can also be exported. A run ID fingerprints numerical inputs and package version. It is not a unique identifier for different edits of the same version.

## Reproduce the checks

For standalone use, install NumPy in Python 3.11 or newer. The test scripts use synthetic roads. Run the Blender scripts with a clean startup.

```sh
python -m unittest discover -s tests -v
python tests/stress.py
python examples/review.py
python build_addon.py
blender -b --factory-startup --python-exit-code 1 -P tests/blender_smoke.py -- HILO-Vehicle-Dynamics-0.1.0.zip
blender -b --factory-startup --python-exit-code 1 -P tests/blender_contact.py
blender -b --factory-startup --python-exit-code 1 -P examples/demo.py -- drive.blend
```

Open the generated **HILO-Review.html** offline to compare nine takes. It uses the same solver as Blender. The demo script requires a fresh output filename and creates a standalone shot with four cameras. Playback of the baked shot works without the add-on.

## Technical reading

- [Engine comparisons, camera checks and signal definitions](docs/ENGINE_NOTES.md)
- [Measured prototype checks and development priorities](docs/ROADMAP.md)
- Earlier design summaries for [vehicle motion](docs/Vehicle_Dynamics_Guideline_v5.md), [engine selection](docs/Physics_Engine_Deep_Research_v1.md) and [GT racing lines](docs/GT3_Racing_Line_Guideline_v4.md) describe the broader research goals.

The candidate search draws on the distinction between path length, curvature and elapsed time in [TUM's racing trajectory work](https://github.com/TUMFTM/global_racetrajectory_optimization). The road-frame model is informed by [Rowold et al. on three-dimensional race tracks](https://arxiv.org/abs/2304.10954). The NumPy implementation was written for this project.

## License

No license has been selected for this repository.
