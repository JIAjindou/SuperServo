# R1 Lite · two-arm cube experiment

## Six turns in 54.01 seconds

[Full recording and synchronized replay](https://jiajindou.com/precise-control/#r1-cube) · [Original simulator window](example/skydive.mp4) · [Submitted waypoints](example/route.txt) · [Timing](example/timing.json) · [Offline audit](example/optimality.json)

One MuJoCo trial, timed from submitting the prompt through Finish trial, including all waits. The first scan ended at 16.85 s. The first turn started at 40.25 s. The six quarter turns ended at 50.38 s. Sky requested placement and released the cube about 3.8 mm from its starting center in the table plane. Motion took 20.65 s of wall time. The rest includes planning, UI operations and waiting.

The random draw was the regular sequence `U R U R U R`. After the earlier four-turn interface rejected a longer batch, we stopped that attempt and restarted Skydive on the same scramble with the batch limit increased. The recorded run submitted `R' U' R' U' R' U'` in one ROUTE. A separate search after the run verified a six-turn minimum under the U/R restriction. This single repeat is not a success rate. Restarting the app does not establish server-side memory isolation.

### Exact Skydive prompt

> Use only R1 Lite Cube Lab. Solve from scratch as fast as possible in the fewest U/R quarter turns. Click cube top, Pick from RGB-D, Run ROUTE, then Flip & inspect. Read the camera net and immediately run your shortest candidate as one ROUTE. Place and Run ROUTE to return upright to the start. Finish trial. No files, code, other apps or previous solutions.

### Reproduce on macOS

Use Python 3.11 with Tk and Menlo. Start at the repository root. The model fetcher downloads the pinned upstream URDF and ten meshes and verifies each file against `assets.sha256`. Review upstream terms before reuse.

```bash
python -m pip install -r precision/pin-insertion/code/requirements.txt
cd precision/r1-cube/code
python fetch_robot.py
python summarize.py ../example
python replay.py ../example
```

Replay uses recorded actions and the window video to generate `../example/paired.mp4`. It does not call Sky. To run a new random challenge, use `python console.py --six --fast --sky` and submit only the prompt above in Skydive. For the same initial puzzle add `--repeat-scene ../example`. The capture option records the window locally. See timing instructions below before recording. Keep the example, scramble, score and evaluator outside Sky's view.

### For the hardware team

| Component | What the simulation assumes | What to measure on the rig |
|---|---|---|
| Pickup | 66 mm upright cube, calibrated head RGB-D, fixed tabletop | Camera intrinsics and table transform, grasp offset, jaw aperture |
| Inspection | `inspection.py` performs wrist rolls and handovers. `wrist_net.py` rectifies measured pixels with fixed quadrilaterals. | Recalibrate each view and face orientation. Check visibility, slip and grip after each transfer. Occluded colors remain unknown. |
| Execution | `waypoints.py` expands face tokens. `servo.py` tracks ROUTE using encoders and limited torque commands. | Check tool frames, actuator interfaces, sensor timestamps, joint limits and contact forces. Simulation speed factors and waypoints are not hardware commands. |
| Verification | `run.py` switches the active hinge, indexes a settled layer and updates sticker state. Physics pauses while Sky decides. | A physical cube can jam, slip or turn multiple layers. Verify each turn optically and monitor the grasp continuously during waits. |

No hardware driver or real-world validation is included.

## Interactive controls

Run from this directory's `code` folder in the SuperServo MuJoCo environment. Keep the sibling `bottle-cap` and `conveyor-bin` folders available.

```sh
python check.py
python console.py
```

The first command runs eight scripted mechanical checks with pickup displaced by ±6 mm, verifies the turns, handovers, clearance from joint limits and free fall on release. The second opens the interactive simulator with a fresh two-turn scramble. Use `--four` for four alternating U/R turns. Start with a mouse click on the cube top in the head view. The readout gives the clicked surface and estimated center in table millimeters. Insert XYZ copies the surface point to the cursor. Pick from RGB-D optionally drafts the approach, grasp and transfer waypoints from the measured center and tool calibration. It requires a valid depth selection and an empty editor, previews the trajectory, and leaves execution to the operator. The motion is never submitted automatically. Enter one line per waypoint in the editor, then Preview ROUTE and Run ROUTE (Command-Return). A pickup example for center (320, 0, 33) is shown below.

```text
R 320 -14 112 0 1.7 stop
R 320 -14 45 0 0.55 close
R 370 -204 146 0 1.45 stop
```

Columns are arm, XYZ in mm, local tool roll in degrees, segment seconds, and action. A `pass` point continues smoothly to the next point for the same arm. Rows run in order with the other arm holding its target. The chart overlays planned TCP paths in cyan for the right arm and amber for the left. Arrows indicate wrist roll. Dots follow encoder-based forward kinematics.

After lift, enter one to eight space-separated turns from U, U', R and R'. Preview expands each turn into editable absolute waypoints with one blank line between turns. Each block must have one turning wrist. Positive tool roll is CW facing that layer. Review the wrist cameras after the batch. After visual verification, type `Place` alone and preview it. The return uses the pickup row plus the calibrated grasp offset, transfers to the overhead hand if required, opens near the surface, then retracts both arms. Run ROUTE, wait for PLACEMENT COMPLETE and click Finish trial to write the score. The audit requires a solved puzzle within 10 mm of the start center, low residual speed, open hands, arms at rest and no drop before placement. Use `prompt.txt` for all scramble lengths. It provides only the task goal and operator boundaries. Keep the example above, calibration notes, scramble and motion logs outside the agent input. Use a fresh agent session for a cold-start test. Reusing a desktop agent across demonstrations may carry prior task experience forward. Sky selects pickup waypoints, move order and direction. The simulator supplies calibrated transfer, turn and placement primitives and a size-based estimate of the center around a clicked top surface.

The console defaults to 2× command timing. Segment seconds are nominal. ROUTE evaluates the original curve on a doubled time base and scales feedforward velocity and acceleration by two and four respectively. The control period remains 2 ms. Use `--normal` for nominal timing. Use `--ideal` to disable sensor perturbations and added latency. The simulation-only defaults are assumptions for sensitivity testing, pending real measurements.

| Signal | Simulation assumption |
|---|---|
| RGB | Shared-channel intensity noise with 2 levels RMS on 8-bit pixels |
| Depth | Independent 1 mm Gaussian noise and 1% missing pixels |
| Camera | 50 ms image history during motion, then a 50 ms settle wait at the decision boundary |
| Joint encoders | 0.00003 rad position noise and 0.001 rad/s velocity noise, Gaussian |
| Command channel | One 2 ms cycle delay for the limited command, also accounted for by the observer |

`python compare_routes.py results/ID` replays the submitted rows at nominal and double speed with ideal sensors, then at double speed with the saved control noise seed. This holds Sky's decisions and the pickup coordinates fixed. It does not re-evaluate image perception. No artificial delay is added to the language model.

On macOS, `console.py --sky` captures the simulator window. Sky is a separate operator. Recording export requires the original submission timestamp saved by `cap_timing.confirm_send` and a completed trial. Run `python ../../bottle-cap/code/cap_window.py results/ID` followed by `python replay.py results/ID` to produce the full window and synchronized external replay. Waiting is included in wall time. Physics pauses at decision boundaries.

## Scope

- The [Galaxea robot descriptions](https://github.com/userguide-galaxea/robot_descriptions/tree/a19269bcff8c7924dbdf205184f2934f835d60b8) supply `r1lite_description/urdf_r1lite_2025.urdf` (locally lite.urdf) and visual meshes from `a1x_description/meshes`. The fetch script retrieves them from that revision.
- Both arms follow the URDF joint offsets, axes, limits, link masses and inertias. The torso is stationary. Estimated fixtures, the wrist housings, wiring, contact pads, armature, friction, cameras and lighting are approximations. The table frame puts the mounts 100 mm above the surface at ±335 mm, with a 66 mm cube initially 320 mm forward. Known size and upright orientation are assumptions. The featured run uses noisy depth. The table and curtains are procedural.
- Sky receives the head and two wrist views plus operator telemetry. The plan uses a depth crop to locate the tabletop pickup. Subsequent poses are commanded relative to a fixed handover target. No state-based correction for slip. One turn triggers scripted grasp, transfer and wrist motion as needed. Sky selects turns from the visible images. No solver supplies moves. Ground truth is used for simulated physics, face indexing and offline scoring.
- The original `cap_route.references` and `route.optimize` generate minimum-jerk references with synchronized axial rotation. The adapter uses analytic six-axis IK and the Jacobian derivative for joint feedforward. Both 500 Hz computed-torque loops use nominal arm-only models and the original velocity observer with a zero uncoupled seventh channel. NDO receives the saturated torque command. Gripper position targets ramp over 190 ms with 270 ms total dwell at nominal speed. Dynamics advance at 3 kHz.
- The puzzle has a free base and one passive indexed layer selected by the commanded face. Changing the active axis transfers pose and velocity. Measured rotation within 6 degrees of a quarter turn advances the sticker permutation at rest. The simulator currently models only U and R, including their inverses. It does not simulate a full interlocking cube, calibrated actuator response or arbitrary scrambles. Keep this experiment in simulation.

## Shortest-turn evaluation

For the next trial use a fresh Skydive session, a new simulator instance and only the text in `code/prompt.txt`. Keep prior runs, demonstration prompts and scramble metadata out of the agent input. A request to start from scratch does not clear a session's memory. Record whether a fresh session was available. Once Finish trial has closed the simulator, run `python audit_moves.py results/ID`. The audit uses breadth-first search over the four supported quarter turns. Every command counts, including corrections. A half turn costs two. The agent sees no minimum or suggested moves from this check.

## Fixed-route speed experiment

Run `python speed_test.py results/ID uniform 2 3 4 4.98 5` to time-scale the submitted path, or `python speed_test.py results/ID 4.55 7 7.05 7.1` to cap segments involving wrist roll at 4.55× nominal. These experiments require a recorded noisy run. The seed, actions, nominal knot times and contact model come from that one run. Jaw slew and dwell scale up to 3.2×. Position and speed limits are checked at the controller cadence. The search checks the returned state, layer indexing, arm contacts, drop, placement and joint limits. Results in `sweep.jsonl` measure simulation time only. Timing factors above 2× are experimental and do not change the interactive default.

Use `python console.py --sky --four --fast` to exercise the fastest previously accepted time scaling with a new four-turn scramble. Replace `--four` with `--six` for a random six-turn challenge. The nominal timing factors are 7.05× for translation, 4.55× for segments with wrist rotation and 3.2× for gripper motion. This option fixes noise seed 2239059175. The speed screen checks limits on measured joints at 500 Hz. Results for one route do not guarantee feasibility of other routes. Operator input is required. An open approach is recorded separately from a pickup. Closure and encoder aperture indicate a possible grasp and do not establish that the cube is held.

### Physical inspection

After pickup the operator may click **Flip & inspect**. The holding wrist rotates the free puzzle while the other wrist camera captures the sides. A transfer exposes the underside, then the arms switch back. The scan uses ordinary grip and torque commands. It does not assign the cube pose, read out stickers or increment the turn counter. The six labeled images and rectified net come from noisy camera frames saved as `scan-*.png`. Their labels follow the commanded scan orientation. Fingers, slip and perspective can obscure stickers. The photos retain the turn count at capture. Scan again after moves to refresh them.

For a controlled comparison with a previously generated scramble use `--repeat-scene results/ID`. Only the initial scramble is reused. No turn list is supplied to Sky. Run `python summarize.py results/ID` after Finish trial to compute elapsed times and check the move count. Non-execution time includes pauses, UI and planning.
