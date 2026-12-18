# Reproduction notes

The release separates fresh MuJoCo simulations, execution of recorded references, and offline numerical checks. All suites use simulation time for trajectories. Wall time also includes planning, rendering and any pauses. A GUI decision can contain many waypoints. It is not a count of foundation model API calls.

## Controller inputs and validation

SuperServo combines computed torque control (CTC) with a nonlinear disturbance observer (NDO). Each 2 ms cycle, the controller computes the torque command, including the observer correction. The observer uses the command clipped to the actuator limits for that cycle and the updated joint velocity. The controller accounts for damping and dynamics bias according to the model used in each suite.

| Suite | Planning and feedback | Implementation |
|---|---|---|
| Panda | Calibrated RGB-D and a joint arm–gripper plan. Encoder feedback drives a nominal robot model. | [Servo](../panda/sensors/servo.py) |
| Conveyor and insertion | Desktop trials use camera views, depth queries and robot telemetry. Replays supply recorded tool references and gripper commands. | [Desktop control](../precision/conveyor-bin/code/sky_gpu.py) · [Conveyor replay](../precision/conveyor-bin/code/compare_bin.py) |
| Dual-arm bottle opening | Sky uses four camera views, calibrated TOP depth clicks and robot readouts. The replay executes two recorded ROUTE batches with joint encoders and command-torque NDO. | [Task and scoring](../precision/bottle-cap/README.md) · [Recorded commands](../precision/bottle-cap/route.txt) |
| X5 | ROUTE supports depth queries. The console displays gripper width and dual contact. The controller uses the simulation model for arm inertia and bias compensation. | [Control](../x5/runtime/studio/control.py) · [Console](../x5/runtime/studio/console3d.py) |

### SuperServo checks on Apple silicon

The following checks used Python 3.11.18 and the pinned environments. The first three used MuJoCo 4.1.0 and the recorded commands for each default case. X5 used MuJoCo 3.3.7 and the scripted tube fixture. The comparison covered **CTC + NDO only**. In each case the saved tracking samples, positions and final outcome matched exactly across the two runs at revisions `2ec876d` and `782fb8d`.

| Check | Control samples | TCP RMSE (mm) | Outcome |
|---|---:|---:|---|
| Conveyor, 32 mm/s | 10,034 | 0.023506 | Both parts in bin |
| Octagonal pin, layout 5, 0.1 mm | 10,016 | 0.018136 | Seated |
| Double dowel, 0.1 mm | 21,193 | 0.023696 | Both seated |
| X5 tube insertion | 12,601 per arm | Left 0.029683, right < 0.000001 | 100/100 |

The X5 fixture moves the left arm and holds the right arm at home. These checks measure execution for the specified inputs. The desktop results elsewhere in the repository come from the original agent sessions. The checks do not estimate autonomous success rates or establish equivalence on other layouts.

For the first three rows, use the [precision replay commands](../precision/README.md) and read the SuperServo row from each output. Those public launchers also run the three baselines. To run just the X5 fixture after [Mac setup](../x5/runtime/README.md), start at the repository root.

```bash
cd x5/runtime/studio
../work/tkenv/bin/python - <<'PY'
from pathlib import Path
from tempfile import TemporaryDirectory
from test_full_route import check

with TemporaryDirectory() as folder:
    check("insert_tubes", Path(folder), mode="NDO")
PY
```

The fixture prints the score, route count, revision count and initial waypoint count. Expect `insert_tubes 100 1 1 18`. It deletes the temporary traces on exit.

## Dynamic task timing

The gate and conveyor demos use a slower simulation clock to study the effect of shorter agent latency relative to robot motion. The 17× label identifies the Skydive configuration used by the experimenters. It is independent of both simulation speed and waypoint timing.

| Demo | Simulation clock | Wall time per second of robot motion | A 1 s response spans |
|---|---:|---:|---:|
| Rising gate | 0.08× | 12.5 s | 80 ms of simulated motion |
| Conveyor picking | 0.25× | 4 s | 250 ms of simulated motion |

The controller still updates every 2 ms of simulated time. Clock scaling gives the entire visual feedback loop more time, including screen capture, inference and GUI input. The ratios describe the available response time. They do not measure a change in model throughput. To test the prediction on a faster model, repeat the same layouts at a 1× clock and log observation-to-command latency, accepted updates and task outcomes. The offline controller replays use recorded commands and do not benchmark inference.

## 01 · Panda

Follow the [Panda guide](../panda/README.md) for the sensor-based runs. The archived JOG and waypoint comparisons used simulator-assisted interfaces with contact feedback. Layouts, prompts and timing also differed from the current Panda runs. Interpret the headline comparison as an end-to-end result across those conditions.

The 12 Carry runs use the movement flag in the sample tables. For each run, square the Euclidean distance from the measured tool position to its logged reference at every moving sample, take the mean and square root, then convert metres to millimetres. The Carry summary averages the three trial RMSEs per controller. The [separate time-aligned metric](../panda/experiments/carry-ndo/2026-12-16/all_trials.csv) shifts the reference to the post-step instant.

## 02 · Conveyor and insertion

The archived trials ran on macOS. The validation below used Python 3.11.18, MuJoCo 4.1.0 and NumPy 2.4.6 on Windows, using the Python microstep loop. Each cell gives the original TCP RMSE followed by the Windows result in mm. The final outcome check is separate from tracking error. Contacts can make the numerical error sensitive to small changes in the solver trajectory.

| Replay | PD | PD + FF | CTC | SuperServo |
|---|---:|---:|---:|---:|
| Pin, layout 5, 0.1 mm | 8.79903 → 8.79899 | 0.18552 → 0.18838 | 0.15090 → 0.12090 | 0.01797 → 0.01814 |
| Double dowel, 0.1 mm | 6.16644 → 6.16991 | 1.72882 → 2.04882 | 1.92697 → 1.92742 | 0.02369 → 0.02369 |
| Conveyor, 32 mm/s | 12.91611 → 12.91609 | 0.24393 → 0.24394 | 0.16064 → 0.16071 | 0.02352 → 0.02351 |

All twelve controller outcomes matched the archive. Both NDO dowels seated to 16 mm. On the conveyor, all four controllers delivered both objects with the frozen plan. These tests cover the default cases. Additional layouts and original desktop rendering scripts need separate validation.

## 03 · Dual-arm X5

The [data checker](../verify.py) reads 55 compact traces and compares each arm against the original mean, maximum and RMS errors in [tracking.csv](../x5/tracking.csv). These traces retain the scalar TCP error at every original time step. For researchers with both full source archive trees, `python x5/extract.py /path/to/experiments outputs/rebuilt` reconstructs the compact data using NumPy. It matches trajectory and error filenames by trial ID because the first egg batch spans two directories. The original 500 Hz joint states are required to recompute the joint-space metrics. See [X5 requirements](../x5/runtime/README.md).

## Source snapshots

| Suite | Input revision | Material |
|---|---|---|
| Panda RGB-D | `7a09557` | Joint plans, calibration, prompts and sensor-based controller |
| Panda archive | `579eb55c905a717f41182dffc75b1018455adbfa` | Core simulator, reference tables and experiment-specific code |
| Conveyor | `6b993e2bce28f1f74fa5b5add5507d48a18bdc00` | Conveyor archive and replay bundle |
| Pin | `96742d49bd017f7e908f75d0d664ad1e6d161dd3` | Octagonal pin layouts and paired trials |
| Dowel | `8e5a424ecc5acd954ea50ef53a9baca0bb2d631e` | Two-pin scene and guarded finger conditions |
| X5 | `9f5c614d8db686cd6b351166557b5f4bf6c58bff` | Updated scoring history, 55-trial index and per-arm results |

These IDs identify the original experiment repository. No access to its history is needed for the included checks. Code from the replay bundles stays grouped by task because their modules share filenames but implement different scenes. The local model preparation step replaces network downloads and symlinks. The release excludes desktop recordings, private agent sessions, duplicate ZIPs and machine-generated development outputs.

