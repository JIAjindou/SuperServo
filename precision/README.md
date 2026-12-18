# 02 · Conveyor picking, insertion and bottle opening

All commands start at the repository root in a separate Python 3.11 environment. Each task has its own scene definition. All SuperServo implementations feed the saturated joint torque command to the disturbance observer. The bundled Menagerie model is copied locally during preparation. No Git checkout or administrator privileges are needed.

```bash
python -m pip install -r precision/pin-insertion/code/requirements.txt
python precision/replay.py pin
python precision/replay.py double
python precision/replay.py belt
python precision/replay.py cap
```

The three dependency files match. Use the CPU for the physics checks. The original optional desktop recording and rendering tools target macOS with Tk and Xcode command-line tools. On other platforms the Python contact loop can take several minutes per case. Run one command at a time. Each replay creates a fresh timestamped directory in its own `code/results/`.

| Replay | Input | What to check |
|---|---|---|
| [Octagonal pin](pin-insertion/code/README.md) | Layout 5 by default, 0.1 mm per side | Final seating, pin center offset, shoulder height and gripper opening in `paired.csv`. Inspect `pin_audit.csv` for pre-contact alignment. |
| [Dual dowel](double-dowel/code/README.md) | One plan recorded at 0.5 mm, replayed with a 0.1 mm gap and guarded finger limits | Both dowels must seat. Read `metrics.csv` for left and right depths. |
| [Conveyor](conveyor-bin/code/README.md) | Belt at 32 mm/s and the accepted two-object route | `paired.csv` contains separate final-bin checks for the octagon and hexagon. |

The [dual-arm bottle task](bottle-cap/README.md) uses SuperServo alone. The two arms lift a free bottle and release its threaded cap. Run `python precision/replay.py cap` to replay the two accepted batches or `python precision/bottle-cap/code/run.py --ui` to plan a new trial. The cap replay uses eight substeps per 500 Hz control tick and reports success in `score.json`.

Use `python precision/replay.py pin --layout 4` or `--layout 6` for other initial poses. The [24-row table](pin-insertion/reference/metrics.csv) covers three poses, two clearances and four controllers. At 0.1 mm, only SuperServo seated the pin in layout 5, none did in layout 4, and the other three did in layout 6. Use all layouts when comparing methods. For the 0.5 mm control, follow the case-specific commands with `--clearance-mm 0.5`. Strict pose and hash assertions for a source-condition replay can depend on the original platform.

Each four-controller comparison resets the scene, then passes the recorded Cartesian position, velocity, acceleration and grip commands to each controller at 500 Hz. The physics solver uses 64 substeps per command. Saved object poses support offline scoring and video rendering. Replaying a plan does not rerun the visual agent. In [conveyor data](conveyor-bin/reference/metrics.csv), desktop trials include human-interface latency, different action limits and different decisions. All four controllers placed both objects on the same recorded route.

The [Mac validation table](../docs/reproduction.md#controller-inputs-and-validation) reports SuperServo tracking errors for the three default cases. The reference tables retain the original measurements.

The launcher compares categorical outcomes with the archived rows and prints both numerical errors. A mismatch exits with an error and leaves the output available for inspection. Keep the exact MuJoCo version when investigating a difference.

