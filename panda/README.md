# Panda manipulation

Run from the repository root with Python 3.11 and [these dependencies](requirements.txt).

```bash
python panda/sensors/run.py carry       # first check, about 2.75 s of simulated motion
python panda/sensors/run.py             # replay all four submitted plans
python panda/sensors/run.py payload     # replay one
python panda/sensors/run.py carry --ui  # interactive, requires Tk and a display
```

Use `carry`, `payload`, `precision` or `dynamic`. For a fresh trial, give the visual agent the matching [prompt](sensors/prompts) and access only to the window. Enter one waypoint per line as `x_mm y_mm z_mm seconds opening [pass/stop]`. Opening ranges from 0 (closed) to 1 (open). Submit with Ctrl+Enter or Cmd+Enter. At 10×, a 3 s command runs for 0.3 s.

The launcher selects **ROUTE, CTC + NDO and 10× command speed**. Each waypoint specifies both the arm position and the jaw opening. The gripper can move while the arm travels. The [recorded results](sensors/summary.csv) distinguish planning time, simulated motion and elapsed wall time.

The UI estimates positions from calibrated RGB-D and known block size. The gate template uses the initial image estimates. The [controller](sensors/servo.py) reads arm and jaw encoders and evaluates a nominal robot model. Its observer uses the torque command clipped to the joint limits, with model bias and damping accounted for separately. The simulator supplies physics, rendering, collision stops and offline scoring.

Replay checks execution time and final block error at the recorded scoring time (tolerance 0.02 mm). It skips model inference. The gate edit was rejected in the recorded trial, so replay uses the original plan. The missed placement is expected.

Earlier [fixed-plan tests](reference/tasks.csv) and [recorded comparisons](experiments) use a separate simulator-assisted setup. Run `python panda/offline/run.py` or `python panda/offline/replay_routes.py` to check those results.
