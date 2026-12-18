# Dual-arm bottle opening

Two Panda arms share a stationary workbench. The right hand lifts a free blue bottle. The left hand turns its orange cap counterclockwise through one revolution while rising 4 mm, then lifts the cap clear. The bottle has two flat grip faces. The surrounding tools are visual scenery.

## Replay the recorded Sky plan

Run from the repository root using Python 3.11 in the [precision environment](../README.md). The CPU replay uses the bundled Panda model. It needs neither a display nor an agent.

```bash
python -m pip install -r precision/conveyor-bin/code/requirements.txt
python precision/replay.py cap
```

The launcher prints a new output directory under `precision/bottle-cap/code/results/`. Check `success` in `score.json`. The replay exits with a nonzero status if the task fails. The two blocks in [route.txt](route.txt) preserve the accepted commands and batch boundary from one successful Skydive trial. The replay recomputes the motion and contact dynamics. It skips the time the agent spent planning.

| Reference event | Simulation time |
|---|---:|
| Bottle lifted | 3.262 s |
| Cap released from the thread | 9.178 s |
| End of motion | 10.600 s |

The reference replay ended with 48.35 mm of axial separation and no arm collision. These numbers describe one layout and one plan. They do not estimate an autonomous success rate.

## Run a fresh trial

```bash
python precision/bottle-cap/code/run.py --ui
```

The empty console needs Tk, a display and OpenGL 3.3. Give a desktop agent the [English prompt](prompt.txt) or operate the console yourself. Click a visible surface in TOP to read its calibrated RGB-D coordinates. FRONT, TOP and SIDE show commanded paths and yaw arcs. Mint denotes the left arm and gold the right. The wrist view stays unobstructed. The interface reports encoder-based tool poses and jaw openings.

Enter one waypoint per line as `arm X Y Z yaw seconds action`. Use `L` or `R`, millimetres and an absolute yaw in degrees relative to each hand's starting orientation. Positive yaw is counterclockwise viewed from above. A command of 360° performs a full positive turn from zero. Use `pass` for continuous motion or `stop` to settle. The `open` and `close` actions add 0.7 s at the target.

Select **Run ROUTE**. Both arms start together and the shorter path holds its last target. While the arms move, use **Queue next ROUTE** to submit one follow-up batch. At handoff the console checks inverse kinematics and limits from the current encoder state. A rejected batch stays in the editor for correction. Simulation pauses between batches when the queue is empty. Select **Finish trial** after motion ends.

## Control and scoring

SuperServo tracks position and unwrapped yaw with computed torque and NDO at 500 Hz. MuJoCo takes eight physics steps per command. The controller uses joint encoders, the nominal arm model, the planned references and saturated torque commands. The live interface never loads the recorded plan. Object state and contacts are used for physics, rendering, logging and evaluation.

A hinge and slide approximate a right-hand screw with a 4 mm lead. A temporary constraint connects the cap to the screw guide on the bottle. Finger contact drives rotation. The guide disengages when actual relative rotation reaches 360° and travel reaches 3.8 mm.

To pass, the right gripper must lift the bottle more than 25 mm with both fingers in contact before disengagement. The cap must disengage and the bottle must stay off the bench through the end. A brief loss of finger contact alone does not count as a drop. The prompt asks the agent to hold both parts separately. Continued cap contact, separation and arm collision are diagnostics. The replay writes relative rotation, axial gap and instantaneous contacts to `audit.csv`.

## Optional macOS capture

Use `python precision/bottle-cap/code/run.py --sky` to record only the console window. Skydive and the sender run separately. The sender must save `sent_at = time.monotonic()` immediately before submitting the exact prompt. Once Skydive confirms that submission by entering Working, call `cap_timing.confirm_send(folder, prompt, sent_at)` from the code directory on the same machine. Use the printed trial folder. Export after finishing the trial.

```bash
python precision/bottle-cap/code/cap_window.py PATH_TO_TRIAL
```

The exporter needs the confirmed send record and window frames. It puts the actual prompt above the window and retains elapsed time from submission through completion, including measurement, checks, retries and waits. Report elapsed time separately from simulation time.
