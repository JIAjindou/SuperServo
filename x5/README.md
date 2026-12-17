# 03 · Dual-arm X5 evaluation

## Choose a check

- **Archived tracking metrics** — run `python verify.py` from the repository root.
- **SuperServo only** — the [scripted tube insertion check](../docs/reproduction.md#controller-inputs-and-validation) exercises the controller and scoring without a visual agent. The recorded regression score is 100/100.
- **New agent evaluation** — use the 20-trial schedule below.

## Final evaluation · 20 live trials

**[20-trial checklist](final_20.csv)** · [Mac setup](runtime/README.md) · [Single launcher](runtime/studio/Run-Final-20.command) · [Skydive prompt](runtime/studio/Prompt-Final-20.txt)

Run each task once with each method, from left to right. The numbers below are run positions. The full [55-trial archive](trial_index.csv) includes 35 additional historical records that do not need a rerun.

|Task|Skydive JOG|PD|PD + FF|CTC|SuperServo (CTC + NDO)|Archive group|
|---|---:|---:|---:|---:|---:|---|
|Fill Egg Holder · four eggs and lid|01|02|03|04|05|6 · 640a74|
|Insert Tubes · three distinct holes|06|07|08|09|10|7 · 640a74|
|Stacked Bridge · four blocks and beam|11|12|13|14|15|10 · 91801a|
|Narrow Pen Holder · four pens in one row|16|17|18|19|20|11 · 91801a and b35b80|

After setup, run `./studio/Run-Final-20.command` from `x5/runtime`. Each trial ends on success or after 180 seconds. Preserve timeouts. JOG uses read-only camera views. The four ROUTE methods allow simulated depth queries. Speed starts at 3× and can be adjusted. The original bridge and wide holder, earlier pilots and depth-disabled tube ablation are outside this selection.

The checklist links run positions to existing records. Historical scores are for reference. Run 20 uses the completed NDO retest b35b80 (1×, live 10, reviewed 80, timeout). See the [scoring history](REVISION_HISTORY.md). The launcher starts fresh trials and does not replay archived commands.

The X5 interface displays gripper width and a dual-contact indicator computed from MuJoCo contacts. The agent can see this indicator during execution.

## Historical data audit

**Available here** · Independently recompute end-effector errors for both arms of all 55 trials. Inspect live decisions, timing, scores and adjudication history. No simulator is required for this check.

```bash
python verify.py
```

The [trial index](trial_index.csv) is the canonical list. It contains 11 groups of five methods. There are 23 live successes and 32 timeouts. A timeout counts as a completed record. Keep reviewed scores separate from live outcomes. The other tables overlap and must not be concatenated to count trials.

| Task group | Records |
|---|---|
| Egg packing, tube insertion, bridge building and pen placement | [Full-route comparison](Full_640a74/trials.csv) with 20 earlier and 20 later records |
| Stacked bridge and narrow pen holder | [Harder layouts](Hard_91801a/trials.csv) with 10 records, including a separate NDO retest |
| Protocol changes | [Revision history](REVISION_HISTORY.md) and [earlier comparison](Comparison_640a74/summary.csv) |

The first JOG implementation could reopen an idle gripper. The harder pen retest used a different speed and depth queries. The initial and full-route tube results also differ in measurement strategy. These comparisons do not isolate a planner or controller effect. GUI decisions are observable. Model call counts remain unknown.

### Trace format

The stem of `repository_video_path` identifies each [error file](errors). Paths in the tables identify upstream records. Videos, provider sessions and full-state logs are omitted.

Each gzip stream contains interleaved little-endian float32 pairs at 500 Hz, one pair per sample. Left comes first. Each value is the Euclidean distance in mm between desired and actual tool positions at that sample. The extraction used the original XYZ columns from `trajectory.csv.gz` and compared each arm against its archived RMSE before storing the compact data. [tracking.csv](tracking.csv) retains the original metrics and the SHA-256 of each source gzip. The checker recomputes the mean, peak and RMS values with absolute and relative tolerances of 1e-6. Joint errors, jerk and task scores remain reported values.

The [runtime](runtime/README.md) launches fresh trials. The [archived tools](tools) and compact tracking traces support offline checks. Re-scoring historical contacts still requires full-state recordings.
