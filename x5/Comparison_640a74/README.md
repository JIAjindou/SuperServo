# Eggs and tubes · before and after full-route guidance

[Why the tasks and scoring changed](../REVISION_HISTORY.md) · [All 55 trials and original scores](../trial_index.csv)

16 December 2026 · UTC+08:00 · Batch 640a74 · Dual X5 · MuJoCo at 500 Hz

[Trial-level data](trials.csv) · [All arm metrics](arm_metrics.csv) · [Group means](summary.csv) · New egg videos · New tube videos

The latest run completed 8 of 10 trials versus 1 of 10 in the preceding matched batches after egg rescoring. The four ROUTE controllers completed both tasks. Both JOG trials reached the time limit. Each cell represents a single trial.

## Comparison basis

The baselines are the 18:33 egg batch and the 19:42 tube batch, the last complete batches for each task. The earlier 19:04 tube batch scored 0, 2, 3, 3, 3 after lift credit. It is excluded from the paired comparison. All scores are out of 100.

Original egg scores were 0, 0, 10, 40, 10. Replay with 0.5 mm horizontal contact tolerance gave 0, 40, 40, 90, 100. The earlier NDO success time is the first qualifying replay timestamp. Original recordings ran for 180 s. Tube lift credit was active in both compared batches. The previous JOG controller reopened idle grippers. The new run used the hold fix. JOG comparisons are descriptive only.

## Outcomes and timing

Each pair reads previous → latest. The wall column includes timeouts. Completion is defined only on success. Execution includes commanded motion and holds. Other wall time includes observation, GUI interaction and idle intervals. Model calls, tokens and costs remain NA.

### Eggs

|Method|Score|Wall s|Completion s|Execution s|Other s|GUI decisions|
|---|---|---|---|---|---|---|
|Skydive JOG|0 → 0|180.0 → 180.0|NA → NA|39.03 → 32.81|140.97 → 147.19|64 → 74|
|PD|40 → 100|180.0 → 103.91|NA → 103.91|137.98 → 48.85|42.02 → 55.06|16 → 7|
|PD + FF|40 → 100|180.0 → 74.49|NA → 74.49|149.65 → 49.91|30.35 → 24.58|9 → 9|
|CTC|90 → 100|180.0 → 70.34|NA → 70.34|130.77 → 44.92|49.23 → 25.42|9 → 6|
|CTC + NDO|100 → 100|180.0 → 63.91|171.09 → 63.91|137.79 → 44.92|42.21 → 18.99|18 → 6|

### Tubes

|Method|Score|Wall s|Completion s|Execution s|Other s|GUI decisions|
|---|---|---|---|---|---|---|
|Skydive JOG|0 → 2|180.0 → 180.0|NA → NA|45.53 → 23.09|134.47 → 156.91|74 → 41|
|PD|3 → 100|180.0 → 52.87|NA → 52.87|118.4 → 27.43|61.6 → 25.44|13 → 5|
|PD + FF|3 → 100|180.0 → 38.62|NA → 38.62|117.09 → 25.76|62.91 → 12.86|11 → 3|
|CTC|3 → 100|180.0 → 35.6|NA → 35.6|126.13 → 25.78|53.87 → 9.82|11 → 3|
|CTC + NDO|3 → 100|180.0 → 48.55|NA → 48.55|126.09 → 27.43|53.91 → 21.12|11 → 5|

## Planning and corrections

The updated instructions request a complete multi-object plan per arm phase, with future rows patched only when needed. JOG uses direction buttons. Route counts below are accepted events. Each revision also counts as a submission. The old new-route and revision counts come from the original event streams. Time to first submission includes observation and typing.

### Eggs

|Method|Initial L rows|Initial R rows|New routes|Revisions|Total submits|First submit s|Speed ×|
|---|---|---|---|---|---|---|---|
|PD|24 → 24|NA → 13|3 → 2|11 → 0|14 → 2|21.95 → 25.19|1.0 → 1.0/3.0|
|PD + FF|28 → 24|10 → 14|3 → 2|2 → 3|5 → 5|8.0 → 8.07|1.0 → 1.0/3.0|
|CTC|28 → 24|7 → 11|3 → 2|3 → 0|6 → 2|35.13 → 7.44|1.0 → 1.0/3.0|
|CTC + NDO|28 → 24|8 → 11|3 → 2|6 → 0|9 → 2|4.15 → 5.93|1.0 → 1.0/3.0|

### Tubes

|Method|Initial L rows|Initial R rows|New routes|Revisions|Total submits|First submit s|Speed ×|
|---|---|---|---|---|---|---|---|
|PD|5 → 24|NA → NA|8 → 1|0 → 0|8 → 1|27.89 → 27.07|0.5/1.0 → 3.0|
|PD + FF|6 → 24|NA → NA|9 → 1|0 → 0|9 → 1|1.66 → 12.78|0.5/1.0 → 3.0|
|CTC|6 → 24|NA → NA|9 → 1|0 → 0|9 → 1|7.2 → 9.56|0.5/1.0 → 3.0|
|CTC + NDO|6 → 24|NA → NA|9 → 1|0 → 0|9 → 1|1.73 → 22.75|0.5/1.0 → 3.0|

The old egg trials already used 24–28 initial left-arm points. New trials used 24 left points at 3× and 11–14 right points at 1×. All completed with one route per arm. PD + FF revised right rows 11–13 individually at simulation times 64.618, 66.552 and 68.074 s, moving release earlier and raising the retreat. PD had one rejected edit on locked rows. CTC and NDO each executed for 44.92 s. Their wall-time gap mostly reflects time outside motion.

Previous tube plans used 8–9 submissions at 0.5× or 1×. Their insertion Y target of −294 mm missed the common hole centerline at −275 mm by 19 mm. New routes used one 24-point plan at 3×. Release Y was −275 mm except one PD release at −274 mm. The nominal release height changed from 99 to 90 mm. No accepted online edits occurred in either tube batch.

## Control and smoothness

Left-arm metrics below use the full recorded interval for each trial. The linked per-arm CSV also includes the right arm, per-joint errors, peak jerk and sample counts. Stops are interior pauses below 5 mm/s lasting at least 0.2 s. RMS jerk uses unfiltered 500 Hz acceleration differences. Idle duration, contact transients, speed and different routes affect these measures.

### Eggs

|Method|TCP RMSE mm|Joint RMSE rad|RMS jerk m/s³|Peak jerk m/s³|Length m|Stops|
|---|---|---|---|---|---|---|
|Skydive JOG|4.878 → 0.939|0.01080 → 0.00229|5547.2 → 1146.0|832373.0 → 127654.6|2.22 → 2.42|60 → 58|
|PD|3.506 → 1.015|0.00487 → 0.00282|4770.3 → 231.6|666017.2 → 17529.2|6.62 → 3.83|24 → 10|
|PD + FF|0.095 → 0.037|0.00014 → 0.00005|311.2 → 330.3|42965.6 → 33486.6|3.85 → 3.83|17 → 10|
|CTC|2.000 → 0.570|0.00362 → 0.00128|278.6 → 383.7|23166.9 → 23125.0|4.98 → 3.86|21 → 10|
|CTC + NDO|0.069 → 0.083|0.00010 → 0.00018|394.4 → 469.6|46435.1 → 44269.1|4.39 → 3.84|19 → 10|

### Tubes

|Method|TCP RMSE mm|Joint RMSE rad|RMS jerk m/s³|Peak jerk m/s³|Length m|Stops|
|---|---|---|---|---|---|---|
|Skydive JOG|0.431 → 0.475|0.00157 → 0.00161|513.8 → 545.4|55519.4 → 12761.3|2.09 → 1.49|65 → 35|
|PD|0.373 → 1.079|0.00111 → 0.00419|1680.8 → 514.5|20243.7 → 8616.3|2.30 → 2.88|20 → 16|
|PD + FF|0.285 → 0.032|0.00031 → 0.00005|1616.5 → 619.8|14379.9 → 5442.1|2.84 → 2.61|21 → 15|
|CTC|2.862 → 0.206|0.00599 → 0.00040|1162.0 → 403.4|8223.2 → 5382.9|3.17 → 2.62|26 → 11|
|CTC + NDO|0.046 → 0.031|0.00006 → 0.00010|2353.7 → 708.4|21288.2 → 9804.9|3.23 → 2.89|26 → 16|

## Interpretation

Seven of eight successful ROUTE trials had no accepted online edits. Initial plans, speeds and targets changed together. The logs support fewer submissions and better placement in these runs. They cannot isolate a prompt effect, demonstrate concurrent inference or establish a controller ranking. The next controlled comparison should fix speed, initial conditions, observation and checker version, repeat each condition, and vary only the planning instruction.
