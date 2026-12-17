# Four-task X5 evaluation · before and after full-route guidance

[Why the tasks and scoring changed](../REVISION_HISTORY.md) · [All 55 trials and original scores](../trial_index.csv)

16 December 2026 · UTC+08:00 · Batch 640a74 · Dual X5 · MuJoCo at 500 Hz

[Trial-level data](trials.csv) · [All arm metrics](arm_metrics.csv) · [Group means](summary.csv) · New egg videos · New tube videos

[Original 20-trial batch summary](batch_summary.csv) · Bridge videos · Pen videos

## Paired scores and workflow

|Task|Mean score (all 5)|Successes (of 5)|ROUTE submissions (total)|ROUTE GUI decisions (total)|
|---|---|---|---|---|
|Eggs|54.0 → 80.0|1 → 4|34 → 11|52 → 28|
|Tubes|2.4 → 80.4|0 → 4|35 → 4|46 → 16|
|Bridge|78.0 → 86.0|3 → 4|16 → 4|23 → 12|
|Pens|25.0 → 82.0|0 → 4|59 → 11|83 → 27|

The latest run completed 16 of 20 trials versus 4 of 20 in the preceding batches after egg rescoring. All four ROUTE controllers completed all four tasks. All four JOG trials reached the time limit in both rounds. Each method ran once per task per round. Average score across all 20 trials increased from 39.85 to 82.10. Across the 16 ROUTE trials, GUI submissions fell from 204 to 83, and accepted route submissions fell from 144 to 30. This includes 22 and 3 accepted revisions respectively.

## Comparison basis

The baselines are the 18:33 egg batch the 19:42 tube batch, the 19:22 bridge batch and the 20:01 pen batch. Each is the most recent complete run before batch 640a74. The earlier 19:04 tube batch scored 0, 2, 3, 3, 3 after lift credit. It is excluded from the paired comparison. All scores are out of 100.

Original egg scores were 0, 0, 10, 40, 10. Replay with 0.5 mm horizontal contact tolerance gave 0, 40, 40, 90, 100. The earlier NDO success time is the first qualifying replay timestamp. Original recordings ran for 180 s. Tube lift credit was active in both compared batches. The previous egg, tube and bridge JOG trials had an idle gripper release bug. The previous pen trial and all new trials used the hold fix. JOG comparisons are descriptive only.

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

### Bridge

|Method|Score|Wall s|Completion s|Execution s|Other s|GUI decisions|
|---|---|---|---|---|---|---|
|Skydive JOG|0 → 30|180.0 → 180.0|NA → NA|41.5 → 31.44|138.5 → 148.56|83 → 68|
|PD|90 → 100|180.0 → 54.45|NA → 54.45|108.57 → 14.9|71.43 → 39.55|7 → 3|
|PD + FF|100 → 100|80.98 → 23.49|80.98 → 23.49|62.99 → 14.9|17.99 → 8.59|6 → 3|
|CTC|100 → 100|68.95 → 30.64|68.95 → 30.64|63.66 → 15.06|5.29 → 15.57|5 → 3|
|CTC + NDO|100 → 100|79.46 → 20.33|79.46 → 20.33|63.66 → 15.06|15.8 → 5.27|5 → 3|

### Pens

|Method|Score|Wall s|Completion s|Execution s|Other s|GUI decisions|
|---|---|---|---|---|---|---|
|Skydive JOG|10 → 10|180.0 → 180.0|NA → NA|52.13 → 26.29|127.87 → 153.71|113 → 52|
|PD|25 → 100|180.0 → 85.51|NA → 85.51|80.83 → 24.1|99.17 → 61.41|28 → 6|
|PD + FF|40 → 100|180.0 → 49.69|NA → 49.69|90.47 → 25.46|89.53 → 24.24|25 → 7|
|CTC|25 → 100|180.0 → 41.56|NA → 41.56|72.41 → 25.43|107.59 → 16.13|15 → 7|
|CTC + NDO|25 → 100|180.0 → 42.57|NA → 42.57|71.62 → 25.76|108.38 → 16.8|15 → 7|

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

### Bridge

|Method|Initial L rows|Initial R rows|New routes|Revisions|Total submits|First submit s|Speed ×|
|---|---|---|---|---|---|---|---|
|PD|4 → 24|NA → NA|6 → 1|0 → 0|6 → 1|8.61 → 37.07|1.5/2.0/3.0 → 3.0|
|PD + FF|5 → 24|NA → NA|4 → 1|0 → 0|4 → 1|1.51 → 8.45|3.0 → 3.0|
|CTC|10 → 24|NA → NA|3 → 1|0 → 0|3 → 1|1.58 → 15.46|3.0 → 3.0|
|CTC + NDO|10 → 24|NA → NA|3 → 1|0 → 0|3 → 1|1.5 → 5.33|3.0 → 3.0|

### Pens

|Method|Initial L rows|Initial R rows|New routes|Revisions|Total submits|First submit s|Speed ×|
|---|---|---|---|---|---|---|---|
|PD|3 → 25|2 → 2|23 → 2|0 → 0|23 → 2|3.09 → 7.81|1.0/3.0 → 3.0|
|PD + FF|8 → 25|3 → 2|14 → 3|0 → 0|14 → 3|2.53 → 7.89|3.0 → 3.0|
|CTC|8 → 25|3 → 2|11 → 3|0 → 0|11 → 3|1.46 → 4.03|3.0 → 3.0|
|CTC + NDO|8 → 25|3 → 2|11 → 3|0 → 0|11 → 3|2.92 → 3.2|3.0 → 3.0|

The old egg trials already used 24–28 initial left-arm points. New trials used 24 left points at 3× and 11–14 right points at 1×. All completed with one route per arm. PD + FF revised right rows 11–13 individually at simulation times 64.618, 66.552 and 68.074 s, moving release earlier and raising the retreat. PD had one rejected edit on locked rows. CTC and NDO each executed for 44.92 s. Their wall-time gap mostly reflects time outside motion.

Previous tube plans used 8–9 submissions at 0.5× or 1×. Their insertion Y target of −294 mm missed the common hole centerline at −275 mm by 19 mm. New routes used one 24-point plan at 3×. Release Y was −275 mm except one PD release at −274 mm. The nominal release height changed from 99 to 90 mm. No accepted online edits occurred in either tube batch.

All four bridge controllers moved to a single 24-row route at 3×. They previously used 3–6 separate submissions. PD improved from 90 to 100. In the latest trials execution took 14.90–15.06 seconds, while wall times ranged from 20.33 to 54.45 seconds. Most of the spread occurred outside motion.

For pens, each controller used one 25-row left-arm route and one or two right-arm routes. Prior runs used 11–23 submissions. All four targeted the handle at (90, −270, 35) mm. Dual pad contact with the handle went from 0, 0, 1.31, 3.38 s to 75.28, 38.04, 34.03, 35.60 s for PD, PD + FF, CTC and CTC + NDO. This is cumulative contact in simulation time. The old NDO peak was 40 but it finished at 25. All four now finished at 100. No pen scores were reclassified.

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

### Bridge

|Method|TCP RMSE mm|Joint RMSE rad|RMS jerk m/s³|Peak jerk m/s³|Length m|Stops|
|---|---|---|---|---|---|---|
|Skydive JOG|20.280 → 2.190|0.05437 → 0.00328|6336.3 → 866.3|843423.7 → 94152.6|1.80 → 2.80|34 → 63|
|PD|3.761 → 1.190|0.00406 → 0.00355|411.6 → 700.5|53569.9 → 50978.4|2.67 → 2.21|23 → 11|
|PD + FF|0.408 → 0.156|0.00041 → 0.00018|529.8 → 1063.6|12421.1 → 50975.1|2.20 → 2.22|17 → 11|
|CTC|1.317 → 0.968|0.00312 → 0.00208|246.1 → 548.0|12329.6 → 30406.3|2.23 → 2.24|15 → 12|
|CTC + NDO|0.084 → 0.088|0.00011 → 0.00021|726.5 → 1380.0|67904.2 → 64240.3|2.24 → 2.24|16 → 10|

### Pens

|Method|TCP RMSE mm|Joint RMSE rad|RMS jerk m/s³|Peak jerk m/s³|Length m|Stops|
|---|---|---|---|---|---|---|
|Skydive JOG|0.903 → 0.614|0.00235 → 0.00187|979.6 → 289.3|68035.0 → 5441.3|3.06 → 1.44|75 → 32|
|PD|1.785 → 1.236|0.00266 → 0.00354|513.5 → 115.0|55254.0 → 4076.1|4.76 → 4.04|29 → 11|
|PD + FF|1.109 → 0.075|0.00106 → 0.00010|4893.6 → 154.5|97095.6 → 4151.1|7.15 → 4.04|45 → 11|
|CTC|6.096 → 0.681|0.00981 → 0.00126|1122.7 → 93.9|45346.7 → 2732.4|6.25 → 4.04|31 → 10|
|CTC + NDO|0.259 → 0.068|0.00030 → 0.00016|1414.0 → 151.3|44851.2 → 5772.6|4.44 → 4.04|27 → 10|

## Interpretation

Fifteen of sixteen successful ROUTE trials had no accepted online edits. Initial plans, speeds and targets changed together. The logs support fewer submissions and better placement in these runs. They cannot isolate a prompt effect, demonstrate concurrent inference or establish a controller ranking. The next controlled comparison should fix speed, initial conditions, observation and checker version, repeat each condition, and vary only the planning instruction.

## Latest recordings

|Trial|Task|Method|Score|Wall s|Video|Logs|
|---|---|---|---|---|---|---|
|1|Eggs|Skydive JOG|0|180.0|Video|Data|
|2|Eggs|PD|100|103.91|Video|Data|
|3|Eggs|PD + FF|100|74.49|Video|Data|
|4|Eggs|CTC|100|70.34|Video|Data|
|5|Eggs|CTC + NDO|100|63.91|Video|Data|
|6|Tubes|Skydive JOG|2|180.0|Video|Data|
|7|Tubes|PD|100|52.87|Video|Data|
|8|Tubes|PD + FF|100|38.62|Video|Data|
|9|Tubes|CTC|100|35.6|Video|Data|
|10|Tubes|CTC + NDO|100|48.55|Video|Data|
|11|Bridge|Skydive JOG|30|180.0|Video|Data|
|12|Bridge|PD|100|54.45|Video|Data|
|13|Bridge|PD + FF|100|23.49|Video|Data|
|14|Bridge|CTC|100|30.64|Video|Data|
|15|Bridge|CTC + NDO|100|20.33|Video|Data|
|16|Pens|Skydive JOG|10|180.0|Video|Data|
|17|Pens|PD|100|85.51|Video|Data|
|18|Pens|PD + FF|100|49.69|Video|Data|
|19|Pens|CTC|100|41.56|Video|Data|
|20|Pens|CTC + NDO|100|42.57|Video|Data|
