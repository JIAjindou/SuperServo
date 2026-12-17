# X5 archive and revision history

[55-trial index](trial_index.csv) · [Original results](README.md) · [Full-route comparison](Full_640a74/README.md) · [Harder tasks](Hard_91801a/README.md)

## What the archive counts

The X5 evaluation contains 11 task groups of five completed trials each. Each group contains Skydive JOG, PD, PD + FF, CTC and CTC + NDO once. Each method appears 11 times. The live logs contain 23 successes and 32 timeouts. A timeout is a completed trial. Interrupted runs are excluded. Each row has a unique MP4 and matching manifest, command log, events, raw samples, trajectory and smoothness data.

|Task version|Source batches in time order|Trials|
|---|---|---:|
|Fill Egg Holder|a26a35, 640a74|10|
|Insert Tubes|0794ac, 67eda7, 640a74|15|
|Build Bridge|08a94a, 640a74|10|
|Fill Pen Holder|b7a7c8, 640a74|10|
|Stacked Bridge|91801a|5|
|Narrow Pen Holder|91801a (four methods), b35b80 (NDO retest)|5|

The first five egg trials live in the earlier egg archive. The other 50 live here. Count each recording once, even when it appears in multiple reports. The separate four-controller tube run with depth disabled (ede3a8) has no JOG trial and is outside this archive.

## Why the protocols changed

- **Grip retention.** The first egg, tube and bridge JOG recordings showed the gripper reopening between commands. The fix keeps the gripper closed during idle periods. Earlier affected recordings remain available for audit. The original JOG controller also applied to the 19:42 tube run.
- **Planning and observation.** Early ROUTE trials often used short successive plans. Repeated submissions took time and tube placement frequently failed. Batch 640a74 asked for one full route per arm phase, with edits to upcoming waypoints. The tube instructions added measuring opposite edges to estimate hole centers. ROUTE could query surface XYZ using simulator depth and calibrated cameras. JOG views were read-only. Earlier logs did not count queries. The 19:04 tube videos show depth readings for PD + FF, CTC and NDO. No PD reading was confirmed. An absent count means unknown. Speed, plans and observations varied, so the comparison cannot isolate a controller or prompt effect.
- **Task difficulty.** In 640a74 all four ROUTE methods scored 100 on both the original bridge and holder. To test stacking accuracy, 91801a replaced two single supports with four blocks forming two stable two-level supports before beam placement. To test insertion precision, the opening shrank from 84 × 52 mm to 72 × 22 mm for four pens in one row. These are separate task versions. Keep the original scores with their original scenes.
- **Which four tasks to compare.** The updated 20-trial selection uses eggs and tubes from 640a74 plus Stacked Bridge and Narrow Pen Holder from groups 10 and 11. It reuses existing recordings. It is a descriptive comparison with one trial per method per task.

## Why some scores differ from the videos

The index retains the recorded termination reason and live score. The reviewed score applies the following disclosed changes to all affected methods. These retrospective rules were introduced after observing the runs. Videos and raw data remain unchanged. The score order below is JOG, PD, PD + FF, CTC, CTC + NDO.

|Task and batch|Reason and rule|Live → reviewed|
|---|---|---|
|Eggs a26a35|The old checker rejected seated eggs touching a divider. Replay allowed 0.5 mm horizontal contact tolerance. NDO first qualified at 171.087 wall seconds.|0/0/10/40/10 → 0/40/40/90/100|
|Tubes 0794ac|Insertion-only scoring hid successful pickups. Award one point per distinct tube lifted at least 5 mm with two-finger contact on the same gripper for five consecutive 100 Hz checks. Later tube runs already used this rule.|0/0/0/0/0 → 0/2/3/3/3|
|Narrow holder 91801a and b35b80|The upright rule gave little credit for retaining all four pens. After the retest, four stable, released pens inside with at least one tilted beyond the upright tolerance earn 80. Full success still requires upright seating and both arms Home.|0/0/0/0/10 → 0/0/0/0/80|

The original narrow-holder NDO run ended with an interrupted status. The completed 1× retest b35b80 replaces it in group 11. Its live outcome remains a timeout. Three pens tilted about 20 degrees and the shallowest tip extended 16.5 mm below the rim. Replay of all five pen trials matched recorded robot joint positions exactly. PD + FF briefly reached 80 under the revised rule and ended at 0. Final scores use the end state. See the [replay measurements](Hard_91801a/pen_end.csv).
