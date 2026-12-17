# Harder X5 tasks · 16 December 2026

[Why the tasks and scoring changed](../REVISION_HISTORY.md) · [All 55 trials and original scores](../trial_index.csv)

[Trial scores and timing](trials.csv) · [Tracking and smoothness](arm_metrics.csv) · [Final NDO pen positions](pen_end.csv)

Ten completed trials, including timeouts. Batch 91801a started at 21:19 SGT. Its interrupted pen NDO trial is excluded. The separate 22:01 SGT retest b35b80 uses depth queries at 1×. Original recordings and logs retain their live scores. Video links below open individual files.

|Method|Stacked bridge|Bridge time (s)|Narrow holder, live|Narrow holder, reviewed|Reviewed peak|
|---|---:|---:|---:|---:|---:|
|Skydive JOG|35|180.00|0|0|10|
|PD|100|48.00|0|0|10|
|PD + FF|100|35.36|0|0|80|
|CTC|100|33.62|0|0|25|
|CTC + NDO|100|32.78|10|80|80|

## Conditions

The bridge requires four blocks stacked into two two-level supports before placing the beam. All four ROUTE trials succeeded at 3×. The JOG trial timed out. The pen holder opening shrank from 84 × 52 to 72 × 22 mm. All five pen trials timed out. Speeds varied. ROUTE supports simulator depth queries and JOG has read-only views. GUI decisions and depth queries are logged separately. External model calls are unknown.

## Scoring amendment after the NDO retest

The original rule awarded 10, 25, 40 or 90 for one to four fully seated upright pens. Full success requires all four and both arms Home. An additional 80-point tier now covers four stable, released pens inside the holder with at least one tilted beyond the original upright tolerance (vertical cosine below 0.96). Each tip must be below the rim and the shaft must cross the opening. A partially inserted tilted pen can qualify. The final score uses the settled end state, not the peak.

All five completed pen trials were replayed at 500 Hz using their original joint references. The maximum absolute difference across recorded robot joint positions was zero for every trial. PD + FF reached 80 temporarily but ended at 0. The NDO retest finished with all four inside, three tilted by about 20 degrees. The shallowest tip was 16.5 mm below the rim. Only one met the original upright and seating tests. Both arms returned Home. The reviewed score is 80, with the original timeout and live score of 10 preserved. Coordinates in pen_end.csv use the holder frame with the rim at 67 mm.

Each trial includes the original MP4, command log, event records, metrics and losslessly compressed raw samples and trajectories. See trials.csv for original batch IDs and relative video paths. Times are in seconds. Wall time includes observation and planning.
