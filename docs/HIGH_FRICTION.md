# High-friction test (exploratory, after the final run)

Written and committed before any test game was played.  Exploratory: added after the final run's planned
comparisons (`docs/FINAL_RUN.md`, `docs/RESULTS.md`) and reported separately from them.

## Question

Does the force probe help when block friction varies more widely, 0.3-1.0 [user] instead of 0.3-0.7?  In the final
run friction did not predict failure (failure rate 16-17% for the least and most sticky blocks), though stickier
blocks dragged the others further (within-layer rank correlation +0.3 edges, +0.5-0.7 middles), so the probe had
nothing to catch.

## Thresholds (trials 0-99, set before the test)

The final run's rule (D-28): reject the 10% of blocks that resist most, from measure-only runs at the new range
(rule-based, `cluster/probe_sweep.sh hf_push_measure, hf_all_measure`, commit aa6b5dc).
- Middle pushes **7.6 N** [derived]: 90th percentile of 102 push readings (7.60 N).
- Edges (edge push-probe) **6.3 N** [derived]: 90th percentile of 454 edge readings (6.26 N).

What those runs showed [measured], 100 games each, paired with the 0.3-0.7 probe-off games on the same towers:
- The wider range costs about 1.7 blocks per game (6.29 -> 4.57 middle-only measuring, 4.47 all blocks; p < 0.001).
- Failures now track friction: 6-11% of turns fail for blocks under 0.44, 32-33% over 0.86; median friction of
  failed turns 0.74, good 0.59-0.60 (Mann-Whitney p < 0.001).
- Middle-push readings: at 7.6 N, 21% of failed middles would be rejected and 8% of good ones.  Edge readings: failed
  edges read lower than good ones (median 2.72 vs 3.05 N), so the edge threshold mostly rejects good edges.

No threshold cost checks (unlike the final run): the test itself measures the cost.

## Conditions (`cluster/high_friction_conditions.py`)

Trials 500-599, the final run's towers: same first block and the same order of block frictions (friction is drawn as
lo + (hi - lo) * u with the same u per seed), so D2 and F2 pair with the final run's D and F.  Frozen commit,
`DIAG_LOG_LEVEL=1`, replays off.

| | Condition | Probe |
|---|---|---|
| D2 | rule-based, friction 0.3-1.0 | off |
| E2 | rule-based + probe | middle pushes, 7.6 N |
| H2 | rule-based + probe on all blocks | middle pushes 7.6 N, edges (push-probe) 6.3 N |
| F2 | random, friction 0.3-1.0 | off |
| G2 | random + probe | middle pushes, 7.6 N |

Two batches (the cluster's 500-job submit limit): D2, E2, H2, then F2, G2.

## Comparisons

Blocks per game, paired by trial, second minus first, Wilcoxon signed-rank, Holm across the three, alpha 0.05:
- **X1** E2 vs D2: does the middle probe help rule-based at high friction?
- **X2** H2 vs D2: does probing all blocks help rule-based at high friction?
- **X3** G2 vs F2: does the middle probe help random at high friction?

Described, not tested: D2 vs the final run's D and F2 vs F (what the wider range costs); friction against failure at
the new range; probe rejections and readings.  Validity checks, crash reruns and replays as in `docs/FINAL_RUN.md`
(`CONDITIONS=high_friction_conditions` for `cluster/final_run.sh`, `analyze_final.py`, `replays.py`).
