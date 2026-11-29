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

## Results

Run on frozen commit `2762a39`, trials 500-599, 500 games.  All completed, none rerun, every game's settings and
commit matched its condition (`cluster/analyze_final.py`).  G2 was refused once by the submit limit and resubmitted
unchanged.  Every number here is [measured].  Data in `high_friction_results/`, laid out like `final_results/`
(`docs/RESULTS.md`): per-game CSVs and `overrides.txt`, `code.txt`, `analysis/` (`report.md`, `comparisons.csv`,
`per_condition.csv`).  Redo with `CONDITIONS=high_friction_conditions python cluster/analyze_final.py
high_friction_results --commit 2762a39` (in the container).  Videos and block files are not committed (ORCD only).

| | Condition | Blocks per game (mean, median) | Wall min per game |
|---|---|---|---|
| D2 | rule-based | 4.07, 4 | 7.9 |
| E2 | + middle probe | 4.18, 4 | 8.1 |
| H2 | + probe on all blocks | 4.14, 4 | 12.3 |
| F2 | random | 2.27, 2 | 5.8 |
| G2 | random + middle probe | 2.38, 2 | 6.0 |

| | Question | Result | Better / worse / same |
|---|---|---|---|
| X1 | middle probe, rule-based (E2 vs D2) | +0.11 (95% CI -0.15 to +0.37), Holm p 0.93: **no difference found** | 14 / 13 / 73 |
| X2 | all blocks, rule-based (H2 vs D2) | +0.07 (95% CI -0.37 to +0.51), Holm p 0.93: **no difference found** | 27 / 27 / 46 |
| X3 | middle probe, random (G2 vs F2) | +0.11 (95% CI -0.02 to +0.24), Holm p 0.32: **no difference found** | 11 / 5 / 84 |

Described, not tested:
- **The wider range costs blocks.**  Same towers, same friction order: rule-based 5.88 -> 4.07 (D -> D2; 3 better, 50
  worse, 47 same; Wilcoxon p < 0.001), random 2.61 -> 2.27 (F -> F2; p 0.003).
- **Friction now predicts failure for rule-based**, not for random.  D2 (512 turns, 105 failed): 12% of turns fail
  for blocks under 0.44, 33% over 0.86; median friction failed 0.75 vs good 0.64 (Mann-Whitney p < 0.001); 77 of 105
  failures at the extraction itself.  F2: 24-37% with no trend (p 0.33).
- **The probe finds the sticky blocks.**  Rejected blocks' true friction (median) 0.83-0.92 against 0.62-0.67
  accepted, in every probe condition.
- **But it seldom gets the chance, and a rejection does not buy a block.**  Rule-based takes edges on 85% of turns, so
  the middle probe fired 0.8 times a game and rejected 8 blocks in 100 games (E2).  Probing edges too (H2) rejected 92
  (83 edges) in 44 games and changed the result in half the games, but gains and losses cancel (27 / 27), at +4.4 min
  a game.  Random takes more middles (24-27% of turns) and was rejected 19 times; G2 vs F2 is the closest to a gain
  (11 better, 5 worse) but not significant.

**Answer:** no.  At 0.3-1.0 the sticky blocks are dangerous and the probe can spot them, but the probe still does not
add blocks: the middle probe sees too few turns, and the edge probe's rejections reshuffle the game without a net gain.

Replays: 27 games chosen by the final run's rules (best, worst, typical per condition; most gained and lost per
comparison); all 27 reran identically (`cluster/replays.py verify`).  Manifest
`high_friction_results/replays/replays.csv`.
