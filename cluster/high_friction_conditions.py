"""The high-friction test's conditions (exploratory, after the final run): does a wider friction range, 0.3-1.0
instead of 0.3-0.7, make the force probe useful?  Same trials as the final run (500-599), so each tower has the same
first block and the same order of block frictions (geometry.assign_friction draws lo + (hi - lo) * u).

Used by cluster/final_run.sh, analyze_final.py and replays.py with CONDITIONS=high_friction_conditions.
Run as a script, it prints one line per condition for cluster/final_run.sh:  letter strategy NAME=VALUE ...
"""

TRIALS = range(500, 600)  # the final run's trials: same towers, paired with the final run's D and F
COMMON = {"DIAG_LOG_LEVEL": 1}
HIGH = {"FRICTION_MODE": "random", "FRICTION_RANGE": (0.3, 1.0)}  # [user] the range under test
# Thresholds by the final run's rule (D-28): the 90th percentile of measure-only readings at this range, trials 0-99
# (cluster/probe_sweep.sh hf_push_measure, hf_all_measure; runs_scratch/hf_thresholds_aa6b5dc).
PUSH_N = 7.6  # [derived] middle pushes: 90th percentile of 102 hf_push_measure readings, 7.60 N
EDGE_N = 6.3  # [derived] edge push-probe: 90th percentile of 454 hf_all_measure edge readings, 6.26 N
PROBE = {"PROBE_ENABLED": True, "PROBE_MAX_PUSH_N": PUSH_N}  # middle pushes only
ALL = dict(PROBE, PROBE_END_PULLS=True, PROBE_EDGE_PUSH=True, PROBE_MAX_PULL_N=EDGE_N)

CONDITIONS = {
    "D2": dict(name="rule-based, friction 0.3-1.0", strategy="rule_based", set=dict(HIGH)),
    "E2": dict(name="rule-based + probe, friction 0.3-1.0", strategy="rule_based", set=dict(HIGH, **PROBE)),
    "H2": dict(name="rule-based + probe on all blocks, friction 0.3-1.0", strategy="rule_based",
               set=dict(HIGH, **ALL)),
    "F2": dict(name="random, friction 0.3-1.0", strategy="random", set=dict(HIGH)),
    "G2": dict(name="random + probe, friction 0.3-1.0", strategy="random", set=dict(HIGH, **PROBE)),
}

# (id, first, second, kind): all three are Wilcoxon, Holm-corrected together.  The difference is second minus first.
COMPARISONS = [
    ("X1", "D2", "E2", "difference"),
    ("X2", "D2", "H2", "difference"),
    ("X3", "F2", "G2", "difference"),
]
EQUIVALENCE_MARGIN = 0.5  # unused here (no equivalence test); kept so the analysis script reads one interface


def overrides(letter: str) -> dict:
    """Every config override for a condition's games (COMMON plus the condition's own)."""
    return dict(COMMON, **CONDITIONS[letter]["set"])


def set_args(letter: str) -> str:
    """The overrides as run_one_trial.py --set arguments (Python literals, no spaces inside a value)."""
    return " ".join(f"{k}={v!r}".replace(", ", ",") for k, v in overrides(letter).items())


if __name__ == "__main__":
    if PUSH_N is None or EDGE_N is None:
        raise SystemExit("thresholds not set yet (PUSH_N, EDGE_N): fill them from the hf_*_measure runs first")
    for letter, c in CONDITIONS.items():
        print(letter, c["strategy"], set_args(letter))
