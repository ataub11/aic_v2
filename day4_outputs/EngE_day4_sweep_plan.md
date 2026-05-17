# EngE Day 4 Sweep Plan — May 12 2026

## Context

Day 3 ship decision remains PENDING (baseline and T1 sign-off both PENDING per
`day3_outputs/ship_decision.txt`). Day 4 picks up with ANT v2 now committed and
carrying the Day 3 Oversight sign-off forward. All Day 3 fixes to `seed_sweep.py`
(`EVAL_LAUNCH_PREFIX`, `EVAL_LAUNCH_FILE`, `EVAL_STARTUP_WAIT`, per-seed stats)
are in place — no further harness changes needed.

---

## Sweep Commands

### Baseline (5 seeds — establishes `yesterday.mean` for the Day 4→5 ship gate)

```bash
./run_sweep.sh 5 ant_v2_5seed_baseline
```

Equivalent direct call:

```bash
pixi run python seed_sweep.py \
  --policy aic_example_policies.ros.ANT \
  --seeds 5 \
  --output day4_outputs/ant_v2_5seed_baseline.csv
```

After completion, copy the `mean - SE` value into `day4_outputs/ship_decision.txt`
as `day4_baseline`. The script appends it automatically; TL should also record it
manually as the canonical `yesterday.mean` for the Day 4→5 decision.

### Full sweep (20 seeds — characterizes ANT v2 distribution)

```bash
./run_sweep.sh 20 ant_v2_20seed
```

Equivalent direct call:

```bash
pixi run python seed_sweep.py \
  --policy aic_example_policies.ros.ANT \
  --seeds 20 \
  --output day4_outputs/ant_v2_20seed.csv
```

---

## When to Run

| Step | When |
|---|---|
| Smoke test | First thing — before any live sweep |
| Baseline (5 seeds) | Immediately after smoke test passes |
| Schema validation | After the first seed of the baseline completes (see below) |
| Full sweep (20 seeds) | After smoke test passes and baseline is running cleanly |

**Baseline must start by 13:00 PST.** If it has not completed by 14:00 PST,
re-ship the Day 3 tag rather than waiting.

---

## Smoke Test

Run this before any live sweep to verify the launch commands are correct:

```bash
./smoke_test_sweep.sh
```

Verify output shows:
- `pixi run ros2 launch aic_bringup aic_gz_bringup.launch.py ...`
- `pixi run ros2 run aic_model aic_model ...`

---

## Schema Validation

After the first seed of the baseline completes, validate the scoring output:

```bash
python validate_scoring_yaml.py ~/aic_results/seed_sweep/seed_00000/scoring.yaml
```

If validation fails, stop the sweep and surface to TL immediately — a schema
mismatch means the scorer is not reading ANT v2 output correctly.

---

## Ship Gate: What to Do If Mean Drops vs Day 3

1. **Stop the sweep immediately** and escalate to TL.
2. Compare: `ant_v2_5seed_baseline mean - SE` vs the Day 3 ANT v1.1 baseline
   (recorded in `day3_outputs/ship_decision.txt`).
3. If `ANT v2 baseline < ANT v1.1 baseline`:
   - **Re-ship ANT v1.1** (restore yesterday's tag).
   - TL + Oversight must both concur in writing before pinging the token-holder.
4. Do not wait for the full 20-seed sweep if the 5-seed baseline is already
   below the prior-day bar — the 5-seed result is the decision metric.

Ship gate formula:

```
SHIP  if  day4_mean_minus_se  >  day3_baseline
SKIP  if  day4_mean_minus_se  <=  day3_baseline  (re-ship ANT v1.1)
```

---

## File Map

| File | Purpose |
|---|---|
| `seed_sweep.py` | Core evaluation harness |
| `run_sweep.sh` | Wrapper: runs sweep + appends metric to ship_decision |
| `smoke_test_sweep.sh` | Dry-run sanity check before live sweep |
| `validate_scoring_yaml.py` | Schema check for per-seed scoring.yaml |
| `day4_outputs/ant_v2_5seed_baseline.csv` | Day 4 baseline results (per-trial rows) |
| `day4_outputs/ant_v2_20seed.csv` | Day 4 full distribution sweep results |
| `~/aic_results/seed_sweep/seed_NNNNN/scoring.yaml` | Raw per-seed scoring from aic_engine |

---

## Notes from Day 3

- `seed_sweep.py` is fully fixed — no further changes needed.
- Per-seed stats (`compute_stats()` over per-seed means, SE computed over seed
  means not pooled trial rows) are correct.
- If any seed times out (>720 s), `seed_sweep.py` logs `TIMEOUT` to stderr and
  skips that seed. SE will be underestimated; surface to TL before ship call.
