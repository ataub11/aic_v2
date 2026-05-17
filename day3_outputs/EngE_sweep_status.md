# EngE Day 3 Sweep Status — May 11 2026

## seed_sweep.py current state (all fixes applied)

| Setting | Value | Notes |
|---|---|---|
| `EVAL_LAUNCH_PREFIX` | `["pixi", "run"]` | Correct — was `[]` on Day 1 (pixi not on PATH outside container) |
| `EVAL_LAUNCH_FILE` | `aic_gz_bringup.launch.py` | Correct — was `aic_eval.launch.py` (wrong file, Day 1 bug) |
| `EVAL_STARTUP_WAIT` | `15` (seconds) | Policy node starts 15 s after eval stack; aic_engine has 30 s discovery window |
| Per-seed stats | `compute_stats()` over per-seed means | Correct — SE is computed over seed means, not pooled trial rows |
| Ship-decision metric | `mean - SE` printed as `mean - SE   = X.XX  ← ship decision metric` | Grep target for run_sweep.sh |

No further changes to seed_sweep.py are needed for Day 3.

---

## Baseline run procedure

### Step 0 — Smoke test (do this first, takes ~30 s)

```bash
./smoke_test_sweep.sh
```

Verify the printed commands show:
- `pixi run ros2 launch aic_bringup aic_gz_bringup.launch.py ...`
- `pixi run ros2 run aic_model aic_model ...`

### Step 1 — Day 2 ANT baseline (5 seeds, ~60 min)

This establishes `yesterday.mean` for the ship decision.

```bash
./run_sweep.sh 5 ant_baseline_5seed
```

Equivalent direct call:

```bash
pixi run python seed_sweep.py \
  --policy aic_example_policies.ros.ANT \
  --seeds 5 \
  --output day3_outputs/ant_baseline_5seed.csv
```

After completion, copy the `mean - SE` value into `day3_outputs/ship_decision.txt` as
`day2_baseline`. The script appends it automatically; TL should also record it manually
as the canonical `yesterday.mean` reference.

### Step 2 — Day 3 ANT v2 sweep (N seeds TBD by TL, ~60–120 min)

```bash
./run_sweep.sh <N> ant_v2_day3
```

The script will append the `mean - SE` line to `ship_decision.txt`.

### Step 3 — Ship decision (14:30 PST hard cutoff)

Open `day3_outputs/ship_decision.txt`. Compare:

```
SHIP  if  day3_mean_minus_se  >  day2_baseline
SKIP  if  day3_mean_minus_se  <=  day2_baseline  (re-ship yesterday's tag)
```

Both TL and Oversight must concur in writing before pinging the token-holder.

---

## How to read ship_decision.txt

```
day2_baseline = <number>        # yesterday.mean — the bar to beat
day3_mean_minus_se = <number>   # today's conservative estimate
day3_decision = SHIP | SKIP     # filled in by TL+Oversight
```

The `mean - SE` line in sweep stdout looks like:

```
  mean - SE   = 47.83  ← ship decision metric
```

`run_sweep.sh` greps for `mean - SE` and appends the full line to `ship_decision.txt`.

---

## WARNING — Hard deadline

**If the baseline (Step 1) has not completed by 14:00 PST, TL should re-ship yesterday's tag.**

Do not wait for a slow/stalled sweep — a clean re-ship is safer than a missed window.
If a seed times out (>720 s), `seed_sweep.py` logs `TIMEOUT` to stderr and skips that
seed. The SE will be underestimated; treat the result with caution and surface to TL
before the ship call.

---

## File map

| File | Purpose |
|---|---|
| `seed_sweep.py` | Core evaluation harness |
| `run_sweep.sh` | Wrapper: runs sweep + appends metric to ship_decision.txt |
| `smoke_test_sweep.sh` | Dry-run sanity check before live sweep |
| `day3_outputs/ship_decision.txt` | Ship/skip ledger |
| `day3_outputs/ant_baseline_5seed.csv` | Day 2 baseline results (per-trial rows) |
| `~/aic_results/seed_sweep/seed_NNNNN/scoring.yaml` | Raw per-seed scoring from aic_engine |
