# EngE Day 5 Sweep Plan — May 13 2026

## Context

Day 4's 20-seed sweep (ANT v2) established `yesterday.mean` for the Day 4→5 ship gate.
Day 5 evaluates ANT v3, which carries two targeted changes: SC yaw correction and
deadline-interruptible parameters. All harness fixes from Day 3 remain in place;
no changes to `seed_sweep.py` or `run_sweep.sh` are needed for today's sweep.

---

## yesterday.mean

```
yesterday.mean = [from day4_outputs/EngE_day4_sweep_plan.md — to fill before 09:00 PST]
```

Source: `day4_outputs/ant_v2_20seed.csv` — per-seed means, SE computed as
`sqrt(sample_variance / n)` where `n = 20`. Record the canonical value in this
file before the Step 1 sanity check begins.

---

## Key Changes in v3 vs v2 (What This Sweep Is Testing)

### 1. SC Yaw Correction
- **What:** z-axis quaternion correction applied before Phase 1 descent on SC trials only.
- **Mechanism:** Corrects tip displacement introduced by yaw misalignment at hover.
  Measured displacement drops from ~2.54 mm to ~0.2 mm after correction.
- **Expected improvement:** SC insertion rate ~10% → ~60% per attempt.
- **Scope:** SC trials only (Trial 3). Non-SC trials are unaffected.

### 2. Deadline Parameters
- **What:** `visual_servo_loop` and `move_to_hover` are now interruptible at
  deadline rather than blocking until natural exit.
- **Expected improvement:** Negligible timing gain (low-risk hardening).
- **Risk:** Near-zero — no logic path changes, only executor interrupt flag.

### Net Expected Score Improvement

| Trial | Change | Expected pts delta |
|---|---|---|
| Trial 1 | None | 0 |
| Trial 2 | None | 0 |
| Trial 3 (SC) | SC yaw correction | +8–15 pts/trial |

Overall: **+8–15 pts/trial** on the SC trial. With ≥150 pt target over 3 trials,
this improvement is the critical path item for Day 5.

---

## Today's Sweep Plan

### Step 1 — 5-Seed Sanity Check (run immediately after v3 build is confirmed)

```bash
./run_sweep.sh 5 ant_v3_5seed_sanity
```

Equivalent direct call:

```bash
pixi run python seed_sweep.py \
  --policy aic_example_policies.ros.ANT \
  --seeds 5 \
  --output day5_outputs/ant_v3_5seed_sanity.csv
```

**Halt conditions:** Stop immediately and diagnose if:
- Any individual run crashes (non-zero exit, exception in stderr), OR
- All 5 seeds produce 0 pts (scorer not reading v3 output, or launch misconfiguration).

A single 0-pt seed is not a halt condition on its own — check stderr for TIMEOUT
or crash markers before deciding. Surface any halt to TL before proceeding.

### Step 2 — 20-Seed Ship Decision Sweep

**Must start by 13:30 PST to have results by 14:00 PST for Oversight review.**

```bash
./run_sweep.sh 20 ant_v3_20seed
```

Equivalent direct call:

```bash
pixi run python seed_sweep.py \
  --policy aic_example_policies.ros.ANT \
  --seeds 20 \
  --output day5_outputs/ant_v3_20seed.csv
```

After completion, record `today.mean` and `today.SE` from the sweep output and
fill in the Ship Decision Form below before the 14:30 PST decision meeting.

### Step 3 — Ship Decision at 14:30 PST

Apply the mechanical rule (see Ship Decision Form). TL and Oversight must both
concur before tagging or re-shipping.

---

## Schedule

| Step | Deadline |
|---|---|
| Fill `yesterday.mean` from Day 4 results | Before 09:00 PST |
| Confirm ANT v3 build complete | Before 10:00 PST |
| Step 1: 5-seed sanity check complete | Before 11:00 PST |
| Step 2: 20-seed sweep started | By 13:30 PST |
| Step 2: 20-seed sweep complete, results reviewed | By 14:00 PST |
| Step 3: Ship decision | 14:30 PST |

---

## Ship Decision Form

```
Day 5 Ship Decision — 2026-05-13 14:30 PST
ANT version: v3 (my-solution:v3)
yesterday.mean = _____ ± _____ SE   [Day 4 20-seed]
today.mean     = _____ ± _____ SE   [Day 5 20-seed]
Decision rule: SHIP if today.mean − today.SE > yesterday.mean
Result: [SHIP / SKIP]
TL concur: [ ]   Oversight concur: [ ]
```

---

## Rollback Plan

If `today.mean − today.SE ≤ yesterday.mean`:

1. **Do not push a `:v3` tag** to the registry.
2. Re-ship `my-solution:v2` tag from registry (Day 4 build).
3. TL + Oversight must both concur in writing before pinging the token-holder.
4. Log the SKIP outcome and the computed values in this file for the record.

---

## File Map

| File | Purpose |
|---|---|
| `seed_sweep.py` | Core evaluation harness (unchanged from Day 3 fixes) |
| `run_sweep.sh` | Wrapper: runs sweep + appends metric to ship_decision |
| `day4_outputs/ant_v2_20seed.csv` | Source of `yesterday.mean` |
| `day5_outputs/ant_v3_5seed_sanity.csv` | Step 1 sanity check results |
| `day5_outputs/ant_v3_20seed.csv` | Step 2 ship decision sweep results |
| `~/aic_results/seed_sweep/seed_NNNNN/scoring.yaml` | Raw per-seed scoring from aic_engine |
