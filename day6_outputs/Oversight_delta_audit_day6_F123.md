# Oversight Delta T1 Audit — Day 6 Fixes F1/F2/F3
**Auditor:** Oversight Lead | **Date:** 2026-05-14 | **Method:** Static analysis
**Baseline:** Day 5 delta audit (day5_outputs/Oversight_delta_audit_day5.md, signed 2026-05-13)
**Subject:** aic_example_policies/aic_example_policies/ros/ANT.py (F1 line 92, F2 line 102, F3 line 595)

---

## Fix F1 — DESCENT_SPEED_M_S: 0.003 → 0.008

**Change:** Line 92. Module-level constant `DESCENT_SPEED_M_S` increased from 0.003 m/s (3 mm/s) to 0.008 m/s (8 mm/s).

**Findings:**

1. **No new publisher introduced.** The change is a scalar constant reassignment. No `publish()`, `create_publisher()`, or `create_lifecycle_publisher()` appears in the surrounding block or the descent loop (lines 366–413).

2. **No unbounded blocking sleep introduced.** The descent loop calls `self.sleep_for(COMMAND_PERIOD_S)` (line 413) — a fixed 0.05 s sleep on the policy thread, unchanged from baseline.

3. **No lifecycle state machine modification.** The constant is module-level; no `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, or `on_shutdown` methods are touched.

4. **Safety envelope check — MAX_DESCENT_M hard cap preserved.** The descent loop condition is `while traveled < MAX_DESCENT_M and self._has_time(deadline)` (line 378). `MAX_DESCENT_M = 0.16 m` (line 95) is unchanged. The increased speed raises the per-tick step from `0.003 × 0.05 = 0.15 mm` to `0.008 × 0.05 = 0.40 mm`. The hard cap still terminates the loop at 160 mm of Z travel regardless of speed, so the safety envelope is intact.

5. **Force-cutoff and delta-PE contact detection unchanged.** `FORCE_CUTOFF_N = 3.5 N` and the delta-PE threshold (0.002 m) are unmodified. A faster descent may reach contact in fewer loop ticks, but both detection paths remain active from the first tick. No bypass of contact checks is introduced.

6. **Deadline guard preserved.** The `_has_time(deadline)` condition on the loop is unchanged; the speed increase does not affect deadline checking.

**Verdict: PASS**

---

## Fix F2 — TIME_LIMIT_MARGIN_S: 10.0 → 5.0

**Change:** Line 102. Module-level constant `TIME_LIMIT_MARGIN_S` decreased from 10.0 s to 5.0 s.

**Findings:**

1. **No new publisher introduced.** No `publish()` or publisher creation call appears in the `_deadline()` method or any caller.

2. **No unbounded blocking sleep introduced.** The constant is consumed exclusively by `_deadline()` (line 188); no sleep is added.

3. **No lifecycle state machine modification.** `_deadline()` is a helper method with no lifecycle callbacks modified.

4. **Negative-Duration guard verified.** Line 188 reads:
   ```python
   effective = max(limit_s - TIME_LIMIT_MARGIN_S, 1.0)
   ```
   The `max(..., 1.0)` clamp is unconditional. Even if `task.time_limit` is less than `TIME_LIMIT_MARGIN_S` (5.0 s), `effective` floors at 1.0 s. No negative value can be passed to `_seconds()`. Additionally, if `limit_s` is 0 or absent, line 185–186 substitutes 180.0 before the subtraction. **No negative Duration can be produced.**

5. **Effect of reduction from 10.0 to 5.0 s.** Reducing the margin gives the policy 5 extra seconds of runway per task slice. This is a tuning decision, not a structural change. The deadline is still computed before the retry loop and propagated unchanged through all `_has_time(deadline)` guards.

6. **All loops using TIME_LIMIT_MARGIN_S still bounded.** The constant feeds only `_deadline()`, which returns a single deadline value used by `_has_time()` in every loop. No loop was added or modified.

**Verdict: PASS**

---

## Fix F3 — board_z = BOARD_Z_DEFAULT_M (replaces dynamic estimate)

**Change:** Line 595. Assignment changed from `board_z = sz - _calib._dz - HOVER_OFFSET_M` to `board_z = BOARD_Z_DEFAULT_M`.

**Findings:**

1. **No new publisher introduced.** The assignment is a plain local variable write. No publish or publisher-creation call is present.

2. **No unbounded blocking sleep introduced.** No sleep of any kind appears in the changed line or immediate context.

3. **No lifecycle state machine modification.** The change is inside `insert_cable()`, a policy method; no lifecycle callbacks are touched.

4. **BOARD_Z_DEFAULT_M is already defined and is a plain float literal.** Line 143 reads:
   ```python
   BOARD_Z_DEFAULT_M  = 1.14  # fallback if not available from task config
   ```
   The constant is a bare float literal, already present in the module since Day 3. It is not computed, not callable, and carries no side effects. No new constant is introduced by F3.

5. **_calib._dz still referenced on line 598.** The feedback log on line 598 continues to reference `_calib._dz` for diagnostic purposes:
   ```python
   f"(sz={sz:.4f} dz={_calib._dz:.5f})"
   ```
   `_calib` is constructed at line 580 (`GraspCalibration("sc" if sc else "sfp")`), so this reference is valid. The removal of `_calib._dz` from the `board_z` computation does not leave any dangling reference; it is retained for logging only.

6. **Correctness note (non-blocking).** The dynamic formula `sz - _calib._dz - HOVER_OFFSET_M` depends on the TCP Z at first observation, which can vary across trials due to arm pose jitter. The comment on line 595 documents that this was wrong for SC trial geometry. Using the hard-coded 1.14 m constant is a deliberate correctness fix, consistent with the Day 3 comment on `BOARD_Z_DEFAULT_M` ("fallback if not available from task config"). This is a tuning/correctness change, not a structural one.

**Verdict: PASS**

---

## Overall Verdict

All three fixes (F1, F2, F3) are **T1-PASS**. Static analysis confirms:

- No new `publish()`, `create_publisher()`, or `create_lifecycle_publisher()` calls introduced by any fix.
- No unbounded or executor-thread sleeps introduced.
- No modifications to any lifecycle callback (`on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, `on_shutdown`).
- F1: Hard descent cap (`MAX_DESCENT_M = 0.16 m`) and both contact-detection paths (force and delta-PE) remain active and unmodified; speed increase does not bypass any safety check.
- F2: The `max(..., 1.0)` guard in `_deadline()` at line 188 prevents any negative Duration regardless of `time_limit` value or margin size.
- F3: `BOARD_Z_DEFAULT_M` is a plain float literal defined at line 143; the substitution is structurally safe and eliminates a pose-dependent instability.

No FAIL items. No concerns requiring escalation. Changes are cleared for final submission.

Oversight | SIGNED 2026-05-14
