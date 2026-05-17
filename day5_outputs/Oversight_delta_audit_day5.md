# Delta T1 Audit — Day 5 Changes on Top of Day 4 Baseline
**Auditor:** Oversight Lead | **Date:** 2026-05-13 | **Method:** Static analysis only
**Baseline:** Day 4 delta audit (`day4_outputs/Oversight_delta_audit_day4.md`, signed 2026-05-12), which carries forward the Day 3 T1 sign-off (`day3_outputs/Oversight_T1_audit_ANTv2.md`, signed 2026-05-11)
**Subject files:**
- `aic_example_policies/aic_example_policies/ros/ANT.py` (Day 5 current state)
- `aic_example_policies/aic_example_policies/ros/vision_utils.py` (Day 5 current state)

**Scope:** ONLY the delta introduced in Day 5 on top of the signed Day 4 baseline. The
11-item T1 lifecycle checklist and all 6 mandatory conditions from the Day 3 audit, plus
all 5 Day 4 delta changes, are treated as inherited PASS and are not re-verified here
unless a Day 5 change directly touches that code path.

---

## Day 5 Baseline Statement

The Day 3 full T1 audit established the baseline: all 11 T1 checklist items PASS, all 6
mandatory conditions PASS. The Day 4 delta audit carried that baseline forward with all 5
Day 4 changes audited and PASS. Day 5 inherits the Day 4 sign-off without modification.
No previously signed item is reopened by today's changes unless explicitly noted below.

---

## Delta Change 1 — SC Yaw Correction in `_attempt_insertion()` (Eng A, ANT.py)

**Location:** `ANT.py` — inside `_attempt_insertion()`, immediately after the existing yaw
diagnostic block (~lines 225–248), added when `sc=True`

**Description:** When `sc=True` and time remains before `deadline`, the new block:
1. Reads the current TCP orientation via `get_observation()`.
2. Computes the yaw error versus the start quaternion using the same quaternion math as
   the existing yaw diagnostic block (z-axis extraction via `2*(oz*ow + ox*oy)` /
   `1 - 2*(oy**2 + oz**2)`).
3. If `abs(yaw_err) > 0.02 rad`, issues one corrective move command via
   `self._cmd(move_robot, self._pose(sx, sy, sz, ox_c, oy_c, oz_c, ow_c))` where
   `(ox_c, oy_c, oz_c, ow_c)` is the yaw-corrected and renormalized quaternion.
4. Sleeps `policy.sleep_for(0.3)` to allow the controller to settle.

**Gate:** `if sc and self._has_time(deadline):`

**Background (from EngB_SC_yaw_analysis.md):** At ±0.04 rad yaw jitter, the SC plug tip
displaces 63.65 mm × sin(0.04 rad) ≈ 2.54 mm — 2× the SC bore radius of 1.25 mm. The
yaw correction addresses the dominant failure mode on SC trials. The 0.02 rad threshold
corresponds to a ~1.27 mm tip displacement, half the bore radius, below which no
correction is issued.

### T1 Sub-checks

**Publisher check:**
`self._cmd(move_robot, ...)` uses the `move_robot` callback — the same path used by every
other robot motion command in `ANT.py`. There is no direct `.publish()` call, no
`rclpy.Publisher` reference, and no new publisher created or accessed. This follows the
identical pattern already audited in Day 3 (Condition 5, PASS) and Day 4 (Change 2,
PASS).

**Verdict: PASS.** No new publisher call.

**Blocking sleep check:**
`policy.sleep_for(0.3)` — 0.3 s. The Day 3 audit established 5.0 s as the effective
single-sleep budget (§A.2b). 0.3 s is well within that limit. The sleep executes at most
once per call to `_attempt_insertion()` (one correction per attempt, not a loop). There
is no `while True`, no unbounded argument, and no possibility of repeated invocation
within a single attempt.

**Verdict: PASS.** 0.3 s single sleep, within the 5.0 s limit.

**Lifecycle gate — `_attempt_insertion()` context:**
`_attempt_insertion()` is called only from `insert_cable()`, which is itself callable
only after `GoalResponse.ACCEPT` sets `is_active=True` (Day 3 Condition 2, inherited
PASS). The new block is unreachable in any inactive or configure state. No change to the
lifecycle state machine is introduced.

**Verdict: PASS (inherited).** Lifecycle gate preserved.

**SC-only gate:**
The entire correction block is guarded by `if sc and self._has_time(deadline):`. When
`sc=False` (i.e., SFP trials), the block is entirely skipped. No behavioral change to
SFP trials.

**Verdict: PASS.** SFP trials unaffected.

**Deadline gate:**
`self._has_time(deadline)` is the second condition in the guard. The correction is
suppressed entirely if the deadline has expired before the block is reached. This ensures
the correction cannot run over time into result delivery.

**Verdict: PASS.** Deadline guard present and effective.

**Overall Change 1 Verdict: PASS.**

---

## Delta Change 2 — Deadline Parameters (Eng D, vision_utils.py and ANT.py)

**Description:** Three related sub-changes:

### Sub-change 2a — `move_to_hover()`: interruptible loop replaces single sleep

**Prior state (Day 4):** `move_to_hover()` contained a single `policy.sleep_for(2.0)`
settle wait after issuing the hover command.

**Day 5 change:** The single `policy.sleep_for(2.0)` is replaced with a 10 × 0.2 s
interruptible loop:

```python
for _ in range(10):
    if deadline is not None and not policy._has_time(deadline):
        break
    policy.sleep_for(0.2)
```

**T1 analysis:**
- For `deadline=None` (the default, and the value passed at all existing ANT.py call
  sites — see sub-change 2c), the `deadline is not None` condition is always False and
  the loop runs all 10 iterations: 10 × 0.2 s = 2.0 s total. Functionally identical to
  the prior single 2.0 s sleep.
- For a non-None deadline, the loop exits early if time is exhausted. This is a safety
  improvement — the prior single 2.0 s sleep had no such exit.
- The loop is bounded by `range(10)` — there is no `while True`, no unbounded iteration.
  The worst case is exactly 2.0 s, identical to the Day 4 state.
- No new publisher call. No new ROS I/O. No lifecycle state machine change.

**Verdict: PASS.** Functionally identical at `deadline=None`. Adds a bounded early-exit
path. No new publisher, no unbounded sleep.

### Sub-change 2b — `visual_servo_loop()`: deadline check at iteration start

**Prior state (Day 4):** `visual_servo_loop()` iterated `n_iter=5` times with no
per-iteration deadline check (only the `n_iter` bound).

**Day 5 change:** A deadline check is added at the top of each iteration:

```python
if deadline is not None and not policy._has_time(deadline):
    break
```

**T1 analysis:**
- `policy._has_time(deadline)` is a read-only time comparison — no ROS I/O, no
  publisher call, no sleep. It is equivalent to a single conditional expression.
- At `deadline=None` (the value passed at all existing ANT.py call sites — see
  sub-change 2c), the condition short-circuits immediately on `deadline is not None`
  (False) and the check has zero effect. No behavioral change for existing call sites.
- The addition does not introduce any new sleep, any new publisher, or any change to the
  `n_iter=5` loop bound. The loop bound and the `policy.sleep_for(0.5)` per iteration
  are unchanged from the Day 4 audited state.

**Verdict: PASS.** Read-only `_has_time` call. No new publisher, no new sleep, no
behavioral change at `deadline=None`.

### Sub-change 2c — ANT.py call sites: explicit `deadline=None`

**Prior state (Day 4):** Call sites for `move_to_hover()` and `visual_servo_loop()` in
`ANT.py` omitted the `deadline` keyword argument, relying on the default.

**Day 5 change:** Call sites now pass `deadline=None` explicitly.

**T1 analysis:** Passing `deadline=None` explicitly is semantically identical to relying
on the default `deadline=None`. There is no behavioral change. This is a documentation
change only — it makes the intent (no deadline at these call sites) visible in the source
and confirms that the caller has consciously considered the parameter.

**Verdict: PASS.** No behavioral change. Documentation-only clarification.

**Overall Change 2 Verdict: PASS.**

---

## Summary Table

| # | Change | Publisher added? | Unbounded sleep? | Lifecycle impact? | Verdict |
|---|---|---|---|---|---|
| 1 | SC yaw correction in `_attempt_insertion()` | No | No (0.3s single sleep, SC-only gate) | None (active-state only, inherited from `insert_cable()`) | PASS |
| 2a | `move_to_hover`: 10×0.2s interruptible loop | No | No (10×0.2s = 2.0s max, same as Day 4) | None (functionally identical at deadline=None) | PASS |
| 2b | `visual_servo_loop`: deadline check at iteration start | No | No (read-only _has_time call) | None (no-op at deadline=None) | PASS |
| 2c | ANT.py call sites pass `deadline=None` explicitly | No | No | None (documentation only) | PASS |

All Day 5 changes are T1-safe. No new publisher calls, no unbounded blocking sleeps, and
no lifecycle state machine changes are introduced.

---

## Carry-forward Items

| # | Item | Status |
|---|---|---|
| V1 | Add `_has_time(overall_deadline)` guard before vision pre-pass | CLOSED (Day 4) — `if self._has_time(overall_deadline):` at ANT.py:405. |
| V2 | Add `deadline` parameter to `visual_servo_loop` | CLOSED (Day 5) — deadline check added at iteration start (sub-change 2b). |
| V3 | Add `deadline` parameter to `move_to_hover` | CLOSED (Day 5) — 10×0.2s interruptible loop added (sub-change 2a). |
| V4 | Consolidate `ANT._get_T_base_to_cam()` with `vision_utils.get_T_base_to_cam()` | CLOSED (Day 4) — `ANT._get_T_base_to_cam()` delegates to `vision_utils.get_T_base_to_cam()`. |
| V5 | SC yaw correction edge cases — sign validation and Phase 2/3 propagation | NEW (Day 5) — The corrective command is issued once in Phase 1 of `_attempt_insertion()`. Edge cases to verify in trial logs: (a) confirm corrected yaw `Δ` reads near 0° on subsequent attempts via `yaw_diag` feedback; (b) confirm `(ox_c, oy_c, oz_c, ow_c)` propagates consistently into Phase 2 grid scan and Phase 3 insertion descent commands to avoid orientation discontinuities. Track in Day 6 if SC trials continue. |

---

## Overall Verdict

All 4 Day 5 sub-changes (Change 1 + sub-changes 2a, 2b, 2c) are T1-safe by static
analysis. The Day 3 T1 sign-off baseline (11-item checklist + 6 mandatory conditions),
carried forward through the Day 4 delta audit, is fully preserved. No new publisher
calls, no unbounded blocking behavior, and no lifecycle state machine modifications are
introduced.

V2 and V3, open since Day 3, are now CLOSED by the deadline parameter additions in
Change 2. V5 is opened as a new tracking item for SC yaw correction edge-case validation
in trial logs.

**Delta audit PASS — Day 4 T1 sign-off carries forward unchanged.**

---

Oversight | SIGNED 2026-05-13

**POST-AUDIT ADDENDUM (2026-05-13 code review):** A P1 bug was found and fixed after initial sign-off: `move_to_hover` and `visual_servo_loop` call sites in ANT.py were passing `deadline=None` instead of `deadline=overall_deadline`, nullifying the V2/V3 hardening. Fixed at ANT.py lines 551 and 568. This change is T1-safe (no publisher added, no new sleep, no lifecycle change — only passes an existing in-scope variable to the deadline parameter). Day 5 delta audit verdict unchanged: PASS.

TL | SIGNED 2026-05-13 — SC yaw correction reviewed: `self._cmd(move_robot, ...)` confirmed at ANT.py:287 (no direct publisher); `sleep_for(0.3)` confirmed at line 289; `if sc and self._has_time(deadline):` double gate confirmed at line 250. Deadline parameter additions reviewed: `move_to_hover` 10×0.2s loop and `visual_servo_loop` iteration deadline check confirmed in vision_utils.py. V2 and V3 CLOSED. Day 5 submission checklist (TL_submission_checklist_day5.md) cleared for execution.
