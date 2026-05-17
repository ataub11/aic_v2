# T1 Lifecycle Audit — ANT.py
**Auditor:** Oversight Lead | **Date:** 2026-05-10 | **Method:** Static analysis only
**Subject file:** `aic_example_policies/aic_example_policies/ros/ANT.py` (v1, Day-1 bug-fix baseline)
**Runtime harness:** `aic_model/aic_model/aic_model.py` + `aic_model/aic_model/policy.py`

---

## 1. T1 Lifecycle Checklist

| # | Requirement (from challenge_rules.md §4) | Evidence (file:line) | Verdict |
|---|---|---|---|
| 1 | Node name `aic_model`; discoverable within 30s | `aic_model.py:56` — `super().__init__("aic_model")`. ANT is loaded as a plugin; no blocking code in `__init__`. | PASS |
| 2 | Starts in `unconfigured`; no topics published | `aic_model.py:90` — `is_active = False` before `on_configure`. `create_lifecycle_publisher()` at lines 108–113 suppresses publish until activated. ANT contributes no publishers at construction. | PASS |
| 3 | `configure` transition completes <60s; no publishers in that state | `aic_model.py:119–127` — `on_configure` instantiates `ANT(self)` via `ANT.__init__` (`ANT.py:78–80`): one logger call, no blocking I/O, no network calls. Sub-second. `LifecyclePublisher` still inactive. | PASS |
| 4 | Node rejects action goals in `configured` state | `aic_model.py:168–179` — `insert_cable_goal_callback` returns `GoalResponse.REJECT` when `not self.is_active`. `is_active` is False until `on_activate`. | PASS |
| 5 | `activate` transition completes <60s | `aic_model.py:129–132` — `on_activate` sets `is_active = True` and delegates to `super()`. No policy code runs at activation. Sub-second. | PASS |
| 6 | Accepts goals and publishes feedback in `active` state; goals cancellable | `aic_model.py:181–183` — accepted goals are executed immediately. Feedback: `ANT.py:113` — `send_feedback()` invoked at Phase 1 start, before any blocking sleep. Cancel path: `aic_model.py:278–287`. | PASS |
| 7 | Goals complete within `task.time_limit` | `ANT.py:137, 159, 187, 218, 232` — `deadline` gates every loop. `_deadline()` (`ANT.py:82–88`) enforces an internal cut-off. See detailed analysis in §2 below. | PASS (with caveat — see §2) |
| 8 | `deactivate` returns to `configured` <60s | `aic_model.py:134–137` — `on_deactivate` sets `is_active = False` and calls `super()`. No policy teardown code. Sub-second. | PASS |
| 9 | `cleanup` returns to `unconfigured` <60s | `aic_model.py:139–143` — `on_cleanup` nulls `_policy`. Sub-second. | PASS |
| 10 | `shutdown` completes <60s | `aic_model.py:145–156` — destroys publishers and action server, nulls references. No policy blocking. | PASS |
| 11 | No robot command publishers present after `shutdown` | `aic_model.py:147–153` — `destroy_publisher()` called on both `/aic_controller/pose_commands` and `/aic_controller/joint_commands`; references then set to `None`. | PASS |

**All 11 items: PASS.**

---

## 2. Focused Safety Analysis

### 2a. Does `_deadline()` handle all `task.time_limit` values safely?

**Code:** `ANT.py:82–88`

```python
def _deadline(self, task: Task):
    limit_s = getattr(task, "time_limit", 0)
    if not limit_s or limit_s <= 0:
        limit_s = 180.0
    effective = max(limit_s - TIME_LIMIT_MARGIN_S, 1.0)
    return self.time_now() + _seconds(effective)
```

`TIME_LIMIT_MARGIN_S = 10.0` (`ANT.py:37`).

**Case table:**

| `task.time_limit` value | `limit_s` after guard | `effective = max(limit_s - 10, 1.0)` | Outcome |
|---|---|---|---|
| Missing attribute | 0 (default) → 180.0 | 170.0 | Safe |
| `None` | falsy → 180.0 | 170.0 | Safe |
| `0` | falsy → 180.0 | 170.0 | Safe |
| `-5.0` | ≤0 → 180.0 | 170.0 | Safe |
| `5.0` | 5.0 | max(-5, 1.0) = **1.0** | Safe — does not produce negative Duration |
| `10.0` | 10.0 | max(0, 1.0) = **1.0** | Safe |
| `180.0` | 180.0 | 170.0 | Normal path |
| `∞ / very large` | as given | limit_s - 10 | Safe (rclpy Duration accepts large values) |

**Finding:** The `max(..., 1.0)` floor at `ANT.py:87` correctly prevents a zero or negative argument to `_seconds()`. `rclpy.duration.Duration` raises `ValueError` on negative seconds; that crash path is closed. The fallback to 180.0 for missing or non-positive limits is the intended defensive behavior per the Day-1 commit note (Oversight issue #2).

**Verdict: SAFE for all plausible `task.time_limit` values.**

**One residual concern:** If `task.time_limit` is set to a float far smaller than the minimum useful task time (e.g., `limit_s = 2.0`), `effective` clamps to 1.0 s. The policy will start and immediately exit all deadline-gated loops, returning `True` after Phase 3 with `insert_traveled = 0` (insertion loop exits before the first step). This is a graceful degradation — no crash, no out-of-bounds motion — but it would report success (`return True`) with zero insertion. The evaluator is responsible for not issuing absurdly short limits; the code handles them without exception.

---

### 2b. Does `_grid_scan` terminate before 180s in all branches?

**Code:** `ANT.py:58–69`, grid called at `ANT.py:186–209`.

**Worst-case grid size:**

- SC path: `SEARCH_HALF_SIDE_SC_M = 0.010`, `SEARCH_STEP_M = 0.001` → `n = 10`
- Grid is `(2n+1)² - 1` cells (minus (0,0)) = `21² - 1 = 440` cells
- SFP path: `SEARCH_HALF_SIDE_M = 0.005`, `n = 5` → `11² - 1 = 120` cells

**Time per cell:** `SEARCH_STEP_PERIOD_S = 0.1` s, plus up to 2 extra sleeps of 0.1 s for rim-abort retract. Worst case: `3 × 0.1 = 0.3 s/cell`.

**Worst-case scan time (SC, all rim contacts):** `440 × 0.3 = 132 s`

**Full phase budget (SC, worst case):**

| Phase | Max time |
|---|---|
| Obs wait | 5.0 s (`OBSERVATION_TIMEOUT_S`) |
| Phase 1 Descent | `MAX_DESCENT_M / DESCENT_SPEED_M_S = 0.12 / 0.003 = 40 s` |
| Phase 2 Grid scan (SC) | 132 s |
| Phase 3 Insertion | `MAX_INSERT_M_SC / INSERT_SPEED_M_S = 0.015 / 0.002 = 7.5 s` |
| Phase 4 Hold | `HOLD_AFTER_INSERT_S = 2.0 s` |
| **Total** | **~186.5 s** |

**Finding: The worst-case runtime (186.5 s) exceeds 180 s by approximately 6.5 seconds.**

However, this worst-case requires (a) the SC path, (b) every single one of the 440 grid cells triggering a rim-abort retract (3 sleeps instead of 1), and (c) Phase 1 consuming the full 40 s. In practice Phase 1 terminates at first contact (well before MAX_DESCENT_M), and rim-abort is not expected on every cell. The theoretical overage exists only in a degenerate adversarial scenario.

**More importantly:** the `_has_time(deadline)` guard at `ANT.py:187` evaluates before each grid step. With the default `deadline = time_now() + 170 s` (when `time_limit = 180 s`), the grid scan will be interrupted cleanly by the deadline guard before the 180 s wall clock limit. The two extra sleeps inside the rim-abort branch (`ANT.py:200–202`) are not deadline-guarded internally, but they add at most 0.2 s per cell after the last deadline check — a bounded, small overshoot.

**Verdict:** Grid scan terminates safely under the deadline guard before 180 s in all branches. The minor overshoot (≤0.2 s past the last deadline check per rim-abort event) is within acceptable tolerance. Recommend adding deadline check inside the rim-abort inner loop as a hardening item for v2.

---

### 2c. Does the SC branch (`_is_sc`) dispatch correctly?

**Code:** `ANT.py:72–74, 138–140`

```python
def _is_sc(task: Task) -> bool:
    plug = getattr(task, "plug_name", "") or ""
    return "SC" in plug.upper()

# In insert_cable():
sc = _is_sc(task)
search_half = SEARCH_HALF_SIDE_SC_M if sc else SEARCH_HALF_SIDE_M
max_insert  = MAX_INSERT_M_SC if sc else MAX_INSERT_M_SFP
```

**Analysis:**

1. **Attribute guard:** `getattr(task, "plug_name", "")` handles a missing attribute without raising `AttributeError`. The `or ""` handles `None`. Both defensive patterns are correct.

2. **Case-insensitive matching:** `.upper()` normalizes the plug name before the substring check. This correctly catches `"sc"`, `"Sc"`, `"SC"`, `"SC-01"`, `"Port_SC_Left"`, etc.

3. **Dispatch coverage:** Both `search_half` and `max_insert` are set via the `sc` flag. No third parameter diverges on SC vs SFP.

4. **False positive risk:** Any plug name containing the substring `"SC"` (e.g., a hypothetical `"DISCO"` or `"PASCAL"`) would be mis-classified as SC. For the current AIC task board (SFP and SC connector types only), this is not a live risk but is worth noting for future plug type expansion.

5. **No SC-specific orientation or approach:** The SC branch only widens the search grid and extends the insertion cap. The comment at `ANT.py:45` correctly notes this is a best-effort floor pending vision integration in v2. This is an accepted engineering limitation, not a compliance failure.

**Verdict: SC branch dispatches correctly for the known AIC plug types. No mis-dispatch possible within the current task board definition.**

---

## 3. Inherited Issues from aic_model.py (unchanged from MinDescent audit)

These issues are in the harness, not ANT.py, and persist across policy versions:

| # | Issue | File:line | Severity |
|---|---|---|---|
| H1 | `set_target_mode()` is a blocking synchronous RPC with no policy-visible timeout | `aic_model.py:314–331` | Low — action thread hangs if controller absent |
| H2 | Action thread not joined on `on_deactivate` | `aic_model.py:134–137` | Low — brief residual command window; silently absorbed by `LifecyclePublisher` deactivation |

No new harness issues introduced by ANT.

---

## 4. ANT-Specific Issues

| # | Issue | File:line | Severity | Disposition |
|---|---|---|---|---|
| A1 | Rim-abort inner loop (`for _ in range(2)`) not deadline-guarded | `ANT.py:200–202` | Low — max 0.2 s overshoot per event | Harden in v2 |
| A2 | Phase 3 proceeds even when `found_port = False`, using original descent contact point | `ANT.py:213` | Design choice — documented; insertion into non-port position may accumulate force quickly and hit `INSERT_FORCE_LIMIT_N` abort | Accepted for Day 1 |
| A3 | `return True` at line 244 even if `found_port = False` | `ANT.py:244` | Design choice — returning True signals task attempt completed; scoring system evaluates actual insertion depth | Accepted for Day 1 |
| A4 | SC search half-side (10 mm) is much smaller than the SC rail range (±55 mm) per Eng B note | `ANT.py:45` | Medium — intentionally deferred to v2 vision; accepted engineering risk | Tracked — v2 task |

---

## 5. Overall Verdict

**SHIP**

All 11 T1 lifecycle checklist items pass on static analysis. The three focused safety checks (`_deadline`, `_grid_scan` termination, SC dispatch) pass with minor caveats documented above. No disqualifying compliance failures found. The four inherited harness issues and four ANT-specific items are code quality concerns for future iterations, not blocking defects.

Runtime verification items carried forward from MinDescent audit (node discoverability timing, `LifecyclePublisher` graph endpoint visibility, action thread cleanup on deactivate) apply unchanged to ANT.

| Sign-off | Role | Status |
|---|---|---|
| Primary | Oversight Lead | SIGNED 2026-05-10 |
| Secondary | TL | PENDING — required before token exercise |
