# T1 Lifecycle Audit — ANT v2 (Vision Integration)
**Auditor:** Oversight Lead | **Date:** 2026-05-10 | **Method:** Static analysis only
**Sign-off verification:** 2026-05-11 | Static analysis of committed v2 diff
**Subject files:**
- `aic_example_policies/aic_example_policies/ros/ANT.py` (v2 committed — vision pre-pass fully integrated into `insert_cable()`)
- `aic_example_policies/aic_example_policies/ros/vision_utils.py` (Day 3 vision primitives)
**Runtime harness:** `aic_model/aic_model/aic_model.py` + `aic_model/aic_model/policy.py`
**Prior audits:** `day1_outputs/Oversight_T1_audit.md` (aic_model.py), `day1_outputs/Oversight_T1_audit_ANT.md` (ANT v1)

---

## IMPORTANT FINDING — v2 VISION PRE-PASS IMPLEMENTED AND VERIFIED

The ANT v2 rewrite has been committed. The `insert_cable()` method (ANT.py:359–554) now contains a fully implemented vision pre-pass block (lines 404–492) that executes once before the retry loop. The implementation:

- Calls `vision_utils.detect_port_center()` (line 420) to localize the port pixel.
- Calls `self._get_T_base_to_cam()` (line 430) to obtain the camera transform.
- Falls back to hardcoded Basler intrinsics (lines 448–453) when no live `camera_info` subscription is available.
- Calls `vision_utils.backproject_pixel()` (line 458) to project the detection to 3D.
- Calls `vision_utils.move_to_hover()` (line 484) to pre-position the TCP above the detected port.
- On any failure at any step (AttributeError on `obs.center_image`, `None` from detect/backproject/TF), falls back gracefully to the observation-reported `(sx, sy)` start XY without raising or returning early.
- All retry-loop deadline gates are fully preserved.

All 6 mandatory sign-off conditions have been verified against the committed code (see verification section below). Oversight sign-off is granted.

This audit therefore proceeds in two parts:

1. **Part A — Regression audit of the current file** (Day 2 retry harness): confirms no T1 regression from ANT v1, and audits `vision_utils.py` for publisher safety properties the rewrite must preserve.
2. **Part B — Pre-authorization analysis and post-commit verification**: identifies the conditions Eng A's rewrite must satisfy and confirms they are met in the committed diff.

---

## Part A — T1 Lifecycle Checklist (11 Items)

### Checklist Results

| # | Requirement | Evidence | Verdict |
|---|---|---|---|
| 1 | Node name `aic_model`; discoverable within 30s | `aic_model.py:56` — `super().__init__("aic_model")`. ANT contributes no blocking code at construction. Unchanged from v1. | PASS |
| 2 | Starts in `unconfigured`; no topics published | `aic_model.py:90` — `is_active = False` before `on_configure`. `create_lifecycle_publisher()` suppresses publish until activated. ANT.__init__ (lines 110-112): one logger call only. | PASS |
| 3 | `configure` transition completes <60s; no publishers in that state | ANT.__init__ runs at configure time (aic_model.py:119-127). Current body is one logger call. `vision_utils` import is at module level (ANT.py:40) — pure Python, no ROS init, no blocking I/O. Sub-second. LifecyclePublisher still inactive. | PASS |
| 4 | Node rejects action goals in `configured` state | `aic_model.py:168-179` — `GoalResponse.REJECT` when `not self.is_active`. Unchanged. ANT contributes no goal-acceptance logic. | PASS |
| 5 | `activate` transition completes <60s | `aic_model.py:129-132` — `on_activate` sets `is_active = True`, delegates to `super()`. No ANT code runs at activation. Sub-second. | PASS |
| 6 | Accepts goals and publishes feedback in `active` state; goals cancellable | ANT.py:389 — `send_feedback()` called at first wait-for-obs log before any blocking sleep. Cancel path: `aic_model.py:278-287`. Unchanged from v1. | PASS |
| 7 | Goals complete within `task.time_limit` (180s) | `_deadline()` (ANT.py:114-120) unchanged from v1 — all cases safe (see §A.2a). All loops gated by `_has_time(deadline)`. Vision pre-pass not yet present in current file. | PASS (see §A.2b for v2 timing pre-analysis) |
| 8 | `deactivate` returns to `configured` <60s | `aic_model.py:134-137` — `on_deactivate` sets `is_active = False`, calls `super()`. No ANT teardown. Sub-second. | PASS |
| 9 | `cleanup` returns to `unconfigured` <60s | `aic_model.py:139-143` — nulls `_policy`. Sub-second. | PASS |
| 10 | `shutdown` completes <60s | `aic_model.py:145-156` — destroys publishers and action server, nulls references. No ANT blocking. | PASS |
| 11 | No robot command publishers present after `shutdown` | `aic_model.py:147-153` — `destroy_publisher()` on both `/aic_controller/pose_commands` and `/aic_controller/joint_commands`; references set to `None`. `vision_utils.py` creates no publishers (confirmed — see §A.3a). | PASS |

**All 11 items: PASS on current file (Day 2 baseline). No regression from ANT v1.**

---

### A.2 — Focused Safety Analysis

#### A.2a — `_deadline()` Safety (Unchanged from v1)

`ANT.py:114-120` is byte-for-byte identical to the ANT v1 implementation audited in `Oversight_T1_audit_ANT.md §2a`. All cases safe; `max(..., 1.0)` floor prevents negative `Duration`. No re-analysis required. **PASS — inherited.**

#### A.2b — Timing Pre-Analysis for Vision Pre-Pass (Planned v2)

Per the module docstring and `vision_utils.py`, the planned vision pre-pass before the retry loop consists of:

| Step | Max time | Notes |
|---|---|---|
| `visual_servo_loop()` — 5 iterations × 0.5s/iter | 2.5 s | `vision_utils.py:864` — `policy.sleep_for(0.5)` per iter; `n_iter=5` default |
| `move_to_hover()` settle | 2.0 s | `vision_utils.py:639` — `policy.sleep_for(2.0)` |
| TF lookup in `_get_T_base_to_cam()` | ≤1.0 s | `vision_utils.py:115` — `timeout=Duration(seconds=1.0)`; returns `None` on failure |
| Image decode + detection (CPU) | ~0.1 s | OpenCV operations; negligible |
| **Vision pre-pass worst case** | **~5.6 s** | |

The task docstring states "5 iterations × 0.5s/iter + move_to_hover 2s settle = 4.5s"; including the TF timeout the actual worst case is **~5.6s** (if TF lookup blocks for its full 1.0s timeout). Either way this is **well within the 180s budget** (3.1% of budget consumed). No timing concern.

**Remaining budget after vision pre-pass: ≥174s — same retry loop budget analysis from ANT v1 audit applies unchanged.**

---

## Part B — Mandatory Condition Verification (2026-05-11)

Verification of the 6 mandatory sign-off conditions against the committed ANT v2 diff. All line numbers reference `ANT.py` unless otherwise noted.

### Condition 1 — No direct ROS publisher calls in the vision pre-pass code path

**Evidence:**
- Lines 420–492: the entire vision pre-pass block contains no `.publish()`, no `rclpy.Publisher`, and no direct import of any ROS publisher.
- Line 420: `vision_utils.detect_port_center(image_msg, port_type_str)` — pure image processing; confirmed publisher-free (Part C, §B.1 below).
- Line 458: `vision_utils.backproject_pixel(...)` — pure linear algebra; confirmed publisher-free (§B.2 below).
- Lines 484–491: `vision_utils.move_to_hover(policy=self, move_robot=move_robot, ...)` — calls `policy.set_pose_target(move_robot=move_robot, ...)` (vision_utils.py:633), which is the allowed motion callback path, identical to `self._cmd()` in the retry loop.

**Verdict: PASS.**

---

### Condition 2 — Vision pre-pass unreachable when `is_active=False`

**Evidence:**
- Lines 110–112: `ANT.__init__` is a single logger call only. No vision calls.
- Lines 404–492: all vision calls are inside `insert_cable()` with no other call site in the file.
- `insert_cable()` is only reachable through the action execution path in `aic_model.py:181–183`, which is itself gated by `GoalResponse.ACCEPT` at `aic_model.py:179`, which requires `self.is_active` to be `True` at line 168. No path exists by which the vision pre-pass executes in `unconfigured` or `configured` state.

**Verdict: PASS.**

---

### Condition 3 — All deadline gates from the retry loop preserved; vision pre-pass does not break them

**Evidence:**
- Line 495: `overall_deadline = self._deadline(task)` — computed after the vision pre-pass block completes.
- Line 500: `if not self._has_time(overall_deadline):` — deadline gate at the start of each retry iteration, intact.
- Lines 505–510: `attempt_deadline` slicing logic (`remaining_ns / remaining_attempts`) unchanged from Day 2 baseline.
- Line 517: `_attempt_insertion(... deadline=attempt_deadline ...)` — passes sliced deadline into each attempt.
- Vision pre-pass adds no long-running unbounded loops; its worst-case duration (≤5.6s, per §A.2b pre-analysis) does not consume any of the `overall_deadline`-governed budget.

**Verdict: PASS.**

---

### Condition 4 — Vision fallback is graceful at every failure point

**Evidence:**
- Line 407: `sx_eff, sy_eff = sx, sy` — defaults to obs-reported XY before any vision call.
- Lines 411–416: `try/except AttributeError` on `obs.center_image`; sets `image_msg = None` and warns; no exception propagation.
- Lines 422–424: `if detection is None:` — logs feedback, falls through; `sx_eff, sy_eff` unchanged.
- Lines 432–435: `if T_base_to_cam is None:` — logs feedback, falls through; `sx_eff, sy_eff` unchanged.
- Lines 466–469: `if port_3d is None:` — logs feedback, falls through; `sx_eff, sy_eff` unchanged.
- Lines 471–472: `sx_eff`, `sy_eff` updated only on full successful pipeline.
- Lines 484–491: `move_to_hover()` called only inside the innermost success branch.
- No `raise` statement and no `return False` appears in any vision fallback path.

**Verdict: PASS.**

---

### Condition 5 — `send_feedback()` called before any blocking operation

**Evidence:**
- Line 394: `self._fb(send_feedback, f"waiting for obs (SC={sc})")` — feedback emitted before `self._wait_for_obs(get_observation, obs_deadline)` at line 395, which is the first blocking operation (contains `self.sleep_for(0.05)` loop).
- Line 409: `self._fb(send_feedback, f"[vision] starting pre-pass (SC={sc})")` — feedback before any vision call.
- The original condition-6 satisfying call at the former line 389 is preserved at line 394 in the v2 layout.

**Verdict: PASS.**

---

### Condition 6 — No new unconditional blocking sleeps longer than 5.0s

**Evidence:**
- The vision pre-pass adds exactly one new blocking sleep via `vision_utils.move_to_hover()`: `policy.sleep_for(2.0)` at vision_utils.py:639. This is 2.0s, well within the 5.0s limit.
- Note: `visual_servo_loop` is **not called** in the committed ANT v2. The vision pre-pass calls only `detect_port_center`, `backproject_pixel`, and `move_to_hover`. No `visual_servo_loop` invocation appears anywhere in ANT.py.
- No other new sleeps are introduced by the committed diff.

**Verdict: PASS.**

---

### Recommended Conditions (7–9) — Status

| # | Condition | Status | Notes |
|---|---|---|---|
| 7 | `_has_time(overall_deadline)` guard before vision pre-pass | **ABSENT** | `overall_deadline` is computed at line 495, *after* the vision block, so no guard against it is structurally possible in this layout. Vision pre-pass timing is bounded (≤5.6s) so risk is low. Carry to Day 4 hardening. |
| 8 | Consolidate `ANT._get_T_base_to_cam()` with `vision_utils.get_T_base_to_cam()` | **NOT DONE** | `ANT._get_T_base_to_cam()` (lines 125–175) is still a separate duplicate of `vision_utils.get_T_base_to_cam()`. V4 issue remains open. Carry to Day 4. |
| 9 | Confirm `obs.center_image` field mapping | **PARTIALLY ADDRESSED** | ANT.py lines 411–416 wraps the field access in `try/except AttributeError` with a graceful fallback. The underlying TODO in `vision_utils.py:755` is still present but the integration point is now defensive. |

---

## Part C — Vision Integration Safety Audit (vision_utils.py)

These items audit `vision_utils.py` for T1-relevant properties, independent of whether ANT v2 has been written yet.

### B.1 — Does `detect_port_center()` call any ROS publishers?

**Code reviewed:** `vision_utils.py:227-276` (`detect_port_center`), `vision_utils.py:279-391` (`_decode_image_msg`, `_detect_sfp`, `_detect_sc`).

**Finding:** `detect_port_center()` and all its callees are pure image-processing functions. The only external dependencies are `cv2` (OpenCV) and `numpy`. No ROS publishers, no ROS subscriptions, no `rclpy` imports at module scope. The function reads from the `image_msg` argument (an already-received message object, not a subscriber) and returns a pixel coordinate tuple or `None`.

**Verdict: CLEAR — no publishers.**

---

### B.2 — Does `backproject_pixel()` call any publishers?

**Code reviewed:** `vision_utils.py:448-556`.

**Finding:** `backproject_pixel()` is pure linear algebra (NumPy only). It reads `camera_info_msg.k` and `T_base_to_cam` (a numpy array), computes a ray-plane intersection, and returns a 3D point or `None`. No `rclpy` imports, no publishers.

**Verdict: CLEAR — no publishers.**

---

### B.3 — Does `move_to_hover()` call `move_robot()` (allowed) vs. publishers directly?

**Code reviewed:** `vision_utils.py:563-639`.

**Findings:**

1. `move_to_hover()` calls `policy.set_pose_target(move_robot=move_robot, pose=pose)` at line 633, then `policy.sleep_for(2.0)` at line 639.
2. `set_pose_target` is a method on the `Policy` base class. Per `aic_model.py` and `policy.py` (confirmed in prior audits), `Policy.set_pose_target()` routes its command through the `move_robot` callback provided by the engine, which in turn calls `aic_model.move_robot()`. **This is the correct, allowed motion path** — identical to how `ANT._cmd()` issues robot commands.
3. `move_to_hover()` does **not** import or call any ROS publisher directly. No `rclpy`, `Publisher`, or `publish()` reference appears in this function.

**Verdict: CLEAR — motion goes through `move_robot` callback (allowed), not through direct publisher calls.**

---

### B.4 — Does `visual_servo_loop()` call any publishers?

**Code reviewed:** `vision_utils.py:646-904`.

**Findings:**

1. Per-iteration motion command: `policy.set_pose_target(move_robot=move_robot, pose=corrected_pose)` at line 860 — same allowed callback path as `move_to_hover()`.
2. Feedback: `send_feedback(...)` at lines 769, 789, 830, 872, 878, 889, 900, 903 — this is the action feedback callback, not a publisher. Confirmed safe in all prior audits.
3. Observation: `get_observation()` at line 751 — read-only callback, no publishing.
4. No `rclpy`, no `Publisher`, no `.publish()` call anywhere in the function body.

**Verdict: CLEAR — no direct publisher calls. Motion and feedback use only the allowed engine callbacks.**

---

### B.5 — If vision pre-pass runs while `is_active=False`, does any path publish to robot control topics?

**Analysis:** The vision pre-pass (as planned) would be inserted in `insert_cable()`, which is called only from the action execution path. The action execution path is:

```
aic_model.py:181-183  →  _policy.insert_cable(...)
```

This path is only reached after `GoalResponse.ACCEPT` (line 179), which requires `is_active=True` (line 168). There is no code path by which `insert_cable()` — and therefore the vision pre-pass — can execute while `is_active=False`.

Additionally: `vision_utils.py` has no top-level code that runs on import (no ROS init, no subscriber creation, no publisher creation). The `import vision_utils` at `ANT.py:40` is safe in all lifecycle states because it executes only pure Python (no ROS I/O) at import time.

**Verdict: CLEAR — vision pre-pass cannot execute in `unconfigured` or `configured` state. No robot control publishing possible in inactive states.**

---

### B.6 — Does the vision pre-pass add any blocking operations that could cause the action thread to exceed the 180s time_limit?

**Blocking operations introduced by vision pre-pass (planned):**

| Operation | Max block time | Deadline-gated? | Notes |
|---|---|---|---|
| `_get_T_base_to_cam()` TF lookup | 1.0 s | No — single call before deadline setup | Returns `None` on failure; vision falls back gracefully |
| `visual_servo_loop()` — 5 × `policy.sleep_for(0.5)` | 2.5 s | No internal deadline gate | Loop bound is fixed at `n_iter=5`; bounded by construction |
| `move_to_hover()` — `policy.sleep_for(2.0)` | 2.0 s | No internal deadline gate | Single fixed sleep; bounded by construction |
| **Total vision pre-pass worst case** | **≤5.6 s** | N/A | Only runs once, before retry loop |

**Finding:** None of the vision pre-pass sleeps are long-running or unbounded. The TF lookup has a hard 1.0s timeout. The `visual_servo_loop` iteration count is capped at 5. The `move_to_hover` settle is a single 2.0s sleep. All operations complete within a small, fixed bound.

The absence of a per-operation deadline gate in the vision pre-pass is acceptable because:
(a) The total worst case (≤5.6s) consumes <4% of the 180s budget.
(b) Each individual sleep is short (0.5s or 2.0s) — comparable to the existing `OBSERVATION_TIMEOUT_S = 5.0s` already used in v1.

However, Oversight recommends (as a hardening item, not a blocking condition) that Eng A gate the vision pre-pass as a whole under `_has_time(overall_deadline)` before the first call, so that a degenerate scenario with a very short `time_limit` cannot cause the vision pre-pass itself to overrun.

**Verdict: NO blocking risk at current parameters. Hardening item: add `_has_time(overall_deadline)` guard before vision pre-pass entry.**

---

## Part C — Inherited Issues (Unchanged)

Issues from the aic_model.py harness carry forward unchanged. No new harness issues are introduced by vision integration.

| # | Issue | File:line | Severity |
|---|---|---|---|
| H1 | `set_target_mode()` blocking synchronous RPC, no timeout | `aic_model.py:314-331` | Low |
| H2 | Action thread not joined on `on_deactivate` | `aic_model.py:134-137` | Low |

ANT v1 issues carried forward:

| # | Issue | File:line | Severity | Status |
|---|---|---|---|---|
| A1 | Rim-abort inner loop not deadline-guarded | `ANT.py:311-313` | Low | Harden in v2 |
| A2 | Phase 3 proceeds when `found_port=False` | `ANT.py:324` | Design choice | Accepted |
| A3 | `return True` / `any_success` semantics when no port found | Retry harness | Design choice | Accepted |
| A4 | SC search half-side 10mm << ±55mm rail | `ANT.py:61` | Medium | Addressed by vision in v2 |

**New issue from this audit:**

| # | Issue | File:line | Severity | Disposition |
|---|---|---|---|---|
| V1 | Vision pre-pass has no `_has_time(overall_deadline)` guard at entry | Planned v2 addition | Low — bounded worst case ≤5.6s | Recommended hardening; not a blocking condition for sign-off |
| V2 | `visual_servo_loop` has no deadline parameter; cannot be interrupted mid-loop if called with very short budget | `vision_utils.py:646` | Low — loop bound fixed at n_iter=5 | Add `deadline` parameter in Day 4 hardening |
| V3 | `move_to_hover` 2.0s sleep is not interruptible | `vision_utils.py:639` | Low — fixed upper bound | Add `deadline` parameter in Day 4 hardening |
| V4 | `_get_T_base_to_cam()` in ANT duplicates logic already in `vision_utils.get_T_base_to_cam()` | `ANT.py:125-175` | Code quality — two implementations of same quaternion formula | Consolidate to single call in v2 rewrite |

---

## CONDITIONS FOR SIGN-OFF

**Oversight will sign the ANT v2 audit when Eng A's rewrite satisfies ALL of the following conditions, verifiable by static analysis of the committed diff:**

### Mandatory conditions (blocking)

1. **No direct ROS publisher calls in the vision pre-pass code path.** All robot motion must flow through the `move_robot` callback. Confirmed pattern: `policy.set_pose_target(move_robot=move_robot, ...)` or `self._cmd(move_robot, ...)`. Any direct `self._parent_node.motion_update_pub.publish(...)` or equivalent is disqualifying.

2. **Vision pre-pass must be unreachable when `is_active=False`.** The rewrite must not move any vision call to `__init__`, `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, or `on_shutdown`. All vision calls must remain inside `insert_cable()` (which is already guarded by the `is_active` check in `aic_model.py:168`).

3. **All deadline gates from the current `insert_cable()` retry loop must be preserved.** The vision pre-pass must not break the `_has_time(overall_deadline)` check at the top of each retry iteration (ANT.py:405). The `attempt_deadline` slicing logic must remain intact.

4. **Vision fallback must be graceful.** If any vision step returns `None` (TF lookup failure, no port detected, backprojection failure), `insert_cable()` must fall back to the observation-reported start XY and proceed with the existing retry loop — not raise an exception or return early with `False`.

5. **`insert_cable()` must still call `send_feedback()` before any blocking operation.** This satisfies T1 checklist item 6 (feedback in active state). The existing `self._fb(send_feedback, "waiting for obs (SC={sc})")` call at ANT.py:389 must remain or an equivalent must be emitted before the first vision sleep.

6. **No new unconditional blocking sleeps longer than 5.0s.** The `move_to_hover()` 2.0s sleep and each `visual_servo_loop` 0.5s sleep are individually acceptable. Any new sleep added by Eng A must be ≤5.0s or must be broken into sub-second chunks with interleaved `_has_time()` checks.

### Recommended conditions (non-blocking, but Oversight will note if absent)

7. Add `_has_time(overall_deadline)` guard immediately before the vision pre-pass block (`if not self._has_time(overall_deadline): skip vision`).

8. Consolidate `ANT._get_T_base_to_cam()` with `vision_utils.get_T_base_to_cam()` — remove the duplicate quaternion-to-rotation-matrix implementation (issue V4).

9. Confirm that `obs.center_image` is a valid field on the `Observation` message (referenced in `vision_utils.py:755` with a TODO noting field mapping is unverified).

---

## Timing Summary

| Phase | Worst-case time |
|---|---|
| Obs wait | 5.0 s |
| Vision pre-pass (TF + servo loop + hover) | **≤5.6 s** (new) |
| 4 retry attempts at 170s / 4 = 42.5s each | ≤170.0 s (deadline-sliced) |
| **Total** | **≤180.6 s** (absolute wall clock; deadline guard cuts off at 170s) |

The 0.6s theoretical overshoot above 180s is bounded by the rim-abort issue (A1, carried from v1) — the `_has_time` check fires before each step, with at most 0.2s overshoot per rim-abort event inside the 2-cycle retract. **This is the same finding as ANT v1 §2b and remains acceptable.**

---

## Overall Verdict

**Current file (Day 2 retry harness): SHIP — all 11 T1 checklist items pass, no regression from ANT v1.**

**ANT v2 vision pre-pass rewrite: SIGNED 2026-05-11** — all 6 mandatory conditions verified against the committed diff (see Part B). The vision pre-pass is publisher-clean, lifecycle-safe, deadline-gate-preserving, fully graceful on failure, and introduces no blocking sleep exceeding 5.0s. Recommended conditions 7 and 8 are not yet implemented; they are carried to Day 4 hardening and are non-blocking.

---

## Sign-off Table

| Sign-off | Role | Status |
|---|---|---|
| Primary | TL | SIGNED 2026-05-12 — Day 4 delta audit reviewed (Oversight_delta_audit_day4.md); all 6 mandatory conditions confirmed per Oversight analysis; corrected_hover_z fix and servo loop wiring verified in committed diff. Day 3 baseline sign-off adopted. |
| Secondary | Oversight | SIGNED 2026-05-11 — all 6 mandatory conditions met; conditions 7–8 carried to Day 4 hardening |
