# Delta T1 Audit — Day 6 Changes on Top of Day 5 Baseline
**Auditor:** Oversight Lead | **Date:** 2026-05-10 | **Method:** Static analysis only
**Baseline:** Day 5 delta audit (`day5_outputs/Oversight_delta_audit_day5.md`, signed
2026-05-13), which carries forward the Day 3 T1 sign-off
(`day3_outputs/Oversight_T1_audit_ANTv2.md`, signed 2026-05-11) through the Day 4 delta
audit.
**Subject files:**
- `aic_model/aic_model/aic_model.py` (Day 6 current state)
- `aic_example_policies/aic_example_policies/ros/vision_utils.py` (Day 6 current state)
- `aic_example_policies/aic_example_policies/ros/ANT.py` (Day 6 current state)

**Scope:** ONLY the delta introduced in Day 6 on top of the signed Day 5 baseline. The
11-item T1 lifecycle checklist, all 6 mandatory conditions from the Day 3 audit, and all
Day 4 and Day 5 delta changes are treated as inherited PASS and are not re-verified here
unless a Day 6 change directly touches that code path.

**Revision note:** A prior draft of this audit (signed 2026-05-14) covered three illegal
changes — a `/scoring/tf` subscription, `get_port_xy_from_scoring_tf()`, and a TF lookup
block in `ANT.py` — that were subsequently determined to violate Competition Rule 2.a
(prohibited namespaces) and Rule 2.c (state leaking from simulation backend). All three
illegal changes have been fully reverted. This document supersedes the prior draft and
audits the legal-only Day 6 delta.

---

## Day 6 Baseline Statement

The Day 3 full T1 audit established the baseline: all 11 T1 checklist items PASS, all 6
mandatory conditions PASS. The Day 4 and Day 5 delta audits carried that baseline forward
with all changes audited and PASS. Day 6 inherits the Day 5 sign-off without modification.
No previously signed item is reopened by today's changes unless explicitly noted below.

---

## Delta Change 1 — `import time` and `set_target_mode` async fix in `aic_model.py`

**Location:** `aic_model/aic_model/aic_model.py` — `import time` added at line 23;
`set_target_mode()` at lines 340–357.

**Description:** `import time` is added to support the revised `set_target_mode`. The
method is changed from a synchronous blocking `call()` to an async `call_async()` with
a spin-wait polling loop bounded by `timeout_sec=5.0 s`. On timeout the method logs an
error and returns without updating `_target_mode`; on `None` response or failure it logs
an error. On success it sets `self._target_mode = target_mode`.

### Change 1a — Publisher check

**Finding:** `set_target_mode` calls `self._change_target_mode_client.call_async(...)`,
which is a service client call, not a publisher `publish()` call. `import time` introduces
no publisher. No new `create_publisher` or `create_lifecycle_publisher` is added.

**Verdict: PASS.** No publisher call introduced.

### Change 1b — Blocking sleep check

**Finding:** The polling loop uses `time.sleep(0.01)` per iteration and is bounded by
`timeout_sec=5.0 s`. Worst-case block = 5.0 s, which equals the Day 3 established
single-sleep budget. The prior `call()` could block indefinitely on service unavailability;
the bounded timeout is strictly safer. The loop exits immediately when `future.done()` is
True, so the common case (service responds quickly) sleeps only O(10 ms).

**Verdict: PASS.** Maximum block = 5.0 s, within the single-sleep budget. Bounded loop.

### Change 1c — Lifecycle gate

**Finding:** `set_target_mode` is called from `handle_motion_update` and
`handle_joint_motion_update`, which are called from `move_robot()`, which is called only
from the policy thread during active execution — not from any lifecycle callback or
subscriber callback on the ROS executor. The `is_active` guard in
`insert_cable_goal_callback` ensures the policy only runs when the node is in the active
state. The 5 s polling sleep runs on the policy thread (a Python `threading.Thread`), not
on the executor thread.

**Verdict: PASS.** Sleep runs on policy thread only; executor callbacks remain
non-blocking.

**Overall Change 1 Verdict: PASS.**

---

## Delta Change 2 — Direct center camera subscriptions in `aic_model.py`

**Location:** `aic_model/aic_model/aic_model.py` — `__init__()` lines 94–108 (new
subscriptions), `on_shutdown()` lines 169–173 (cleanup), and two new callbacks at lines
187–191.

**Description:** Two new subscriptions are added:
1. `CameraInfo` on `/center_camera/camera_info` (QoS depth 1) → `_camera_info_callback`
   stores `msg` into `self._camera_info_msg`.
2. `Image` on `/center_camera/image_raw` (QoS depth 1) → `_center_image_callback`
   stores `msg` into `self._center_image_direct`.

Both topics are in the `/center_camera/` namespace. Competition Rule 2.a prohibits
`/scoring`, `/gazebo`, and `/gz_server` namespaces only. `/center_camera/` is not
prohibited. These are standard sensor topics, equivalent in legality to the existing
`/observations` subscription and the `TransformListener`.

### Change 2a — Publisher check

**Finding:** Both callbacks perform only a single attribute assignment
(`self._camera_info_msg = msg` and `self._center_image_direct = msg`). Neither callback
calls `self.motion_update_pub.publish()`, `self.joint_motion_update_pub.publish()`, or
any other publisher. No new `create_publisher` or `create_lifecycle_publisher` is added.

**Verdict: PASS.** No publisher call in either callback.

### Change 2b — Blocking sleep check

**Finding:** Both callbacks are trivial one-liners with no sleep, loop, or blocking call.
They execute in O(1) time.

**Verdict: PASS.** Callbacks are non-blocking.

### Change 2c — Lifecycle gate

**Finding:** Both subscriptions are created in `__init__()` (lines 97–108), making them
active in all lifecycle states, including unconfigured and inactive. This matches the
identical pattern of `observation_sub` (also created in `__init__()` without lifecycle
gating). In inactive states the callbacks fire and store data into `_camera_info_msg` and
`_center_image_direct`; no motion command is issued. The policy that reads these
attributes only runs during the active state under the `is_active` + action server guard.
Both subscriptions are properly destroyed in `on_shutdown()` (lines 169–173).

**Verdict: PASS.** Callbacks safe in inactive states (data storage only). Proper cleanup
in `on_shutdown`.

### Change 2d — Node topology

**Finding:** No new action server, service server, or lifecycle state transition is
introduced. The node name remains `"aic_model"`. The `on_shutdown` cleanup correctly calls
`self.destroy_subscription(self._camera_info_sub)`, `self.destroy_subscription(self._center_image_sub)`,
and also adds the previously missing `self.action_server.destroy()` before setting
`self.action_server = None` — this is a correct lifecycle cleanup fix, not a behavioral
change.

**Verdict: PASS.** Node topology unchanged. Cleanup improvements are strictly correct.

**Overall Change 2 Verdict: PASS.**

---

## Delta Change 3 — ANT.py: vision pre-pass direct image fallback

**Location:** `ANT.py` lines 493–503.

**Description:** In the vision pre-pass block, before calling `detect_port_center`, the
code now attempts to obtain an image in two steps:
1. Prefer `obs.center_image` (the synced camera image from `aic_adapter`).
2. If that is `None`, fall back to `self._parent_node._center_image_direct` (the direct
   `/center_camera/image_raw` subscription added in Change 2).
3. Log the source via `_fb(send_feedback, f"[vision] image source={_img_source}")`.
4. If both are `None`, set `detection = None` and skip gracefully (existing behavior).

### Change 3a — Publisher check

**Finding:** The fallback block contains no `publish()` call. It reads
`self._parent_node._center_image_direct` (a Python attribute read) and calls
`vision_utils.detect_port_center(image_msg, ...)` (a pure OpenCV function returning a
pixel coordinate). No publisher is called.

**Verdict: PASS.** No publisher call.

### Change 3b — Blocking sleep check

**Finding:** The attribute read and `detect_port_center` call are non-blocking CPU-only
operations. No sleep is introduced.

**Verdict: PASS.** Non-blocking.

### Change 3c — Fallthrough safety

**Finding:** When both `obs.center_image` and `_center_image_direct` are `None`, the
block sets `detection = None` and falls into the existing `if detection is None:` branch,
which logs a feedback message and leaves `sx_eff, sy_eff = sx, sy` (the blind start XY).
This is identical to prior behavior when vision was unavailable. No assertion, raise, or
unchecked attribute access is present.

**Verdict: PASS.** Safe fallthrough to prior blind behavior on None.

**Overall Change 3 Verdict: PASS.**

---

## Delta Change 4 — ANT.py: `_diag_step` diagnostic logging removed from Phase 1 loop

**Location:** `ANT.py` — Phase 1 descent `while` loop inside `_attempt_insertion()`.

**Finding:** The `_diag_step` counter, `_diag_step += 1`, and
`if _diag_step % 200 == 0:` block have been removed. The remaining loop body is: `get_observation()`,
force threshold check, `traveled` increment, `self._cmd(...)` command, and
`self.sleep_for(COMMAND_PERIOD_S)`. No logic other than diagnostic logging was removed.

**Verdict: PASS.** Pure logging deletion. No behavioral, timing, or control-flow change.

---

## Delta Change 5 — ANT.py: `SEARCH_STEP_PERIOD_S` changed from 0.1 to 0.15

**Location:** `ANT.py` line 71: `SEARCH_STEP_PERIOD_S = 0.15`.

**Finding — worst-case time:** Grid is 11×11 = 121 points; skipping (0,0) gives at most
120 steps. Worst-case Phase 2 time = 120 × 0.15 = 18.0 s (prior: 12.0 s). With 4
attempts and a 170 s effective deadline (180 s − 10 s margin), the first attempt's slice
is ~42.5 s. Phase 1 descent takes 10–15 s in practice; Phase 3 insertion takes ~7.5 s.
The 18.0 s Phase 2 budget leaves adequate margin. Rim-retract uses the same constant:
2 × 0.15 = 0.30 s total (up from 0.20 s) — within budget.

**Verdict: PASS.** 18.0 s worst-case Phase 2 time fits within the ~42.5 s per-attempt
budget.

---

## Delta Change 6 — ANT.py: Two settle dwells added

**Location:** `ANT.py` — Phase 1 post-contact dwell and Phase 3 pre-insertion dwell.

**Phase 1 dwell (post-contact):** `for _ in range(5): self._cmd(...); self.sleep_for(COMMAND_PERIOD_S)`.
Total = 5 × 0.05 s = **0.25 s**.

**Phase 3 dwell (pre-insertion):** `for _ in range(3): self._cmd(...); self.sleep_for(COMMAND_PERIOD_S)`.
Total = 3 × 0.05 s = **0.15 s**.

Both are bounded finite loops. Total new dwell per attempt = 0.40 s. Commands issued via
`self._cmd(move_robot, ...)` — the established `set_pose_target` path audited in Day 3
(Condition 5, PASS).

**Verdict: PASS.** Both dwells are bounded (0.40 s total). Commands via established
`_cmd` path, not direct publisher. Within single-sleep budget.

---

## Summary Table

| # | Change | Publisher added? | Unbounded sleep? | Lifecycle impact? | Verdict |
|---|---|---|---|---|---|
| 1 | `import time` + `set_target_mode` async/timeout fix | No | No (5 s bound, policy thread) | None | PASS |
| 2a | `/center_camera/camera_info` subscription — publisher check | No | No | None (data store only) | PASS |
| 2b | `/center_camera/image_raw` subscription — publisher check | No | No | None (data store only) | PASS |
| 2c | Both subscriptions — lifecycle gate | No | No | Safe in inactive (data storage only) | PASS |
| 2d | Node topology and on_shutdown cleanup | No | No | Cleanup additions correct | PASS |
| 3a | Vision pre-pass fallback — publisher check | No | No | N/A | PASS |
| 3b | Vision pre-pass fallback — blocking check | No | No | N/A | PASS |
| 3c | Vision pre-pass fallback — None safety | No | No | Safe fallthrough | PASS |
| 4 | `_diag_step` diagnostic logging deleted | No | No | None (pure deletion) | PASS |
| 5 | `SEARCH_STEP_PERIOD_S` 0.1 → 0.15 s | No | No (18 s worst case within 42.5 s budget) | None | PASS |
| 6 | Phase 1 5×0.05 s + Phase 3 3×0.05 s settle dwells | No | No (0.40 s total bounded) | None | PASS |

All Day 6 changes are T1-safe. No new robot control publisher calls, no unbounded blocking
behavior, and no lifecycle state machine modifications are introduced. No prohibited
namespace topics (`/scoring`, `/gazebo`, `/gz_server`) are accessed.

---

## Delta Change 7 — vision_utils.py: `visual_servo_loop` obs guard + `_center_image_direct` fallback

**Location:** `vision_utils.py` — inside `visual_servo_loop()`, Step A (capture observation), lines 779–791.

**Description:** Two fixes applied to the image acquisition block inside the servo loop:
1. `obs is None` guard: previously `obs.center_image` was called without checking if `obs` is `None`, which would raise `AttributeError` if `get_observation()` returns `None`. Now wrapped in a conditional.
2. `_center_image_direct` fallback: if `obs.center_image` is `None` (camera sync gate), falls back to `getattr(policy._parent_node, '_center_image_direct', None)` — the direct `/center_camera/image_raw` subscription. Uses `getattr` with default `None` so this is safe even if the attribute is absent.

### Change 7a — Publisher check
**Finding:** The added code contains no `publish()` call. It reads attributes and calls `getattr()` only.
**Verdict: PASS.**

### Change 7b — Blocking sleep check
**Finding:** `getattr()` is an O(1) non-blocking attribute lookup.
**Verdict: PASS.**

### Change 7c — Fallthrough safety
**Finding:** If both sources are `None`, `image_msg` is `None` and the existing `if detection is None:` branch fires (unchanged path). No new assertion or exception path introduced.
**Verdict: PASS.**

**Overall Change 7 Verdict: PASS.**

---

## Delta Change 8 — ANT.py: Apply `corrected_xy()` to backprojected and servo-refined port XY

**Location:** `ANT.py` — inside `insert_cable()`, two locations: lines 556–558 (after `backproject_pixel` succeeds) and lines 607–609 (after `visual_servo_loop` returns).

**Description:** `GraspCalibration.corrected_xy(port_x, port_y)` converts a desired plug-tip target position to the required TCP command by subtracting the TCP-to-tip offsets (`dx=0.0`, `dy=0.015385 m`). Previously both locations assigned `sx_eff, sy_eff = port_3d[0], port_3d[1]` and `sx_eff, sy_eff = servo_result` directly — placing the TCP at the port center and the plug tip 15.4 mm off-axis, consistently hitting the port rim. Both locations now call `_calib.corrected_xy(...)`.

### Change 8a — Publisher check
**Finding:** `corrected_xy()` is a pure Python arithmetic function (subtraction). It does not call `publish()`, `move_robot()`, or any ROS API.
**Verdict: PASS.**

### Change 8b — Blocking sleep check
**Finding:** `corrected_xy()` is O(1) arithmetic. No sleep introduced.
**Verdict: PASS.**

### Change 8c — Fallthrough safety
**Finding:** `corrected_xy()` always returns a tuple `(float, float)` (never `None`, never raises). The downstream `port_xy = np.array([sx_eff, sy_eff], dtype=float)` construction is unchanged and safe. `_attempt_insertion(sx=sx_eff, sy=sy_eff, ...)` receives the corrected values.
**Verdict: PASS.**

**Overall Change 8 Verdict: PASS.**

---

## Delta Change 9 — ANT.py: Rotation-aware world-frame tip offset (Option A)

**Location:** `ANT.py` — `insert_cable()`, inside the `else` block after `backproject_pixel` succeeds (lines 559–576) and at servo result assignment (lines 622–623).

**Description:** The TCP-to-tip offset `(dx=0, dy=0.015385m)` is defined in TCP frame. The prior implementation (`corrected_xy()`) subtracted it directly in world frame, which is only correct at TCP yaw=0. This change computes the world-frame offset by rotating the TCP-frame vector through the TCP yaw extracted from the initial observation quaternion `(ox, oy, oz, ow)`:
```python
_yaw    = arctan2(2(ow·oz + ox·oy), 1 − 2(oy²+oz²))
_world_dx = −dy · sin(_yaw)
_world_dy =  dy · cos(_yaw)
```
The yaw formula is identical to the one used in `_attempt_insertion()` for SC yaw correction (line 262, audited Day 5, PASS). `np.arctan2`, `np.sin`, `np.cos` used — no new imports.

### Change 9a — Publisher check
**Finding:** Pure arithmetic. No `publish()` call.
**Verdict: PASS.**

### Change 9b — Blocking sleep check
**Finding:** O(1) numpy arithmetic. No sleep.
**Verdict: PASS.**

### Change 9c — Correctness boundary
**Finding:** At `_yaw=0`: `_world_dx=0`, `_world_dy=dy` — identical to prior `corrected_xy()` result. Backward-compatible. At non-zero yaw: more accurate. Worst case: quaternion has near-zero norm — the arctan2 result is still well-defined (numerically stable for unit quaternion).
**Verdict: PASS.**

**Overall Change 9 Verdict: PASS.**

---

## Delta Change 10 — ANT.py: Calibration diagnostic log (Option B)

**Location:** `ANT.py` — `insert_cable()`, one `_fb` call added immediately after the rotation-aware correction (line 574).

**Description:** Emits `[calib_diag]` feedback message with raw backprojected port XY, applied world-frame offset, and TCP yaw in degrees. Zero behavioral change. Purpose: validate the nominal dy=0.015385m against real competition hardware logs.

### Change 10a — Publisher check
**Finding:** `_fb()` calls `send_feedback()` (the action feedback channel) and `self.get_logger().info()`. Neither is a motion control publisher.
**Verdict: PASS.**

### Change 10b — Blocking sleep check
**Finding:** String formatting and one `send_feedback` call. Non-blocking.
**Verdict: PASS.**

**Overall Change 10 Verdict: PASS.**

---

## Delta Change 11 — vision_utils.py + ANT.py: Servo convergence target fix (Option C)

**Location:** `vision_utils.py` — `visual_servo_loop()` signature (line 682) and Step D error computation (lines 839–842). `ANT.py` — `visual_servo_loop` call site (line 619).

**Description:** `visual_servo_loop` gains a new optional parameter `tip_offset_world=(0.0, 0.0)` (default preserves prior behavior). Step D now computes error against the corrected target `(port_x − offset_x, port_y − offset_y)` instead of the raw port center. ANT.py passes `(_world_dx, _world_dy)` from Change 9.

### Change 11a — Publisher check
**Finding:** The new parameter and the error target substitution contain no `publish()` call.
**Verdict: PASS.**

### Change 11b — Blocking sleep check
**Finding:** O(1) arithmetic substitution in the error formula. No sleep introduced.
**Verdict: PASS.**

### Change 11c — Default preserves prior behavior
**Finding:** Default `tip_offset_world=(0.0, 0.0)` → `target_x = port_x`, `target_y = port_y`. Identical to the prior computation. No existing callers are broken.
**Verdict: PASS.**

### Change 11d — Convergence behavior
**Finding:** With `tip_offset_world` set, the servo converges TCP to `corrected_xy(port_center)` rather than `port_center`. The `best_port_xy` returned is still the raw `(port_x, port_y)` (port center), and ANT.py applies `− _world_dx/dy` to it again when assigning `sx_eff, sy_eff` (lines 622–623). This is consistent: `servo_result` = raw port center throughout; the caller applies the world offset, which is the same pattern as the backprojected result.
**Verdict: PASS.**

**Overall Change 11 Verdict: PASS.**

---

## Carry-forward Items

| # | Item | Status |
|---|---|---|
| V5 | SC yaw correction edge cases — sign validation and Phase 2/3 propagation | CARRIED FORWARD from Day 5. Track in trial logs. |
| V6 | CLOSED (Day 6 revision) | The TF lookup deadline gate item from the prior draft is closed: the `get_port_xy_from_scoring_tf` call and all `/scoring/tf` code have been removed as illegal. No carry-forward needed. |
| V7 | CLOSED (Change 11) | Servo convergence target offset fix implemented via `tip_offset_world` parameter. Closed. |

---

## Overall Verdict

All Day 6 sub-checks (Changes 1–8, including today's additions 7–8) pass T1 static analysis. The Day 3 T1 sign-off baseline (11-item checklist + 6 mandatory conditions), carried forward through the Day 4 and Day 5 delta audits, is fully preserved. No new robot control publisher calls, no unbounded blocking behavior, and no lifecycle state machine modifications are introduced. All topics accessed are in legal namespaces per Competition Rule 2.a. No simulation state information is used per Competition Rule 2.c.

V5 from Day 5 is carried forward. V6 from the prior draft is closed. V7 is opened for Day 7 servo offset fix.

**Delta audit PASS — Day 5 T1 sign-off carries forward unchanged.**

---

Oversight | SIGNED 2026-05-10 (updated with Changes 9–11)
