# T1 Lifecycle Audit — MinDescent.py
**Auditor:** Oversight Lead | **Date:** 2026-05-09 | **Method:** Static analysis only

---

## Checklist Results

| # | Item | Verdict |
|---|---|---|
| 1 | Node name `aic_model`, discoverable <30s | PASS |
| 2 | Starts unconfigured; no control publishers | PASS |
| 3 | Configured <60s; no publishers in that state | PASS |
| 4 | Action server rejects goals in `configured` | PASS |
| 5 | Transition to `active` <60s | PASS |
| 6 | Action server accepts goals + publishes feedback in `active` | PASS |
| 7 | Goals complete within `time_limit` (180s) | PASS |
| 8 | `deactivate` <60s, returns to `configured` | PASS |
| 9 | `cleanup` <60s, returns to `unconfigured` | PASS |
| 10 | `shutdown` <60s; no publishers | PASS |
| 11 | No robot command publishers after shutdown | PASS |

---

## Key Evidence

**Item 1 (node name):** `aic_model.py:55` — `super().__init__("aic_model")`. No blocking startup operations; discoverability latency is ROS 2 graph registration time only.

**Items 2 & 3 (no publishers in unconfigured/configured):** `aic_model.py:107-111` — both publishers are `create_lifecycle_publisher()`, not `create_publisher()`. Standard rclpy `LifecyclePublisher` silently drops `publish()` calls until `super().on_activate()` is called. Publishers become live only at `aic_model.py:131`. Caveat: the publisher endpoints ARE visible in the ROS graph even before activation (this is standard behavior for all lifecycle nodes); if the evaluator measures graph endpoints rather than received messages, this warrants runtime verification.

**Item 4 (reject in configured):** `aic_model.py:166` — `if not self.is_active: return GoalResponse.REJECT`. `is_active` is `False` at construction (`aic_model.py:90`) and only set `True` in `on_activate` (`aic_model.py:130`).

**Item 6 (feedback in active):** `send_feedback()` called at `MinDescent.py:97`, `118`, and `158`. First call occurs before any blocking sleep.

**Item 7 (time_limit):** Worst-case runtime = 5s (obs wait) + 24s (480 descent steps × 0.05s) + 2s (hold) = **31s**, well within 180s. `MinDescent` does NOT read `task.time_limit` — this is a code quality issue (tracked below), not a compliance failure at current parameters.

**Items 10 & 11 (shutdown / no publishers):** `aic_model.py:147-153` — explicit `destroy_publisher()` calls on both `/aic_controller/pose_commands` and `/aic_controller/joint_commands`, then references nulled. Both are removed from the ROS graph.

---

## Bugs / Issues

**None are T1 disqualifying.** All are code quality concerns for future iterations:

1. **Missing self-enforced `time_limit` deadline** (`MinDescent.py:89-162`): `insert_cable()` never reads `task.time_limit`. Safe for Day 1 (31s << 180s), but must be wired in before adding retry loops (Day 2+). Assign to Eng A.

2. **`set_target_mode()` is a blocking synchronous RPC** (`aic_model.py:315`): Called from the action thread with no timeout. If the controller service is absent or slow, the action thread hangs indefinitely. Add a timeout with `call_async` + `wait_for_future`.

3. **`action_server = None` without `.destroy()`** (`aic_model.py:153`): Relies on CPython reference-count GC for cleanup. Should call `self.action_server.destroy()` explicitly before nulling.

4. **`on_deactivate` action thread not joined**: When deactivate is called mid-goal, the background action thread continues for up to ~1s (the execute loop's poll interval). During that window, the thread may call `move_robot()` → `motion_update_pub.publish()`. Since the `LifecyclePublisher` is deactivated by `super().on_deactivate()` at that point, publishes are silently dropped — the robot stops receiving commands, which is the correct behavior. Safe, but verify at runtime.

---

## Items Requiring Runtime Verification

1. Node discoverable within 30s — time the container cold start.
2. `LifecyclePublisher` graph endpoint visibility in unconfigured/configured states — run `ros2 topic info /aic_controller/pose_commands` in each state to confirm evaluator's "no publishers" criterion is met.
3. Action thread cleanup on deactivate — verify no robot commands arrive after `deactivate` returns.
4. `set_target_mode()` blocking behavior under controller absence.

---

## Overall Verdict: SHIP

All 11 T1 checklist items pass static analysis. No disqualifying compliance failures found. The four runtime items should be validated in container integration testing, but none represents a known failure mode.

**TL co-sign required before submission token is exercised.**

| Sign-off | Name | Status |
|---|---|---|
| Primary (TL) | TL | SIGNED 2026-05-10 |
| Secondary (Oversight) | Oversight | SIGNED 2026-05-09 |
