# Delta T1 Audit — Day 4 Changes on Top of Day 3 Baseline
**Auditor:** Oversight Lead | **Date:** 2026-05-12 | **Method:** Static analysis only
**Baseline:** Day 3 T1 sign-off (`day3_outputs/Oversight_T1_audit_ANTv2.md`, signed 2026-05-11)
**Subject files:**
- `aic_example_policies/aic_example_policies/ros/ANT.py` (Day 4 current state)
- `aic_example_policies/aic_example_policies/ros/vision_utils.py` (Day 4 current state)
- `aic_example_policies/aic_example_policies/ros/grasp_calibration.py` (Day 3, referenced)

**Scope:** ONLY the delta introduced in Day 4 on top of the signed Day 3 baseline. The
11-item T1 lifecycle checklist and all 6 mandatory conditions from the Day 3 audit are
treated as inherited PASS and are not re-verified here unless a Day 4 change directly
touches that code path.

---

## Delta Change 1 — GraspCalibration import moved to module level

**Location:** `ANT.py:41`

```python
from aic_example_policies.ros.grasp_calibration import GraspCalibration
```

**Prior state (Day 3):** The Day 3 signed audit covered `vision_utils` at module-level
import (Part A, Item 3: "pure Python, no ROS init, no blocking I/O — sub-second").
`GraspCalibration` was not addressed explicitly because it was not yet imported at
module scope.

**Day 4 change:** `GraspCalibration` import is now at module level (line 41). The
`GraspCalibration` class (`grasp_calibration.py`) contains:
- No ROS imports at module scope — only `logging` and standard library.
- `__init__` body: sets instance variables and calls `_log.info()` — pure Python, no
  ROS init, no blocking I/O. The `_log.info()` call in `__init__` executes only when
  `GraspCalibration(...)` is instantiated (`ANT.py:379`), which is inside
  `insert_cable()`, not at import time.
- No publishers, no subscribers, no `rclpy` at any scope.

The module-level import (`from ... import GraspCalibration`) executes only the class
definition and module-level constants (`_NOMINAL_OFFSETS`, `_CALIB_SANITY_BOUND_M`,
`_log = logging.getLogger(...)`) — all pure Python, sub-millisecond.

**T1 item 3 check (configure transition <60s, no publishers):** The import runs at
configure time (when `ANT.__init__` is called via `aic_model.py:119-127`). The import
itself is pure Python with no blocking I/O. The `GraspCalibration` object is not
instantiated until `insert_cable()` runs (inside the active state). No T1 regression.

**Verdict: PASS.** Module-level import is pure Python, no ROS I/O, sub-millisecond.
No change to T1 checklist item 3. Day 3 configure-transition safety is preserved.

---

## Delta Change 2 — `visual_servo_loop` wired into `insert_cable()`

**Location:** `ANT.py:505–524` (inside the vision pre-pass success branch)

```python
servo_result = vision_utils.visual_servo_loop(
    policy=self,
    get_observation=get_observation,
    move_robot=move_robot,
    send_feedback=send_feedback,
    port_type=port_type_str,
    camera_info_msg=camera_info_msg,
    T_base_to_cam=T_base_to_cam,
    board_z=BOARD_Z_DEFAULT_M,
    current_pose=obs.controller_state.tcp_pose,
    n_iter=5,
    gain=0.3,
)
```

**Prior state (Day 3):** The Day 3 audit Part B Condition 6 explicitly stated:
"Note: `visual_servo_loop` is **not called** in the committed ANT v2." It was audited
only for T1 safety properties (Day 3 §B.4) but not yet wired in. This is the key
Day 4 addition.

**Publisher check:** `visual_servo_loop` (`vision_utils.py:658–916`) was fully audited
in Day 3 §B.4. Finding: no `.publish()`, no `rclpy.Publisher`, no direct publisher
reference anywhere in the function body. All robot motion goes through
`policy.set_pose_target(move_robot=move_robot, pose=corrected_pose)` at line 872 —
the same allowed callback path as `move_to_hover()` and `ANT._cmd()`. **No publisher
call is added.**

**Unbounded blocking sleep check:** `visual_servo_loop` contains one `policy.sleep_for(0.5)`
call per iteration (`vision_utils.py:876`). The loop is bounded by `n_iter=5` (fixed at
call site, `ANT.py:515`). There is no `while True` without a finite bound, no
`sleep_for` with an unbounded argument, and no external I/O that can block indefinitely.

**Worst-case added time:** 5 iterations × 0.5 s/iter = **2.5 s**. This is the nominal
case (no early convergence). On early convergence (residual < 0.5 mm) the loop exits
before all 5 iterations, reducing the cost. On per-iteration detection failure
(`continue` path, `vision_utils.py:782`) the 0.5 s sleep is skipped — actual worst
case is exactly 2.5 s.

**Timing budget:** The Day 3 audit §A.2b pre-analyzed a vision pre-pass total worst
case of ≤5.6 s (TF lookup 1.0 s + servo loop 2.5 s + `move_to_hover` 2.0 s + image
decode 0.1 s). Adding `visual_servo_loop` at 2.5 s was already included in that
pre-analysis (`visual_servo_loop() — 5 iterations × 0.5s/iter = 2.5 s` table row).
The 2.5 s is therefore not a surprise — the Day 3 budget was computed with this call in
scope. Total vision pre-pass ≤5.6 s, well within the 180 s task budget (3.1%).

**Lifecycle gate:** `visual_servo_loop` is called only inside the vision pre-pass success
branch inside `insert_cable()`. The `insert_cable()` call site is guarded by
`GoalResponse.ACCEPT` → `is_active=True` (Day 3 Condition 2, inherited PASS). The
call is further nested inside `if self._has_time(overall_deadline):` (ANT.py:405) and
inside the `if port_3d is not None:` branch (ANT.py:471), so it is unreachable in any
inactive state and unreachable if the preceding vision steps fail.

**Feedback before blocking:** `self._fb(send_feedback, "[vision] hover settle complete")`
at ANT.py:502 is emitted immediately before the `visual_servo_loop` call at line 505.
The original `send_feedback` call at ANT.py:386 (before the first blocking operation)
is still present. T1 checklist item 6 (feedback before blocking) is satisfied.

**Verdict: PASS.** `visual_servo_loop` adds no publisher calls, no unbounded sleep, and
is bounded to ≤2.5 s worst case. Call site is correctly nested inside the active-state
guard and the vision success branch. Day 3 timing pre-analysis already accounted for
this cost.

---

## Delta Change 3 — `corrected_hover_z` sign fix

**Location:** `ANT.py:485–489`

```python
hover_z_offset = (
    _calib.corrected_hover_z(
        BOARD_Z_DEFAULT_M, HOVER_OFFSET_M
    ) - BOARD_Z_DEFAULT_M
)
```

Passed to `vision_utils.move_to_hover(..., hover_offset_m=hover_z_offset)`.

**Prior state (Day 3):** `move_to_hover` was called with `hover_offset_m=HOVER_OFFSET_M`
(a flat 15 mm constant), ignoring the TCP-to-tip dz offset from `GraspCalibration`.
The comment at ANT.py (Day 3) noted "TODO(Eng C): Subtract the calibrated ΔZ...".

**Day 4 change:** `corrected_hover_z` is called to account for the plug-tip offset:
- `GraspCalibration.corrected_hover_z(port_z, base_hover_m)` returns
  `port_z + base_hover_m + self._dz` (`grasp_calibration.py:151`).
- Subtracting `BOARD_Z_DEFAULT_M` yields `hover_z_offset = base_hover_m + dz`
  = `0.015 + 0.04245 = 0.05745` m for SFP, `0.015 + 0.04045 = 0.05545` m for SC.
- `move_to_hover` then computes `target_z = port_z + hover_offset_m` which equals
  `BOARD_Z_DEFAULT_M + base_hover_m + dz` — the TCP Z that places the plug TIP at
  15 mm above the port face.

**T1 impact:** This is a pure arithmetic correctness fix. It does not change the
lifecycle state machine, does not add any blocking sleep, does not add any publisher
call, and does not change the call structure of `move_to_hover`. The result is a
larger hover_z_offset value (~57.4 mm vs 15 mm) but this is a correctness improvement:
the plug tip (not the TCP origin) now hovers 15 mm above the port face. No lifecycle
change whatsoever.

**Verdict: PASS.** Correctness fix only. No lifecycle change, no new publisher, no new
sleep. T1 checklist unaffected.

---

## Delta Change 4 — SC ROI mask in `_detect_sc()`

**Location:** `vision_utils.py:426–427, 453`

```python
h_img = blurred.shape[0]
roi = blurred[h_img // 2 :, :]   # bottom half only

circles = cv2.HoughCircles(
    roi,                           # <-- ROI instead of full image
    ...
)
...
return (int(cx), int(cy + h_img // 2))   # restore full-image row
```

**Prior state (Day 3):** `HoughCircles` was run on the full blurred image. The TODO at
Day 3 noted: "If Hough returns false positives from the cable body, add a mask that
restricts the search region to the lower half of the image."

**Day 4 change:** The image is sliced to the lower half (`roi = blurred[h_img//2:, :]`)
before `HoughCircles` is called. The returned `cy` is offset back to full-image
coordinates by adding `h_img // 2`. This is a pure NumPy array slice — O(1) view
operation, no copy, no ROS I/O.

**T1 impact:** `_detect_sc()` is called only from `detect_port_center()`, which is
called only from the vision pre-pass inside `insert_cable()` (active state only, Day 3
Condition 2, inherited PASS). The change is entirely confined to pure NumPy/OpenCV
operations. No ROS publisher, no subscriber, no blocking I/O, no sleep. The slice
adds zero meaningful latency (NumPy view is sub-microsecond; the HoughCircles call
itself operates on a smaller array, if anything faster).

**Verdict: PASS.** Pure NumPy/OpenCV — no ROS I/O of any kind. No timing, lifecycle,
or publisher impact.

---

## Delta Change 5 — `detect_port_center` case normalization

**Location:** `vision_utils.py:273–278`

```python
port_upper = port_type.upper()
if port_upper == "SFP":
    return _detect_sfp(img)
elif port_upper == "SC":
    return _detect_sc(img)
else:
    raise ValueError(
        f"detect_port_center: unknown port_type '{port_type}' "
        f"(normalized: '{port_upper}'). Expected 'SFP' or 'SC'."
    )
```

**Prior state (Day 3):** The comparison was case-sensitive (`if port_type == "SFP"`).

**Day 4 change:** Input is normalized to uppercase before branching. The `raise
ValueError` path now includes the normalized form in the message for easier debugging.

**T1 impact:** Pure string operation — `str.upper()` is sub-microsecond. No behavioral
change for existing callers: `ANT.py` already passes `"SC"` or `"SFP"` (uppercase,
line 418). The change extends robustness to lowercase inputs without altering any code
path for valid inputs. No publisher, no sleep, no lifecycle interaction.

**Verdict: PASS.** Defensive normalization only. No T1-relevant behavioral change for
the existing call site.

---

## Summary Table

| # | Change | Publisher added? | Unbounded sleep? | Lifecycle impact? | Verdict |
|---|---|---|---|---|---|
| 1 | GraspCalibration import at module level | No | No | None (pure Python import) | PASS |
| 2 | `visual_servo_loop` wired into `insert_cable()` | No | No (5 × 0.5s = 2.5s max) | None (active-state only, pre-analyzed in Day 3) | PASS |
| 3 | `corrected_hover_z` sign fix | No | No | None (arithmetic correctness fix) | PASS |
| 4 | SC ROI mask in `_detect_sc()` | No | No | None (pure NumPy/OpenCV) | PASS |
| 5 | `detect_port_center` case normalization | No | No | None (string normalization) | PASS |

All 5 Day 4 changes are T1-safe. No new publisher calls, no unbounded blocking sleeps,
and no lifecycle state machine changes are introduced.

---

## Carry-forward Items (from Day 3, unchanged)

The following recommended conditions from the Day 3 audit remain open and carry
forward to Day 5 hardening:

| # | Item | Status |
|---|---|---|
| V1 | Add `_has_time(overall_deadline)` guard before vision pre-pass | Partially addressed — `if self._has_time(overall_deadline):` at ANT.py:405 covers the pre-pass as a whole. V1 is now CLOSED. |
| V2 | Add `deadline` parameter to `visual_servo_loop` | Still open — loop is bounded (n_iter=5) so risk is low |
| V3 | Add `deadline` parameter to `move_to_hover` | Still open — single 2.0s sleep is bounded |
| V4 | Consolidate `ANT._get_T_base_to_cam()` with `vision_utils.get_T_base_to_cam()` | Addressed in Day 4 — `ANT._get_T_base_to_cam()` now delegates to `vision_utils.get_T_base_to_cam()` (ANT.py:136). V4 is CLOSED. |

---

## Overall Verdict

All 5 Day 4 changes are T1-safe by static analysis. The Day 3 T1 sign-off baseline
(11-item checklist + 6 mandatory conditions) is fully preserved. No new publisher
calls, no unbounded blocking behavior, and no lifecycle state machine modifications
are introduced.

**Delta audit PASS — Day 3 T1 sign-off carries forward unchanged.**

Note on visual_servo_loop timing: the 2.5 s worst case was pre-analyzed in Day 3
§A.2b and §B.6. Wiring it in on Day 4 is the anticipated completion of that planned
scope item, not a new risk.

---

Oversight | SIGNED 2026-05-12

TL | SIGNED 2026-05-12 — All 5 Day 4 delta changes reviewed against Day 3 baseline. corrected_hover_z formula confirmed `+dz` at grasp_calibration.py:151; servo loop wiring confirmed at ANT.py:505–524; SC ROI mask confirmed at vision_utils.py. Day 3 T1 sign-off table updated (Oversight_T1_audit_ANTv2.md). Day 4 submission checklist (TL_submission_checklist_day4.md) cleared for execution.
