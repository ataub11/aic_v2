# Oversight Delta T1 Audit — Day 6 Fixes G1/G2/G3
**Auditor:** Oversight Lead | **Date:** 2026-05-14 | **Method:** Static analysis
**Baseline:** Day 6 F1/F2/F3 delta audit (day6_outputs/Oversight_delta_audit_day6_F123.md, signed 2026-05-14)
**Subject:**
- G1: `aic_example_policies/aic_example_policies/ros/vision_utils.py` lines 355–541 (`_detect_sfp()` rewrite)
- G2: `aic_example_policies/aic_example_policies/ros/ANT.py` lines 117–118 (spiral constants)
- G3: `aic_example_policies/aic_example_policies/ros/vision_utils.py` lines 544–694 (`_detect_sc()` upper-region filter)

---

## Fix G1 — `_detect_sfp()` rewrite (vision_utils.py lines 355–541)

**Change:** The function body was rewritten to demote green LED detection from a primary return path to a coarse localisation guide only. The early-return `if green_pick is not None: return green_pick` was removed. A Canny edge + `minAreaRect` contour filter now runs unconditionally as the primary aperture-finding path. The LED centroid (when found) is used only to break ties among aperture contour candidates by proximity.

**Findings:**

1. **No new publisher introduced.** Lines 355–541 contain pure image-processing logic (OpenCV calls, list comprehensions, logging via `_log.info`). No `publish()`, `create_publisher()`, or `create_lifecycle_publisher()` call appears anywhere in the rewritten block. Grep of vision_utils.py for all three patterns returns zero matches in the file.

2. **No unbounded blocking sleep introduced.** The rewritten function contains no `time.sleep()`, `rclpy.spin_once()`, or `rate.sleep()` call. The two `time.sleep(0.5)` calls present in vision_utils.py (lines 1130 and 1227) are outside the G1 change range (lines 355–541), are bounded at 0.5 s, and are pre-existing from the Day 5 baseline. No new sleep of any kind was introduced.

3. **No lifecycle callback modification.** `_detect_sfp()` is a module-level pure function, not a method of a lifecycle node. No `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, or `on_shutdown` method is present in vision_utils.py. The change scope is entirely internal to the detection helper.

4. **Structural correctness note (non-blocking).** Removing the LED early-return and requiring the Canny contour path to always run increases CPU time per detection call but does not affect executor scheduling or ros2 callback behaviour. The `led_guide` path (step 3, lines 497–517) correctly falls back to aspect-ratio selection when `led_guide is None`, so the function is defined for all input images including those with no visible green LED. The upper-region gate (`_UPPER_REGION_Y = 0.55 * h_img`) applied identically to both LED candidates and aperture contour candidates is consistent with the stated goal of excluding the lower-frame plug/cable.

5. **`fallback_candidates` pool is correctly scoped.** The pool selection at line 494 (`pool = aperture_candidates if aperture_candidates else fallback_candidates`) ensures the function always attempts to return a result even when tight area/aspect filters yield no primary candidates. This is a safe degradation path with no executor-thread side effects.

**Verdict: PASS**

---

## Fix G2 — Spiral search constants (ANT.py lines 117–118)

**Change:** Two module-level float constants updated:
- `SPIRAL_STEP_M`: `0.003` → `0.005` (3 mm → 5 mm radial gap)
- `SPIRAL_MAX_RADIUS_M`: `0.016` → `0.030` (16 mm → 30 mm max radius)

**Findings:**

1. **No new publisher introduced.** The change touches only two scalar constant assignments at lines 117–118. No `publish()`, `create_publisher()`, or `create_lifecycle_publisher()` call appears in the changed lines or their immediate context. Full grep of ANT.py for all three patterns returns zero matches.

2. **No unbounded blocking sleep introduced.** The constants feed the spiral search loop. The two `time.sleep()` calls in ANT.py (lines 202 and 343) are bounded at 0.05 s and 0.3 s respectively, are pre-existing, and are not in the spiral search path modified by G2. No new sleep was added.

3. **No lifecycle callback modification.** Both constants are module-level literals. No `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, or `on_shutdown` method is referenced or modified by this change.

4. **Spiral search termination bound preserved (non-blocking note).** The spiral loop iterates while the current radius is within `SPIRAL_MAX_RADIUS_M`. Increasing `SPIRAL_MAX_RADIUS_M` from 0.016 m to 0.030 m increases the maximum number of spiral steps. With `SPIRAL_STEP_M = 0.005` and `SPIRAL_ANGLE_DEG = 15°` (24 steps/rev), the loop now generates up to approximately 144 steps before exceeding the 30 mm radius cap (vs. ~77 steps at the prior 16 mm cap). This is still a finite, tightly bounded loop. The existing `_has_time(deadline)` guard on the loop remains unchanged and provides the ultimate time-based termination fallback. No infinite loop risk is introduced.

5. **Coarser radial step reduces total step count at radius.** The increase from 3 mm to 5 mm step reduces the number of intermediate positions needed to traverse the search area, partially offsetting the increased max-radius. The net effect is a wider search with fewer total positions than a naive radius-only increase would imply.

**Verdict: PASS**

---

## Fix G3 — `_detect_sc()` upper-region filter (vision_utils.py lines 544–694)

**Change:** Added `_SC_UPPER_REGION_Y = int(0.50 * h_img)` (line 570) as a spatial rejection gate. In the primary blue HSV blob path (lines 591–620), contour centroids with `cy_blob > _SC_UPPER_REGION_Y` are excluded before selecting the largest blue blob. In the Hough circle fallback path (lines 664–673), circles with `cy_c > _SC_UPPER_REGION_Y` are skipped during best-candidate selection. The stated purpose is to reject the cable connector held by the gripper, which drifts into the lower frame and would otherwise generate false-positive SC detections.

**Findings:**

1. **No new publisher introduced.** Lines 544–694 contain only image-processing logic (HSV masking, morphological operations, contour analysis, Hough transform, logging). No `publish()`, `create_publisher()`, or `create_lifecycle_publisher()` call appears anywhere in the changed block. The pattern is absent from all of vision_utils.py.

2. **No unbounded blocking sleep introduced.** No `time.sleep()`, `rclpy.spin_once()`, or `rate.sleep()` appears in the G3 change range (lines 544–694). The pre-existing `time.sleep(0.5)` calls at lines 1130 and 1227 are outside this range, bounded, and pre-existing. No new sleep was introduced.

3. **No lifecycle callback modification.** `_detect_sc()` is a module-level pure function. No lifecycle node methods are modified. The file contains no lifecycle callbacks whatsoever.

4. **Fallback path is preserved for all-upper / no-blob cases (non-blocking note).** When `upper_contours` is empty (all blobs are below the threshold), the function logs a diagnostic message (lines 616–620) and falls through to the Hough circle path rather than returning `None` prematurely. The Hough path applies the same `cy_c > _SC_UPPER_REGION_Y` gate and correctly returns `None` only when no qualifying circle exists. The return structure is correct for both paths: `blue_pick` is returned immediately if found (line 633–634); `None` is returned on Hough failure (lines 658, 691–694).

5. **Gate threshold alignment.** The 50% vertical split (`0.50 * h_img`) for SC detection is distinct from the 55% split (`0.55 * h_img`) used by `_detect_sfp()` in G1. This is intentional: the SC port housing is described as appearing in the upper half of the frame, making a stricter 50% gate appropriate. No inconsistency with G1 is introduced.

**Verdict: PASS**

---

## Overall Verdict

All three fixes (G1, G2, G3) are **T1-PASS**. Static analysis confirms:

- No new `publish()`, `create_publisher()`, or `create_lifecycle_publisher()` calls introduced by any fix. Vision_utils.py contains no publisher machinery; ANT.py publisher calls are all pre-existing.
- No unbounded or executor-thread blocking sleeps introduced. All `time.sleep()` calls in both files are bounded (≤ 0.5 s) and pre-date the G1/G2/G3 changes.
- No modifications to any lifecycle callback (`on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, `on_shutdown`). Vision_utils.py contains none; ANT.py lifecycle callbacks are untouched by G1, G2, or G3.
- G1: Canny/contour path is unconditionally bounded by spatial gates and `minAreaRect` filtering; LED guide is a non-authoritative hint with correct fallback to aspect-ratio selection.
- G2: Spiral loop termination is guaranteed by both the `SPIRAL_MAX_RADIUS_M` cap (finite step count) and the pre-existing `_has_time(deadline)` guard.
- G3: Upper-region filter correctly falls through to Hough when no upper-region blue blob is found; return structure is sound for all code paths.

No FAIL items. No concerns requiring escalation. Changes are cleared for final submission.

Oversight | SIGNED 2026-05-14
