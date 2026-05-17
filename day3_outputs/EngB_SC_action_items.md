# Eng B — SC (Trial 3) Action Items for Day 4
**Day 3 (2026-05-11) | Role: Insertion — SC / Camera**
**Target: Tier 3 score on Trial 3 (SC plug into sc_rail_1)**

All file references use paths relative to `/home/ataub/Repos/aic_v2/`.
Every code change is cited to the exact file, line number, and new value.

---

## Section 1 — Hough Parameter Validation: THE RADIUS RANGE IS WRONG

### Current state (the bug)

**File:** `aic_example_policies/aic_example_policies/ros/vision_utils.py`, **lines 64–65**

```python
_SC_HOUGH_RADIUS_MIN_PX: int = 6
_SC_HOUGH_RADIUS_MAX_PX: int = 18
```

The inline comment at lines 62–64 states these values target working distances of
300–600 mm. That assumption is inconsistent with the camera recon data (see
`day1_outputs/EngB_camera_recon.md §1`) which documents the nominal working distance
as **~150 mm**.

### Why it fails

SC ferrule outer diameter = **10.8 mm** (confirmed from
`aic_assets/models/SC Port/model.sdf` line 37: collision box size Y = `0.0108`).
Ferrule radius = **5.4 mm**.

Using the center-camera focal length fx = fy = 1235 px (derived from
`aic_assets/models/Basler Camera/basler_camera_macro.xacro` lines 98–108;
full derivation in `day3_outputs/EngB_SC_sim_session.md §Q1`):

```
r_px = (r_ferrule_m / working_distance_m) * fx
     = (0.0054 / working_distance_m) * 1235
```

| Working distance | Ferrule radius in px | Inside [6, 18]? |
|---|---|---|
| 100 mm | 66.7 px | NO — 3.7x too large |
| 150 mm | 44.5 px | NO — 2.5x too large |
| 200 mm | 33.2 px | NO — 1.8x too large |
| 300 mm | 22.2 px | NO — 1.2x too large |
| 400 mm | 16.6 px | YES (barely) |
| 500 mm | 13.3 px | YES |
| 600 mm | 11.1 px | YES |

**At every plausible working distance for Trial 3 (100–300 mm), the ferrule radius
(22–67 px) is entirely outside the current [6, 18] range. `HoughCircles` will return
`None` on every call. The vision pre-pass will always fall back to blind start XY.**

### Correct values

The expected working distance range for Trial 3 is **100–300 mm** (conservative upper
bound 350 mm to allow for a higher-than-expected start pose). Adding 10% headroom:

```
r_min = floor(0.9 * r_px_at_300mm) = floor(0.9 * 22.2) = floor(19.98) = 19 px
r_max = ceil(1.1 * r_px_at_100mm)  = ceil(1.1 * 66.7)  = ceil(73.4)  = 74 px
```

**Required change — lines 64–65 of `vision_utils.py`:**

```python
# BEFORE (wrong):
_SC_HOUGH_RADIUS_MIN_PX: int = 6
_SC_HOUGH_RADIUS_MAX_PX: int = 18

# AFTER (correct for 100–300 mm working distance, fx=1235 px, ferrule OD=10.8 mm):
_SC_HOUGH_RADIUS_MIN_PX: int = 19   # r_px at 300 mm WD with 10% margin
_SC_HOUGH_RADIUS_MAX_PX: int = 74   # r_px at 100 mm WD with 10% margin
```

Also update the stale comment at lines 62–64 to reflect the correct geometry:

```python
# BEFORE (stale comment, lines 62–64):
# TODO(Eng D): Confirm SC ferrule outer diameter (≈10.8 mm per design doc
#   section 1.5).  At 500 mm, pixel pitch ≈ 0.7 mm → radius ≈ 7.7 px.
#   At 300 mm → radius ≈ 12.9 px.  Choose Hough range [6, 18] for coverage.

# AFTER:
# SC ferrule OD = 10.8 mm (confirmed: SC Port/model.sdf collision box.001 size Y).
# Camera: fx=fy=1235 px (1152x1024, HFOV=0.8718 rad; Basler macro lines 98–108).
# Expected working distance: 100–300 mm → r_px range [22, 67] px.
# With 10% margin: min=19, max=74.  (Old [6,18] targeted 400–600 mm and was wrong.)
```

---

## Section 2 — Detection Strategy: Stay with Hough, Fix the Parameters

### Recommendation: fix the radius range (Section 1), do NOT switch to housing rectangle

Given the ferrule diameter of 44–134 px across the expected working distance range,
Hough Circle Transform is the **correct algorithm**: the ferrule is a well-defined
circle, is large enough for reliable Hough accumulation, and the `HOUGH_GRADIENT`
method with the corrected radius range will find it cleanly.

The housing rectangle approach (`_detect_sfp`-style contour filter) would be a
fallback if the ferrule were too small or too noisy. At 44+ px radius, the ferrule
occupies a significant image area and Hough is preferred.

**Specific `_detect_sc` parameter recommendations** (`vision_utils.py` lines 420–429):

| Parameter | Current value | Recommended value | Rationale |
|---|---|---|---|
| `minRadius` | 6 (line 427) | **19** | See Section 1 |
| `maxRadius` | 18 (line 428) | **74** | See Section 1 |
| `dp` | 1.5 (line 423) | **1.2** | Finer accumulator resolution improves centering accuracy at large radii |
| `minDist` | `img.shape[0] / 4` = 256 px (line 424) | **`img.shape[0] / 8`** = 128 px | Only one ferrule is expected; halving minDist reduces false-miss risk if the circle center is near a quarter-image boundary |
| `param1` | 80 (line 425) | **60** | Lower Canny upper threshold to detect the ferrule edge in variable lighting |
| `param2` | 25 (line 426) | **20** | Lower accumulator threshold to reduce misses; monitor for false positives in sim |

The housing rectangle fallback should be added as a **secondary call** inside
`_detect_sc` (after the Hough attempt returns `None`) only if runtime sim shows
persistent false-`None` returns after the radius fix. Do not add it preemptively.

**Full corrected `_detect_sc` call block** (`vision_utils.py` lines 420–429, replace in-place):

```python
    circles = cv2.HoughCircles(
        blurred,
        cv2.HOUGH_GRADIENT,
        dp=1.2,
        minDist=img.shape[0] / 8,
        param1=60,
        param2=20,
        minRadius=_SC_HOUGH_RADIUS_MIN_PX,
        maxRadius=_SC_HOUGH_RADIUS_MAX_PX,
    )
```

The `ideal_r` midpoint selection at line 438 also updates automatically because it
reads from the corrected constants:

```python
ideal_r = (_SC_HOUGH_RADIUS_MIN_PX + _SC_HOUGH_RADIUS_MAX_PX) / 2.0
        = (19 + 74) / 2.0 = 46.5 px  ← targets 150 mm WD exactly
```

No further change needed at line 438 — it self-corrects.

---

## Section 3 — FORCE_IN_PORT_SC_N = 1.5 N: No Change Required

**Finding from Q3 analysis** (`day3_outputs/EngB_SC_sim_session.md §Q3`):

The maximum credible quasi-static Fz from the dangling SFP module contacting the
task board is **~0.25 N**, derived from:

```
Fz_max = m_sfp * g = 0.020 kg * 9.81 m/s^2 = 0.196 N  (SFP Module, SFP/model.sdf line 6)
       + cable_drape_Fz_component ≈ 0.055 N  (conservative half-cable low-angle drape)
       = 0.25 N total
```

**Margin analysis:**

```
Margin = FORCE_IN_PORT_SC_N / Fz_false_contact_max
       = 1.5 N / 0.25 N = 6.0x
```

Even at 2x SFP mass + 3x cable component: Fz_max ≈ 0.55 N, still 2.7x margin.

**Decision: FORCE_IN_PORT_SC_N = 1.5 N is correct. No change needed.**

The only scenario that could approach 1.5 N is a cable-wrap event where the free
cable end wraps around a board protrusion and the full cable weight (0.075 kg * 9.81
= 0.74 N) loads the FTS. This is geometrically unlikely at hover height (only 15 mm
clearance leaves insufficient cable slack for a wrap). Monitor Fz in sim; if any
false spike > 1.0 N is observed before plug-board contact, raise to:

```
FORCE_IN_PORT_SC_N = max(observed_false_fz * 1.5, 1.5)
```

Current value at `ANT.py` **line 80** — leave unchanged:

```python
FORCE_IN_PORT_SC_N = 1.5   # no change
```

---

## Section 4 — Yaw Correction: Analysis of ±0.04 rad Grasp Jitter

### Plug geometry from SDF

**Source:** `aic_assets/models/SC Plug/model.sdf`

- SC plug tip frame (`sc_tip_link`) pose at line 142:
  `<pose>0.01165 0 0 -1.5708 0 -1.5708</pose>`
  The tip is **11.65 mm** from the sc_plug_link origin in X.

- Cable attachment (`cable_connection_0`) offset in the cable SDF
  (`aic_assets/models/sfp_sc_cable_reversed/model.sdf` line 38):
  `<pose relative_to="cable_connection_0">-0.052 0 0 0 0 3.14159</pose>`
  The plug origin (sc_plug_link) is **52 mm behind** cable_connection_0.

- Gripper config offset (`aic_engine/config/sample_config.yaml` lines 309–314):
  `z: 0.04045` — TCP to plug-attachment Z offset.
  The grasp point is at cable_connection_0 in the cable model.

**Lever arm from grasp point (cable_connection_0) to SC tip:**

```
L = cable_to_plug_origin + plug_origin_to_tip
  = 0.052 m + 0.01165 m
  = 0.06365 m  ≈ 64 mm
```

### Tip displacement from ±0.04 rad yaw jitter

ANT has no yaw correction loop. Grasp jitter of ±0.04 rad around the plug's
insertion axis causes a lateral tip displacement of:

```
delta_tip = L * sin(theta) ≈ L * theta  (small angle)
           = 0.06365 m * 0.04 rad
           = 0.002546 m  ≈ 2.5 mm
```

### SC ferrule aperture radius

**Source:** `aic_assets/models/SC Port/model.sdf` line 37 (collision `cube_collider_box.001`):
`<size>0.025781 0.0108 0.00085</size>`

The collision body Y dimension (0.0108 m) is the ferrule outer housing width.
The aperture (the opening the plug must enter) is the ferrule inner bore.
Standard SC ferrule: inner bore radius ≈ **1.25 mm** (2.5 mm diameter — SC standard).
This is confirmed by the two ferrule cylinders in the SC Plug SDF (`model.sdf` lines 107–120):
`<radius>0.00125</radius>` on both ferrule collision cylinders.

**The SC ferrule inner aperture radius is 1.25 mm.**

### Assessment

```
Tip displacement from ±0.04 rad yaw jitter:  2.5 mm
SC ferrule aperture radius:                   1.25 mm
Ratio:                                        2.5 / 1.25 = 2.0x — EXCEEDS aperture
```

**The ±0.04 rad yaw jitter tip displacement (2.5 mm) is 2x the ferrule aperture
radius (1.25 mm). A yaw error of 0.04 rad will cause the ferrule to miss the port
bore entirely.**

The YAW correction problem is already partially mitigated by the XY grid scan in
Phase 2 (`_attempt_insertion`): if the plug tip misses laterally due to yaw jitter,
the boustrophedon scan will eventually position the tip over the bore. However, a
pure XY translation cannot fully compensate for an angular error — the plug tip will
be centered over the bore, but the plug body will be angled, causing binding during
insertion (Phase 3).

**The yaw correction is a Day 5+ item**, not Day 4, because it requires either:
(a) wrist FT torque feedback to detect angular binding, or
(b) a vision-based pose estimation (not just centroid).

However, one Day 4 mitigation is available: reduce the approach yaw error by
using the TCP quaternion from `obs.controller_state.tcp_pose` and commanding the
wrist joint to minimize the yaw error before descent. This requires no new sensors —
only a wrist angle correction step added before Phase 1.

**Day 4 recommendation:** Log the TCP yaw value at the start of each attempt
(already available via `p.orientation`) and compare to the expected insertion yaw
from `sample_config.yaml` line 314: `yaw: 1.3303` rad. If the difference exceeds
0.02 rad, abort and escalate to Oversight. This does not fix yaw but provides
diagnostic data for Day 5.

---

## Section 5 — Day 4 Priority List

The following changes are ordered by expected score impact. Each is within one
engineer's Day 4 budget (< 2 hours total across all items).

---

### P1 — Fix Hough radius constants (BLOCKS all SC vision)

**Owner:** Eng C or Eng D
**File:** `aic_example_policies/aic_example_policies/ros/vision_utils.py`
**Lines:** 64–65

```python
# CHANGE:
_SC_HOUGH_RADIUS_MIN_PX: int = 19   # was 6
_SC_HOUGH_RADIUS_MAX_PX: int = 18   # was 18 → change to:
_SC_HOUGH_RADIUS_MAX_PX: int = 74   # was 18
```

**Also update** the `_detect_sc` HoughCircles call (lines 420–429):

```python
dp=1.2,           # was 1.5
minDist=img.shape[0] / 8,  # was img.shape[0] / 4
param1=60,        # was 80
param2=20,        # was 25
```

**Expected score impact:** Without this fix, the vision pre-pass always returns
`None` and Trial 3 runs fully blind. With the fix, the vision pre-pass will localize
the SC port before the first attempt, potentially cutting the retry count from 3–4
to 1–2. Estimated: +10–15 pts from earlier successful first insertion.

---

### P2 — Add search image ROI mask for SC detection

**Owner:** Eng D
**File:** `aic_example_policies/aic_example_policies/ros/vision_utils.py`
**Lines:** 414–415 (start of `_detect_sc`, after grayscale conversion)

The `_detect_sc` docstring at line 408 already notes a TODO for a lower-half mask.
At the nominal home pose, the SC port on sc_rail_1 appears in the **lower half** of
the center camera image (camera is above and forward of the port, looking down at
75°). Restricting Hough search to rows `[img.shape[0]//2 : img.shape[0]]` halves
the area searched and eliminates false positives from the cable body above.

```python
# ADD after line 415 (after: blurred = cv2.GaussianBlur(gray, (9, 9), 2.0)):
# Restrict search to lower half of image where Zone 2 (SC rail) appears.
roi_mask = np.zeros_like(blurred)
roi_mask[blurred.shape[0] // 2:, :] = blurred[blurred.shape[0] // 2:, :]
blurred = roi_mask
```

**Expected score impact:** Reduces false-positive circles from cable body / board
background. If false positives were causing the current code (even after P1 fix) to
return wrong XY centroids, this fix brings them to near-zero. Estimated: +3–5 pts
from improved port localization accuracy on first attempt.

---

### P3 — Wire `visual_servo_loop` into the retry loop (not just the pre-pass)

**Owner:** Eng B
**File:** `aic_example_policies/aic_example_policies/ros/ANT.py`
**Lines:** 505–541 (the retry loop)

Currently `visual_servo_loop` is defined in `vision_utils.py` but is never called
by `ANT.py`. The vision pre-pass at lines 411–503 runs once, then all 4 retry
attempts use the static `(sx_eff, sy_eff)` starting point. If the first port
localization is off by > 2 mm (due to working-distance uncertainty in
backprojection), all 4 retries start from a slightly wrong XY and may never find
the bore.

Call `visual_servo_loop` at the start of each retry attempt (before Phase 1
descent), using the image available from `obs.center_image`. Insert after line 527
(after `self._fb` for attempt budget announcement, before `found_port, insert_traveled = ...`):

```python
# Refine XY using closed-loop visual servo (up to 5 iterations, 0.3 gain)
T_cam = self._get_T_base_to_cam()
if T_cam is not None and image_msg is not None:
    servo_result = vision_utils.visual_servo_loop(
        policy=self,
        get_observation=get_observation,
        move_robot=move_robot,
        send_feedback=send_feedback,
        port_type="SC",
        camera_info_msg=camera_info_msg,
        T_base_to_cam=T_cam,
        board_z=BOARD_Z_DEFAULT_M,
        current_pose=obs.controller_state.tcp_pose,
        n_iter=3,
        gain=0.3,
    )
    if servo_result is not None:
        sx_eff, sy_eff = servo_result
        self._fb(send_feedback, f"[servo] refined XY: ({sx_eff:.4f}, {sy_eff:.4f})")
```

**Expected score impact:** Closes the localization loop from a static one-shot
back-projection to an iterative correction that compensates for working-distance
errors. Estimated: +8–12 pts from improved first-attempt success rate.

---

### P4 — Log TCP yaw at attempt start for diagnostic (yaw jitter monitoring)

**Owner:** Eng B
**File:** `aic_example_policies/aic_example_policies/ros/ANT.py`
**Lines:** 525–527 (inside the retry loop, after the attempt budget log)

Insert after line 527:

```python
import math
tcp_yaw = math.atan2(
    2.0 * (ow * oz + ox * oy),
    1.0 - 2.0 * (oy * oy + oz * oz)
)
expected_yaw = 1.3303  # rad, from sample_config.yaml line 314
yaw_error_rad = abs(tcp_yaw - expected_yaw)
self._fb(send_feedback,
         f"[yaw_check] tcp_yaw={tcp_yaw:.4f} expected={expected_yaw:.4f} "
         f"error={math.degrees(yaw_error_rad):.2f} deg")
if yaw_error_rad > 0.04:
    self._fb(send_feedback,
             f"[yaw_check] WARNING: yaw error {math.degrees(yaw_error_rad):.1f} deg "
             f"exceeds 0.04 rad ({math.degrees(0.04):.1f} deg) — tip may miss bore")
```

This adds no behavioral change but provides the data needed to decide whether a
yaw correction pre-step is warranted on Day 5.

**Expected score impact:** Zero direct score impact. Provides critical diagnostic
data. If yaw errors > 0.04 rad are confirmed, a Day 5 wrist correction step
could add +5–15 pts (the full difference between Phase 3 binding and clean insertion).

---

### P5 — Confirm `camera_info_msg` subscription is wired (not just hardcoded)

**Owner:** Eng C/D
**File:** `aic_example_policies/aic_example_policies/ros/ANT.py`
**Lines:** 444–458

The `TODO(Eng CD)` at line 441 notes that the parent node should subscribe to
`/center_camera/camera_info` and populate `self._parent_node._camera_info_msg`.
Currently it falls back to a hardcoded SimpleNamespace with `k=[1235, ...]`.

The hardcoded values are **correct** for the sim (derived from the Basler xacro FOV
declaration), but if a hardware calibration file is ever loaded, the hardcoded path
will silently use wrong intrinsics. Add the subscription as a proper ROS subscriber
in the node constructor (outside scope of ANT.py — this is a node-level change).

Confirm with `ros2 topic echo /center_camera/camera_info` during Day 4 sim. If the
topic exists and `K[0]` matches 1235 ± 5 px, the hardcoded path is correct and no
change is needed. If it differs, replace the hardcoded values with the live values.

**Expected score impact:** +2–5 pts if the live camera_info differs from hardcoded;
zero if they match (the hardcoded path is already correct for sim).

---

## Summary Table

| Priority | Change | File | Lines | Owner | Score impact |
|---|---|---|---|---|---|
| **P1** | Fix `_SC_HOUGH_RADIUS_MIN_PX` from 6→19, `_MAX` from 18→74; update HoughCircles params | `vision_utils.py` | 64–65, 420–429 | Eng C/D | +10–15 pts |
| **P2** | Add lower-half ROI mask inside `_detect_sc` | `vision_utils.py` | 414–415 | Eng D | +3–5 pts |
| **P3** | Call `visual_servo_loop` inside retry loop | `ANT.py` | 525–527 | Eng B | +8–12 pts |
| **P4** | Log TCP yaw and warn if error > 0.04 rad | `ANT.py` | 525–527 | Eng B | 0 pts (diagnostic) |
| **P5** | Confirm `/center_camera/camera_info` subscription wired | Node constructor | n/a | Eng C/D | +2–5 pts |

**P1 is a Day 4 blocker.** Without it, the entire vision pipeline returns `None`
on SC trials and provides no benefit over blind force-search. P1 + P3 together are
the highest-leverage changes available before Trial 3.

---

## Key Numbers Reference

| Quantity | Value | Source |
|---|---|---|
| SC ferrule OD | 10.8 mm | `SC Port/model.sdf` line 37 (size Y = 0.0108) |
| SC ferrule inner bore radius | 1.25 mm | `SC Plug/model.sdf` lines 107, 116 (radius = 0.00125) |
| Camera fx = fy | 1235 px | `basler_camera_macro.xacro` lines 98–108 (derived) |
| Nominal working distance | 150 mm | `day1_outputs/EngB_camera_recon.md §1` |
| Correct Hough r range (100–300 mm WD) | [19, 74] px | Derived: r_px = 0.0054/WD * 1235 |
| Old Hough r range (wrong) | [6, 18] px | `vision_utils.py` lines 64–65 |
| FORCE_IN_PORT_SC_N | 1.5 N (keep) | `ANT.py` line 80; 6x margin over 0.25 N false-contact max |
| Yaw jitter ±0.04 rad tip displacement | 2.5 mm | L=64 mm lever arm (plug tip to cable connection) |
| SC bore aperture radius | 1.25 mm | `SC Plug/model.sdf` line 107 |
| Yaw jitter vs. aperture verdict | EXCEEDS (2.0x) | Day 5 fix required |
