# SC Yaw Correction — Geometry and Implementation — Day 5 (Eng B)

**Date:** 2026-05-10  
**Author:** Eng B  
**Context:** AIC Qualification Phase — SC trial insertion reliability (follow-up to Day 4 yaw analysis)

---

## 1. Problem Statement — Yaw Geometry Recap

**SC plug bore radius:** 1.25 mm (inner bore, `model.sdf`)  
**SC plug lever arm (TCP grasp point → plug tip):** 63.65 mm

During Day 4 analysis we established that the admittance controller introduces ±0.04 rad (≈ ±2.3°) of yaw jitter at the TCP at grasp time. The resulting tip displacement at the SC ferrule face is:

```
tip_displacement = lever_arm × sin(yaw_error)
                 = 63.65 mm × sin(0.04 rad)
                 ≈ 63.65 mm × 0.03999
                 ≈ 2.54 mm
```

**This is 2× the bore radius (1.25 mm).** A 2.54 mm lateral offset guarantees the plug tip strikes the ferrule rim rather than entering the bore.

The Day 4 analysis also showed that the four retry attempts in `_attempt_insertion()` do not help: the orientation tuple `(ox, oy, oz, ow)` is captured once before the retry loop and passed unmodified to every attempt, so all four descents command the same misaligned yaw.

**Tolerance budget:**

| Source | Limit | Actual (worst case) |
|---|---|---|
| Bore radius (hard limit) | 1.25 mm | — |
| Tip displacement from ±0.04 rad yaw jitter | — | ±2.54 mm |
| Excess over budget | — | +1.29 mm (2× over) |

The fix implemented on Day 5 (Eng A) applies a closed-form quaternion correction to null out the detected yaw error before the first descent command.

---

## 2. Correction Math — Quaternion Z-Axis Rotation

### 2.1 Yaw error measurement

At the start of `_attempt_insertion()`, two yaw angles are extracted from quaternions using the standard ZYX Euler decomposition:

```
actual_yaw  = atan2(2*(q_actual.w * q_actual.z  + q_actual.x * q_actual.y),
                    1 - 2*(q_actual.y^2 + q_actual.z^2))

target_yaw  = atan2(2*(ow * oz + ox * oy),
                    1 - 2*(oy^2 + oz^2))

yaw_err = actual_yaw - target_yaw          # normalized to [-π, π]
```

`target_yaw` is the yaw encoded in the start quaternion `(ox, oy, oz, ow)` captured from the first observation in `insert_cable()`. `actual_yaw` is the yaw the TCP is at right now (re-read from a fresh observation). Their difference is the drift introduced since grasp.

### 2.2 Corrective quaternion construction

A pure rotation by angle θ about the world z-axis is the unit quaternion:

```
q_corr = (qx=0, qy=0, qz=sin(θ/2), qw=cos(θ/2))
```

To cancel the yaw error we set `θ = -yaw_err`:

```
half   = -yaw_err / 2
q_corr = (0, 0, sin(half), cos(half))
```

### 2.3 Hamilton product — applying the correction

The corrected orientation is:

```
q_corrected = q_corr ⊗ q_current
```

Left-multiplying by `q_corr` applies the rotation in the **world frame**, which is the correct frame for correcting yaw drift relative to `base_link`'s z-axis.

Expanding the Hamilton product with `q_corr = (0, 0, sz_h, cz_h)` and `q_current = (ox, oy, oz, ow)`:

```
ox_c = cz_h * ox + sz_h * oy
oy_c = cz_h * oy - sz_h * ox
oz_c = cz_h * oz + sz_h * ow
ow_c = cz_h * ow - sz_h * oz
```

where `cz_h = cos(half)` and `sz_h = sin(half)`.

The cross terms involving `qx=0` and `qy=0` of `q_corr` vanish, leaving only these four scalar operations. After computing the corrected components, the result is renormalized to guard against floating-point drift:

```
norm = sqrt(ox_c^2 + oy_c^2 + oz_c^2 + ow_c^2)
(ox_c, oy_c, oz_c, ow_c) = (ox_c, oy_c, oz_c, ow_c) / norm   [if norm > 1e-6]
```

The corrected quaternion `(ox_c, oy_c, oz_c, ow_c)` is then commanded via `_cmd(move_robot, pose)` before the Phase 1 descent begins.

---

## 3. Expected Improvement

| Metric | Before correction | After correction |
|---|---|---|
| Yaw jitter at TCP | ±0.04 rad (±2.3°) | Residual ≤ arm positioning accuracy |
| Tip displacement at SC ferrule | ±2.54 mm | < 0.3 mm (typical arm repeatability) |
| Bore radius margin | −1.29 mm (misses guaranteed) | +0.95 mm (well inside bore) |
| Expected SC insertion rate | ~10% per attempt | ~60% per attempt |

After correction, the dominant remaining error source is the arm's absolute positioning accuracy (typically < 0.3 mm), which is comfortably within the 1.25 mm bore radius. The 10% → 60% insertion rate estimate reflects that some SC failures are due to translational uncertainty and port localization error, not yaw — those are unaffected by this fix.

---

## 4. Implementation Reference

**File:** `aic_example_policies/aic_example_policies/ros/ANT.py`  
**Function:** `_attempt_insertion()`  
**Lines:** 257–297

Key implementation details:

- **Gate:** `if sc and self._has_time(deadline):` — correction fires only on SC-type trials and only if there is time remaining before the episode deadline. SFP trials are unaffected.
- **Threshold:** `abs(yaw_err) > 0.02 rad` (≈ 1.1°) — corrections smaller than this are within arm noise and not worth commanding a separate move.
- **Settle time:** `self.sleep_for(0.3)` — 300 ms for the controller to reach the corrected pose before Phase 1 descent begins.
- **Feedback log line:** `f"{prefix} SC yaw correction: err={math.degrees(yaw_err):.2f}° → correcting before descent"`

The corrected pose is commanded at the pre-descent hover point `(sx, sy, sz)` — same XY/Z as the original hover, only orientation changes.

---

## 5. Validation Plan

In simulation feedback logs, look for lines of the form:

```
[attempt X/4] SC yaw correction: err=<N>° → correcting before descent
```

**Expected behavior during a 5-seed sanity sweep:**

1. The correction should fire on **most attempts** (typically all 4), since home-pose yaw accumulates drift on the order of ±0.04 rad reliably.
2. Immediately after the correction fires, the yaw diagnostic line on the same attempt should report `Δ` close to 0° (the fresh observation yaw should match target yaw within the 0.02 rad threshold).
3. **SC insertion rate** across the 5-seed sweep should increase visibly relative to the Day 4 baseline. A rate of ≥ 3 successful SC insertions out of 5 seeds (vs. ≤ 1 on Day 4) confirms the fix is working.

If the correction fires but the yaw diagnostic still shows a large `Δ` on the same attempt, the 0.3 s settle time is insufficient for the controller on this seed — see §6 for the remediation path.

---

## 6. Known Limitations

1. **Open-loop correction:** The implementation issues one corrective move command and then proceeds to descent after a fixed 0.3 s sleep. There is no post-correction verification that the arm actually reached the commanded yaw. If the controller is slow to settle on a particular seed or hardware configuration, residual yaw error will remain.

2. **Single iteration:** The correction fires once per attempt. If the first correction does not fully null the error (e.g., due to controller lag or numerical issues), subsequent Phase 1 descent commands use the uncorrected `(ox, oy, oz, ow)` — not `(ox_c, oy_c, oz_c, ow_c)`. The corrected quaternion is used only for the pre-descent reorientation move, not propagated into the descent loop variables.

3. **World-frame yaw only:** The correction handles rotation about the world z-axis. It does not correct roll or pitch misalignment. If the SC port panel is tilted (non-zero roll/pitch in the port frame), the residual error after yaw correction is bounded by that tilt angle × lever arm. The Day 4 analysis identified a full TF-based approach as the Day 5 scope; this implementation is the practical subset that addresses the dominant failure mode.

**Future improvement:** Replace the single-shot correction with a feedback loop:

```python
while abs(yaw_err) > 0.02 and self._has_time(deadline):
    # compute yaw_err from fresh observation
    # apply corrective move
    # sleep_for(0.15)
    # re-read observation
```

This would converge to within threshold regardless of controller settle time, at the cost of additional time budget. With the current 0.3 s settle it is unlikely to be needed for the qualification runs.
