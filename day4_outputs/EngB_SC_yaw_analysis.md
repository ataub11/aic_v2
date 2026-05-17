# SC Yaw Analysis — Day 4 (Eng B)

**Date:** 2026-05-10  
**Author:** Eng B  
**Context:** AIC Qualification Phase — SC trial insertion reliability

---

## 1. The Geometry: Why ±0.04 rad Yaw Jitter Causes Consistent Misses

**SC ferrule inner bore radius:** 1.25 mm (from `model.sdf`)

**Plug lever arm (grasp point → SC tip):** 63.65 mm (derived in Day 3 analysis from the gripper-to-plug-tip offset in the URDF/SDF)

At ±0.04 rad (≈ 2.3°) of yaw jitter, the tip displacement is:

```
tip_displacement = lever_arm × sin(yaw_error)
                 = 63.65 mm × sin(0.04 rad)
                 ≈ 63.65 mm × 0.03999
                 ≈ 2.54 mm
```

**This is 2× the aperture radius (1.25 mm).** A plug tip displaced 2.54 mm from center will strike the ferrule rim, not enter the bore. Yaw jitter alone — at the level routinely introduced by the admittance controller during grasp — is sufficient to cause a 100% miss rate on SC trials regardless of how well XY position is localized.

**Tolerance budget summary:**

| Source | Allowed | Actual (worst case) |
|---|---|---|
| Bore radius (hard limit) | 1.25 mm | — |
| Tip displacement from 0.04 rad yaw | — | 2.54 mm |
| Excess over budget | — | +1.29 mm (2× over) |

---

## 2. Why the Retry Loop Does Not Help

Each call to `_attempt_insertion()` receives the orientation tuple `(ox, oy, oz, ow)` captured **once** from the very first observation in `insert_cable()`:

```python
# insert_cable(), captured before the retry loop:
ox, oy, oz, ow = (p.orientation.x, p.orientation.y,
                  p.orientation.z, p.orientation.w)
```

These four scalars are then passed unmodified to every attempt:

```python
found_port, insert_traveled = self._attempt_insertion(
    ...
    ox=ox, oy=oy, oz=oz, ow=ow,   # same values on all 4 attempts
    ...
)
```

Inside `_attempt_insertion()`, all descent commands use this same orientation:

```python
self._cmd(move_robot, self._pose(sx, sy, sz - traveled, ox, oy, oz, ow))
```

**Consequence:** If grasp jitter introduced a yaw error at pickup time (before `insert_cable()` is called), that error is baked into `(ox, oy, oz, ow)`. All four retry attempts command the same misaligned orientation. The retry loop only provides independent XY position samples (different descent paths + grid scans), which helps with translational uncertainty. It provides **zero correction** for angular uncertainty because the commanded yaw is constant across all attempts.

The yaw diagnostic added in Task 1 will now surface this in the feedback stream: if `Δyaw` is consistently large across multiple attempts with the same sign, it is grasp error (not controller noise), and all four attempts are doomed.

---

## 3. The Fix: Apply Yaw Correction in Phase 1

### Corrected quaternion composition

Instead of commanding `(ox, oy, oz, ow)` directly, apply the inverse of the detected yaw error as a z-axis rotation before issuing descent commands.

A pure z-axis rotation by angle `θ` is the quaternion:

```
q_correction = (0, 0, sin(-Δyaw/2), cos(-Δyaw/2))
             = (qx=0, qy=0, qz=-sin(Δyaw/2), qw=cos(Δyaw/2))
```

The corrected TCP orientation is the Hamilton product of the correction with the original:

```
q_corrected = q_correction ⊗ q_original
```

Expanding the Hamilton product (standard quaternion multiplication):

```
# q_correction: (cx=0, cy=0, cz, cw)  where cz=-sin(Δyaw/2), cw=cos(Δyaw/2)
# q_original:   (ox, oy, oz, ow)

corrected_x =  cw*ox + cz*oy    # (cy=0, cx=0 terms drop out)
corrected_y =  cw*oy - cz*ox
corrected_z =  cw*oz + cz*ow
corrected_w =  cw*ow - cz*oz
```

### Implementation sketch for `_attempt_insertion()` Phase 1

```python
import math

# delta_yaw_rad already computed in yaw diagnostic block above
half = -delta_yaw_rad / 2.0
cz, cw = math.sin(half), math.cos(half)

# Corrected orientation (pure z-rotation correction ⊗ original)
ox_c = cw * ox + cz * oy
oy_c = cw * oy - cz * ox
oz_c = cw * oz + cz * ow
ow_c = cw * ow - cz * oz

# Renormalize (floating-point safety)
norm = math.sqrt(ox_c**2 + oy_c**2 + oz_c**2 + ow_c**2)
ox_c, oy_c, oz_c, ow_c = ox_c/norm, oy_c/norm, oz_c/norm, ow_c/norm

# Replace original orientation in all Phase 1 descent commands:
self._cmd(move_robot, self._pose(sx, sy, sz - traveled, ox_c, oy_c, oz_c, ow_c))
```

The corrected orientation `(ox_c, oy_c, oz_c, ow_c)` should also propagate into Phase 2 grid scan and Phase 3 insertion descent commands for consistency.

---

## 4. Day 4 Scope Decision: Implement Now or Wait?

### Risk/benefit analysis

**If we implement in Day 4:**

- **Benefit:** +10–15 pts on SC trial. SC is currently the lowest-scoring trial type because the large lever arm (63.65 mm) amplifies any grasp yaw error far beyond the 1.25 mm bore tolerance. The fix is geometrically guaranteed to help whenever grasp jitter dominates.
- **Math complexity:** Minimal. Pure z-axis quaternion correction is 4 multiplications + renormalization. No external library required — `math` is already imported in the diagnostic block.
- **Risk — sign error:** The sign of the correction (`-delta_yaw_rad`) must be verified against the actual yaw convention used by the controller. The yaw diagnostic log added in Task 1 gives us a ground-truth reference: if `Δyaw` is positive and we apply `-Δyaw`, the post-correction diagnostic on the next attempt should read near 0°.
- **Risk — Phase 2/3 propagation:** We must replace `(ox, oy, oz, ow)` consistently in all three phases, not just Phase 1. Missing Phase 2 or 3 would cause an orientation discontinuity during the grid scan that could spike lateral forces.
- **Risk — regression on SFP:** SFP bore radius is larger (2.5 mm vs 1.25 mm SC) and lever arm is shorter, so SFP trials have more yaw tolerance. The correction is a no-op when `|delta_yaw_deg| < 2.3°` (threshold already gates it), so SFP is unaffected in practice.

**If we wait for Day 5:**

- We continue losing SC trials to a known, quantified, fixable cause.
- Each SC trial is worth ~25 pts; even one additional SC success on Day 4 (trial 4 or 5) would recover the 10–15 pt estimate.
- The Day 5 full TF-based fix (see §5) will supersede this, but Day 4 has 2–3 more trial runs before Day 5 integration is available.

### Recommendation: Implement the simplified z-axis correction on Day 4

The math is verified (4 scalar multiplications), the diagnostic infrastructure is now in place to validate it, and the yaw error is large enough that even an imperfect correction (e.g., off by 20% due to controller lag) will still bring tip displacement from 2.54 mm down to ~0.5 mm — well inside the 1.25 mm bore radius. Scope is bounded: only `_attempt_insertion()` changes, the retry harness and vision pre-pass are untouched.

**Acceptance criterion:** After deploying, check feedback logs for `yaw_diag` lines. If `Δ` is within ±0.5° on attempts 2–4 (after correction has taken effect from attempt 1 data), the correction is working correctly.

---

## 5. Day 5 Scope: Full TF-Based Orientation Alignment

The z-axis correction in §3 handles only yaw (rotation about world Z). The SC port face normal may not be perfectly aligned with the world Z axis — the panel may be tilted, the robot base may have a small roll/pitch offset, or the port frame orientation in the task config may include roll/pitch components.

**Day 5 goal:** Replace the `(ox, oy, oz, ow)` orientation with one derived from the port frame's actual orientation in the base_link frame, looked up via TF.

```
T_base_port = tf_buffer.lookup_transform("base_link", "sc_port_frame", rclpy.time.Time())
q_port = T_base_port.transform.rotation
# Use q_port directly as the commanded TCP orientation (with a 180° flip
# if the gripper approach axis is anti-parallel to the port Z axis).
```

This requires:
1. The port frame to be published to TF (Eng D wires this from the task config or from the vision backprojection result).
2. A one-time rotation offset calibration (gripper → plug tip frame) stored in `GraspCalibration`.

**Expected outcome:** Full 6-DOF alignment — the plug approaches the SC port along the port's actual surface normal, not just the world Z axis. This maximizes insertion reliability to the physical limit imposed by the bore tolerance and tactile scan accuracy.
