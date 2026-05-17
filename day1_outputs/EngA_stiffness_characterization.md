# Eng A — Controller Stiffness Characterization Report
**Date:** 2026-05-09
**Author:** Eng A (Insertion — SFP)
**Policy under analysis:** MinDescent (Day 1 scripted baseline)
**Goal:** Determine whether 5 mm/s descent speed and 5 N force cutoff are safe given the controller's impedance parameters.

---

## 1. Stiffness and Damping Values in Play

### 1.1 What MinDescent actually sends

`MinDescent._command_pose()` delegates unconditionally to `Policy.set_pose_target()` with no overrides:

```python
self.set_pose_target(move_robot=move_robot, pose=target)
```

This means every `MotionUpdate` published during descent uses `set_pose_target`'s **hardcoded defaults** in `/home/ataub/Repos/aic_v2/aic_model/aic_model/policy.py` (lines 94–95):

| Axis | Stiffness (N/m or Nm/rad) | Damping (Ns/m or Nms/rad) |
|------|--------------------------|--------------------------|
| X (translational) | 90.0 | 50.0 |
| Y (translational) | 90.0 | 50.0 |
| Z (translational) | 90.0 | 50.0 |
| Rx (rotational) | 50.0 | 20.0 |
| Ry (rotational) | 50.0 | 20.0 |
| Rz (rotational) | 50.0 | 20.0 |

These are diagonal matrices; all off-diagonal terms are zero.

`set_pose_target` also sets:
- `feedforward_wrench_at_tip`: all zeros (no constant force bias)
- `wrench_feedback_gains_at_tip`: [0.5, 0.5, 0.5, 0.0, 0.0, 0.0] — force feedback is active in XYZ, torque feedback is off
- `trajectory_generation_mode`: `MODE_POSITION`

### 1.2 Controller-level defaults (YAML)

The bringup YAML (`/home/ataub/Repos/aic_v2/aic_bringup/config/aic_ros2_controllers.yaml`) sets **controller-side** defaults that apply if no per-command stiffness/damping is received, and configures the smoothing and wrench clamping that affect every command:

| Parameter | Value |
|-----------|-------|
| `default_values.control_stiffness` | [75, 75, 75, 75, 75, 75] |
| `default_values.control_damping` | [35, 35, 35, 35, 35, 35] |
| `stiffness_smoothing_constant` | 0.1 (exponential smoothing, 10% weight per cycle) |
| `damping_smoothing_constant` | 0.1 |
| `maximum_wrench` (all axes) | 10.0 N / Nm |
| `pose_error_integrator.gain` | [0, 0, 0, 0, 0, 0] — integrator **disabled** |
| `gravity_compensation` | enabled |
| `control_frequency` | 500 Hz |

**Important:** MinDescent sends `target_stiffness = diag(90,90,90,50,50,50)` per command, which overrides the YAML defaults during descent. However, the **smoothing constant of 0.1** means the controller does not snap immediately to the commanded stiffness — it blends 10% toward the new value each 500 Hz cycle. This slows the effective stiffness ramp-up when the controller first receives commands, but in steady-state descent (after ~20+ cycles, i.e. ~40 ms) the commanded 90 N/m is essentially reached.

**Wrench clamping:** The impedance law output is hard-clamped to ±10 N before torque mapping. This is a firmware-level safety limit independent of the 5 N policy cutoff.

---

## 2. Force Cutoff — Where and How It Is Checked

The cutoff is implemented in `MinDescent.insert_cable()` at lines 129–137:

```python
fz = self._wrist_force_z(obs)   # abs(obs.wrist_wrench.wrench.force.z)
if fz > FORCE_CUTOFF_N:         # FORCE_CUTOFF_N = 5.0 N
    contact_detected = True
    break
```

Key implementation details:

1. **Only Fz is monitored.** The check uses `abs(force.z)` only. Lateral forces (Fx, Fy) from misalignment during contact are ignored. This is acceptable for a pure-descent Day 1 policy but means a tilted-surface impact would not be caught until Fz independently exceeds 5 N.

2. **Check rate matches command rate (20 Hz).** The force is checked once per `COMMAND_PERIOD_S = 0.05 s` loop iteration. The controller runs at 500 Hz internally; the policy only sees a wrench snapshot every 50 ms.

3. **No tare at runtime.** The FTS tare service is unavailable during evaluation. `_wrist_force_z` relies on the sensor already being tared at episode start. If a bias drifts in-episode, the effective cutoff threshold shifts.

4. **Hold phase does not re-check force.** After contact is detected the policy enters a 2-second hold loop (`HOLD_AFTER_CONTACT_S = 2.0`) that continues commanding the contact pose. The force is not monitored during hold. If the plug has not entered the port, this hold applies sustained contact force.

---

## 3. Expected Force Profile at 5 mm/s Descent — Stiff vs. Compliant Analysis

### 3.1 Impedance law at contact

The controller output wrench in Z is:

```
Fz_cmd = Kz * (z_des - z_actual) + Dz * (zdot_des - zdot_actual)
```

With Kz = 90 N/m and Dz = 50 Ns/m.

At 5 mm/s = 0.005 m/s, the policy commands the TCP to move downward continuously. On free-space descent the target and actual pose track closely (small positional error) so contact force is near zero — correct.

**At hard contact:** the actual TCP stops (z_actual stops changing) while z_des continues advancing at 5 mm/s. The pose error builds at 0.005 m/s. Force rise rate:

```
dFz/dt = Kz * v_descent = 90 N/m * 0.005 m/s = 0.45 N/s
```

Over one 50 ms command cycle the error advances 0.25 mm, adding:

```
delta_Fz_per_cycle = 90 * 0.00025 = 0.0225 N (stiffness term)
```

The damping term (`Dz * zdot_error`) adds roughly `50 * 0.005 = 0.25 N` while the TCP is stopped against the surface and the commanded velocity is still 0.005 m/s. This is the dominant term at the moment of contact.

**Combined estimated Fz at the instant of contact detection:**

The policy samples wrench every 50 ms. In the worst case, contact occurs just after a wrench sample is taken. By the next sample (50 ms later):
- Stiffness contribution: ~0.022 N (from 0.25 mm overtravel)
- Damping contribution: ~0.25 N
- Total additional force in one cycle: ~0.27 N

Starting from 0 N at contact, the system needs approximately:
```
time_to_5N = 5 N / 0.45 N/s ≈ 11 seconds
```
to reach the 5 N cutoff by stiffness accumulation alone. At 5 mm/s this corresponds to 55 mm of commanded overtravel — which would be caught by `MAX_DESCENT_M = 0.12 m` long before 5 N is reached by stiffness alone.

**However**, the damping term provides an immediate 0.25 N step at contact and the **wrench feedback gains** (`wrench_feedback_gains_at_tip = [0.5, 0.5, 0.5, ...]`) introduce additional closed-loop wrench feedback. The measured wrist wrench is fed back with gain 0.5, meaning the controller actively tries to track the commanded pose harder when it sees force — this is slightly destabilizing at contact compared to pure impedance with zero wrench feedback.

### 3.2 Assessment: Stiff or Compliant?

Kz = 90 N/m is **soft for a cable insertion task.** For reference:
- Typical rigid industrial robot effective Cartesian stiffness in position mode: 1,000–10,000 N/m
- The doc examples show 85 N/m as the illustrative "reasonable" value; MinDescent's 90 N/m is in the same range
- The controller's `maximum_wrench` hard limit of 10 N provides the true upper bound on contact force regardless of commanded stiffness

**Verdict:** The system is intentionally **compliant** (low Kz). Force rise at contact is slow (~0.45 N/s from stiffness). At 5 mm/s the controller is unlikely to produce a damaging force spike purely from stiffness accumulation over 1–2 command cycles.

### 3.3 Spike risk from command-rate mismatch

The 20 Hz policy loop against a 500 Hz controller means the controller interpolates between policy pose targets. The `stiffness_smoothing_constant = 0.1` reduces instantaneous torque jumps. The `maximum_wrench = 10 N` is the hard clamp. Spike risk is **low** on a rigid flat surface at 5 mm/s.

The risk is higher if:
- Contact surface is angled (sudden Fx/Fy loading not monitored by policy)
- Plug engages a chamfer and a lateral snap-load occurs mid-descent
- Sensor tare offset is significant (the policy subtracts nothing itself; it relies on the tare having been done before the trial)

---

## 4. Is 5 N Cutoff Appropriate? Could Force Spike Before Cutoff Triggers?

### 4.1 Can force exceed 5 N before the policy detects it?

Yes, in theory, for two reasons:

**Reason 1 — Sample-rate gap.** The policy samples at 20 Hz; the controller runs at 500 Hz. Between policy samples the controller can accumulate up to one command cycle of overtravel (0.25 mm = 0.022 N stiffness + damping transient). The damping spike at contact is ~0.25 N. Neither approaches 5 N in a single cycle under nominal conditions.

**Reason 2 — Wrench feedback loop.** `wrench_feedback_gains_at_tip = [0.5, ...]` means the controller uses measured force to modulate the command. If there is a sudden load (e.g., plug snaps into port opening), the feedback gain can transiently amplify the commanded wrench. With `maximum_wrench = 10 N` as the hard cap, the worst transient is 10 N regardless — occurring and decaying before the 50 ms policy sample window closes. The policy-visible wrench is likely to be less than 10 N, but could be in the 5–8 N range on a snap-in event.

**Reason 3 — Non-zero wrench at tare skip.** Evaluation rules prohibit in-trial tare. Any residual FTS bias counts against the 5 N budget.

### 4.2 Is 5 N a safe threshold for the hardware?

5 N is conservative for most cable plugs and ports. The controller's `maximum_wrench = 10 N` ensures the robot cannot apply more than 10 N through the impedance law regardless of threshold. The risk is not damage to hardware but **missing a shallow contact** (force never reaches 5 N for a compliant surface) or **triggering prematurely** if tare offset is large.

**Recommendation on cutoff:** 5 N is acceptable for Day 1 characterization purposes. For scoring runs consider lowering to 3–4 N to account for tare drift and to exit earlier on misaligned contact.

---

## 5. Recommendations for v1

### 5.1 Descent speed

**Recommendation: Keep 5 mm/s for Day 1 data collection; plan to reduce to 2–3 mm/s for scored runs.**

Rationale: 5 mm/s gives a slow enough force ramp (0.45 N/s) that a 20 Hz monitor has time to react before meaningful overtravel. However, for alignment-sensitive insertion the slower approach reduces the effective momentum on contact and gives the wrench feedback loop less to fight. Going below 2 mm/s starts to interact with sensor noise floor.

### 5.2 Stiffness adjustment

**Recommendation: Reduce Z stiffness to 50–60 N/m for insertion phase; keep XY at 90 N/m to resist lateral drift.**

At 90 N/m the robot is nominally compliant but the wrench feedback gains (0.5 in XYZ) partially stiffen the closed-loop response. Reducing Kz to 50 N/m while keeping Dz at 50 Ns/m gives better contact compliance and a slower force ramp. The damping ratio improves. Call `set_pose_target(..., stiffness=[90.0, 90.0, 50.0, 50.0, 50.0, 50.0], damping=[50.0, 50.0, 50.0, 20.0, 20.0, 20.0])` during descent (override the default).

### 5.3 Force cutoff

**Recommendation: Lower to 3.5 N for scored runs.** At 3.5 N the policy exits cleanly on soft contact before force has time to build beyond what typical cable connectors tolerate. This also leaves margin for tare offset.

### 5.4 Hold phase

**Recommendation: Add a force re-check during the hold phase.** Currently `HOLD_AFTER_CONTACT_S = 2.0` blind-holds position. If force continues to build (misaligned contact against port rim), the 2-second hold will accumulate pose error and apply growing force. Add a secondary wrench monitor in the hold loop:

```python
# In the hold loop, add:
obs = get_observation()
if obs is not None and self._wrist_force_z(obs) > FORCE_CUTOFF_N * 1.5:
    break  # abort hold on excessive force
```

### 5.5 Monitor Fx and Fy

**Recommendation:** Change `_wrist_force_z` to monitor total force magnitude (sqrt(Fx^2+Fy^2+Fz^2)) or at minimum add an XY check at a higher threshold (10 N) to catch tilted-surface contacts.

---

## 6. Proposed Concrete Changes for v1 (Day 10): XY Contact Search, No Yaw, No Grasp Calibration

The Day 10 v1 target is an XY contact search during descent with no yaw variation and no grasp calibration. Below is the proposed logic to layer on top of MinDescent.

### 6.1 Design constraints

- No yaw: orientation is locked to start orientation throughout (already done in MinDescent).
- No grasp calibration: the TCP pose from `controller_state.tcp_pose` is used as ground truth for the plug position. No calibration offset is applied.
- XY contact search: when descent detects contact, perform a short raster or spiral in XY to find the port opening.

### 6.2 XY contact search algorithm

```
Phase 1 — Descent (unchanged from MinDescent):
  Descend at 3 mm/s until |Fz| > 3.5 N or MAX_DESCENT_M reached.
  Record contact pose (cx, cy, cz).

Phase 2 — XY search at contact Z:
  Hold cz (stop descending).
  Execute a square raster spiral in XY centered on (cx, cy):
    Step size: 1.0 mm
    Max radius: 5.0 mm (matches expected alignment tolerance from task spec)
    At each XY waypoint, command pose for 2–3 command cycles (100–150 ms).
    Monitor |Fz|:
      If |Fz| drops below 1.0 N (plug slipped into port opening):
        Declare alignment found; record (px, py) = current XY
        Break search
      If |Fz| rises above 6.0 N (hard rim contact):
        Retract 1.0 mm in Z before stepping XY (avoid jamming)

Phase 3 — Insertion descent:
  From aligned (px, py, cz), descend at 2 mm/s with Kz = 50 N/m.
  Cutoff on |Fz| > 5 N or successful socket depth (MAX_DESCENT_M).
  2-second hold with force re-check.

Phase 4 — Retract.
```

### 6.3 Parameter table for v1

| Parameter | Day 1 value | v1 proposed value | Rationale |
|-----------|-------------|-------------------|-----------|
| `DESCENT_SPEED_M_S` | 0.005 | 0.003 | Slower ramp on contact |
| `FORCE_CUTOFF_N` | 5.0 | 3.5 | Margin for tare drift |
| `Kz` (stiffness, Z) | 90.0 N/m | 50.0 N/m | More compliant on contact |
| `Dz` (damping, Z) | 50.0 Ns/m | 50.0 Ns/m | Unchanged; preserves damping ratio |
| `Kxy` (stiffness, XY) | 90.0 N/m | 90.0 N/m | Maintain lateral positioning |
| XY search step | n/a | 1.0 mm | Sub-mm repeatability not needed |
| XY search radius | n/a | 5.0 mm | Expected max misalignment |
| XY search entry force drop threshold | n/a | 1.0 N | Port opening detected by force drop |
| Z retract on rim contact | n/a | 1.0 mm | Prevent jamming during search |
| `HOLD_AFTER_CONTACT_S` | 2.0 | 2.0 | Unchanged |
| Hold force abort threshold | n/a | 7.5 N | Abort hold on overload |

### 6.4 Files to modify

- `/home/ataub/Repos/aic_v2/aic_example_policies/aic_example_policies/ros/MinDescent.py`: Update tunables at module top; override stiffness in `_command_pose()`; add XY search phase and hold force re-check.
- No YAML changes needed (controller config is fixed during evaluation per docs).

---

## 7. Summary

| Question | Answer |
|----------|--------|
| Stiffness used by MinDescent | 90 N/m (XYZ), 50 Nm/rad (rotation) — inherited from `Policy.set_pose_target` defaults |
| Damping used by MinDescent | 50 Ns/m (XYZ), 20 Nms/rad (rotation) |
| Controller wrench hard cap | 10 N (YAML `maximum_wrench`) |
| Force cutoff | 5 N on `abs(Fz)`, checked at 20 Hz in policy loop |
| Force rise rate on contact | ~0.45 N/s (stiffness term) + ~0.25 N step (damping term at contact) |
| Spike risk before detection | Low under nominal conditions; moderate on snap-in or tilt contact |
| 5 N cutoff safety | Acceptable; lower to 3.5 N for scored runs |
| 5 mm/s descent safety | Safe; reduce to 3 mm/s for insertion accuracy |
| Day 10 v1 addition | XY spiral search at contact depth, force-drop exit criterion, Z retract on rim contact |
