# Day 3 Grasp Calibration: TCP-to-Plug-Tip Offset

**Author:** Eng C  
**Date:** 2026-05-10 (Day 3)  
**Implements:** `grasp_calibration.py` in `aic_example_policies/ros/`  
**Design ref:** `day1_outputs/EngCD_design_doc.md` §1.1–§1.4

---

## 1. Nominal TCP-to-Plug-Tip Offsets

The nominal gripper offsets are read from `aic_engine/config/sample_config.yaml`. Each `cables.<cable_id>.pose.gripper_offset` block gives the position of the plug tip relative to the TCP (Tool Center Point) in the TCP frame.

### SFP Module (cable_0, trial_1)

Source: `sample_config.yaml` **lines 132–135**

```yaml
gripper_offset:
  x: 0.0
  y: 0.015385
  z: 0.04245
```

| Axis | Value (m) | Value (mm) |
|------|-----------|------------|
| dx   | 0.000000  | 0.000      |
| dy   | 0.015385  | 15.385     |
| dz   | 0.042450  | 42.450     |

The SFP plug tip extends **42.45 mm** from the TCP along the tool Z-axis and **15.385 mm** along the tool Y-axis. There is no X offset.

### SC Connector (cable_1, trial_3)

Source: `sample_config.yaml` **lines 308–311**

```yaml
gripper_offset:
  x: 0.0
  y: 0.015385
  z: 0.04045
```

| Axis | Value (m) | Value (mm) |
|------|-----------|------------|
| dx   | 0.000000  | 0.000      |
| dy   | 0.015385  | 15.385     |
| dz   | 0.040450  | 40.450     |

The SC plug tip extends **40.45 mm** from the TCP, 2.0 mm shorter than the SFP tip. The lateral Y offset is identical at 15.385 mm.

### Orientation parameters (both plug types)

Source: `sample_config.yaml` **lines 136–138** (cable_0) and **lines 312–314** (cable_1)

```yaml
roll:  0.4432
pitch: -0.4838
yaw:   1.3303
```

These Euler angles describe the nominal plug orientation relative to the TCP frame. They are not used directly in `GraspCalibration` (orientation correction is deferred to Day 12 stereo calibration per design doc §3.2), but are recorded here for completeness.

---

## 2. How `corrected_hover_z()` Should Be Called from `move_to_hover()`

### Current state (Day 3)

`vision_utils.move_to_hover()` currently computes the TCP hover height as:

```python
target_z = port_z + hover_offset_m   # line 462 of vision_utils.py
```

This commands the **TCP** to sit `hover_offset_m` above the port face, not the **plug tip**. Because the plug tip protrudes dz = 42.45 mm (SFP) or 40.45 mm (SC) beyond the TCP, the actual tip ends up `dz` too deep — i.e., it is already 27–28 mm **inside** the port before insertion begins, causing an immediate rim collision.

### Correct calculation

The intended hover condition is:

```
plug_tip_z = port_z + base_hover_m          # tip clearance above port face
TCP_z      = plug_tip_z − dz                 # TCP must be dz lower
           = port_z + base_hover_m − dz
```

With `base_hover_m = 0.015` m and `port_z ≈ 1.14` m (task board Z from `sample_config.yaml` line 63):

| Plug type | dz (m)  | Correct TCP hover Z (m)       |
|-----------|---------|-------------------------------|
| SFP       | 0.04245 | 1.14 + 0.015 − 0.04245 = **1.11255** |
| SC        | 0.04045 | 1.14 + 0.015 − 0.04045 = **1.11455** |

### Recommended integration

Replace the one line in `vision_utils.move_to_hover()` that computes `target_z`:

```python
# Before (vision_utils.py line 462):
target_z = port_z + hover_offset_m

# After — import GraspCalibration at module top:
from grasp_calibration import GraspCalibration

# Then in move_to_hover(), add a plug_type parameter and:
calib = GraspCalibration(plug_type)           # "sfp" or "sc"
target_z = calib.corrected_hover_z(port_z, base_hover_m=hover_offset_m)
```

The `corrected_hover_z()` method in `grasp_calibration.py` encapsulates this calculation:

```python
def corrected_hover_z(self, port_z: float, base_hover_m: float = 0.015) -> float:
    tcp_z = port_z + base_hover_m - self._dz
    return tcp_z
```

The same correction applies to XY: `corrected_xy()` subtracts `(dx, dy)` from the detected port centre so that the tip (not the TCP origin) aligns with the port. For the current nominal config, `dx = 0` means only the Y correction matters (`dy = 0.015385` m).

---

## 3. Grasp Jitter Model

### Jitter specification

From design doc §1.1: grasp jitter is **±2 mm position** and **±0.04 rad** angle (≈ ±2.3°).

### Tip displacement from angular jitter

For a plug of length L (plug tip distance from TCP along tool Z, i.e. dz):

```
tip_lateral_error_from_angle = L × sin(θ)  ≈  L × θ   (for small θ)
```

| Plug type | L = dz (m) | Max angle (rad) | Max tip lateral error (mm) |
|-----------|------------|-----------------|---------------------------|
| SFP       | 0.04245    | 0.04            | 0.04245 × 0.04 × 1000 = **1.70 mm** |
| SC        | 0.04045    | 0.04            | 0.04045 × 0.04 × 1000 = **1.62 mm** |

### Combined worst-case tip error (RSS)

Root-sum-square of position and angular jitter contributions:

```
tip_error_total = sqrt(position_jitter² + angular_tip_error²)
```

| Plug type | Position (mm) | Angular (mm) | RSS total (mm) |
|-----------|---------------|--------------|----------------|
| SFP       | 2.00          | 1.70         | sqrt(4.00 + 2.89) = **2.62 mm** |
| SC        | 2.00          | 1.62         | sqrt(4.00 + 2.63) = **2.57 mm** |

### Context

- SFP port interior: ~12.8 mm wide × 8.3 mm tall (design doc §1.5). Half-width = 6.4 mm, so a 2.62 mm tip error leaves ~3.8 mm margin to the cage wall — tight but within the lead-in chamfer capture range.
- SC ferrule aperture: ~10.8 mm (design doc §1.5). Half-width = 5.4 mm, so a 2.57 mm tip error leaves ~2.8 mm margin.
- **Success criterion** (design doc §1.5): ±0.5 mm in X/Y post-calibration. The ±2.62 mm uncalibrated error is 5× over budget — grasp calibration is not optional for reliable insertion.
- The visual servo loop in `vision_utils.visual_servo_loop()` converges to ≤ 0.5 mm residual, which can absorb the remaining error after nominal offset correction, but only if the calibrated dz is applied first (otherwise the tip is not at the hover plane when the servo begins).

---

## 4. Day 4 Runtime Calibration: Contact Probing

### Proposed step

**Z contact probe** (design doc §1.3, "tactile approach / Day 11 v2 scope"):

1. After grasping the plug, move the TCP to a known flat reference surface (the task board face itself, or a dedicated calibration plate at known Z).
2. Descend in Z at 0.5 mm/s. Record the TCP Z at which Fz crosses a threshold (0.3 N nominal; raise to 0.8 N if FTS baseline noise is elevated per design doc §3.3).
3. The actual tip Z at contact = known surface Z. The actual dz = (TCP Z at contact) − (known surface Z).
4. Compute delta_dz = measured dz − nominal dz. Call `GraspCalibration.update_from_delta(0, 0, delta_dz)`.
5. If |delta_dz| > 4 mm (sanity bound from design doc §1.4), reject and log via `send_feedback()`; use nominal fallback.

### Expected accuracy improvement

The Z probe resolves tip position along the approach axis to the FTS noise floor. Typical threshold crossing jitter is ~0.1–0.2 mm (0.3 N threshold / Kz = 50 N/m spring). This reduces dz uncertainty from ±2 mm to **±0.2 mm**, bringing total tip error from ~2.6 mm down to:

```
tip_error_with_z_probe = sqrt(0.2² + 1.70²)  ≈  1.71 mm  (SFP)
```

Still above the ±0.5 mm target but well within the visual servo capture range. A full X/Y lateral sweep (design doc §1.3, optional) could reduce X/Y position error to ±0.3 mm, meeting the insertion criterion without visual servo.

### Integration point

The Z probe should run as Step 2a in the pipeline (design doc §3.1), immediately after the robot has grasped the plug and before the port localization pass. The probe call sequence:

```python
calib = GraspCalibration(plug_type)
# … descend to contact, record contact_tcp_z …
delta_dz = contact_tcp_z - known_surface_z - calib.tcp_to_tip_offset()[2]
accepted = calib.update_from_delta(0.0, 0.0, delta_dz)
if not accepted:
    send_feedback("Z probe delta out of bounds — using nominal offset")
```

The updated `calib` object is then passed into `move_to_hover()` and `visual_servo_loop()` so all downstream hover and XY corrections use the refined offset.
