# Camera Reconnaissance Report — Eng B (Insertion SC / Camera)
**Date:** 2026-05-09 | Repo: `/home/ataub/Repos/aic_v2`

---

## 1. Camera Specifications

| Parameter | Value |
|---|---|
| Hardware | Basler acA2440-20gc + Edmunds 58-000 lens |
| Sensor resolution | 1152 × 1024 px (R8G8B8) |
| Horizontal FOV | 0.8718 rad ≈ 49.96° |
| Frame rate | 20 FPS |
| Near clip | 0.07 m |
| ROS message type | `sensor_msgs/Image` (rectified) + `sensor_msgs/CameraInfo` |
| Topics | `/left_camera/image`, `/center_camera/image`, `/right_camera/image` |
| Observation field | `left_image`, `center_image`, `right_image` in `aic_model_interfaces/msg/Observation.msg` |

### Camera Placement (from `ur_gz.urdf.xacro` and `basler_camera_macro.xacro`)

The `cam_mount/cam_mount_link` sits at `[0, 0, -0.0265]` from `tool0`. The three Basler cameras attach to that mount, all pitched −1.309 rad (≈ −75° from horizontal — steeply downward), fanning 120° apart in yaw:

| Camera | XYZ offset from cam_mount_link (m) | Yaw from mount forward |
|---|---|---|
| **Center** | `[0, −0.1077, −0.00719]` | 90° |
| **Left** | `[−0.09326, −0.05384, −0.00719]` | 30° (−60° from center) |
| **Right** | `[+0.09326, −0.05384, −0.00719]` | 150° (+60° from center) |

All cameras are ~107 mm below the mount, which is itself 26.5 mm above `tool0`. The cameras converge on the workspace ~80–110 mm above TCP. Left–right stereo baseline: ≈186 mm, giving viable depth estimation.

At 75° downward pitch and 50° HFOV, the projected footprint on a surface ~150 mm below the cameras is roughly **130–180 mm wide** — comfortably encompassing the port and plug tip simultaneously.

---

## 2. SFP Trials (1 & 2): Port Visibility at Task Start

**Yes — the SFP port is almost certainly visible at start from all three cameras.**

- The spec guarantees: "the specific target port of interest will always be within view of the robot cameras" (qualification_phase.md §2).
- Task start is "within a few centimeters" of the insertion target, placing the NIC card face well within the 50° FOV.
- NIC card randomization is small (translation ±21–23 mm, yaw ±10°), so the port stays near FOV center.
- All three cameras converge on the same workspace volume; center camera gives the most head-on view, left/right add stereo depth.
- The SFP cage is a metallic rectangular opening (~9 × 6 mm) with high-contrast edges — visually distinctive in sim.

---

## 3. SC Trial (3): Port Visibility — Key Differences from SFP

**Yes, but with higher positional uncertainty and a weaker visual signature.**

- Same guarantee: target port always in camera view.
- SC port randomization is larger: ±55–60 mm along rail vs ±21–23 mm for NIC cards. The detector must search a wider horizontal strip.
- The SC ferrule is **circular** (~9 mm diameter) with a plastic housing rather than a metallic rectangular cage — lower contrast and no sharp rectangular outline. Yaw is not directly recoverable from a circular contour alone; the surrounding rectangular port body must be used.
- Trial 3 uses `sfp_sc_cable_reversed`: the SC plug (larger, squarer body) is in the gripper. The free SFP module end dangles and may enter the camera FOV.
- Sample config Trial 3 board yaw is `3.0 rad` (≈172°), effectively still facing the robot — approach geometry is similar to Trials 1/2.

---

## 4. Plug Tip Visibility at Task Start

**Yes — the plug tip is very likely visible in at least one camera.**

- From `sample_config.yaml`, the nominal grasp offset places the plug tip at approximately `[0, 0.015, 0.041–0.043]` m from gripper TCP — i.e., ~40 mm below and 15 mm lateral to TCP.
- Since all cameras point steeply downward toward TCP, the tip falls within all three cameras' FOVs at close range.
- Occlusion risk: the Robotiq Hand-E body is centered at TCP; the plug protrudes below it. The cable body may drape across the field. The ±93 mm lateral offset of left/right cameras means at least one side camera should see around the gripper.
- This must be verified in sim (see Blockers section).

---

## 5. Feasible Detection Approaches

**Ranked by prototyping speed:**

1. **Classical CV + CameraInfo back-projection** — Fastest to prototype. SFP: Canny edges + rectangular contour filter on metallic cage. SC: Hough circle transform on ferrule. Use `CameraInfo` K matrix to project pixel centroid to 3D ray; depth from arm kinematics (known TCP height above board from `/tf`). Plug tip: known from `gripper_offset` config + current TCP pose.

2. **Left/right stereo depth** — 186 mm baseline stereo pair with known extrinsics (from URDF). Standard SGBM block matching or semi-global matching gives sparse depth map. Combine with edge detection to anchor features on low-texture connector surfaces. Removes the fixed-depth assumption.

3. **Learned keypoint detection** — Train a lightweight CNN (heatmap output) on rendered sim images. Labels are free: `ground_truth:=true` exposes `task_board/{module}/{port}_link` and `{cable}/{plug}_link` TF frames that can auto-label every training frame. Required for generalization and eventual sim-to-real transfer.

4. **Monocular depth / focus** — Low priority given stereo is already available.

---

## 6. What CheatCode Does — Vision System Must Replicate

Source: `/home/ataub/Repos/aic_v2/aic_example_policies/aic_example_policies/ros/CheatCode.py`

CheatCode uses `ground_truth:=true` TF frames for all localization. A vision policy must produce equivalent estimates:

| CheatCode TF lookup | Vision equivalent |
|---|---|
| `task_board/{module}/{port}_link` → port XYZ + quaternion in `base_link` | Detect port centroid + orientation in image; back-project to 3D via CameraInfo + depth |
| `{cable}/{plug}_link` → plug tip XYZ in `base_link` | Detect plug tip in image; back-project; or compute from gripper TCP + known gripper_offset |
| `q_diff = q_port ⊗ q_plug_inv` — rotation error between port and plug | Estimate angular misalignment from visual alignment or port axis orientation |
| PI integrator on `(port_xy − plug_tip_xy)` | Same; feed estimated XY error from vision into identical control loop |
| 0.5 mm/step Z descent with `z_offset` from port frame | Unchanged; FTS handles contact detection |

The vision system's critical outputs: **port centroid XY ± 2–3 mm in base_link**, **port yaw orientation**, and **plug tip XY in base_link**. The PI integrator in CheatCode can absorb some detection noise, which is favorable.

---

## 7. Recommended First Prototype for Day 11

**Single-camera classical detector on `/center_camera/image` → port XY via CameraInfo ray + TCP-height depth assumption.**

Steps:
1. Subscribe to `/center_camera/image` and `/center_camera/camera_info`.
2. For SFP: Canny + rectangular contour filter → SFP cage bounding box centroid.
3. For SC: Hough circle transform → SC ferrule center.
4. Project centroid pixel through K matrix as a 3D ray; intersect with estimated board height plane (from `/tf` TCP Z + known board Z offset from task config).
5. Output `geometry_msgs/PoseStamped` for port center in `base_link`.
6. Compute plug tip estimate from `/tf` `gripper/tcp` + hardcoded `gripper_offset`.
7. Drop these into a modified `insert_cable` replacing CheatCode's TF lookups.

**Rationale:** No training data needed; works day one in sim; camera pose from URDF is already correct; provides a runnable closed-loop baseline. Stereo depth and learned detection are additive improvements for Day 12+.

---

## 8. Blockers / Unknowns — Must Verify in Sim

| Blocker | How to resolve |
|---|---|
| **Gripper occlusion of plug tip** | Launch with `attach_cable_to_gripper:=true ground_truth:=true`, view all three camera feeds — which camera has clearest plug-tip view? |
| **Actual port pixel size at start pose** | At home joint config (`-0.1597, -1.3542, -1.6648, -1.6933, 1.571, 1.411`), how many pixels does the SFP cage / SC ferrule subtend? Need ≥20–30 px for reliable classical CV. |
| **Sim lighting contrast** | Are SFP cage edges and SC ferrule actually high-contrast in rendered images, or washed out by ambient lighting settings in `aic.sdf`? |
| **Camera extrinsic accuracy** | Verify URDF joint origins survive URDF → SDF conversion without rounding error; cross-check against live `/tf_static` in sim. |
| **SC port yaw detectability** | Circular ferrule alone gives no yaw. Verify that the rectangular plastic housing body surrounding the SC port is visible and non-symmetric enough to extract orientation. |
| **Cable drape / free-end occlusion** | Dangling free end of cable may swing into camera FOV and occlude the target port. Observe in sim. |
| **Near-clip constraint** | Camera near-clip is 0.07 m. If any camera is <7 cm from the port at task start, that camera is blind to the port at that distance. Verify stand-off distance for all three cameras at the start pose. |
| **Stereo rectification baseline** | Confirm left + right cameras share identical pitch in actual SDF output (not just URDF nominal) — floating-point accumulation through xacro expansion could offset one camera's pitch. |

---

**Key files referenced:**
- `docs/aic_interfaces.md` — topic list, message types
- `aic_interfaces/aic_model_interfaces/msg/Observation.msg` — image fields in observation bundle
- `aic_description/urdf/ur_gz.urdf.xacro` — camera joint origins, mount offset
- `aic_assets/models/Basler Camera/basler_camera_macro.xacro` — resolution, FOV, update rate
- `docs/task_board_description.md` — port geometry, rail randomization limits
- `docs/qualification_phase.md` — trial start conditions, SC vs SFP differences
- `aic_engine/config/sample_config.yaml` — gripper_offset, trial configs
- `aic_example_policies/aic_example_policies/ros/CheatCode.py` — ground-truth TF usage pattern
