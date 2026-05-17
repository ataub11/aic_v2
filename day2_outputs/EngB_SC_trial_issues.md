# Eng B — SC Trial Issues & Sim Session Plan
**Day 2 (2026-05-10) | Role: Insertion — SC / Camera**

---

## Section 1 — SC Trial Failure Modes in ANT v1 (with line references)

### 1.1 Search Radius Mismatch

**What the code says:** `SEARCH_HALF_SIDE_SC_M = 0.010` — a ±10 mm half-side grid (ANT.py line 45), giving a 21×21 mm scan footprint.

**What the trial requires:** `sample_config.yaml` line 52–53 shows `sc_rail.min_translation: -0.06, max_translation: 0.055` — i.e., the SC port can be anywhere across a 115 mm span. The board itself also has a randomized yaw. Eng D's design doc §2.1 quantifies the compound uncertainty at **up to ~100 mm total XY error in `base_link`** from board yaw + rail translation. The ±10 mm grid covers only the innermost 20% of that range.

**Quantified gap:** At the worst-case Trial 3 configuration (`sc_rail_1 translation = -0.055`, board yaw = 3.0 rad from sample_config line 254/274), the port center can be 55+ mm offset along the rail from the ANT start XY. The grid would miss the port entirely by ~45 mm. Even the full evaluation envelope (±60/55 mm rail) means a ±10 mm grid has less than a 20% XY coverage probability if the robot start XY is not pre-aligned by vision.

The comment in ANT.py line 11 explicitly acknowledges this: "SC trial: search half-side expanded to 10 mm (Eng B: 5 mm too small for ±55 mm rail). Full fix requires vision (v2) — this is a best-effort floor for Day 1."

### 1.2 Yaw Correction Absent

**What CheatCode does (lines 82–117):** `calc_gripper_pose()` computes the quaternion error between the port frame (`q_port` from `task_board/{module}/{port}_link` TF) and the current plug tip frame (`q_plug` from `{cable}/{plug}_link` TF), forms `q_diff = q_port ⊗ q_plug_inv`, and applies this rotation correction to the gripper quaternion before every command. The correction is applied with a slerp fraction that ramps from 0→1 over 100 steps (5 s) during the approach. This actively aligns the plug axis to the port normal throughout descent.

**What ANT does:** ANT captures the initial gripper orientation (`ox, oy, oz, ow`) from `obs.controller_state.tcp_pose` at line 151 and holds it constant throughout all phases (lines 168, 189, 224, 231). No yaw correction is ever applied.

**Impact for SC:** The SC plug has a rectangular ferrule aperture that is sensitive to rotational misalignment around the insertion axis (yaw). The SC port can have an orientation randomization (Trial 1/2 sc_rail_0 has `yaw: 0.1` in sample_config lines 90/184). Even a modest yaw mismatch (0.04 rad from the nominal grasp variation stated in qualification_phase.md §1) will displace the plug tip ~1.7 mm laterally (at 42 mm plug length), comparable to the SC ferrule radius. Without yaw correction, ANT relies entirely on the grid scan's force-dip to find the port despite angular misalignment — which will fail if the plug nose is cocked against a rim rather than co-axial with the ferrule.

### 1.3 Insertion Depth Cap

**ANT code (line 40):** `MAX_INSERT_M_SC = 0.015` — 15 mm maximum Z travel during Phase 3.

**CheatCode reference (line 240):** `if z_offset < -0.015: break` — also 15 mm, consistent.

**Risk:** This is probably correct for sim, but the cap is applied as an absolute Z-travel counter from `contact_z` (Phase 3, lines 218–226), not from a verified port-entry Z. If ANT descends to `contact_z` on a rim or partial-contact rather than the true port floor, the 15 mm budget starts counting from the wrong reference, and the plug may stop 5–10 mm short of full engagement or stall against structure. CheatCode avoids this because it uses the port TF frame as the reference origin, not the first force-contact point.

### 1.4 Dangling SFP End False-Contact Risk

**Trial 3 setup:** `cable_type = "sfp_sc_cable_reversed"` (sample_config line 316). The SC plug is in the gripper; the opposite end (SFP module) is free and dangling. The SFP module is physically larger and heavier than typical cable slack, so it can swing and contact the task board or port housing during the approach or grid scan.

**ANT's detection logic (lines 195–208):** The force-dip scan uses `fz < FORCE_IN_PORT_N` (1.0 N) to declare port found, and `fz > FORCE_RIM_ABORT_N` (6.0 N) for rim abort. A dangling SFP end landing on the board surface during the scan could excite the cable and cause a transient Fz drop at a random XY position, triggering a false port-found event. Alternatively, if the free end tangles with the task board edge, it could create a persistent low-force contact that keeps `fz` below the 1.0 N threshold throughout the grid, causing a port-found false positive at the first grid cell evaluated after contact.

ANT has no cable-state monitoring. CheatCode sidesteps this entirely because it drives the plug directly to the ground-truth port TF without any force-dip scan.

### 1.5 Grid Scan Time Budget

**Grid dimensions for SC:** ±10 mm half-side, 1 mm step → (21×21 - 1) = 440 cells. At `SEARCH_STEP_PERIOD_S = 0.1 s` (line 47), the full grid takes 44 s plus 2×retract cycles for each rim contact. With `TIME_LIMIT_MARGIN_S = 10 s` reserved and `task.time_limit = 180 s` (sample_config line 326), the usable window is ~170 s. The grid alone is 26% of that budget — before accounting for descent, insertion, and hold phases. If the port is near the grid boundary (i.e., the exact scenario where the limited grid fails), ANT will exhaust the grid without finding the port and then incorrectly attempt insertion at center position `(sx, sy)` (line 213), which in Trial 3 is the robot start XY, not the port.

**No vision pre-alignment:** Because ANT has no vision, it cannot narrow the search to the correct half of the rail before descending. A vision-informed start XY could reduce the grid from 440 cells to ~25 cells (±5 mm residual search around a vision estimate), cutting Phase 2 from 44 s to ~2.5 s.

### 1.6 Force Threshold Symmetry Assumption

**ANT (line 102–109):** `_fz()`, `_fx()`, `_fy()` all use `abs()`. This discards the sign of the wrist wrench, which would otherwise encode whether the plug is pushing up (contact from below/rim) vs. down (plug weight + approach). CheatCode does not apply a blind abs() — it uses the full signed wrench from the TF-aware impedance loop. For SC, where the ferrule's spring-loaded retention clip may produce a characteristic Fz dip + snap at engagement, sign-sensitive monitoring would be more robust.

---

## Section 2 — Sim Session Checklist

### 2.1 Launch Command (Trial 3, ground_truth:=true)

```bash
ros2 launch aic_bringup aic_gz_bringup.launch.py \
  ground_truth:=true \
  start_aic_engine:=true \
  spawn_task_board:=true \
  spawn_cable:=true \
  attach_cable_to_gripper:=true \
  cable_type:=sfp_sc_cable_reversed \
  task_board_x:=0.17 \
  task_board_y:=0.0 \
  task_board_z:=1.14 \
  task_board_yaw:=3.0 \
  aic_engine_config_file:=$(ros2 pkg prefix aic_engine)/share/aic_engine/config/sample_config.yaml \
  gazebo_gui:=true \
  launch_rviz:=true
```

The engine will load all three trials from sample_config.yaml sequentially. To isolate Trial 3, either comment out trial_1 and trial_2 in a local copy of the config, or wait for the engine to sequence through the first two trials automatically.

**CheatCode policy (for reference run with ground truth):**
```bash
# In a second terminal after the launch is stable:
ros2 run aic_example_policies cheat_code
```

### 2.2 What to Observe in Each Camera Feed

Subscribe and display all three feeds simultaneously. In RViz, add `Image` displays for each topic. In a terminal:

```bash
# Terminal A — center camera
ros2 run image_view image_view --ros-args -r image:=/center_camera/image

# Terminal B — left camera
ros2 run image_view image_view --ros-args -r image:=/left_camera/image

# Terminal C — right camera
ros2 run image_view image_view --ros-args -r image:=/right_camera/image
```

**Center camera (`/center_camera/image`):**
- Verify the SC port body is visible and not occluded by the task board frame or other mounts.
- Note whether the rectangular SC port housing is visible enough to distinguish orientation (the ferrule alone is circular and gives no yaw).
- Observe the dangling SFP module end: which direction does it swing? Does it enter the center camera FOV and partially occlude the SC port?
- Count pixels subtended by the SC ferrule aperture at the Trial 3 start pose — need ≥20–30 px for classical Hough circle detection.

**Left camera (`/left_camera/image`):**
- Baseline check: is the SC port visible from the left-side stereo camera? This matters for triangulation depth estimation.
- Observe the SC plug tip in the gripper — is the plug face visible without gripper body occlusion from this angle?
- Note whether the dangling SFP end enters this FOV.

**Right camera (`/right_camera/image`):**
- Mirror check of the left camera observations. The right camera is at +93 mm X offset from center (vs. −93 mm for left), meaning it views from the opposite lateral flank.
- Verify at least one of left/right has a clear, unoccluded view of the plug tip for grasp calibration triangulation (Eng C Day 11 plan).

### 2.3 The Three Questions That Must Be Answered

**Q1 — Pixel size of the SC ferrule:**
Measure the diameter of the SC ferrule circle in pixels in the center camera image at the Trial 3 start pose. The ferrule is nominally ~10.8 mm outer diameter (Eng C/D design doc §1.5). A measured pixel size under 20 px means classical Hough circle detection is unreliable and a template-based approach or learned detector is required for Day 11.

**Q2 — Occlusion of the SC port by the dangling SFP end:**
With `attach_cable_to_gripper:=true` and `cable_type:=sfp_sc_cable_reversed`, observe whether the free SFP module swings into any camera's line of sight to the SC port. Specifically: does it occlude the SC port body during the static start pose? Does it swing into view during the CheatCode approach trajectory? Record which camera is most affected and whether the occlusion is partial or total.

**Q3 — False-contact risk from the dangling SFP end:**
Echo the wrist wrench topic during the CheatCode trial and note if any Fz transients occur that are not caused by the SC plug contacting the board:

```bash
ros2 topic echo /fts_broadcaster/wrench --no-arr | grep -E "force|z:"
```

If Fz exceeds 1.0 N (ANT's `FORCE_IN_PORT_N` threshold) at any point before the SC plug reaches the port, record the event and the simultaneous pose from TF — that is a confirmed false-contact scenario.

### 2.4 How to Record Observations

**RViz topics to add (use the aic.rviz config as the base, then add):**
- `Image` display → topic `/center_camera/image`
- `Image` display → topic `/left_camera/image`
- `Image` display → topic `/right_camera/image`
- `WrenchStamped` display → topic `/fts_broadcaster/wrench`
- `TF` display (already present) — expand tree to confirm `task_board/sc_port_1/sc_port_base_link` is being published when `ground_truth:=true`

**ROS 2 topic echo commands:**

```bash
# Wrist wrench — watch for unexpected spikes
ros2 topic echo /fts_broadcaster/wrench

# Ground-truth port pose (confirm frame is present)
ros2 topic echo /scoring/tf --field transforms[0].header.frame_id

# SC port and plug tip TF lookup (run during trial)
ros2 run tf2_ros tf2_echo base_link task_board/sc_port_1/sc_port_base_link
ros2 run tf2_ros tf2_echo base_link cable_1/sc_tip_link

# Controller state (TCP pose during trial)
ros2 topic echo /aic_controller/controller_state

# Insertion event (watch for completion signal)
ros2 topic echo /scoring/insertion_event
```

**To capture a ROS bag for post-analysis:**
```bash
ros2 bag record \
  /center_camera/image \
  /left_camera/image \
  /right_camera/image \
  /fts_broadcaster/wrench \
  /aic_controller/controller_state \
  /aic_controller/pose_commands \
  /scoring/tf \
  /tf \
  /tf_static \
  /scoring/insertion_event \
  -o /home/ataub/Repos/aic_v2/day2_outputs/trial3_gt_bag
```

---

## Section 3 — v2 SC Strategy

### 3.1 Minimum Viable SC Detection for Day 11

Based on the camera recon report (`day1_outputs/EngB_camera_recon.md`) findings:

**The fundamental blocker for SC is XY uncertainty of up to ~100 mm** (rail ±60/55 mm + board yaw propagation). ANT's 10 mm blind grid cannot close that gap. The minimum viable approach is:

1. **SC port centroid detection in center camera → 3D localization.**
   Use Hough circle transform on the grayscale center image to find the SC ferrule (circular, ~10.8 mm dia). If pixel size is ≥20 px (verify in sim per Q1 above): standard `cv2.HoughCircles` with radius range computed from the known physical size and approximate TCP-to-board distance. If pixel size is <20 px: fall back to a rectangular-contour search on the surrounding SC port plastic housing body instead of the ferrule circle.

2. **3D ray back-projection using CameraInfo.**
   Project the detected pixel centroid through the center camera `K` matrix as a ray. Intersect with the board surface plane. Board Z is known from the task config (z=1.14 m in Trial 3) and the board is effectively horizontal. This gives XY in `base_link` with accuracy limited by the depth assumption — acceptable for the initial approach to within ~3–5 mm, after which visual servo closes the residual.

3. **Replace ANT Phase 1 start XY with the vision estimate before descent.**
   Instead of descending from `(sx, sy)` = the robot start XY, move TCP laterally to the vision-estimated port XY (with plug 15–20 mm above the board) before initiating Z descent. This collapses the Phase 2 search grid from 440 cells to ≤25 cells (±5 mm residual after visual servo), reducing search time from 44 s to ~2.5 s.

4. **Yaw alignment from SC port housing orientation (not ferrule).**
   The circular ferrule gives no yaw information. Request from Eng D a rectangular-contour fit on the SC port housing body to extract the port-normal direction in the image. Apply a wrist rotation to align the SC plug face axis with the detected port normal before descent — mirroring CheatCode's `q_diff` correction.

### 3.2 SC vs. SFP Differentiation — What ANT Already Does Correctly

ANT.py lines 72–74 correctly identifies the plug type via `_is_sc()` checking `"SC" in task.plug_name.upper()`. The SC-specific search radius and insertion cap are already branched at lines 139–140. The SC-specific gripper_offset (`z: 0.04045` vs SFP `z: 0.04245`, sample_config lines 309/132) is provided by the task config automatically. The v2 vision layer must preserve this branching and add two SC-only behaviors: port geometry selection (circle vs. rectangle) and yaw correction.

### 3.3 What Is Needed from Eng C/D (vision_utils)

The following specific outputs are required from Eng C/D's `vision_utils` module, with SC-specific behavior called out explicitly:

| Function needed | SFP behavior | SC behavior | Why SC is different |
|---|---|---|---|
| `detect_port_centroid(image, port_type)` | Canny + rectangular contour filter on metallic SFP cage; returns pixel (u, v) | Hough circle on ferrule if ≥20 px diameter; else rectangular contour on port housing body; returns pixel (u, v) | SC ferrule is circular; no rectangular outline at the aperture itself |
| `estimate_port_yaw(image, port_type, centroid_uv)` | SFP_PORT_0/1 pixel separation vector → card yaw; or port face foreshortening | Oriented bounding-box fit on SC port housing rectangle → port-normal direction | Circular ferrule gives no yaw; housing rectangle is the only yaw cue |
| `backproject_to_3d(camera_info, uv, z_world)` | Shared; z_world from TCP TF + known board Z offset | Shared | Same math; port_type selects which known physical size to use for cross-check |
| `detect_plug_tip(image, plug_type)` | SFP module face (smaller, metallic rectangular) | SC plug face (larger, squarer body, plastic) | Different template and size parameters; SC plug body is distinctly larger |

**The SC-specific ask for Day 11:** At minimum, `detect_port_centroid` must correctly branch on `plug_type == "sc"` and use the ferrule circle detector (or housing rectangle fallback). The `estimate_port_yaw` SC branch does not need to be perfect on Day 11 — even a coarse ±5° yaw estimate halves the insertion force from misalignment vs. no correction at all. The Day 12 target is <0.01 rad (Eng C/D design doc §1.5).

**Specific interface request to Eng C/D:** Expose `port_type: str` as a parameter to all detector functions (matching the `task.port_type` field available in ANT's `insert_cable()` — sample_config line 323 sets `port_type: "sc"` for Trial 3). This allows ANT v2's single call path to branch cleanly without duplicating detection logic.

### 3.4 Risk Register for Day 11 SC

| Risk | Severity | Mitigation |
|---|---|---|
| SC ferrule pixel size <20 px at start pose | High — blocks Hough circle | Use housing rectangle fallback; verify in sim session (Q1) |
| Dangling SFP end occludes SC port in center camera | High — no detection possible | Use left or right camera as primary if center is occluded; verify in sim (Q2) |
| Dangling SFP end triggers false Fz contact in grid scan | Medium — false port-found | Raise `FORCE_IN_PORT_N` from 1.0 N to 1.5 N for SC only; requires ANT v2 SC-specific threshold constant |
| Vision estimate > 5 mm error → visual servo won't converge in 5 iterations | Medium | Fall back to ANT v1 blind grid centered on vision estimate; add logging so we know when fallback fires |
| SC port yaw mismatch causes plug to wedge on ferrule rim | Medium | Apply Eng D yaw estimate; if not available, limit Z insertion force to 4.0 N (below `FORCE_RIM_ABORT_N`) and issue a micro-retract on Fx/Fy spike |

---

**Files referenced:**
- `/home/ataub/Repos/aic_v2/aic_example_policies/aic_example_policies/ros/ANT.py`
- `/home/ataub/Repos/aic_v2/aic_example_policies/aic_example_policies/ros/CheatCode.py`
- `/home/ataub/Repos/aic_v2/aic_engine/config/sample_config.yaml`
- `/home/ataub/Repos/aic_v2/docs/qualification_phase.md`
- `/home/ataub/Repos/aic_v2/aic_description/urdf/ur_gz.urdf.xacro`
- `/home/ataub/Repos/aic_v2/aic_bringup/launch/aic_gz_bringup.launch.py`
- `/home/ataub/Repos/aic_v2/day1_outputs/EngB_camera_recon.md`
- `/home/ataub/Repos/aic_v2/day1_outputs/EngCD_design_doc.md`
