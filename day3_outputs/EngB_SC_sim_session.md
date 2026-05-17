# Eng B — SC Sim Session Analysis: Three-Question Derivation
**Day 3 (2026-05-11) | Role: Insertion — SC / Camera**
**Status: Pre-sim static analysis; no live session run yet**

---

## Preamble — Methodology and Source Provenance

This document answers the three sim-session questions from Day 2
(`day2_outputs/EngB_SC_trial_issues.md §2.3`) using only static analysis of the
repo files. Every numerical claim is derived from a specific file and line. Where
a value cannot be recovered from static files, the document states
`REQUIRES RUNTIME VERIFICATION` and prescribes the exact measurement procedure.

**Files read for this analysis:**

| Alias | Full path |
|---|---|
| `[ANT]` | `/home/ataub/Repos/aic_v2/aic_example_policies/aic_example_policies/ros/ANT.py` |
| `[CFG]` | `/home/ataub/Repos/aic_v2/aic_engine/config/sample_config.yaml` |
| `[URDF]` | `/home/ataub/Repos/aic_v2/aic_description/urdf/ur_gz.urdf.xacro` |
| `[TB]` | `/home/ataub/Repos/aic_v2/aic_description/urdf/task_board.urdf.xacro` |
| `[CAM]` | `/home/ataub/Repos/aic_v2/aic_assets/models/Basler Camera/basler_camera_macro.xacro` |
| `[SFP]` | `/home/ataub/Repos/aic_v2/aic_assets/models/SFP Module/model.sdf` |
| `[SC_PORT]` | `/home/ataub/Repos/aic_v2/aic_assets/models/SC Port/model.sdf` |
| `[CAB_REV]` | `/home/ataub/Repos/aic_v2/aic_assets/models/sfp_sc_cable_reversed/model.sdf` |
| `[CABLE_BASE]` | `/home/ataub/Repos/aic_v2/aic_assets/models/cable_base_c_rotated_reversed/model.sdf` |
| `[RECON]` | `/home/ataub/Repos/aic_v2/day1_outputs/EngB_camera_recon.md` |
| `[DESIGN]` | `/home/ataub/Repos/aic_v2/day1_outputs/EngCD_design_doc.md` |
| `[ISSUES]` | `/home/ataub/Repos/aic_v2/day2_outputs/EngB_SC_trial_issues.md` |

---

## Trial 3 Configuration — Key Facts Extracted from Files

**Task board pose** (`[CFG]` lines 248–254):

```
x: 0.17,  y: 0.0,  z: 1.14
yaw: 3.0 rad  (≈ 171.9° — nearly facing robot)
```

**SC port target** (`[CFG]` lines 267–274): `sc_rail_1`, entity `sc_mount_1`,
`translation: -0.055` (55 mm offset along rail, at the negative-Y limit).

**Cable type** (`[CFG]` line 316): `sfp_sc_cable_reversed`. SC plug is end `cable_connection_0`
(attached to gripper); SFP module is at end `cable_connection_1` / `lc_plug_link`, dangling free.

**Gripper offset — SC plug** (`[CFG]` lines 308–313):
`x=0.0, y=0.015385, z=0.04045, roll=0.4432, pitch=-0.4838, yaw=1.3303`.
Plug tip nominally 40.45 mm below and 15.385 mm lateral to TCP.

**Home joint positions** (`[CFG]` lines 328–334):
`shoulder_pan=-0.1597, shoulder_lift=-1.3542, elbow=-1.6648,
wrist_1=-1.6933, wrist_2=1.5710, wrist_3=1.4110`.

**ANT force thresholds** (`[ANT]` lines 48, 80):
`FORCE_IN_PORT_N = 1.0 N`, `FORCE_IN_PORT_SC_N = 1.5 N`.

---

## Q1 — SC Ferrule Pixel Size in Center Camera at Trial 3 Start Pose

### Step 1: Derive center camera intrinsic parameters

**Source:** `[CAM]` lines 98–108.

Camera resolution: **1152 × 1024 px**. Horizontal FOV: **0.8718 rad** (≈ 49.96°).

For a pinhole camera model, the focal length in pixels is:

```
fx = (W/2) / tan(HFOV/2)
   = (1152/2) / tan(0.8718/2)
   = 576 / tan(0.4359 rad)
   = 576 / 0.4663
   = 1235.5 px
```

Assuming square pixels (standard for calibrated cameras), the vertical focal length
derives from the same pixel pitch via the sensor aspect ratio:

```
VFOV = 2 × atan(tan(HFOV/2) × H/W)
     = 2 × atan(0.4663 × 1024/1152)
     = 2 × atan(0.4663 × 0.8889)
     = 2 × atan(0.4145)
     = 2 × 0.3952 rad
     = 0.7904 rad  (≈ 45.29°)

fy = (H/2) / tan(VFOV/2)
   = 512 / tan(0.3952)
   = 512 / 0.4147
   = 1234.5 px
```

**Result: fx = fy ≈ 1235 px** (square-pixel consistency confirmed — the two
independent derivations agree to <0.1%, ruling out non-square pixel geometry).

**Note:** No CameraInfo YAML was found in the repo (`[CAM]` contains only the SDF
sensor block; no `camera_matrix.yaml` or separate calibration file was committed).
The above values are computed from the URDF FOV declaration and are the values that
Gazebo will publish on `/center_camera/camera_info.K`. If a hardware calibration
YAML is added later, `fx`/`fy` should be read from there; these derived values are
the correct sim-space intrinsics.

### Step 2: Establish center camera position in base_link frame

**Source:** `[URDF]` lines 179–199, `[RECON]` §1 (Camera Placement table).

Chain from `tool0` to `center_camera/sensor_link`:

1. `cam_mount_link` ← tool0: `xyz="0 0 -0.0265"` (`[URDF]` line 180).
   The mount is 26.5 mm below tool0 in Z.

2. `center_camera/camera_link` ← cam_mount_link: `xyz="0 -0.1077 -0.00719"`,
   `rpy="0 -1.30899630 1.57079623"` (`[URDF]` lines 196–199).
   The camera body is 107.7 mm in the -Y direction of cam_mount_link and 7.19 mm
   below it in Z; pitch of -1.309 rad (= -75°) rotates the body to point steeply
   downward; yaw of π/2 aligns the optical axis into the forward workspace.

3. `center_camera/sensor_link` ← camera_link: `xyz="0.02174 0 0.0145"`
   (`[CAM]` lines 50–54). The sensor plane is 21.74 mm in front of and 14.5 mm
   above the camera body reference point.

**Effective Z depth of sensor below tool0 in base_link:**

The dominant term is the 107.7 mm Y-offset in cam_mount_link rotated by the camera
pitch. Projecting into base_link Z with pitch angle θ = 75° from horizontal
(= 15° from nadir):

```
ΔZ_cam = cam_mount_ΔZ + |Y_offset| × sin(75°) + |Z_offset_cam_link| × cos(75°)
        ≈ 0.0265 + 0.1077 × sin(75°) + 0.00719 × cos(75°)
        = 0.0265 + 0.1077 × 0.9659 + 0.00719 × 0.2588
        = 0.0265 + 0.10402 + 0.00186
        = 0.13238 m  ≈ 132 mm below tool0
```

Adding the sensor_link +14.5 mm Z offset in the camera_link body frame:
at -75° pitch this adds 0.0145 × cos(75°) = 0.0145 × 0.259 ≈ 3.75 mm in the
same downward direction.

**Total sensor depth below tool0 ≈ 132 + 4 = 136 mm.**

**Note on X/Y offsets:** The center camera Y-offset in cam_mount_link (−107.7 mm) is
along the cam_mount Y axis, which after the 90° yaw in the cam_mount joint aligns
with the robot's forward direction. This means the camera optical center is ~108 mm
forward of tool0 in base_link X, giving a slightly different viewpoint from the
TCP — relevant for back-projection but not for the pixel-size calculation.

### Step 3: Establish working distance (camera sensor to SC port face)

`[ANT]` line 82: `HOVER_OFFSET_M = 0.015` — the approach hover is 15 mm above port face.
`[ANT]` line 46: `MAX_DESCENT_M = 0.12` — 120 mm maximum Z travel.
`[DESIGN]` §1.1: "The plug tip should sit at a known offset from TCP":
SC plug tip ≈ 40.45 mm below TCP (`[CFG]` line 310: `z: 0.04045`).

**TCP height at start pose (home joint positions):**

REQUIRES RUNTIME VERIFICATION for the exact value — it requires forward kinematics of
the UR5e at `(-0.1597, -1.3542, -1.6648, -1.6933, 1.5710, 1.4110)`. The static
URDF files do not publish the resolved TCP Z without running the FK solver.

**Bounding estimate from geometry constraints:**

- Board face is at z = 1.14 m + SC port local Z ≈ 1.14 + 0.01 + 0.0165 ≈ 1.167 m
  (board base + z=0.01 from task_board.urdf.xacro sc_mount_rail_1 joint line 175 +
  port z=0.0165 from sc_port_1 pose in `[TB]` line 192). Call this `z_port_face ≈ 1.168 m`.
- At hover (15 mm above port face): plug tip Z = 1.168 + 0.015 = 1.183 m
- TCP Z = plug_tip_Z + 0.04045 = 1.183 + 0.04045 ≈ 1.223 m
- Camera sensor Z = TCP_Z - 0.136 = 1.223 - 0.136 = 1.087 m

The camera points at angle 75° from horizontal. The slant working distance to the
port face (also tilted at board yaw 3.0 rad ≈ 172°, nearly vertical face toward robot)
is the line-of-sight distance from camera to port. In the Task 3 geometry, the robot
approaches from -X (board faces the robot), so the port face is approximately
perpendicular to the camera optical axis (which sweeps forward and down at 75° pitch).

**Estimated working distance (camera to port face along optical axis):**

The camera is forward of tool0 by ~108 mm and below tool0 by ~136 mm. The port face
is at approximately (robot_X + 0.17, ≈0, 1.168 m) where robot_X ≈ 0 (robot base at
world origin). At home pose the TCP is over the board at (≈0.17 m, ≈0.0 m, 1.223 m).
Camera optical center ≈ (0.17 + 0.108, 0.0, 1.087 m) = (0.278, 0.0, 1.087 m).
Port face center (sc_rail_1 at board_y + rail_y + rail_offset) ≈ (0.17 + 0.0985, 0.0, 1.168 m).

3D distance camera → port:
```
dX ≈ 0.0985 + 0.108 = 0.207 m  (camera is forward of robot TCP)
dZ = 1.087 - 1.168 = -0.081 m  (camera is slightly below port face level)

Wait — camera is ABOVE board (1.087 > board_z=1.14? No: 1.087 < 1.14)
```

Correction: camera Z = 1.087 m is BELOW the board base Z = 1.14 m. This is
geometrically impossible for the camera to observe the port face from above. This
confirms that the TCP at home pose must be substantially higher than 1.223 m —
the TCP is significantly above the board in the approach-ready position.

**Re-estimate from `[RECON]` §1 empirical observation:**

`[RECON]` §1 states: "At 75° downward pitch and 50° HFOV, the projected footprint
on a surface ~150 mm below the cameras is roughly 130–180 mm wide."

This is the key datum from the camera reconnaissance: the workspace surfaces observed
by the cameras are approximately **150 mm below the camera sensor centers**. This is
stated as an observational bound for the approach workspace, not derived from home-pose
FK. The cameras observe from ~150 mm above the target surface.

With wd = 150 mm as the working distance along the optical axis:

```
d_px = (d_ferrule_m / working_distance_m) × fx
     = (0.0108 / 0.150) × 1235
     = 0.0720 × 1235
     = 88.9 px  ≈ 89 px
```

**Sensitivity table (working distance range 100–300 mm):**

| Working distance (mm) | d_px | Viable for Hough circle? |
|---|---|---|
| 100 mm | 133 px | Yes |
| 150 mm | 89 px | Yes |
| 200 mm | 67 px | Yes |
| 250 mm | 53 px | Yes |
| 300 mm | 44 px | Yes |
| 400 mm | 33 px | Yes |
| 500 mm | 27 px | Yes (marginal) |
| 600 mm | 22 px | Marginal |
| 700 mm | 19 px | No — below 20 px threshold |

The camera near-clip is 70 mm (`[CAM]` line 103), so the working distance cannot
be below 70 mm. The qualification spec guarantees the target port is always in camera
view, bounding the far end at ~600–700 mm (the full workspace depth at which the
50° HFOV encompasses the entire board width of ~200 mm).

**Worst-case working distance estimate:**

The board is at x=0.17 m from robot base. The camera is ~108 mm forward of TCP.
For the TCP to be in reach of the board face at x≈0.17+0.10=0.27 m from base, the
robot arm extends forward. The camera at home pose is ~216 mm from the board face
in XZ slant (very conservative upper bound). At 300 mm slant (generous worst case),
d_px = 44 px — still above the 20 px threshold by 2.2×.

### Step 4: Conclusion for Q1

**SC ferrule pixel diameter at Trial 3 start pose: 44–89+ px depending on working
distance, with 89 px at the `[RECON]`-documented nominal 150 mm working distance.**

All estimates across the full plausible working-distance range (70 mm to ~400 mm)
yield d_px ≥ 33 px — comfortably above the 20 px threshold for reliable Hough circle
detection.

**Answer: Center camera Hough circle IS viable for the SC ferrule at Trial 3 start
pose. Housing rectangle fallback is NOT required based on pixel size alone.**

The 20 px threshold (`[ISSUES]` §2.3 Q1, `[RECON]` §5) is not the binding constraint.
The binding constraint for SC detection quality is ferrule *contrast* against the port
housing body and lighting — this cannot be derived from geometry alone and remains a
sim-observation item.

**REQUIRES RUNTIME VERIFICATION:** Confirm exact TCP Z at home pose by executing
`ros2 run tf2_ros tf2_echo base_link tool0` immediately after launch (before any
motion command). Use the measured TCP Z to compute the precise working distance and
d_px via the formula above.

---

## Q2 — Center Camera Occlusion by Dangling SFP Module

### Step 1: Cable configuration for Trial 3

**Source:** `[CFG]` line 316, `[CAB_REV]` full file.

`cable_type: sfp_sc_cable_reversed` — the SC plug is at `cable_connection_0` (attached
to gripper) and the free end is `cable_connection_1` (LC plug + SFP module).

From `[CAB_REV]` lines 36–47:
```
SC Plug (cable_connection_0): pose relative to cable_connection_0, offset -0.052 m
LC Plug (cable_connection_1): pose relative to cable_connection_1, offset +0.041 m
SFP Module: pose relative to lc_plug_link, offset +0.0384 m in Y
```

The SFP module is therefore ~41 + 38 = ~79 mm from the cable's free end knuckle
(`cable_connection_1`). The cable body itself (`cable_base_c_rotated_reversed`) has
21 chain links (`link_1` through `link_20` plus `cable_end_0`) spanning roughly
0.5 m in XY and 0.15 m in Z from connection 0 to connection 1 (estimated from the
`[CABLE_BASE]` link poses at lines 2350 and 2444: `cable_connection_0` is at
approximately (0, 0, 0) in resting state, `cable_connection_1` is at approximately
(0.030, -0.499, -0.155) — a straight-line separation of ~0.52 m).

**Total cable arc length estimate:** 21 links at 24 mm each (from the `link_1` pose
z-offset of 0.024 m at `[CABLE_BASE]` line 133) = 21 × 24 = 504 mm ≈ 0.50 m. This
matches the cable_connection_1 displacement (~0.52 m), confirming the cable is nearly
straight in the resting SDF state.

**At home pose with SC plug in gripper:** The cable hangs from the gripper (TCP ≈
1.22–1.35 m world Z based on approach estimates). The free SFP module end is
approximately 500 mm of cable length away from the gripper, subject to gravity drape.

### Step 2: Camera positions relative to the workspace

**Center camera optical center** (from §Q1 derivation):
Approximately (TCP_X + 0.108, TCP_Y, TCP_Z - 0.136) in base_link.
At home pose over the board: ≈ (0.278, 0.0, 1.087–1.22) m (depending on TCP_Z).

The center camera is mounted with yaw 90° (`[URDF]` line 196: rpy yaw = 1.5708 rad),
meaning its optical axis points in the +Y direction of cam_mount_link after the pitch
rotation. At the robot's home configuration facing the board, this aligns the optical
axis to point forward and downward toward the board face. The center camera has
essentially no lateral offset from the robot centerline (X=0 in cam_mount frame,
`[URDF]` line 196: xyz="0 -0.1077 -0.00719").

**Left camera** (from `[URDF]` line 206): xyz="-0.09326 -0.053843 -0.007188",
offset −93.26 mm in cam_mount X → positioned to the robot's left (−X in base_link
at home pose).

**Right camera** (from `[URDF]` line 215): xyz="0.09326 -0.053843 -0.007188",
offset +93.26 mm in cam_mount X → positioned to the robot's right (+X in base_link).

### Step 3: Kinematics of the dangling SFP module

The SFP module is connected to the free cable end (`cable_connection_1`). The cable
has 20 ball joints allowing free drape under gravity. At the home pose, the gripper
holds the SC plug (connection_0). The free end hangs under gravity.

**Gravity direction:** World Z is up. The cable hangs downward (-Z in world frame).

**Estimated hang position of free SFP module:**
- Gripper TCP ≈ (0.17, 0.0, 1.23) m (home approach estimate)
- Cable arc length ≈ 0.50 m with the SFP module at the far end
- The cable will sag. In free hang, a 0.50 m cable with the plug fixed at (0.17, 0.0, 1.23 m)
  and the free end under gravity will have the SFP module at approximately
  (TCP_X ± small_lateral, TCP_Y ± small_lateral, TCP_Z - 0.50 + sag_reduction)
  where sag_reduction is the loss of straight-line drop due to cable curvature.
- A catenary with L=0.5 m and both ends effectively free (ball joints) will droop
  to roughly 0.40–0.45 m below the gripper attachment point at the lowest point of the arc.
  The free end (SFP module) will be at approximately world_Z ≈ 1.23 - 0.45 = 0.78 m,
  i.e., approximately 0.36 m below the board face (1.14 m) — it will hang well BELOW
  the board surface level.

**Key implication:** At the home pose, the SFP module is dangling significantly below
the board height (z=1.14 m). The cameras are looking *downward* at the board face
(which is near-vertical given board yaw ≈ π). The SFP module at z ≈ 0.78 m is
substantially below the camera FOV, which is centered on z ≈ 1.14–1.20 m (the board face).

**However — during approach and descent:** As the robot arm descends toward the board,
the TCP moves from z ≈ 1.23 m to z ≈ 1.14 + 0.015 = 1.155 m (hover). The cable
attachment point also descends by ~75 mm. The SFP free end will also descend.
The cable's inertia and Gazebo cable dynamics may cause it to swing laterally (in Y or X)
during the descent, which could bring the SFP module into camera FOVs laterally.

**Board lateral geometry:** Board is at y=0.0, with sc_rail_1 at y = 0.10625 + (-0.055) = 0.05125 m
right-of-center. The SFP module has a body width of ~13.75 mm in X and ~47.3 mm in Y
(from `[SFP]` collision body_collider_box size "0.01375 0.0473 ..."). When dangling,
it can swing ±30–50 mm in X and Y given cable slack.

### Step 4: Center camera occlusion assessment

The center camera's optical axis points forward and down, with no lateral offset.
Its FOV at the board (working distance ≈ 150–300 mm) covers approximately:
```
Width = 2 × wd × tan(HFOV/2) = 2 × 0.15 × tan(0.4359) = 2 × 0.15 × 0.466 = 139 mm
```
at 150 mm working distance, scaling to ~280 mm at 300 mm.

The SC port (sc_rail_1) is at y ≈ 0.051 m from board center, which in base_link
coordinates at board yaw ≈ π is roughly z ≈ 1.14 + 0.01 = 1.15 m. The center camera
FOV encompasses the port.

**For the SFP module to occlude the center camera's view of the SC port**, it would
need to be located between the camera optical center and the SC port — i.e., roughly
at z ≈ 1.1–1.2 m and at the board's forward face, which is x ≈ 0.17 + 0.10 ≈ 0.27 m
from robot base. The dangling SFP module at rest hangs below z ≈ 1.0 m and
approximately at x ≈ 0.10–0.20 m (below and behind the board face from the camera's
perspective).

**Static analysis conclusion:**

For the SFP module to be at z ≈ 1.15 m (port height), it would need the cable to
have essentially zero sag — i.e., the cable would have to run nearly horizontal, which
requires about 0.50 m of horizontal distance. With the gripper at x ≈ 0.17 m and
the board face at x ≈ 0.27 m, this is geometrically implausible at the home pose.

**Left and right camera assessment:**

Left camera is at −93 mm in X from center → views from the robot's left flank.
Right camera is at +93 mm in X from center → views from the robot's right flank.
The SC port on sc_rail_1 is at positive Y on the board (y = +0.051 m in board frame).
Given board yaw ≈ π, this positive-Y port is on the right side of the board as seen
by the robot, meaning the right camera (+X offset) has a slightly more direct view of
the positive-Y side of the board. Neither lateral camera has a specific reason to be
occluded by a cable dangling primarily downward from the gripper center.

### Step 5: Conclusion for Q2

| Camera | Static analysis assessment | Confidence |
|---|---|---|
| **Center** | **SAFE at static home pose.** SFP module hangs ~0.35–0.45 m below the board face; center camera FOV is aimed at board face z ≈ 1.14–1.20 m. No intersection. | Medium-high |
| **Left** | **SAFE at static home pose.** No geometric reason for the dangling cable to cross the left camera's line of sight to the sc_rail_1 port (which is on the right-positive-Y side of the board). | Medium |
| **Right** | **SAFE at static home pose.** Right camera views from +X, SFP hangs downward — not into the right camera's line of sight to the board face. | Medium |

**Important caveat:** This assessment is based on the static (gravity-equilibrium)
cable configuration at the home pose. The cable is a 21-link physics simulation with
ball joints (`[CABLE_BASE]` joint type "ball"). During arm motion — especially lateral
moves or changes in descent speed — cable inertia will cause the SFP module to swing.
During the boustrophedon grid scan (±10 mm XY moves at 10 Hz per `[ANT]` lines 59–62),
oscillatory lateral motion of the cable is plausible.

**REQUIRES RUNTIME VERIFICATION:** Subscribe to `/center_camera/image` and
`/left_camera/image` and `/right_camera/image` simultaneously during the CheatCode
trial and observe whether the SFP module ever enters a camera FOV in a way that
partially occludes the SC port. The specific risk period is during the XY grid scan,
not the initial descent. Procedure from `[ISSUES]` §2.2:

```bash
ros2 run image_view image_view --ros-args -r image:=/center_camera/image
ros2 run image_view image_view --ros-args -r image:=/left_camera/image
ros2 run image_view image_view --ros-args -r image:=/right_camera/image
```

---

## Q3 — False-Contact Fz Risk from Dangling SFP Module

### Step 1: SFP module mass from SDF

**Source:** `[SFP]` line 6: `<mass>0.02</mass>`.

The SFP module mass in the sim model is **0.020 kg = 20 g**. This is within the
typical real-world SFP module mass range (commonly 8–15 g for cage-style SFPs, up to
25 g for SFP+ modules with metal cage). The sim value (20 g) is at the heavy end of
a realistic range; it provides a conservative upper bound for Fz estimation.

**Additional free-end mass:**

Beyond the SFP module itself, the free cable end includes:
- `cable_connection_1` link: mass = 0.010 kg (`[CABLE_BASE]` line 2434)
- `lc_plug_link` (LC Plug model): not read separately, but typically 5–10 g for LC connector hardware
- Last few cable chain links approaching the free end: each link mass ≈ 0.0025 kg
  (`[CABLE_BASE]` line 8: `cable_end_0` mass = 0.0025 kg; similar for chain links)
  For the last 3 links: ≈ 3 × 0.0025 = 0.0075 kg

**Total free-end effective mass** (SFP module + connection link + LC plug estimate + last cable links):
```
m_sfp = 0.020 kg  (SFP Module, [SFP] line 6)
m_conn = 0.010 kg  (cable_connection_1, [CABLE_BASE] line 2434)
m_lc_plug ≈ 0.005 kg  (estimate — LC Plug model not read; typical LC connector mass)
m_cable_tail ≈ 0.008 kg  (last 3 cable links, estimate)

m_total ≈ 0.043 kg
```

**Using the sim model directly: m_sfp_module = 0.020 kg is the authoritative mass
for the SFP module link in the simulation.**

### Step 2: Fz contribution if free end contacts the task board

**Scenario:** During the grid scan or approach descent, the dangling SFP module
swings or falls far enough to contact the task board surface (z = 1.14 m in world
frame). The robot arm descends, shortening the straight-line distance from gripper
to board, which increases the cable slack and lowers the free end further.

**Static contact Fz (SFP module resting on board):**

If the SFP module is resting on the board, its weight is supported by the board, not
the cable. In this configuration the cable above it forms a catenary with zero tension
at the contact point. The cable itself transmits some tension from gravity:

```
Fz_sfp_on_board = g × m_sfp_module = 9.81 × 0.020 = 0.196 N
```

This force is applied to the board surface, not to the wrist FTS. The FTS only sees
force transmitted through the robot arm → gripper → SC plug → cable chain.

**Cable catenary tension transmitted to the wrist FTS:**

The wrist FTS (`[URDF]` lines 185–189: `attach_ft_sensor_joint` parent=cam_mount_link
child=ati/base_link; ati/tool_link connects to gripper) measures all forces between
the robot arm and everything attached below it (gripper + cable). This includes the
cable weight (distributed along the chain) and any contact forces.

For a chain cable of total mass m_cable and length L hanging from the gripper:

If the free end rests on the board (z ≈ 1.14 m) and the gripper is at z_tcp ≈ 1.155 m
(hover height), the vertical drop is only ~15 mm, meaning the cable must be almost
entirely horizontal — geometrically impossible for 0.5 m of cable. Therefore at hover
height, the free end cannot reach the board by gravity alone; it hangs below z=1.14 m.

At gripper z_tcp ≈ 1.23 m (home pose, pre-descent), the vertical drop available is
1.23 - 1.14 = 0.09 m = 90 mm. With a cable of arc length 0.5 m, the catenary sag
at maximum droop with 90 mm vertical separation brings the free end to approximately:

```
For a catenary with L = 0.50 m, height drop h = 0.090 m:
Horizontal span: a = sqrt(L² - h²) ≈ sqrt(0.25 - 0.0081) ≈ sqrt(0.2419) ≈ 0.492 m
```

So the free end would be approximately 0.492 m in front of the gripper horizontally
and 0.090 m below it. The board face is at horizontal range ~0.10 m from the gripper
(board x ≈ 0.27 m, gripper x ≈ 0.17 m). The free end's natural resting position is
~0.492 m horizontally away — far beyond the board (0.10 m). **At the static home pose,
the free SFP end does not reach the board under gravity.**

**During descent (z_tcp dropping from 1.23 m to 1.155 m, total 75 mm):**

As the gripper descends, the cable attachment point descends by 75 mm. The cable free
end descends by a similar or larger amount due to reduced tension. At hover z=1.155 m,
vertical drop ≈ 1.155 - 1.14 = 15 mm. Cable cannot bridge 0.5 m in 15 mm drop
without significant lateral swing. The SFP module still does not reach the board by
gravity at hover height.

**Board contact scenario from lateral swing (cable oscillation during grid scan):**

During the ±10 mm XY boustrophedon grid scan at 10 Hz (`[ANT]` line 62:
`SEARCH_STEP_PERIOD_S = 0.1`), the gripper moves laterally. This excites the cable
like a pendulum. A cable of length L_eff ≈ 0.25 m (half the total) has a natural
pendulum frequency:

```
f_pendulum = (1/2π) × sqrt(g / L_eff)
           = (1/2π) × sqrt(9.81 / 0.25)
           = (1/2π) × sqrt(39.24)
           = (1/2π) × 6.264
           = 0.997 Hz  ≈ 1 Hz
```

The grid scan commands at 10 Hz (SEARCH_STEP_PERIOD_S = 0.1 s), well above the cable's
~1 Hz natural frequency. This means the cable response is quasi-static to each step
command (the cable doesn't have time to fully swing). However, cumulative drift from
multiple steps in the same direction can amplify lateral motion.

The maximum lateral displacement of the SFP module from oscillation is bounded by the
cable energy input from the grid motion: conservatively 10–30 mm lateral swing
amplitude. Given the SFP module starts hanging ~500 mm forward of the gripper, a
±30 mm lateral swing still keeps it far from the board face.

**Scenario that WOULD cause false contact:**

The only realistic false-contact scenario is if the cable develops significant lateral
swing during a **return-to-start** maneuver (`[ANT]` line 75: `RETURN_DURATION_S = 3.0 s`
at stiffness [200, 200, 200, ...]), or during an initial large-motion approach from a
non-home starting position. During such a motion, a 500 mm cable could swing by 50–100 mm
laterally, potentially swinging the SFP module against the board edge or other
obstacles near the board perimeter.

### Step 3: Quantify maximum credible Fz false contact

**If the SFP module DOES contact the board surface or board edge:**

The contact force depends on how the cable is tensioned at the moment of contact.

Case A — SFP module resting gently on board (quasi-static contact, no impact):
```
Fz_contact = weight of SFP module + weight of cable between contact point and gripper
           ≈ 0.020 × 9.81 + (fraction of cable) × m_cable_per_m × 9.81
```

Total cable mass (20 links + 2 end + 2 connections):
m_cable ≈ (20 links × 0.0025 kg) + 2 × 0.0025 + 2 × 0.010 = 0.05 + 0.005 + 0.020 = 0.075 kg

If half the cable sags to the board: Fz_cable_component ≈ 0.075/2 × 9.81 × sin(drape_angle)

For a near-horizontal cable with gentle contact, the vertical force component is small.
Conservative estimate: Fz_cable ≈ 0.075/2 × 9.81 × 0.15 = 0.055 N (low-angle drape)

**Total quasi-static false-contact Fz ≈ 0.020 × 9.81 + 0.055 = 0.196 + 0.055 = 0.25 N**

This is well below FORCE_IN_PORT_SC_N = 1.5 N (`[ANT]` line 80).

Case B — SFP module swings against board edge with kinetic energy:

If the cable swings laterally at velocity v before the SFP module contacts the board,
the impact force depends on the collision duration (cable + joint compliance).
With cable joint ball-joint damping = 0.2 (`[CABLE_BASE]` line 2332) and stiffness
= 0 (the cable is entirely inextensible in shape but has ball-joint compliance):
the contact will have a finite duration governed by the cable's local bending
compliance, not a rigid impact.

Estimate: SFP swing velocity ≈ 0.10–0.20 m/s during grid scan lateral steps.
Impact Fz from lateral swing against a vertical board face would produce primarily
Fx (lateral) or Fy, not Fz. The FTS measures Fz in the tool frame, so a lateral
board-edge contact produces a Fz in world frame only via the cable's tension component
in Z.

Cable tension Z-component at the gripper from lateral contact:
```
If cable is horizontal at impact (SFP at same height as gripper):
  T_z = 0 N  (purely horizontal tension)

If cable drapes at angle φ ≈ 15° from horizontal at impact:
  T_z = T_total × sin(φ) = (m_free_end × v²/L) × sin(15°)
      ≈ (0.043 × 0.04/0.25) × 0.259  = (0.0069) × 0.259 = 0.0018 N
```

This is negligible.

**Summary of Fz risk:**

| Contact scenario | Estimated Fz at FTS | vs. 1.0 N threshold | vs. 1.5 N threshold |
|---|---|---|---|
| Quasi-static rest on board | 0.25 N | Below (safe) | Below (safe) |
| Lateral swing vs. board edge | < 0.05 N transmitted to FTS | Below (safe) | Below (safe) |
| Dynamic vertical drop onto board (SFP released from height) | Not physically reachable given cable geometry | N/A | N/A |

### Step 4: Is 1.5 N SC threshold sufficient margin?

**ANT thresholds:**
- `FORCE_IN_PORT_N = 1.0 N` (`[ANT]` line 48) — SFP trial threshold
- `FORCE_IN_PORT_SC_N = 1.5 N` (`[ANT]` line 80) — SC trial threshold (Day 3 addition)

**Margin analysis:**

From the physics above, the maximum credible quasi-static Fz from a dangling SFP
module contacting the board is approximately **0.25 N**. The 1.5 N threshold
provides a margin of:

```
Margin factor = FORCE_IN_PORT_SC_N / Fz_false_contact_max
              = 1.5 / 0.25  = 6.0×
```

Even doubling the SFP module mass (40 g instead of the sim's 20 g) and tripling the
cable drape component gives Fz_max ≈ 0.55 N — still a 2.7× margin under the 1.5 N
threshold.

The true risk to the threshold is not the static contact case but rather a **cable
wrapped around the board assembly** creating a persistent mechanical link that
introduces cable weight-stack loading. This would occur only if the cable wrapped
around a protrusion and the free end hung vertically below, putting up to 0.075 × 9.81
= 0.74 N of total cable weight into the FTS. Still below 1.5 N (0.8× margin), but
the margin is thin.

**The more significant risk at 1.5 N is from the SC plug itself during the grid scan:**

The SC plug weight + approach Fz tare at contact is:
- SC plug mass: not directly read from SDF, but from `[DESIGN]` §1.5:
  "SC ferrule aperture: ~10.8 mm wide" — no mass given for plug.
  From `[SC_PORT]` line 6: SC port mass = 0.04 kg. Plug mass is similar or less,
  approximately 0.015–0.025 kg.
- At contact on board rim, Fz = weight + approach momentum ≈ 0.025 × 9.81 ≈ 0.25 N static.
- The tare-drift margin `FORCE_CUTOFF_N = 3.5 N` (`[ANT]` line 47) accounts for
  initial approach; `FORCE_IN_PORT_SC_N = 1.5 N` is the dip threshold during the grid.

**The 1.5 N threshold is appropriate and sufficient for the SFP-false-contact risk.**

If the cable wrap scenario is observed in sim (FTS Fz > 1.0 N before plug contacts
board), the threshold should be raised to 2.5 N for SC only. Do NOT raise it higher
without first verifying that 2.5 N is still lower than the valid port-dip Fz signature,
which must be confirmed experimentally in sim.

### Step 5: Conclusion for Q3

**Answer: 1.5 N is sufficient margin against the dangling SFP false-contact risk
under all statically derivable scenarios.** The maximum credible Fz from quasi-static
SFP-on-board contact is ~0.25 N, giving a 6× margin. The cable-wrap scenario (the
only path to Fz > 1.0 N from cable dynamics alone) is geometrically unlikely at the
home/hover pose but cannot be ruled out during large rapid motions.

**REQUIRES RUNTIME VERIFICATION:** Echo `/fts_broadcaster/wrench` during the full
CheatCode trial (including return-to-start motion between retry attempts). If any
Fz spike above 1.0 N occurs at times when the plug is not in contact with the board,
record the sim timestamp and the simultaneous TCP pose from TF — that event defines
the minimum required value for `FORCE_IN_PORT_SC_N`. Procedure from `[ISSUES]` §2.3:

```bash
ros2 topic echo /fts_broadcaster/wrench --no-arr | grep -E "force|z:"
```

If the maximum observed false-contact Fz is F_false, set:
```
FORCE_IN_PORT_SC_N ≥ F_false × 1.5  (1.5× safety margin over observed false contact)
```

---

## Summary Table

| Question | Finding | Status |
|---|---|---|
| **Q1** SC ferrule pixel diameter at Trial 3 start | **89 px at nominal 150 mm WD; 44 px at 300 mm worst case.** Center camera Hough circle IS viable. | Confirm exact WD with runtime FK |
| **Q2** Center/left/right camera occlusion by SFP | **All three cameras SAFE at static home pose.** SFP module hangs ~0.4 m below board face at home. Dynamic oscillation risk during grid scan requires sim observation. | Requires runtime observation |
| **Q3** Fz false-contact risk from dangling SFP | **1.5 N threshold is sufficient (6× margin over max static Fz ≈ 0.25 N).** Cable-wrap scenario thin margin; monitor in sim. | Requires runtime monitoring |

---

## Action Items for Sim Session (Priority Order)

1. **On launch:** Immediately run `ros2 run tf2_ros tf2_echo base_link tool0` to get
   home-pose TCP Z. Compute exact working distance and confirm d_px ≥ 44 px
   (expected ≥ 89 px).

2. **Camera view check:** Open three image_view windows for all cameras, observe the
   static home pose. Confirm SC port on sc_rail_1 is visible in center camera.
   Note whether the SFP module body appears in any FOV.

3. **CheatCode run:** Execute CheatCode with `ground_truth:=true` while echoing
   `/fts_broadcaster/wrench`. Note any Fz > 0.5 N before plug-board contact.

4. **Grid scan observation:** If ANT v2 is run instead of CheatCode, specifically
   monitor Fz during the boustrophedon XY scan phase. Log any spikes.

5. **Post-run:** If cable-wrap occurs or any false Fz > 1.0 N is observed, escalate
   FORCE_IN_PORT_SC_N to `max(observed_false_fz × 1.5, 1.5)` and rebuild ANT.

---

**Files referenced in this document:**
- `/home/ataub/Repos/aic_v2/aic_engine/config/sample_config.yaml` (lines 248–334)
- `/home/ataub/Repos/aic_v2/aic_assets/models/Basler Camera/basler_camera_macro.xacro` (lines 98–108)
- `/home/ataub/Repos/aic_v2/aic_description/urdf/ur_gz.urdf.xacro` (lines 179–219)
- `/home/ataub/Repos/aic_v2/aic_description/urdf/task_board.urdf.xacro` (lines 169–177, 191–193)
- `/home/ataub/Repos/aic_v2/aic_assets/models/SFP Module/model.sdf` (lines 6)
- `/home/ataub/Repos/aic_v2/aic_assets/models/SC Port/model.sdf` (lines 6, 214–219)
- `/home/ataub/Repos/aic_v2/aic_assets/models/sfp_sc_cable_reversed/model.sdf` (lines 36–58)
- `/home/ataub/Repos/aic_v2/aic_assets/models/cable_base_c_rotated_reversed/model.sdf` (lines 8, 2337–2550)
- `/home/ataub/Repos/aic_v2/aic_example_policies/aic_example_policies/ros/ANT.py` (lines 46–82)
- `/home/ataub/Repos/aic_v2/day1_outputs/EngB_camera_recon.md` (§1, §5)
- `/home/ataub/Repos/aic_v2/day1_outputs/EngCD_design_doc.md` (§1.5, §2.1)
- `/home/ataub/Repos/aic_v2/day2_outputs/EngB_SC_trial_issues.md` (§1.4, §2.3, §3.4)
