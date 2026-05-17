# Grasp Calibration + Port Localization: Day 1 Design Document

**Authors:** Eng C (Grasp Calibration) + Eng D (Port Localization)
**Date:** 2026-05-09
**Scope:** Approach document — no implementation code yet

---

## Section 1: Grasp Calibration (Eng C)

### 1.1 What "Grasp Calibration" Means Here

The `gripper/tcp` frame is the robot's nominal tool-control point. The plug tip should sit at a known offset from TCP per `sample_config.yaml`:

```
SFP Module: x=0.0, y=0.015385, z=0.04245, roll=0.4432, pitch=-0.4838, yaw=1.3303
SC Plug:    x=0.0, y=0.015385, z=0.04045, roll=0.4432, pitch=-0.4838, yaw=1.3303
```

In practice the actual grasp deviates by up to **±2 mm / ±0.04 rad**. Grasp calibration means estimating, at trial start, the true `T_tcp_to_plug_tip` transform so that all downstream Cartesian commands correctly target the plug tip. Without calibration, worst-case tip error from combined position + angular jitter at z≈42 mm is 4–5 mm — exceeding port apertures and making reliable insertion unlikely.

### 1.2 Visual Approach

1. Move wrist ~15° from start pose so plug tip is in view of at least two cameras simultaneously.
2. Detect plug tip in each image via template matching (known plug face appearance) or Canny+Hough rectangular-face finder. Subpixel centroid via match-score moments.
3. Back-project centroid to a 3D ray using `CameraInfo.P`. Triangulate across center + left cameras using the known `tf_static` transform between camera frames.
4. Look up `T_base_to_tcp` from `/tf`. Compute `delta_tip = T_tcp_inv * p_plug_tip - nominal_offset`. Apply delta as correction to the stored gripper_offset.
5. Orientation: fit oriented bounding box to the plug face contour in the center image. Angular deviation of the long axis gives roll/pitch corrections (1 px angular error at ~80 mm range ≈ 0.1° — within the ±2.3° budget).

### 1.3 Tactile Approach (Fallback)

1. Descend plug in Z at 0.5 mm/s toward a known flat surface (task board face). Record Z at Fz = 0.3 N threshold — this gives tip extent along approach axis.
2. Optional lateral sweeps at ±3 mm in X and Y while in light contact: the position where Mx/My changes sign brackets the tip center in each axis.
3. Off-axis torques during Z-descent reveal plug tilt (Mx, My at contact → roll/pitch correction).
4. Used only as fallback if visual confidence is low; adds ~3–5 s. Day 11 (v2): Z-probe only.

### 1.4 Hardcoded Fallback

If calibration fails (bad image, no contact, or delta > 4 mm sanity bound), use the nominal offsets from `sample_config.yaml` verbatim. With this fallback, tip error may reach 2–5 mm; port localization's visual servo must absorb the residual.

### 1.5 Success Criterion

- SFP port interior: ~12.8 mm wide × 8.3 mm tall (from NIC Card collision geometry). SC ferrule aperture: ~10.8 mm wide.
- **±0.5 mm in X/Y** places the plug face within the cage lead-in chamfer, where insertion geometry corrects remaining alignment.
- **Orientation:** residual < 0.01 rad post-calibration → < 0.5 mm tip deviation at plug length.
- **Operational sign of success:** Fz rises smoothly during Z-descent without Fx/Fy spikes > 0.5 N. Plug advances to full engagement.

---

## Section 2: Port Localization (Eng D)

### 2.1 Randomization Range

**Task board global pose:** Yaw is randomized each trial (trial configs span 3.0–3.14 rad; full evaluation range not bounded but covers at least ±10–15°). XYZ varies by trial (x=0.15–0.17 m, y=-0.2–0.0 m, z=1.14 m in examples).

**NIC card on rail (SFP target):**
- Translation: [-21.5 mm, +23.4 mm] (~45 mm total span)
- Yaw: [-10°, +10°]

**SC port on rail:**
- Translation: [-60 mm, +55 mm] (~115 mm total span)

**Compound uncertainty:** Board global yaw propagates as sin(yaw_err) × board-to-port distance. Assuming ~300 mm radius and ±15°, lateral shift ≈ ±78 mm. Adding rail translation gives **up to ~100 mm total XY uncertainty in base_link**. Hard-coded port coordinates are completely infeasible.

### 2.2 Visual Approach

1. At trial start, capture `Observation` (all three images + CameraInfo) via `get_observation()`.
2. Detect port aperture in center image:
   - *Contour method:* Grayscale threshold → contour extraction → filter by aspect ratio (~1.5:1 for SFP, ~1:1 for SC) and area. Centroid = port center in pixels.
   - *Template matching:* Pre-rendered templates of port face at multiple scales and rotations (±15° range at 2° steps). Multi-scale NCC. Fallback if contour is ambiguous.
3. Triangulate port center from center + left camera rays (same approach as Section 1.2). Depth estimated from port face projected size vs. known physical size if stereo is insufficient.
4. **Visual servo refinement:** Move plug to XY-aligned position 15 mm above port. Loop up to 10 iterations: capture image → detect port centroid → compute XY residual in mm → issue incremental Cartesian correction via `set_pose_target()`. Stop when residual < 2 px ≈ 0.4 mm.
5. **Yaw estimation:** If both SFP_PORT_0 and SFP_PORT_1 are visible, their pixel-space separation vector gives the card horizontal axis → card yaw. Otherwise, foreshortening of the port face enclosure gives viewing angle → port normal.

### 2.3 Force-Based Port Centering (Fallback)

1. Position plug 2–3 mm in front of port face.
2. X-sweep at 1 mm/s: detect Fx threshold in +X → X_right; then −X → X_left. Center X = (X_right + X_left)/2.
3. Y-sweep: same method → center Y.
4. Port width/height from edge-to-edge as a geometry cross-check against known CAD values.
5. Yaw correction: rotate ±2° around Z in light contact; minimize Mx+My.
6. Full sweep takes ~10 s; used only when visual servo residual is stuck > 1 mm after 5 iterations.

### 2.4 Coordinate Frame

Port localization output: `T_base_to_port` (position + orientation in `base_link`).

Insertion target for TCP:
```
T_tcp_target = T_base_to_port * T_port_to_plug_tip_desired_inv * T_tcp_to_plug_tip_calibrated_inv
```
Where `T_port_to_plug_tip_desired` encodes the plug tip at the port entrance plane (Z=0 of port frame), and `T_tcp_to_plug_tip_calibrated` is the grasp calibration output. This mirrors the ground-truth computation in `CheatCode.py` (which looks up `task_board/{module}/{port}_link` and `{cable}/{plug}_link` from TF), but driven by perception.

### 2.5 Grasp Calibration Feeds Into Port Localization

- **Accurate visual servo error:** XY correction computed during visual servoing is in plug-tip space, not TCP space. Using the calibrated `T_tcp_to_plug_tip` ensures the servo loop drives the actual tip to the port center, not the nominal tip.
- **Correct Z standoff:** Δz from calibration shifts the pre-insertion hover height — ensuring the plug tip is the correct distance from the port face before the descent begins.
- **Decoupling:** Port localization only needs to estimate the port frame in `base_link`. The insertion target computation combines both estimates cleanly.

---

## Section 3: Integration Plan

### 3.1 Combined Pipeline

```
Step 1 — Sensor check (0.1 s)
  Read one Observation. Verify images non-black, FTS wrench ≈ zero.

Step 2 — Grasp calibration (1–3 s)
  a. Capture 3-camera Observation.
  b. Detect plug tip in center + left cameras; triangulate 3D tip position.
  c. Compute delta from nominal offset. If delta < 4 mm: store calibrated T_tcp_to_plug_tip.
     Else: use hardcoded fallback; log via send_feedback().

Step 3 — Port localization, coarse (0.5–1 s)
  a. Capture fresh Observation.
  b. Detect port aperture in center image (template + contour).
  c. Triangulate port center. Estimate T_base_to_port with uncertainty.

Step 4 — Approach to servo range (1–3 s)
  Move TCP to plug-tip XY-aligned with port, Z = 15 mm above port face.
  Use set_pose_target() with moderate stiffness [90, 90, 90, 50, 50, 50].

Step 5 — Port localization, fine: visual servo (1–3 s)
  Loop up to 10 iterations until XY residual < 0.5 mm:
    Capture center image → detect port centroid → compute residual → Cartesian correction.
  If residual stuck > 1 mm after 5 iterations: go to Step 5b.

Step 5b — Force-based centering (optional, ~10 s)
  X-sweep → center X. Y-sweep → center Y. Update T_base_to_port.

Step 6 — Yaw alignment (0.5 s)
  Rotate TCP to align plug axis with port normal from visual estimate.

Step 7 — Insertion descent
  Descend Z at 0.5 mm/step, 50 ms/step (mirrors CheatCode loop).
  Monitor Fz: spike + no advance → micro-XY correct from wrench torques.
  Stop at Fz drop (seated) or z_offset < -15 mm. Pause 2 s to stabilize.
```

### 3.2 Day 11 (v2) vs. Day 12 (v3)

**Day 11 — v2:**
- Grasp calibration: single-camera (center only), 2D centroid, XY offset only, no orientation correction
- Port localization coarse: single-camera template match, depth from known board Z (1.14 m)
- Port localization fine: 5-iteration visual servo, center camera, proportional gain P=0.3
- Force fallback: Z-probe only (confirm hover height before descent)
- Insertion: CheatCode-style descent, perception-estimated port pose, no mid-insertion correction

**Day 12 — v3:**
- Grasp calibration: stereo triangulation (center + left), orientation correction from bounding-box fit, tactile Z-probe as sanity cross-check
- Port localization coarse: multi-scale template + contour fusion, left+center stereo triangulation
- Port localization fine: adaptive-gain visual servo; auto-switch to force probing if stuck
- Force centering: full X+Y lateral sweeps + yaw differential probing
- Insertion: adaptive descent rate from Fz profile; mid-insertion Fx/Fy wrench correction

### 3.3 Key Risks and Fallbacks

| Risk | Fallback |
|---|---|
| Plug tip occluded in all cameras | Hardcoded nominal offset; visual servo absorbs residual |
| Port not in camera view at start pose | Arc sweep motion ±15° around Z until port detected |
| Template match false positive | Cross-check vs. coarse board pose prior; reject if delta > 50 mm |
| Visual servo oscillates | Hard switch to force probing after 10 iterations |
| FTS noise > 0.3 N baseline | Raise threshold to 0.8 N; accept larger force-probe uncertainty |
| NIC card at ±10° yaw, plug axis misaligned | Estimate yaw from dual-port geometry (SFP_PORT_0 + SFP_PORT_1 pixel separation) before approach |
| Calibration delta > 4 mm (bad measurement) | Reject calibration; use hardcoded fallback; log to send_feedback() |
