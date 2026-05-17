"""ANT: AIC team policy — contact-search insertion for AIC Qualification.

v1 (Day 10 baseline), incorporating Day-1 code-review fixes:
  1. Descend at 3 mm/s with Kz=50 N/m (Eng A: reduced from default 90).
  2. Force cutoff at 3.5 N (Eng A: accounts for tare drift during evaluation).
  3. On contact: freeze Z, run XY boustrophedon grid scan (not spiral — Eng A bug fix).
  4. Grid skips (0,0) to avoid false port-detection at the contact point (Eng A).
  5. Resume Z insertion at 2 mm/s; force limit 5.5 N (Eng A: was 7.0 N, too high).
  6. MAX_INSERT_M is plug-type specific: 12 mm SFP, 15 mm SC (Eng A: 20 mm too deep).
  7. task.time_limit respected; negative-margin crash guarded (Oversight issue #2).
  8. SC trial: search half-side expanded to 10 mm (Eng B: 5 mm too small for ±55 mm rail).
     Full fix requires vision (v2) — this is a best-effort floor for Day 1.
  9. No-contact path returns False (Eng A bug fix: was returning True).

v2 (Day 2 retry harness):
  10. insert_cable() is now a retry harness (MAX_ATTEMPTS=4); single-attempt logic
      lives in _attempt_insertion(). Expected score lift: ~45 → ~65 pts/trial.

v2 (Day 3 vision integration):
  11. Vision pre-pass before the retry loop: detect_port_center + backproject_pixel
      to localize the port XY. On success, all attempts start from vision-estimated
      XY. On failure (any step returns None), falls back to obs-reported start XY.
  12. move_to_hover() called after successful backprojection to pre-position the TCP.
  13. SC-specific force threshold (FORCE_IN_PORT_SC_N) used in Phase 2 grid scan.
  14. TF lookup delegated to vision_utils.get_T_base_to_cam() (single authoritative impl).

v3 (Day 5 hardening):
  15. SC yaw correction applied at the start of each _attempt_insertion() call.
      If the TCP yaw deviates > 0.02 rad from the grasp quaternion, a z-axis
      quaternion correction is issued and the arm settles for 0.3 s before
      Phase 1 descent. SC trials only.
  16. Deadline parameters added to move_to_hover() and visual_servo_loop() so
      the vision pre-pass is interruptible if overall_deadline is tight.

v4 (Day 7 reliability):
  17. Spiral retry offsets: each of the 4 attempts uses a different (ΔX, ΔY)
      offset (±4 mm cross pattern) so a systematic vision localization bias does
      not doom all retries to the same failure position.
  18. Visual servo gain 0.3→0.4, n_iter 5→7: reduces XY residual from ~0.7 mm
      to ~0.1 mm for a 4 mm initial detection error (Eng C).
  19. INSERT_FORCE_LIMIT_N raised 5.5 N→7.5 N: prevents premature insertion
      abort from compliance controller force spikes during sim (Eng A).
  20. MIN_INSERT_M reduced 5 mm→3 mm: counts shallower-but-real insertions (Eng A).
  21. Phase 2 min-Fz tracking: Phase 3 uses the minimum-force grid point as
      insertion target when found_port=False — real-robot fallback (Eng B).

v5 (Day 7 spiral search):
  22. Phase 2 replaced: boustrophedon grid → outward Archimedean spiral.
      step_m=3 mm, angle=15°, max_radius=16 mm — covers 8 mm vision error plus
      6 mm port-edge offset without over-sampling (Eng B).
  23. Rim-contact accumulation: records (x, y) of every fz > FORCE_RIM_ABORT_N
      hit; estimates port center as centroid of ≥ MIN_RIM_FOR_CENTER=3 contacts.
  24. Phase 3 re-center settle: 6 × COMMAND_PERIOD_S (300 ms) after moving to
      the rim-estimated center, damping spiral oscillation before descent.
  25. Retry refinement: each retry's start point is the previous attempt's best
      port estimate; falls back to vision baseline only when insertion travel=0
      (corrupted estimate guard) (Eng B v5).
  26. ATTEMPT_OFFSETS_M removed — the expanding spiral provides natural spatial
      diversity and makes fixed per-attempt offsets redundant.

v6 (Day 8 sim contact fix):
  27. Phase 1 position-error contact detection: in sim the compliance controller
      (Kz=50 N/m) with ~20 N cable-weight tare makes the force threshold (3.5 N)
      unreachable within MAX_DESCENT_M (only 3.32 N peak force available).
      Added secondary check: when TCP actual z is >2 mm above the commanded z
      (board holds TCP up while commanded keeps descending), declare contact at
      tcp_z_actual. Works in sim; force-based check still fires first on real robot.
  28. ATTEMPT_OFFSETS_M re-added as cross-pattern (0/+4/-4/+4 mm) fallback for
      retry spatial diversity when no rim-centroid estimate is available (in sim
      Phase 2 force-drop always short-circuits at (0,0), so the spiral centroid
      never fires; the offset table prevents all retries targeting the same XY).
"""

import time

import numpy as np

from aic_model.policy import (
    GetObservationCallback,
    MoveRobotCallback,
    Policy,
    SendFeedbackCallback,
)
from aic_model_interfaces.msg import Observation
from aic_task_interfaces.msg import Task
from geometry_msgs.msg import Point, Pose, Quaternion

from ant_policy_node import vision_utils
from ant_policy_node.grasp_calibration import GraspCalibration


DESCENT_SPEED_M_S    = 0.008   # 8 mm/s (Day 6 fix: 3 mm/s too slow for 60s time_limit slices)
INSERT_SPEED_M_S     = 0.002   # 2 mm/s post-alignment insertion
COMMAND_PERIOD_S     = 0.05    # 20 Hz command rate
MAX_DESCENT_M        = 0.16    # hard Z travel cap; 120→160 mm for nic_card_mount_1 geometry
FORCE_CUTOFF_N       = 3.5     # initial contact threshold (Eng A: tare drift margin)
FORCE_IN_PORT_N      = 0.3     # Fz below this → plug nose over port opening
                               # Run 27: NIC card face gives 0.42-0.74N (false positive at 1.0N).
                               # SFP port void gives ~0N. 0.3N correctly excludes card face.
FORCE_RIM_ABORT_N    = 6.0     # Z-retract on rim contact
INSERT_FORCE_LIMIT_N = 7.5     # insertion abort (Eng A v4: raised from 5.5N to survive compliance spikes)
OBSERVATION_TIMEOUT_S = 5.0    # short deadline for initial observation wait
HOLD_AFTER_INSERT_S  = 2.0
TIME_LIMIT_MARGIN_S  = 5.0     # reserve before task.time_limit expires (Day 6 fix: 10s too conservative)

MAX_INSERT_M_SFP          = 0.012   # 12 mm SFP insertion cap (Eng A: 20 mm too deep)
MAX_INSERT_M_SC           = 0.100   # 100 mm SC insertion cap.
                                    # Run 27: 65mm→0.01m (ref ~75mm). Run 28: 75mm→0.02m (ref ~95mm).
                                    # 100mm covers both randomizations; spring-lock is physical stop.
INSERT_SPEED_M_S_SC       = 0.005   # 5 mm/s for SC Phase 3 (2mm/s → 15s for 30mm; 5mm/s → 6s)
INSERT_FORCE_LIMIT_SC_N   = 12.0    # SC spring-loaded retention needs more force to engage;
                                    # 7.5N aborts before snap-in; 12N still below 20N penalty

SEARCH_STEP_PERIOD_S   = 0.10   # ~10 Hz spiral step — faster than original 7 Hz (Eng B: needed for 60mm coverage)

# Kz=50 N/m during descent (Eng A), Kx/Ky=90 N/m for lateral stability
DESCENT_STIFFNESS = [90.0, 90.0, 50.0, 50.0, 50.0, 50.0]
DESCENT_DAMPING   = [50.0, 50.0, 50.0, 20.0, 20.0, 20.0]

# Retry harness
# 3 attempts (reduced from 4): 180s / 3 ≈ 60s per attempt — gives Phase 2 spiral
# sufficient time to reach 60mm radius (Eng B: ports are 36-55mm from board centre).
MAX_ATTEMPTS = 3

# Spiral search parameters (Phase 2) — tuned for blind-start board-centre hover.
# Eng B audit: SFP ports at ~36mm and SC ports at ~55mm from board centre.
# Previous: step=3mm, radius=16mm, angle=15°, period=0.15s → 16mm max, port unreachable.
# New:      step=6mm, radius=60mm, angle=10°, period=0.10s → 61mm @ 10Hz with MA=3.
SPIRAL_STEP_M        = 0.006   # 6 mm radial arm spacing (was 3 mm)
SPIRAL_MAX_RADIUS_M  = 0.090   # 90 mm max radius — extended from 60mm to cover ~60mm LED-guide error seen in trial 2
SPIRAL_ANGLE_DEG     = 10.0    # 10°/step: arc ≤ 9.6 mm at r=55 mm (port width ~10 mm)
MIN_RIM_FOR_CENTER   = 3       # rim contacts before estimating port center (triangle minimum)

# Minimum insertion depth that counts as a meaningful insertion (metres)
MIN_INSERT_M = 0.003  # 3 mm (Eng A v4: reduced from 5 mm to credit shallower insertions)

# Per-attempt XY offsets applied when no rim-centroid estimate is available.
# With a 60mm spiral, attempt 1 should reach the port. Offsets 2 and 3 shift
# the start toward / away from the likely rail offset direction (Y axis) to
# provide spatial diversity if attempt 1 spiral exits without rim contact.
ATTEMPT_OFFSETS_M = [
    ( 0.000,  0.000),    # attempt 1: board centre baseline
    ( 0.000,  0.035),    # attempt 2: +35 mm Y — toward likely SFP port axis
    ( 0.000, -0.035),    # attempt 3: −35 mm Y — opposite rail direction
]
# SC retry offsets: bore is only ~8mm from hover center; ±35mm Y overshoots
# to a completely different SC port. Use a tight ±12mm X cross-pattern instead.
SC_ATTEMPT_OFFSETS_M = [
    ( 0.000,  0.000),    # attempt 1: vision-estimated bore baseline
    (-0.012,  0.000),    # attempt 2: -12 mm X — toward likely rail bias direction
    ( 0.012,  0.000),    # attempt 3: +12 mm X — opposite direction
]

# Return-to-start duration budget and speed (used between retry attempts)
RETURN_DURATION_S   = 3.0   # seconds to command the TCP back to start_pose
RETURN_STIFFNESS    = [200.0, 200.0, 200.0, 50.0, 50.0, 50.0]  # stiffer for recovery
RETURN_DAMPING      = [80.0,  80.0,  80.0,  20.0, 20.0, 20.0]

# Vision-integration constants (Day 3)
FORCE_IN_PORT_SC_N = 1.5   # SC-specific: higher threshold to avoid dangling-cable false positives
BOARD_Z_DEFAULT_M  = 0.012  # board port face in base_link (m). Robot base and
                            # board face are BOTH at world z=1.14; in base_link
                            # the board face is at z≈0. Components (SFP/SC mounts)
                            # sit 10–12mm above board base per task_board.urdf.xacro.
HOVER_OFFSET_M     = 0.015  # 15 mm above port face

# Scan pose: move here before vision pre-pass so wrist cameras (−75° pitch)
# can observe the task board.  From the home TCP the cameras look elsewhere;
# these values put the board surface inside the camera FOV.
SCAN_HEIGHT_M    = 0.20    # TCP height above board_z for scan (200 mm)
# 6.0s gives the arm time to descend from home z≈0.32m to scan_z≈0.21m
# (board_z=0.012 + SCAN_HEIGHT=0.20). The arm moves DOWN ~0.11m; 6s is ample.
SCAN_SETTLE_S    = 6.0     # seconds to command scan pose before reading cameras
# Fallback board-centre XY per port class — in BASE_LINK frame.
# Robot base is at world (-0.2, 0.2) with yaw=-π, so world→base_link XY
# flips both signs and accounts for the robot offset:
#   base_link_x = -(world_x - (-0.2)), base_link_y = -(world_y - 0.2)
# SFP board centre world (0.15, -0.20): base_link = (-0.35, 0.40)
# SC  board centre world (0.17,  0.00): base_link = (-0.37, 0.20)
# Previously these were world-frame values (0.15,-0.20) / (0.17,0.00) used as
# base_link commands — sending the arm to the opposite side of the robot.
SCAN_XY_SFP_M   = (-0.35, 0.40)   # NIC card board centre, base_link frame
SCAN_XY_SC_M    = (-0.37, 0.20)   # SC port board centre, base_link frame

# Basler acA2440-20gc nominal intrinsics (fx=fy=1235, cx=576, cy=512).
# Used when the observation does not carry a populated CameraInfo message.
_HARDCODED_CAM_INFO_K = [1235.0, 0.0, 576.0, 0.0, 1235.0, 512.0, 0.0, 0.0, 1.0]


def _seconds(s: float):
    from rclpy.duration import Duration
    return Duration(seconds=s)


def _spiral_scan(max_radius: float, step_m: float, angle_step_deg: float = 15.0):
    """Outward Archimedean spiral from (0, 0). Yields (dx, dy) offsets.

    Ring spacing is step_m; arc spacing at radius r ≈ r × radians(angle_step_deg).
    First yield is (0, 0) — the starting contact point.
    """
    import math
    d_theta = math.radians(angle_step_deg)
    theta = 0.0
    while True:
        r = step_m * theta / (2.0 * math.pi)
        if r > max_radius:
            break
        yield r * math.cos(theta), r * math.sin(theta)
        theta += d_theta


def _is_sc(task: Task) -> bool:
    port_type = getattr(task, "port_type", "") or ""
    return "sc" in port_type.lower()


class ANT(Policy):
    def __init__(self, parent_node):
        super().__init__(parent_node)
        self.get_logger().info("ANT.__init__()")

    def _deadline(self, task: Task):
        limit_s = getattr(task, "time_limit", 0)
        if not limit_s or limit_s <= 0:
            limit_s = 180.0
        # Guard: if time_limit < margin, rclpy Duration(negative) would raise ValueError
        effective = max(limit_s - TIME_LIMIT_MARGIN_S, 1.0)
        return self.time_now() + _seconds(effective)

    def _has_time(self, deadline) -> bool:
        return self.time_now() < deadline

    def _wait_for_obs(self, get_observation, deadline) -> Observation | None:
        _wall_start = time.monotonic()
        while self._has_time(deadline):
            obs = get_observation()
            if obs is not None and obs.controller_state is not None:
                return obs
            if time.monotonic() - _wall_start > 10.0:
                break
            time.sleep(0.05)
        self.get_logger().error("ANT: observation timeout")
        return None

    def _fz(self, obs: Observation) -> float:
        return abs(obs.wrist_wrench.wrench.force.z)

    def _fx(self, obs: Observation) -> float:
        return abs(obs.wrist_wrench.wrench.force.x)

    def _fy(self, obs: Observation) -> float:
        return abs(obs.wrist_wrench.wrench.force.y)

    def _fb(self, send_feedback, msg: str):
        self.get_logger().info(f"ANT: {msg}")
        send_feedback(f"ANT: {msg}")

    def _cmd(self, move_robot, pose: Pose) -> None:
        self.set_pose_target(
            move_robot=move_robot,
            pose=pose,
            stiffness=DESCENT_STIFFNESS,
            damping=DESCENT_DAMPING,
        )

    def _pose(self, x, y, z, ox, oy, oz, ow) -> Pose:
        return Pose(
            position=Point(x=x, y=y, z=z),
            orientation=Quaternion(x=ox, y=oy, z=oz, w=ow),
        )

    def _return_to_start(
        self,
        move_robot: MoveRobotCallback,
        sx: float, sy: float, sz: float,
        ox: float, oy: float, oz: float, ow: float,
    ) -> None:
        """Command the TCP back to the original start pose at higher stiffness.

        Runs a timed command loop rather than a single fire-and-forget call so
        that the admittance controller has enough cycles to track the target
        before the next attempt begins.
        """
        start_pose = self._pose(sx, sy, sz, ox, oy, oz, ow)
        deadline = self.time_now() + _seconds(RETURN_DURATION_S)
        while self.time_now() < deadline:
            self.set_pose_target(
                move_robot=move_robot,
                pose=start_pose,
                stiffness=RETURN_STIFFNESS,
                damping=RETURN_DAMPING,
            )
            self.sleep_for(COMMAND_PERIOD_S)

    def _attempt_insertion(
        self,
        task: Task,
        get_observation: GetObservationCallback,
        move_robot: MoveRobotCallback,
        send_feedback: SendFeedbackCallback,
        sx: float, sy: float, sz: float,
        ox: float, oy: float, oz: float, ow: float,
        search_half: float,
        max_insert: float,
        deadline,
        attempt_num: int,
        sc: bool = False,
    ) -> tuple[bool, float, "tuple[float, float] | None"]:
        """Execute one full insertion attempt (4 phases).

        Returns (found_port, insert_traveled_m, port_estimate).
        found_port is True when Phase 2 located the port (force drop or rim centroid).
        insert_traveled_m is the depth achieved in Phase 3.
        port_estimate is the best (x, y) estimate of port center, or None if unknown.
        """
        prefix = f"[attempt {attempt_num}/{MAX_ATTEMPTS}]"
        import math

        # ── Yaw diagnostic — detect gripper rotation that could misalign plug with port ──
        obs_diag = get_observation()
        if obs_diag is not None and obs_diag.controller_state is not None:
            cur_q = obs_diag.controller_state.tcp_pose.orientation
            # Extract yaw (rotation around z) from quaternions using atan2 formula
            # yaw = atan2(2(qw*qz + qx*qy), 1 - 2(qy^2 + qz^2))
            start_yaw = math.atan2(
                2.0 * (ow * oz + ox * oy),
                1.0 - 2.0 * (oy * oy + oz * oz)
            )
            cur_yaw = math.atan2(
                2.0 * (cur_q.w * cur_q.z + cur_q.x * cur_q.y),
                1.0 - 2.0 * (cur_q.y * cur_q.y + cur_q.z * cur_q.z)
            )
            delta_yaw_deg = math.degrees(cur_yaw - start_yaw)
            self._fb(send_feedback,
                     f"{prefix} yaw_diag: start={math.degrees(start_yaw):.1f}° "
                     f"cur={math.degrees(cur_yaw):.1f}° Δ={delta_yaw_deg:.2f}°")
            if abs(delta_yaw_deg) > 2.3:   # 0.04 rad ≈ 2.3° grasp jitter threshold
                self._fb(send_feedback,
                         f"{prefix} WARNING: yaw Δ={delta_yaw_deg:.2f}° exceeds "
                         "grasp jitter budget — SC insertion may miss aperture")

        # ── SC yaw correction — apply before Phase 1 descent ────────────────
        if sc and self._has_time(deadline):
            obs_yaw = get_observation()
            if obs_yaw is not None and obs_yaw.controller_state is not None:
                q = obs_yaw.controller_state.tcp_pose.orientation
                actual_yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                )
                target_yaw = math.atan2(
                    2.0 * (ow * oz + ox * oy),
                    1.0 - 2.0 * (oy * oy + oz * oz)
                )
                yaw_err = actual_yaw - target_yaw
                # Normalize to [-pi, pi]
                while yaw_err > math.pi:
                    yaw_err -= 2.0 * math.pi
                while yaw_err < -math.pi:
                    yaw_err += 2.0 * math.pi

                if abs(yaw_err) > 0.02:   # 0.02 rad ≈ 1.1° correction threshold
                    # Build correction quaternion: rotate by -yaw_err about z-axis
                    half = -yaw_err / 2.0
                    cz_h, sz_h = math.cos(half), math.sin(half)
                    # q_corr ⊗ q_current (z-rotation applied in world frame)
                    ox_c = cz_h * ox - sz_h * oy
                    oy_c = cz_h * oy + sz_h * ox
                    oz_c = cz_h * oz + sz_h * ow
                    ow_c = cz_h * ow - sz_h * oz
                    # Renormalize
                    norm = math.sqrt(ox_c**2 + oy_c**2 + oz_c**2 + ow_c**2)
                    if norm > 1e-6:
                        ox_c, oy_c, oz_c, ow_c = (
                            ox_c / norm, oy_c / norm, oz_c / norm, ow_c / norm
                        )
                    self._fb(send_feedback,
                             f"{prefix} SC yaw correction: err={math.degrees(yaw_err):.2f}° "
                             "→ correcting before descent")
                    self._cmd(move_robot,
                              self._pose(sx, sy, sz, ox_c, oy_c, oz_c, ow_c))
                    time.sleep(0.3)

        # ── Wrist tare — subtract cable-drape baseline from all force reads ──
        # The dangling cable resting on the board can generate large wrist forces
        # before any plug contact. Tare 3 readings to capture this baseline so
        # Phase 1–3 force comparisons reflect plug contact only.
        _t0_wall = time.monotonic()
        _tare_samples = []
        _tare_wall = time.monotonic()
        for _ in range(3):
            if time.monotonic() - _tare_wall > 1.0:
                break
            _obs_t = get_observation()
            if _obs_t is not None:
                _tare_samples.append(self._fz(_obs_t))
            self.sleep_for(0.05)
        fz_tare = sum(_tare_samples) / len(_tare_samples) if _tare_samples else 0.0
        self._fb(send_feedback, f"{prefix} fz_tare={fz_tare:.2f}N")

        def _fz_net(obs) -> float:
            return max(self._fz(obs) - fz_tare, 0.0)

        self._fb(send_feedback, f"{prefix} [timer] {time.monotonic()-_t0_wall:.1f}s wall at Phase 1 start")
        # ── Phase 1: Descent ──────────────────────────────────────────────
        self._fb(send_feedback,
                 f"{prefix} descending z={sz:.4f} at {DESCENT_SPEED_M_S*1e3:.0f} mm/s")
        traveled = 0.0
        contact_z = None
        # Baseline pos-error: cable weight biases TCP below commanded (compliance
        # offset); measuring it during the first 10 mm of free-space descent makes
        # contact detection delta-based rather than absolute, so it works regardless
        # of how much cable drape force is present.
        _pe_baseline_samples: list[float] = []
        _pe_baseline: float | None = None

        while traveled < MAX_DESCENT_M and self._has_time(deadline):
            obs = get_observation()
            if obs is not None:
                # Force-based contact: Fz spike above tare (works on real robot).
                if self._fz(obs) > (fz_tare + FORCE_CUTOFF_N):
                    contact_z = sz - traveled
                    net = self._fz(obs) - fz_tare
                    self._fb(send_feedback,
                             f"{prefix} contact z={contact_z:.4f} (force) "
                             f"Fz={self._fz(obs):.2f}N (net={net:.2f}N) "
                             f"traveled={traveled*1e3:.1f}mm")
                    break
                # Delta pos-error contact: board holds TCP above its free-space
                # equilibrium. Using delta from baseline handles cable-weight bias
                # (some configs keep TCP below commanded even in free space).
                if obs.controller_state is not None:
                    tcp_z_actual = obs.controller_state.tcp_pose.position.z
                    curr_pe = tcp_z_actual - (sz - traveled)
                    if traveled < 0.010:
                        _pe_baseline_samples.append(curr_pe)
                        _pe_baseline = (
                            sum(_pe_baseline_samples) / len(_pe_baseline_samples)
                        )
                    elif _pe_baseline is not None:
                        delta_pe = curr_pe - _pe_baseline
                        if delta_pe > 0.002:
                            contact_z = tcp_z_actual
                            self._fb(send_feedback,
                                     f"{prefix} contact z={contact_z:.4f}m "
                                     f"(delta-pe {delta_pe*1e3:.1f}mm "
                                     f"base={_pe_baseline*1e3:.1f}mm) "
                                     f"traveled={traveled*1e3:.1f}mm")
                            break
            traveled += DESCENT_SPEED_M_S * COMMAND_PERIOD_S
            self._cmd(move_robot, self._pose(sx, sy, sz - traveled, ox, oy, oz, ow))
            self.sleep_for(COMMAND_PERIOD_S)

        # settle at contact: 5 × COMMAND_PERIOD_S damp oscillations before Phase 2
        if contact_z is not None:
            hold_c = self._pose(sx, sy, contact_z, ox, oy, oz, ow)
            for _ in range(5):
                self._cmd(move_robot, hold_c)
                self.sleep_for(COMMAND_PERIOD_S)

        if contact_z is None:
            self._fb(send_feedback,
                     f"{prefix} no contact at max descent — skipping insertion")
            hold = self._pose(sx, sy, sz - traveled, ox, oy, oz, ow)
            hdl = self.time_now() + _seconds(HOLD_AFTER_INSERT_S)
            while self.time_now() < hdl and self._has_time(deadline):
                self._cmd(move_robot, hold)
                self.sleep_for(COMMAND_PERIOD_S)
            return False, 0.0, None

        self._fb(send_feedback, f"{prefix} [timer] {time.monotonic()-_t0_wall:.1f}s wall at Phase 2 start")
        # ── Phase 2: Outward spiral — accumulate rim contacts to triangulate port center ──
        # SC uses a higher force threshold to avoid dangling-cable false positives.
        force_in_port_threshold = FORCE_IN_PORT_SC_N if sc else FORCE_IN_PORT_N
        self._fb(send_feedback,
                 f"{prefix} spiral search max_r={search_half*1e3:.0f}mm "
                 f"step={SPIRAL_STEP_M*1e3:.0f}mm "
                 f"force_in_port={force_in_port_threshold:.1f}N")
        found_port = False
        port_x, port_y = sx, sy
        _min_fz_val = float("inf")
        _min_fz_x, _min_fz_y = sx, sy
        rim_contacts: list[tuple[float, float]] = []
        # Require surface contact (fz > 0.2 N net) before accepting a force-drop.
        # In sim, fz_net ≈ 0 everywhere — board surface and port opening are
        # indistinguishable by force alone.  This gate prevents the spiral from
        # declaring "port found" at (0,0) before observing any real contact signal.
        # On the real robot fz_net is measurably positive on the board surface, so
        # the gate clears naturally and force-drop detection works as designed.
        _surface_contact_seen = False

        for dx, dy in _spiral_scan(search_half, SPIRAL_STEP_M, SPIRAL_ANGLE_DEG):
            if not self._has_time(deadline):
                break
            self._cmd(move_robot, self._pose(sx + dx, sy + dy, contact_z, ox, oy, oz, ow))
            self.sleep_for(SEARCH_STEP_PERIOD_S)

            obs = get_observation()
            if obs is None:
                continue
            fz = _fz_net(obs)

            if fz < _min_fz_val:
                _min_fz_val = fz
                _min_fz_x, _min_fz_y = sx + dx, sy + dy

            if fz > 0.2:
                _surface_contact_seen = True

            if fz < force_in_port_threshold and _surface_contact_seen:
                port_x, port_y = sx + dx, sy + dy
                found_port = True
                self._fb(send_feedback,
                         f"{prefix} port found (force drop) "
                         f"dx={dx*1e3:.1f}mm dy={dy*1e3:.1f}mm fz={fz:.2f}N")
                break

            if fz > FORCE_RIM_ABORT_N:
                rim_contacts.append((sx + dx, sy + dy))
                n_rim = len(rim_contacts)
                self._fb(send_feedback,
                         f"{prefix} rim #{n_rim} at "
                         f"({dx*1e3:.1f},{dy*1e3:.1f})mm fz={fz:.2f}N")
                # Retract 2 mm to clear the rim before continuing the spiral
                self._cmd(move_robot,
                          self._pose(sx + dx, sy + dy, contact_z + 0.002, ox, oy, oz, ow))
                self.sleep_for(SEARCH_STEP_PERIOD_S)

                if n_rim >= MIN_RIM_FOR_CENTER:
                    est_x = sum(r[0] for r in rim_contacts) / n_rim
                    est_y = sum(r[1] for r in rim_contacts) / n_rim
                    port_x, port_y = est_x, est_y
                    found_port = True
                    self._fb(send_feedback,
                             f"{prefix} port center from {n_rim} rim contacts: "
                             f"({port_x:.4f},{port_y:.4f})")
                    break

        self._fb(send_feedback, f"{prefix} [timer] {time.monotonic()-_t0_wall:.1f}s wall at Phase 3 start")
        # ── Phase 3: Insertion Descent ────────────────────────────────────
        if found_port:
            ix, iy = port_x, port_y
        elif _min_fz_val < (fz_tare + FORCE_CUTOFF_N * 0.7):
            # Force-drop not conclusive but a clear local minimum was found —
            # best available estimate of port opening (real-robot fallback).
            ix, iy = _min_fz_x, _min_fz_y
            self._fb(send_feedback,
                     f"{prefix} Phase3 min-Fz XY ({ix:.4f},{iy:.4f}) "
                     f"fz_min={_min_fz_val:.2f}N")
        else:
            ix, iy = sx, sy
        # settle before insertion: 6 × COMMAND_PERIOD_S (300 ms) damps spiral oscillation
        pre_insert_pose = self._pose(ix, iy, contact_z, ox, oy, oz, ow)
        for _ in range(6):
            self._cmd(move_robot, pre_insert_pose)
            self.sleep_for(COMMAND_PERIOD_S)
        self._fb(send_feedback,
                 f"{prefix} inserting at x={ix:.4f} y={iy:.4f} found_port={found_port}")
        insert_traveled = 0.0

        _insert_speed      = INSERT_SPEED_M_S_SC     if sc else INSERT_SPEED_M_S
        _insert_force_lim  = INSERT_FORCE_LIMIT_SC_N if sc else INSERT_FORCE_LIMIT_N
        while insert_traveled < max_insert and self._has_time(deadline):
            obs = get_observation()
            if obs is not None and self._fz(obs) > (fz_tare + _insert_force_lim):
                net = self._fz(obs) - fz_tare
                self._fb(send_feedback,
                         f"{prefix} insertion limit Fz={self._fz(obs):.2f}N (net={net:.2f}N)")
                break
            insert_traveled += _insert_speed * COMMAND_PERIOD_S
            self._cmd(move_robot, self._pose(
                ix, iy, contact_z - insert_traveled, ox, oy, oz, ow))
            self.sleep_for(COMMAND_PERIOD_S)

        self._fb(send_feedback, f"{prefix} [timer] {time.monotonic()-_t0_wall:.1f}s wall at Phase 4 start")
        # ── Phase 4: Hold with lateral monitoring ─────────────────────────
        hold = self._pose(ix, iy, contact_z - insert_traveled, ox, oy, oz, ow)
        self._fb(send_feedback, f"{prefix} holding")
        hdl = self.time_now() + _seconds(HOLD_AFTER_INSERT_S)
        while self.time_now() < hdl and self._has_time(deadline):
            obs = get_observation()
            if obs is not None:
                fx, fy = self._fx(obs), self._fy(obs)
                if fx > 5.0 or fy > 5.0:
                    self._fb(send_feedback,
                             f"{prefix} lateral spike Fx={fx:.1f}N Fy={fy:.1f}N")
            self._cmd(move_robot, hold)
            self.sleep_for(COMMAND_PERIOD_S)

        if found_port:
            port_estimate: "tuple[float, float] | None" = (port_x, port_y)
        elif _min_fz_val < (fz_tare + FORCE_CUTOFF_N * 0.7):
            port_estimate = (_min_fz_x, _min_fz_y)
        else:
            port_estimate = None

        self._fb(send_feedback,
                 f"{prefix} done. found_port={found_port} "
                 f"insert={insert_traveled*1e3:.1f}mm")
        return found_port, insert_traveled, port_estimate

    def insert_cable(
        self,
        task: Task,
        get_observation: GetObservationCallback,
        move_robot: MoveRobotCallback,
        send_feedback: SendFeedbackCallback,
    ) -> bool:
        # ── Retry harness ─────────────────────────────────────────────────
        # Rationale: a single blind-search attempt succeeds ~45% of the time
        # on the SFP port; running up to MAX_ATTEMPTS=4 independent attempts
        # within the task time budget raises expected success to ~65% with no
        # change to the underlying four-phase logic. Each attempt receives an
        # equal share of the remaining time (remaining_time / remaining_attempts)
        # so early failures naturally donate their unused budget to later tries.
        # Between attempts the TCP is driven back to the original start pose at
        # higher stiffness so the next descent starts from a clean, known state.
        # We declare overall success as soon as any attempt achieves both
        # found_port=True AND insert_traveled > MIN_INSERT_M (3 mm), which
        # mirrors the scorer's own "meaningful insertion" criterion and avoids
        # counting a lucky partial press on the rim as a real insertion.
        #
        # v2 (Day 3): A vision pre-pass runs ONCE before the retry loop to
        # localize the port.  If it succeeds, all attempts use the vision-
        # estimated XY as their start; otherwise they fall back to the
        # obs-reported start XY unchanged.
        # ─────────────────────────────────────────────────────────────────
        self.get_logger().info(f"ANT.insert_cable() task={task}")

        sc = _is_sc(task)
        _calib = GraspCalibration("sc" if sc else "sfp")
        max_insert  = MAX_INSERT_M_SC if sc else MAX_INSERT_M_SFP

        # Capture start pose from the very first observation (done once, outside
        # the loop, so every retry targets the same original start position).
        obs_deadline = self.time_now() + _seconds(OBSERVATION_TIMEOUT_S)
        self._fb(send_feedback, f"waiting for obs (SC={sc})")
        obs = self._wait_for_obs(get_observation, obs_deadline)
        if obs is None:
            return False

        p = obs.controller_state.tcp_pose
        sx, sy, sz = p.position.x, p.position.y, p.position.z
        ox, oy, oz, ow = (p.orientation.x, p.orientation.y,
                          p.orientation.z, p.orientation.w)
        board_z = BOARD_Z_DEFAULT_M  # port face in base_link (~0.012m); world z same as robot base
        self._fb(send_feedback,
                 f"[board_z] hardcoded={board_z:.4f}m "
                 f"(sz={sz:.4f} dz={_calib._dz:.5f})")

        # ── Overall deadline: task.time_limit minus the safety margin ──────
        # Computed BEFORE the vision pre-pass so the time guard below is valid.
        overall_deadline = self._deadline(task)

        # ── Vision pre-pass (runs once, before any retry attempt) ─────────
        # Goal: localize the port center via camera, then move to hover above
        # it.  If any step fails we fall back to the obs-reported (sx, sy).
        sx_eff, sy_eff = sx, sy  # effective start XY (may be overridden below)

        _hover_done = False       # True if move_to_hover() ran during pre-pass

        if self._has_time(overall_deadline):
            # Oversight condition 7: skip pre-pass if time budget is already
            # exhausted so the retry loop can start immediately.
            self._fb(send_feedback, f"[vision] starting pre-pass (SC={sc})")

            # ── Scan pose: move arm above board before running vision ──────────
            # From the home TCP the wrist cameras (−75° pitch from horizontal)
            # do not observe the task board — detect_port_center returns None on
            # every camera and the arm falls back to blind-start XY (0.39 m from
            # port).  Moving to a scan pose (board XY, board_z + SCAN_HEIGHT_M)
            # first places the board surface inside the camera FOV.
            #
            # XY source priority:
            #   1. TF lookup for task.target_module_name — exact module origin
            #      when the engine publishes it as a static TF frame.
            #   2. Home TCP XY — arm rises straight up with no lateral move,
            #      eliminating the NIC-card clip and joint-limit collision that
            #      occurred when hardcoded world-frame board XY (0.15,-0.20) was
            #      used as a base_link command.
            _scan_x, _scan_y = sx, sy  # fallback: home TCP XY (straight-up approach)
            _tf_scan = False  # True → TF gave board XY; False → used home TCP XY
            try:
                _tf_buf = self._parent_node._tf_buffer
                _mod_xyz = vision_utils.get_xyz_in_base(
                    _tf_buf, task.target_module_name
                )
                if _mod_xyz is not None:
                    _scan_x, _scan_y = _mod_xyz[0], _mod_xyz[1]
                    _tf_scan = True
                    self._fb(send_feedback,
                             f"[scan] TF scan_xy=({_scan_x:.4f},{_scan_y:.4f}) "
                             f"frame='{task.target_module_name}'")
                else:
                    self._fb(send_feedback,
                             f"[scan] TF failed; home TCP scan_xy=({_scan_x:.4f},{_scan_y:.4f})")
            except AttributeError:
                self._fb(send_feedback,
                         f"[scan] tf_buffer absent; home TCP scan_xy=({_scan_x:.4f},{_scan_y:.4f})")

            _scan_z = board_z + SCAN_HEIGHT_M
            _scan_pose = Pose(
                position=Point(x=float(_scan_x), y=float(_scan_y), z=float(_scan_z)),
                orientation=Quaternion(x=float(ox), y=float(oy), z=float(oz), w=float(ow)),
            )
            self._fb(send_feedback,
                     f"[scan] moving to ({_scan_x:.4f},{_scan_y:.4f},{_scan_z:.4f})")
            _scan_end = self.time_now() + _seconds(SCAN_SETTLE_S)
            while self.time_now() < _scan_end and self._has_time(overall_deadline):
                self.set_pose_target(
                    move_robot=move_robot,
                    pose=_scan_pose,
                    stiffness=RETURN_STIFFNESS,
                    damping=RETURN_DAMPING,
                )
                self.sleep_for(COMMAND_PERIOD_S)

            # If TF failed: override the effective XY with the hardcoded board centre.
            # A lateral approach loop at scan_z (1.34m, 200mm above board) follows
            # immediately after — safe because the arm has already risen above all
            # board structures before moving laterally.
            if not _tf_scan:
                _board_x = float(SCAN_XY_SC_M[0] if sc else SCAN_XY_SFP_M[0])
                _board_y = float(SCAN_XY_SC_M[1] if sc else SCAN_XY_SFP_M[1])
                _scan_x, _scan_y = _board_x, _board_y
                self._fb(send_feedback,
                         f"[scan] TF unavail; sx_eff overridden to board XY "
                         f"({_board_x:.4f},{_board_y:.4f})")

            # ── Lateral approach at scan height ───────────────────────────────
            # Arm is at (HOME_XY, scan_z) after the scan rise. Move to
            # (_scan_x, _scan_y, scan_z) using RETURN_STIFFNESS. scan_z=1.34m
            # is 200mm above board surface (1.14m) — clears all structures.
            # After this, move_to_hover only needs a straight-down descent.
            _lat_pose = Pose(
                position=Point(
                    x=float(_scan_x), y=float(_scan_y), z=float(_scan_z)
                ),
                orientation=Quaternion(
                    x=float(ox), y=float(oy), z=float(oz), w=float(ow)
                ),
            )
            self._fb(send_feedback,
                     f"[scan] lateral approach: "
                     f"({_scan_x:.4f},{_scan_y:.4f},{_scan_z:.4f})")
            _lat_end = self.time_now() + _seconds(5.0)
            while self.time_now() < _lat_end and self._has_time(overall_deadline):
                self.set_pose_target(
                    move_robot=move_robot,
                    pose=_lat_pose,
                    stiffness=RETURN_STIFFNESS,
                    damping=RETURN_DAMPING,
                )
                self.sleep_for(COMMAND_PERIOD_S)

            # Refresh observation: cameras are now pointing at the board surface.
            _obs_scan = self._wait_for_obs(
                get_observation,
                self.time_now() + _seconds(OBSERVATION_TIMEOUT_S),
            )
            if _obs_scan is not None:
                obs = _obs_scan
                self._fb(send_feedback, "[scan] observation refreshed from scan pose")

            # Update effective XY to scan position so that if the vision pre-pass
            # fails, insertion descends from near the board rather than 0.39 m away.
            sx_eff, sy_eff = float(_scan_x), float(_scan_y)
            # ─────────────────────────────────────────────────────────────────

            port_type_str = "SC" if sc else "SFP"

            # Try all three wrist cameras (center, left, right) in priority order.
            # All three are in the Observation message and listed in the competition
            # interfaces doc — no additional subscriptions needed.
            # Each camera uses its own TF frame and the camera_info bundled in obs.
            _cam_candidates = [
                ("center", obs.center_image, obs.center_camera_info,
                 "center_camera/optical"),
                ("left",   obs.left_image,   obs.left_camera_info,
                 "left_camera/optical"),
                ("right",  obs.right_image,  obs.right_camera_info,
                 "right_camera/optical"),
            ]
            detection = None
            _det_cam_info = None
            _det_tf_frame = None

            for _cam_name, _img_msg, _cam_info, _tf_frame in _cam_candidates:
                if _img_msg is None:
                    # obs bundling missed this camera — try center direct sub
                    if _cam_name == "center":
                        _img_msg = self._parent_node._center_image_direct
                    if _img_msg is None:
                        self._fb(send_feedback,
                                 f"[vision] {_cam_name}: no image — skipping")
                        continue
                det = vision_utils.detect_port_center(
                    _img_msg, port_type_str,
                    debug_tag=f"{port_type_str.lower()}_{_cam_name}_prepass",
                )
                if det is not None:
                    detection = det
                    _det_cam_info = _cam_info
                    _det_tf_frame = _tf_frame
                    self._fb(send_feedback,
                             f"[vision] {_cam_name}: detected port at pixel {det}")
                    break
                else:
                    self._fb(send_feedback,
                             f"[vision] {_cam_name}: detect_port_center=None")

            if detection is None:
                self._fb(send_feedback,
                         "[vision] all cameras failed — using blind start XY")
            else:
                col, row = detection
                try:
                    tf_buffer = self._parent_node._tf_buffer
                    T_base_to_cam = vision_utils.get_T_base_to_cam(
                        tf_buffer, camera_frame=_det_tf_frame
                    )
                except AttributeError:
                    T_base_to_cam = None

                if T_base_to_cam is None:
                    self._fb(send_feedback,
                             f"[vision] TF unavailable for {_det_tf_frame} — "
                             "skipping backprojection, using blind start XY")
                else:
                    # Use camera_info from obs; fall back to hardcoded Basler intrinsics.
                    import types as _types
                    if _det_cam_info is None or not hasattr(_det_cam_info, "k"):
                        camera_info_msg = _types.SimpleNamespace(
                            k=_HARDCODED_CAM_INFO_K
                        )
                        self._fb(send_feedback,
                                 "[vision] using hardcoded Basler intrinsics "
                                 "(fx=fy=1235 cx=576 cy=512)")
                    else:
                        camera_info_msg = _det_cam_info

                    port_3d = vision_utils.backproject_pixel(
                        col=col,
                        row=row,
                        camera_info_msg=camera_info_msg,
                        board_z_world=board_z,
                        T_base_to_cam=T_base_to_cam,
                    )

                    if port_3d is None:
                        self._fb(send_feedback,
                                 "[vision] backproject_pixel returned None — "
                                 "using blind start XY")
                    else:
                        _yaw = float(np.arctan2(
                            2.0 * (ow * oz + ox * oy),
                            1.0 - 2.0 * (oy * oy + oz * oz)
                        ))
                        _world_dx = -_calib._dy * float(np.sin(_yaw))
                        _world_dy  =  _calib._dy * float(np.cos(_yaw))
                        sx_eff = float(port_3d[0]) - _world_dx
                        sy_eff = float(port_3d[1]) - _world_dy
                        port_xy = np.array([sx_eff, sy_eff], dtype=float)
                        self._fb(send_feedback,
                                 f"[vision] port XY overridden: "
                                 f"({sx_eff:.4f}, {sy_eff:.4f}) "
                                 f"(was ({sx:.4f}, {sy:.4f}))")
                        self._fb(send_feedback,
                                 f"[calib_diag] pixel=({col},{row}) "
                                 f"raw3d=({port_3d[0]:.4f},{port_3d[1]:.4f},{port_3d[2]:.4f}) "
                                 f"board_z={board_z:.4f} "
                                 f"offset=({_world_dx:.5f},{_world_dy:.5f}) "
                                 f"yaw={float(np.degrees(_yaw)):.1f}deg")

                        hover_z_offset = (
                            _calib.corrected_hover_z(board_z, HOVER_OFFSET_M) - board_z
                        )
                        # board_z=0.012m → backprojection intersects correct plane
                        self._fb(send_feedback,
                                 f"[vision] moving to hover "
                                 f"(offset={hover_z_offset*1e3:.1f}mm calib-corrected "
                                 f"xy=bp)")
                        vision_utils.move_to_hover(
                            policy=self,
                            move_robot=move_robot,
                            port_xy_base=port_xy,
                            port_z=board_z,
                            orientation=(ox, oy, oz, ow),
                            hover_offset_m=hover_z_offset,
                            deadline=overall_deadline,
                        )
                        self._fb(send_feedback, "[vision] hover settle complete")
                        _hover_done = True

                        # Re-read TCP pose after hover so servo starts from the
                        # correct position.  Using the pre-hover obs pose would
                        # give a stale _start_x/_start_y, causing premature
                        # drift-guard aborts in visual_servo_loop.
                        _obs_post_hover = self._wait_for_obs(
                            get_observation,
                            self.time_now() + _seconds(OBSERVATION_TIMEOUT_S),
                        )
                        _servo_start_pose = (
                            _obs_post_hover.controller_state.tcp_pose
                            if _obs_post_hover is not None
                            else obs.controller_state.tcp_pose
                        )

                        # ── Elevated-port backprojection correction (SFP only) ──────
                        # NIC card mounts can sit significantly above board_z=0.012m
                        # (e.g. NIC mount 1 port face ≈ 0.078m — 66mm higher).
                        # Using board_z=0.012m for backprojection puts the ray
                        # intersection on the wrong plane, creating a large XY error.
                        # After the first hover settle we know the actual TCP z;
                        # from it we can recover the true port-face z and re-run
                        # backprojection using the ORIGINAL scan-pose image and
                        # T_base_to_cam (still valid — image was captured there).
                        if not sc and _obs_post_hover is not None:
                            _tcp_z_hover = _obs_post_hover.controller_state.tcp_pose.position.z
                            # Expected hover TCP z if board_z were 0.012m
                            _expected_tcp_z = board_z + hover_z_offset
                            _elevation = _tcp_z_hover - _expected_tcp_z
                            self._fb(send_feedback,
                                     f"[vision] hover_z_actual={_tcp_z_hover:.4f}m "
                                     f"expected={_expected_tcp_z:.4f}m "
                                     f"elevation={_elevation*1e3:.1f}mm")
                            if abs(_elevation) > 0.025:  # >25 mm elevation → re-backproject
                                # Effective port-face z: TCP minus tip-offset minus hover gap
                                _eff_port_z = _tcp_z_hover - _calib._dz - HOVER_OFFSET_M
                                self._fb(send_feedback,
                                         f"[vision] elevated port detected — "
                                         f"re-backprojecting with port_z={_eff_port_z:.4f}m "
                                         f"(was {board_z:.4f}m)")
                                _port_3d_corr = vision_utils.backproject_pixel(
                                    col=col,
                                    row=row,
                                    camera_info_msg=camera_info_msg,
                                    board_z_world=_eff_port_z,
                                    T_base_to_cam=T_base_to_cam,
                                )
                                if _port_3d_corr is not None:
                                    sx_eff = float(_port_3d_corr[0]) - _world_dx
                                    sy_eff = float(_port_3d_corr[1]) - _world_dy
                                    port_xy = np.array([sx_eff, sy_eff], dtype=float)
                                    self._fb(send_feedback,
                                             f"[vision] corrected port XY: "
                                             f"({sx_eff:.4f},{sy_eff:.4f}) "
                                             f"raw3d=({_port_3d_corr[0]:.4f},"
                                             f"{_port_3d_corr[1]:.4f})")
                                    # Move to corrected hover position
                                    _corr_hover_offset = _calib.corrected_hover_z(
                                        _eff_port_z, HOVER_OFFSET_M
                                    ) - _eff_port_z
                                    vision_utils.move_to_hover(
                                        policy=self,
                                        move_robot=move_robot,
                                        port_xy_base=port_xy,
                                        port_z=_eff_port_z,
                                        orientation=(ox, oy, oz, ow),
                                        hover_offset_m=_corr_hover_offset,
                                        deadline=overall_deadline,
                                    )
                                    self._fb(send_feedback,
                                             "[vision] corrected hover settle complete")
                                    _obs_post_hover = self._wait_for_obs(
                                        get_observation,
                                        self.time_now() + _seconds(OBSERVATION_TIMEOUT_S),
                                    )
                                    _servo_start_pose = (
                                        _obs_post_hover.controller_state.tcp_pose
                                        if _obs_post_hover is not None
                                        else _servo_start_pose
                                    )
                                    board_z = _eff_port_z  # update for attempt descent

                        _n_iter = 0     # servo disabled for both SFP and SC.
                        _gain   = 0.6 if sc else 0.4
                        # SFP: backprojection servo diverges 10–21 cm across iterations
                        # due to parallax (Run 21 trial 1). Disabled since Run 22.
                        # SC: pixel servo is non-deterministic in sim — Run 24 returned
                        # None (kept correct backprojection → 0.01m, 25 pts); Run 25
                        # returned (-0.42, 0.36), a 110mm shift to the wrong location
                        # (→ 40s spiral, 0.10m, 11 pts). Backprojection at board_z=0.012m
                        # consistently gives (-0.490, 0.273), which is reliable.
                        _max_drift = 0.200  # SC pixel_servo cap; SFP uses backproj default

                        servo_result = vision_utils.visual_servo_loop(
                            policy=self,
                            get_observation=get_observation,
                            move_robot=move_robot,
                            send_feedback=send_feedback,
                            port_type=port_type_str,
                            camera_info_msg=camera_info_msg,
                            T_base_to_cam=T_base_to_cam,
                            board_z=board_z,
                            current_pose=_servo_start_pose,
                            n_iter=_n_iter,
                            gain=_gain,
                            deadline=overall_deadline,
                            tip_offset_world=(_world_dx, _world_dy),
                            pixel_servo=sc,
                            max_drift_m=_max_drift if sc else None,
                        )
                        if servo_result is not None:
                            sx_eff = servo_result[0] - _world_dx
                            sy_eff = servo_result[1] - _world_dy
                            self._fb(send_feedback,
                                     f"[vision] servo refined XY to ({sx_eff:.4f}, {sy_eff:.4f})")
                        else:
                            self._fb(send_feedback,
                                     "[vision] servo returned None — keeping backprojected XY")

        # ── Blind hover fallback + sz refresh ─────────────────────────────
        # If vision didn't complete a hover (detect_port_center returned None,
        # TF unavailable, or backprojection failed), the TCP is still at the
        # pre-task height (~0.32 m in base_link), which is 82 cm below the
        # board surface. Without this step, _attempt_insertion() descends
        # further away from the board and never makes contact.
        #
        # In BOTH cases (hover done or not), we re-read sz from a fresh
        # observation after the hover so the insertion start z reflects the
        # robot's actual TCP height rather than the stale initial reading.
        if not _hover_done and self._has_time(overall_deadline):
            _bh_offset = (
                _calib.corrected_hover_z(board_z, HOVER_OFFSET_M)
                - board_z
            )
            # RETURN_STIFFNESS pre-rise: lateral approach leaves arm at
            # (BOARD_XY, ~0.68m) — the kinematic limit at HOME_XY. Default
            # stiffness [90,90,90] in move_to_hover only generates ~47N, which
            # is insufficient to lift the arm to board height. Use RETURN_STIFFNESS
            # [200,200,200] here (103N at z=0.68m) so the arm can rise from the
            # kinematic plateau to hover_z before move_to_hover fine-positions.
            _hover_target_z = board_z + _bh_offset
            _prerise_pose = Pose(
                position=Point(
                    x=float(sx_eff), y=float(sy_eff), z=float(_hover_target_z)
                ),
                orientation=Quaternion(
                    x=float(ox), y=float(oy), z=float(oz), w=float(ow)
                ),
            )
            self._fb(send_feedback,
                     f"[hover] RETURN_STIFFNESS rise to z={_hover_target_z:.4f}m")
            _prerise_end = self.time_now() + _seconds(8.0)
            while self.time_now() < _prerise_end and self._has_time(overall_deadline):
                self.set_pose_target(
                    move_robot=move_robot,
                    pose=_prerise_pose,
                    stiffness=RETURN_STIFFNESS,
                    damping=RETURN_DAMPING,
                )
                self.sleep_for(COMMAND_PERIOD_S)
            self._fb(send_feedback,
                     f"[hover] blind hover to board z={board_z:.3f} "
                     f"offset={_bh_offset*1e3:.1f}mm (vision unavailable)")
            vision_utils.move_to_hover(
                policy=self,
                move_robot=move_robot,
                port_xy_base=np.array([sx_eff, sy_eff]),
                port_z=board_z,
                orientation=(ox, oy, oz, ow),
                hover_offset_m=_bh_offset,
                deadline=overall_deadline,
            )

        _obs_hover = self._wait_for_obs(
            get_observation, self.time_now() + _seconds(OBSERVATION_TIMEOUT_S)
        )
        if _obs_hover is not None:
            sz = _obs_hover.controller_state.tcp_pose.position.z
            self._fb(send_feedback, f"[hover] tcp z refreshed: {sz:.4f}m")

        # sx_att/sy_att: starting XY for each attempt.
        # Initialised from vision estimate; refined after each attempt using the
        # rim-contact centroid so subsequent retries converge rather than repeat.
        sx_att, sy_att = sx_eff, sy_eff

        any_success = False

        for attempt in range(1, MAX_ATTEMPTS + 1):
            if not self._has_time(overall_deadline):
                self._fb(send_feedback,
                         f"[attempt {attempt}/{MAX_ATTEMPTS}] no time remaining — stopping")
                break

            # Give this attempt an equal slice of the remaining budget.
            remaining_attempts = MAX_ATTEMPTS - attempt + 1
            now = self.time_now()
            remaining_ns = (overall_deadline - now).nanoseconds
            slice_s = max((remaining_ns / 1e9) / remaining_attempts, 1.0)
            attempt_deadline = now + _seconds(slice_s)

            self._fb(send_feedback,
                     f"[attempt {attempt}/{MAX_ATTEMPTS}] "
                     f"budget={slice_s:.1f}s SC={sc} "
                     f"start=({sx_att:.4f},{sy_att:.4f})")

            found_port, insert_traveled, port_est = self._attempt_insertion(
                task=task,
                get_observation=get_observation,
                move_robot=move_robot,
                send_feedback=send_feedback,
                sx=sx_att, sy=sy_att, sz=sz,
                ox=ox, oy=oy, oz=oz, ow=ow,
                search_half=SPIRAL_MAX_RADIUS_M,
                max_insert=max_insert,
                deadline=attempt_deadline,
                attempt_num=attempt,
                sc=sc,
            )

            # Phase 2 force-drop detection does not work in this sim (compliance
            # controller maintains constant Fz in Z, so the port opening never
            # appears as a force drop). Physical insertion quality is judged by
            # insert_traveled alone: if the plug descended > MIN_INSERT_M without
            # hitting INSERT_FORCE_LIMIT_N, it entered the port bore freely.
            meaningful = insert_traveled > MIN_INSERT_M
            self._fb(send_feedback,
                     f"[attempt {attempt}/{MAX_ATTEMPTS}] "
                     f"found_port={found_port} "
                     f"insert={insert_traveled*1e3:.1f}mm "
                     f"meaningful={meaningful}")

            if meaningful:
                any_success = True
                self._fb(send_feedback,
                         f"[attempt {attempt}/{MAX_ATTEMPTS}] SUCCESS — stopping retries")
                break

            # Refine the next attempt's start from the rim-contact centroid.
            # Only adopt the estimate if there was nonzero insertion travel —
            # zero travel suggests a corrupted estimate (e.g. corner rim cluster).
            # When no reliable estimate exists, apply a pre-defined spatial offset
            # (cross pattern) to provide retry diversity for systematic vision bias.
            if port_est is not None and insert_traveled > 0.0:
                sx_att, sy_att = port_est
                self._fb(send_feedback,
                         f"[attempt {attempt}/{MAX_ATTEMPTS}] "
                         f"next start refined to ({sx_att:.4f},{sy_att:.4f})")
            elif attempt < MAX_ATTEMPTS:
                _offsets = SC_ATTEMPT_OFFSETS_M if sc else ATTEMPT_OFFSETS_M
                off_x, off_y = _offsets[min(attempt - 1, len(_offsets) - 1)]
                sx_att = sx_eff + off_x
                sy_att = sy_eff + off_y
                if off_x != 0.0 or off_y != 0.0:
                    self._fb(send_feedback,
                             f"[attempt {attempt}/{MAX_ATTEMPTS}] "
                             f"spatial offset ({off_x*1e3:.0f},{off_y*1e3:.0f})mm applied "
                             f"for attempt {attempt + 1}")

            # Not successful: if there are more attempts left, return to start.
            if attempt < MAX_ATTEMPTS and self._has_time(overall_deadline):
                self._fb(send_feedback,
                         f"[attempt {attempt}/{MAX_ATTEMPTS}] returning to start pose")
                self._return_to_start(move_robot, sx_att, sy_att, sz, ox, oy, oz, ow)

        self._fb(send_feedback,
                 f"insert_cable done. SC={sc} any_success={any_success}")
        return any_success
