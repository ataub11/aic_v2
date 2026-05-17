#
#  Copyright (C) 2026 Intrinsic Innovation LLC
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.
#

"""
vision_utils.py — AIC v2 Day 2 vision primitives (Eng C + Eng D)

Implements the four perception helpers that ANT v2 will call during the
port-localization pipeline:

  detect_port_center      — pixel-level port detection (SFP or SC)
  backproject_pixel       — pixel → 3-D point via plane intersection
  move_to_hover           — move TCP to hover pose above port
  visual_servo_loop       — closed-loop XY alignment driven by perception

Design reference: /home/ataub/Repos/aic_v2/day1_outputs/EngCD_design_doc.md
                  (Section 2 – Port Localization, Day 11 scope)

Importable standalone — no imports from ANT.py or other policy files.
"""

from __future__ import annotations

import logging
import os
import time
from pathlib import Path

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# ML model cache — loaded once per process, shared across calls.
# ---------------------------------------------------------------------------
_sfp_onnx_session = None          # onnxruntime.InferenceSession | None
_sfp_template_gray: np.ndarray | None = None  # 2-D grayscale template array

# ---------------------------------------------------------------------------
# Module-level logger.  When running inside a ROS node, callers may replace
# this with their own logger wrapper.
# ---------------------------------------------------------------------------
_log = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Debug image output
# ---------------------------------------------------------------------------
_DEBUG_IMG_DIR: str = "/home/ataub/aic_results/debug_images"
_debug_call_counter: int = 0


def _dbg(tag: str, suffix: str, img: np.ndarray) -> None:
    """Write a debug image; silently no-ops if tag is empty or write fails."""
    if not tag:
        return
    try:
        os.makedirs(_DEBUG_IMG_DIR, exist_ok=True)
        fname = f"{_debug_call_counter:04d}_{tag}_{suffix}.png"
        cv2.imwrite(os.path.join(_DEBUG_IMG_DIR, fname), img)
    except Exception as exc:
        _log.debug("_dbg: write failed: %s", exc)

# ---------------------------------------------------------------------------
# Physical constants
# ---------------------------------------------------------------------------

# Wrist cameras (Basler acA2440-20gc, 1152×1024, fx≈1235 px) are mounted on the
# wrist — working distance at hover ≈ 150–300 mm from the SFP port face.
# SFP cage outer ≈ 13 mm × 9 mm → at 200 mm WD → 80 px × 55 px → area ≈ 4 400 px².
# Inner opening ≈ 8 mm × 6 mm → at 200 mm WD → 49 px × 37 px → area ≈ 1 800 px².
#
# IMPORTANT: area here is minAreaRect(w*h), NOT cv2.contourArea.  Contour area
# is the polygon fill area (wrong for thin/diagonal edges).  minAreaRect area
# correctly captures the bounding box of any edge feature.
# Range [800, 8000] covers SFP port face at 150–350 mm working distance with
# 20% margin.  At 200 mm WD, inner opening ≈ 1800 px², outer ≈ 4400 px².
_SFP_AREA_MIN_PX2: int = 800
_SFP_AREA_MAX_PX2: int = 8000
_SFP_ASPECT_RATIO: float = 1.5  # width / height target; ±40% tolerance below

# Proximity gate for aperture candidates when LED is found.
# Only contours within this pixel radius of LED_GUIDE are considered.
# 200 px at 576px image width covers ≈ ±35 mm at 200 mm WD — enough to reach
# the port from the LED, but far enough to exclude panel-frame diagonals.
_SFP_LED_PROXIMITY_PX: int = 300

# SC ferrule radius range calibrated to actual Trial 3 working distance (Eng B Day 3).
# fx=1235 px, ferrule dia=10.8 mm. At 100 mm WD: r=66.8 px; at 300 mm WD: r=22.3 px.
# Range [19, 74] covers 100–300 mm with 10% margin. Prior [6, 18] was for 400–600 mm
# and missed the ferrule entirely at the nominal ~150 mm approach distance.
_SC_HOUGH_RADIUS_MIN_PX: int = 19
_SC_HOUGH_RADIUS_MAX_PX: int = 74

# Convergence threshold for visual servo (metres)
_SERVO_CONVERGE_M: float = 0.0005  # 0.5 mm


# ===========================================================================
# Helper: get_T_base_to_cam / get_xyz_in_base
# ===========================================================================

def get_xyz_in_base(
    tf_buffer,
    target_frame: str,
    base_frame: str = "base_link",
    timeout_sec: float = 0.5,
) -> "tuple[float, float, float] | None":
    """Return (x, y, z) of target_frame origin expressed in base_frame, or None.

    Uses the same tf2 lookup pattern as get_T_base_to_cam but returns only the
    translation vector.  Intended for locating task-board module frames (e.g.
    ``nic_card_mount_0``) when the engine publishes them as static TF.
    """
    import rclpy.time
    import rclpy.duration
    try:
        stamped = tf_buffer.lookup_transform(
            base_frame,
            target_frame,
            rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=timeout_sec),
        )
        t = stamped.transform.translation
        return (float(t.x), float(t.y), float(t.z))
    except Exception as exc:
        _log.warning(
            "get_xyz_in_base: lookup '%s'→'%s' failed: %s",
            target_frame, base_frame, exc,
        )
        return None


def get_T_base_to_cam(
    tf_buffer,
    camera_frame: str = "center_camera/optical",
    base_frame: str = "base_link",
    timeout_sec: float = 1.0,
) -> np.ndarray | None:
    """Look up camera-to-base_link 4x4 transform from tf2.

    Returns a 4x4 numpy array (rotation + translation) expressing the pose of
    ``camera_frame`` in ``base_frame``, or ``None`` on lookup failure.

    The transform satisfies:  p_base = T_base_to_cam @ p_cam
    (i.e. it maps homogeneous points from camera coordinates to base_link).

    Parameters
    ----------
    tf_buffer:
        A ``tf2_ros.Buffer`` (or ``BufferClient``) instance.
    camera_frame:
        TF frame name for the camera.  Default ``"center_camera/optical"``,
        which is the Z-forward optical frame published by the Gazebo camera
        sensor (see aic_assets/models/Basler Camera/basler_camera_macro.xacro,
        ``optical_frame_id`` field, with ``center_camera_tf_prefix="center_camera/"``
        set in aic_description/urdf/ur_gz.urdf.xacro).
        Frame hierarchy: center_camera/camera_link → center_camera/sensor_link
        → center_camera/optical.  Do NOT use the bare "center_camera_link"
        (that frame does not exist in the sim TF tree).
    base_frame:
        TF frame to express the result in (default ``"base_link"``, the UR arm base).
    timeout_sec:
        How long to wait for the transform before giving up (seconds).

    Returns
    -------
    np.ndarray | None
        4x4 homogeneous transform matrix, or ``None`` if the lookup fails.
    """
    # Import rclpy types inside the function so this module stays importable
    # in non-ROS contexts (e.g. unit tests that mock tf_buffer).
    import rclpy.time
    import rclpy.duration

    try:
        stamped = tf_buffer.lookup_transform(
            base_frame,
            camera_frame,
            rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=timeout_sec),
        )
    except Exception as exc:  # catches TransformException, TimeoutException, etc.
        _log.warning(
            "get_T_base_to_cam: tf2 lookup '%s' -> '%s' failed: %s",
            camera_frame, base_frame, exc,
        )
        return None

    t = stamped.transform.translation
    q = stamped.transform.rotation  # x, y, z, w (geometry_msgs convention)

    # --- Quaternion to rotation matrix (pure numpy, no scipy) ----------------
    # Using the standard formula for unit quaternion (x, y, z, w):
    qx, qy, qz, qw = q.x, q.y, q.z, q.w

    # Normalise to guard against minor numerical drift
    norm = (qx**2 + qy**2 + qz**2 + qw**2) ** 0.5
    if norm < 1e-10:
        _log.warning("get_T_base_to_cam: quaternion has near-zero norm; returning None")
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    # Rotation matrix rows (row-major for clarity)
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r02 = 2.0 * (qx * qz + qy * qw)

    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qx * qw)

    r20 = 2.0 * (qx * qz - qy * qw)
    r21 = 2.0 * (qy * qz + qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)

    T = np.array(
        [
            [r00, r01, r02, t.x],
            [r10, r11, r12, t.y],
            [r20, r21, r22, t.z],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
    return T


# ===========================================================================
# Helper: get_board_z
# ===========================================================================

def get_board_z(task=None, default: float = 0.012) -> float:
    """Get the Z coordinate of the task board surface in base_link.

    Reads a board Z position from the task object if a recognised field is
    present; otherwise returns ``default``.

    The sample_config.yaml sets ``z: 1.14`` for the task board pose, so the
    default mirrors that value.

    Parameters
    ----------
    task:
        An ``aic_task_interfaces/Task`` message (or any object with optional
        board-pose attributes), or ``None``.  The function probes for:

        * ``task.task_board_pose.position.z``
        * ``task.board_pose.position.z``
        * ``task.board_z``

        in that order.  If none are present the ``default`` is returned.

        Note: As of the current Task.msg definition (aic_task_interfaces v2),
        none of the above fields exist — the message carries only task
        identification strings (cable_name, plug_name, port_name, etc.) and
        a time_limit.  The function therefore always returns ``default`` for
        real Task messages; the probe logic is retained for forward-compat when
        the field is added.

    default:
        Fallback Z value in metres (default ``1.14``).

    Returns
    -------
    float
        Z coordinate of the board surface in base_link (metres).
    """
    if task is not None:
        # Probe in order of most-to-least specific field names.
        for attr in ("task_board_pose", "board_pose"):
            try:
                z = getattr(task, attr).position.z
                _log.debug("get_board_z: read z=%.4f from task.%s.position.z", z, attr)
                return float(z)
            except AttributeError:
                pass
        try:
            z = task.board_z
            _log.debug("get_board_z: read z=%.4f from task.board_z", z)
            return float(z)
        except AttributeError:
            pass

    _log.debug("get_board_z: no board_z field found on task; using default=%.4f", default)
    return default


# ===========================================================================
# 1. detect_port_center
# ===========================================================================

def detect_port_center(
    image_msg,
    port_type: str,
    debug_tag: str = "",
) -> tuple[int, int] | None:
    """Detect the pixel-space centroid of a port aperture.

    Supports two port types found on the AIC task board:

    * ``"SFP"`` — Small Form-factor Pluggable cage on a NIC card (Zone 1).
      Approach: Canny edge detector followed by rectangular contour filtering.
      The best candidate is the contour whose bounding rectangle has an aspect
      ratio closest to 1.5:1 (W:H) and whose area lies within
      [_SFP_AREA_MIN_PX2, _SFP_AREA_MAX_PX2].

    * ``"SC"`` — Subscriber Connector ferrule (Zone 2).
      Approach: Hough Circle Transform on a blurred grayscale image.  The
      radius search range (_SC_HOUGH_RADIUS_MIN_PX to _SC_HOUGH_RADIUS_MAX_PX)
      is calibrated to the SC ferrule diameter at the expected working
      distance (~300–600 mm).

    Parameters
    ----------
    image_msg:
        A ``sensor_msgs/Image`` message.  The function decodes the raw byte
        buffer using OpenCV.  Supported encodings: ``bgr8``, ``rgb8``,
        ``mono8``, ``16UC1``.
    port_type:
        ``"SFP"`` or ``"SC"`` (case-sensitive).

    Returns
    -------
    tuple[int, int] | None
        ``(col, row)`` pixel coordinates of the best detected port centroid,
        or ``None`` if no candidate was found.
    """
    # --- Decode ROS image message to a numpy array --------------------------
    img = _decode_image_msg(image_msg)
    if img is None:
        _log.warning("detect_port_center: failed to decode image message")
        return None

    port_upper = port_type.upper()
    if port_upper == "SFP":
        return _detect_sfp(img, debug_tag=debug_tag)
    elif port_upper == "SC":
        return _detect_sc(img, debug_tag=debug_tag)
    else:
        raise ValueError(
            f"detect_port_center: unknown port_type '{port_type}' "
            f"(normalized: '{port_upper}'). Expected 'SFP' or 'SC'."
        )


def _decode_image_msg(image_msg) -> np.ndarray | None:
    """Convert a sensor_msgs/Image message to a BGR uint8 numpy array.

    Works with the encodings used by the AIC simulation (bgr8 / rgb8 /
    mono8).  Falls back to a raw reshape for unknown 8-bit encodings.
    """
    if image_msg is None:
        return None
    try:
        encoding: str = image_msg.encoding.lower()
        height: int = image_msg.height
        width: int = image_msg.width
        raw = np.frombuffer(bytes(image_msg.data), dtype=np.uint8)

        if encoding in ("bgr8", "rgb8"):
            img = raw.reshape((height, width, 3))
            if encoding == "rgb8":
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif encoding == "mono8":
            img = raw.reshape((height, width))
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        elif encoding == "16uc1":
            raw16 = np.frombuffer(bytes(image_msg.data), dtype=np.uint16)
            img16 = raw16.reshape((height, width))
            # Normalise to 8-bit for detection
            img8 = cv2.normalize(img16, None, 0, 255, cv2.NORM_MINMAX).astype(
                np.uint8
            )
            img = cv2.cvtColor(img8, cv2.COLOR_GRAY2BGR)
        else:
            # Generic fallback: assume 8-bit per channel
            n_channels = len(raw) // (height * width)
            if n_channels in (1, 3, 4):
                img = raw.reshape((height, width, n_channels)) if n_channels > 1 else raw.reshape((height, width))
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if n_channels == 3 else img
            else:
                _log.warning(
                    "decode_image_msg: unsupported encoding '%s'", encoding
                )
                return None
        return img
    except Exception as exc:  # noqa: BLE001
        _log.warning("decode_image_msg: exception — %s", exc)
        return None


def _load_sfp_template() -> np.ndarray | None:
    """Load (once) the grayscale SFP port template from the package directory."""
    global _sfp_template_gray
    if _sfp_template_gray is not None:
        return _sfp_template_gray
    candidates = [
        Path(__file__).parent / "sfp_port_template.png",
        Path("/ws_aic/src/aic/.pixi/envs/default/lib/python3.12/site-packages/ant_policy_node/sfp_port_template.png"),
    ]
    for p in candidates:
        if p.exists():
            bgr = cv2.imread(str(p))
            if bgr is not None:
                _sfp_template_gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                _log.info("_load_sfp_template: loaded %s (%s)", p, _sfp_template_gray.shape)
                return _sfp_template_gray
    _log.warning("_load_sfp_template: template file not found in %s", candidates)
    return None


def _load_sfp_onnx() -> "object | None":
    """Load (once) the SFP ONNX detector if available; returns InferenceSession or None."""
    global _sfp_onnx_session
    if _sfp_onnx_session is not None:
        return _sfp_onnx_session
    candidates = [
        Path(__file__).parent / "sfp_detector.onnx",
        Path("/ws_aic/src/aic/.pixi/envs/default/lib/python3.12/site-packages/ant_policy_node/sfp_detector.onnx"),
    ]
    for p in candidates:
        if p.exists():
            try:
                import onnxruntime as ort  # type: ignore[import]
                _sfp_onnx_session = ort.InferenceSession(str(p), providers=["CPUExecutionProvider"])
                print(f"[vision_utils] _load_sfp_onnx: loaded {p}", flush=True)
                _log.info("_load_sfp_onnx: loaded model %s", p)
                return _sfp_onnx_session
            except Exception as exc:
                print(f"[vision_utils] _load_sfp_onnx: FAILED {p}: {exc}", flush=True)
                _log.warning("_load_sfp_onnx: failed to load %s: %s", p, exc)
    return None


def _detect_sfp_onnx(
    img: np.ndarray,
    upper_y: int,
) -> tuple[int, int] | None:
    """Run ONNX YOLOv8n SFP detector; returns best-confidence detection or None.

    The model outputs bounding boxes in YOLO format: [x_c, y_c, w, h, conf] in
    normalised [0,1] coordinates at 640×640 input resolution.  Detection is
    restricted to the upper region (cy_px < upper_y) to exclude gripper artefacts.
    """
    sess = _load_sfp_onnx()
    if sess is None:
        return None
    try:
        h, w = img.shape[:2]
        inp_size = 640
        blob = cv2.dnn.blobFromImage(
            img, scalefactor=1.0 / 255.0, size=(inp_size, inp_size),
            mean=(0, 0, 0), swapRB=True, crop=False,
        )  # shape: (1, 3, 640, 640)
        input_name = sess.get_inputs()[0].name
        preds = sess.run(None, {input_name: blob})[0]  # (1, 5, N) or (1, N, 5)

        # Normalise to (N, 5) regardless of YOLO output shape
        if preds.ndim == 3 and preds.shape[0] == 1:
            preds = preds[0]
        if preds.shape[0] == 5:
            preds = preds.T  # (N, 5)

        # YOLOv8n ONNX outputs xc,yc in the 640-pixel input space (not normalised 0-1).
        # Scale back to original image pixels by multiplying by (orig/640) only.
        scale_x = w / inp_size
        scale_y = h / inp_size
        best_conf, best_cx, best_cy = 0.0, 0, 0
        for det in preds:
            xc, yc, bw, bh, conf = det[:5]
            if conf < 0.45:
                continue
            cx_px = int(xc * scale_x)
            cy_px = int(yc * scale_y)
            if cy_px >= upper_y:
                continue
            if conf > best_conf:
                best_conf, best_cx, best_cy = conf, cx_px, cy_px

        if best_conf >= 0.45:
            print(f"[vision_utils] _detect_sfp_onnx: pick=({best_cx},{best_cy}) conf={best_conf:.3f}", flush=True)
            _log.info(
                "_detect_sfp_onnx: pick=(%d,%d) conf=%.3f",
                best_cx, best_cy, best_conf,
            )
            return (best_cx, best_cy)
    except Exception as exc:
        _log.warning("_detect_sfp_onnx: inference error: %s", exc)
    return None


def _detect_sfp_cage_blue(
    img: np.ndarray,
    upper_y: int,
    edge_margin_x: int,
) -> tuple[int, int] | None:
    """Detect the blue SFP cage housing when no green LED is found.

    The SFP cage is a distinctive blue-cyan metallic element (HSV H≈101, S≈175,
    V≈237) visible in the upper region of the frame when the NIC card face is in
    view.  Calibrated from image 0001 (trial 1, oblique NIC card view):
        area=3512 px², aspect=2.83, HSV=[101,175,237].

    Centroid is computed from the mean position of *actual blue pixels* inside
    the best qualifying contour, not the morphological centroid, to avoid false
    centroids from closing artefacts.
    """
    h, w = img.shape[:2]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    blue_mask_raw = cv2.inRange(hsv, (82, 60, 80), (138, 255, 255))
    blue_mask_raw[upper_y:, :] = 0
    blue_mask_raw[:, :edge_margin_x] = 0
    blue_mask_raw[:, w - edge_margin_x:] = 0

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    blue_mask_closed = cv2.morphologyEx(blue_mask_raw, cv2.MORPH_CLOSE, kernel)

    cnts, _ = cv2.findContours(blue_mask_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None

    best_cnt = None
    best_score = -1.0
    for c in cnts:
        area = cv2.contourArea(c)
        # Minimum 800 px² — real SFP cage measured at 3512 px²; below 800 is noise.
        if area < 800 or area > 20000:
            continue
        rect = cv2.minAreaRect(c)
        _, (rw, rh), _ = rect
        if rw < 1 or rh < 1:
            continue
        aspect = max(rw, rh) / min(rw, rh)
        # SFP cage aspect 2.83 measured; allow 1.8–4.5 range.
        if not (1.8 <= aspect <= 4.5):
            continue

        # Verify genuine blue pixel density: sample raw (non-closed) mask within
        # the bounding box.  Morphological closing can create contours whose
        # centroids fall on white/gray artefacts — require ≥15% blue fill.
        bx, by, bw_c, bh_c = cv2.boundingRect(c)
        roi = blue_mask_raw[by : by + bh_c, bx : bx + bw_c]
        fill_ratio = roi.sum() / (255.0 * max(bw_c * bh_c, 1))
        if fill_ratio < 0.15:
            continue

        score = area / (1.0 + abs(aspect - 2.8))
        if score > best_score:
            best_score = score
            best_cnt = c

    if best_cnt is None:
        return None

    # Use mean position of raw blue pixels inside the winning contour bounding
    # box — more accurate than the morphological centroid.
    bx, by, bw_c, bh_c = cv2.boundingRect(best_cnt)
    roi_raw = blue_mask_raw[by : by + bh_c, bx : bx + bw_c]
    ys, xs = np.where(roi_raw > 0)
    if len(xs) < 10:
        return None
    cx = int(xs.mean()) + bx
    cy = int(ys.mean()) + by

    # Return the cage centroid directly.  The cage body IS on the NIC card and
    # backprojects to a 3D point ~30-63 px from the actual port aperture.
    # _attempt_insertion()'s spiral search covers up to 60 mm radius — enough
    # to reach the port from the cage centroid at any expected working distance.
    # Proportional offsets (previously tried) were not robust to varying cage
    # position in the frame and introduced false positives further from the port.
    _log.info(
        "_detect_sfp_cage_blue: cage pick=(%d,%d) score=%.1f n_blue_px=%d",
        cx, cy, best_score, len(xs),
    )
    return (cx, cy)


def _detect_sfp_template_match(
    gray: np.ndarray,
    upper_y: int,
) -> tuple[int, int] | None:
    """Multi-scale normalized cross-correlation against the SFP port template.

    Only returns a match if confidence exceeds 0.75 — below this threshold the
    detector returns false positives on non-NIC views (tested: best cross-image
    confidence was 0.58 on wrong locations, all below 0.75).
    """
    tmpl = _load_sfp_template()
    if tmpl is None:
        return None

    h, w = gray.shape[:2]
    best_val, best_loc = 0.0, None

    for scale in (0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2):
        th = max(5, int(tmpl.shape[0] * scale))
        tw = max(5, int(tmpl.shape[1] * scale))
        if th > h or tw > w:
            continue
        resized = cv2.resize(tmpl, (tw, th))
        result = cv2.matchTemplate(gray, resized, cv2.TM_CCOEFF_NORMED)
        _, max_val, _, max_loc = cv2.minMaxLoc(result)
        cx = max_loc[0] + tw // 2
        cy = max_loc[1] + th // 2
        if cy < upper_y and max_val > best_val:
            best_val, best_loc = max_val, (cx, cy)

    _TEMPLATE_CONF_THRESH = 0.75
    if best_val >= _TEMPLATE_CONF_THRESH and best_loc is not None:
        _log.info(
            "_detect_sfp_template_match: pick=%s conf=%.3f",
            best_loc, best_val,
        )
        return best_loc

    _log.debug(
        "_detect_sfp_template_match: best conf=%.3f < %.2f — no confident match",
        best_val, _TEMPLATE_CONF_THRESH,
    )
    return None


def _detect_sfp(img: np.ndarray, debug_tag: str = "") -> tuple[int, int] | None:
    """SFP port detection.

    Strategy (revised):
    1. Green LED detection is used ONLY for coarse localisation — it tells us
       which part of the frame the NIC card occupies.  The LED centroid is NOT
       returned directly because the STATUS LED is physically 40-50 mm from the
       port aperture centre.
    2. Canny edge + rectangular contour filter locates the actual aperture
       opening.  When a green LED was found, the aperture contour NEAREST the
       LED centroid is chosen; otherwise the best-scoring contour wins.
    3. Both LED candidates and aperture contour candidates are restricted to
       the upper 40 % of the frame (_UPPER_REGION_Y) to exclude the cable plug
       / bracket in the lower half.
    """
    global _debug_call_counter
    if debug_tag:
        _debug_call_counter += 1

    if debug_tag:
        _dbg(debug_tag, "1_raw", img)

    h_img, w_img = img.shape[:2]
    _EDGE_MARGIN_X = int(0.12 * w_img)
    _EDGE_MARGIN_Y = int(0.12 * h_img)
    # _UPPER_REGION_Y: hard ceiling for LED candidates, aperture contours, and
    # blue-cage fallback.  55% keeps the SFP cage (y≈40-44% of frame in oblique
    # view) and NIC card LEDs (y≈45-50% in frontal view) in scope.
    _UPPER_REGION_Y = int(0.55 * h_img)

    # ------------------------------------------------------------------
    # Step 1: green LED detection — coarse localisation only
    # ------------------------------------------------------------------
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    # OpenCV H range 0-179; green LEDs: ~H 35-85, high saturation.
    # Option 1: raised S floor 60→120, V floor 30→60 to reject low-saturation
    # green reflections from the robot arm / SFP plug assembly visible in the
    # frontal camera.  NIC card SFP LEDs have S≈200 and are unaffected.
    green_mask = cv2.inRange(hsv, (35, 120, 60), (85, 255, 255))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_CLOSE, kernel)

    if debug_tag:
        _dbg(debug_tag, "2_green_mask", green_mask)

    green_contours, _ = cv2.findContours(
        green_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    # Filter LED candidates: inside edge margins AND inside upper region
    led_candidates: list[tuple[int, int, float]] = []  # (cx, cy, area)
    for cnt in green_contours:
        area = cv2.contourArea(cnt)
        if area < 50 or area > 2000:  # min 50px² rejects tiny board artifacts
            continue
        M = cv2.moments(cnt)
        if M["m00"] < 1:
            continue
        cx = M["m10"] / M["m00"]
        cy = M["m01"] / M["m00"]
        # Restrict to upper region so lower-frame plug LEDs are excluded.
        if not (_EDGE_MARGIN_X <= cx <= w_img - _EDGE_MARGIN_X and
                _EDGE_MARGIN_Y <= cy <= _UPPER_REGION_Y):
            continue
        led_candidates.append((int(round(cx)), int(round(cy)), area))

    # LED guide centroid — used only to break ties among aperture contours
    led_guide: tuple[int, int] | None = None
    if led_candidates:
        led_candidates.sort(key=lambda x: x[2], reverse=True)
        top = led_candidates[:2]
        # Fix A: when two widely-separated LEDs are visible (two SFP slots),
        # averaging lands mid-slot ~40-50 mm from either port — use the LED
        # nearest to the horizontal image centre instead.
        if len(top) == 2 and abs(top[0][0] - top[1][0]) > 50:
            best_led = min(top, key=lambda c: abs(c[0] - w_img // 2))
        else:
            best_led = top[0]
        led_guide = (best_led[0], best_led[1])
        _log.info(
            "_detect_sfp: LED guide=%s (n_leds=%d, areas=%s) — used for localisation only",
            led_guide, len(top), [round(c[2]) for c in top],
        )

    if debug_tag:
        ann = img.copy()
        cv2.line(ann, (0, _UPPER_REGION_Y), (w_img, _UPPER_REGION_Y), (0, 200, 255), 1)
        cv2.rectangle(ann, (_EDGE_MARGIN_X, _EDGE_MARGIN_Y),
                      (w_img - _EDGE_MARGIN_X, _UPPER_REGION_Y), (255, 255, 0), 1)
        for cnt in green_contours:
            cv2.drawContours(ann, [cnt], 0, (0, 255, 0), 1)
        if led_guide:
            cv2.circle(ann, led_guide, 10, (0, 255, 128), 2)
            cv2.putText(ann, f"LED_GUIDE {led_guide}", (led_guide[0] + 12, led_guide[1]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 128), 1)
        _dbg(debug_tag, "3_led_guide_annotated", ann)

    # ------------------------------------------------------------------
    # Step 2: Canny + rectangular contour filter to find aperture centre
    #
    # CRITICAL FIX (Bug 1): use minAreaRect w*h, NOT cv2.contourArea.
    # cv2.contourArea returns the fill area of the contour polygon — for a
    # thin diagonal panel-frame edge this is tiny (passes filter) but
    # minAreaRect is huge (should fail filter).  Using rect_area = rw * rh
    # correctly rejects these imposters.
    # ------------------------------------------------------------------
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    v = np.median(blurred)
    sigma = 0.33
    lower = max(0, int((1.0 - sigma) * v))
    upper = min(255, int((1.0 + sigma) * v))
    edges = cv2.Canny(blurred, lower, upper)

    if debug_tag:
        _dbg(debug_tag, "4_edges", edges)

    contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # near_candidates: contours within LED_PROXIMITY_PX of led_guide (most precise)
    # aperture_candidates: all contours in upper region passing area+aspect filter
    # fallback_candidates: relaxed filter, no LED proximity requirement
    near_candidates: list[tuple[int, int, float, float]] = []    # (cx, cy, rect_area, aspect)
    aperture_candidates: list[tuple[int, int, float, float]] = []
    fallback_candidates: list[tuple[int, int, float, float]] = []
    _ann_items: list[tuple] = []

    for cnt in contours:
        rect = cv2.minAreaRect(cnt)
        (cx, cy), (rw, rh), angle = rect  # noqa: F841
        box = cv2.boxPoints(rect).astype(int)
        if rw < 1 or rh < 1:
            continue
        # Use minAreaRect area — correct metric that rejects thin diagonal edges
        rect_area = rw * rh

        # Spatial gate: inside edge margins AND inside upper region.
        # Fix B: when an LED anchor exists, extend the upper gate below the LED
        # so the port aperture (which can sit 150-400 px below the LED in the
        # frontal camera at working distance) is not excluded by the hard 55%
        # cutoff.  Without LED anchor the strict _UPPER_REGION_Y is kept.
        _upper_gate = (
            min(int(0.72 * h_img), led_guide[1] + 400)
            if led_guide is not None else _UPPER_REGION_Y
        )
        in_spatial = (_EDGE_MARGIN_X <= cx <= w_img - _EDGE_MARGIN_X and
                      _EDGE_MARGIN_Y <= cy <= _upper_gate)
        if not in_spatial:
            _ann_items.append((box, (80, 80, 80), None))
            continue

        aspect = max(rw, rh) / min(rw, rh)

        # Proximity gate: distance to LED_GUIDE (if available)
        in_proximity = False
        if led_guide is not None:
            dist = float(np.hypot(cx - led_guide[0], cy - led_guide[1]))
            in_proximity = dist <= _SFP_LED_PROXIMITY_PX

        passed_primary = (_SFP_AREA_MIN_PX2 <= rect_area <= _SFP_AREA_MAX_PX2) and (1.0 <= aspect <= 3.0)
        passed_fallback = (200 <= rect_area <= 30000) and (1.0 <= aspect <= 5.0)

        cxy = (int(round(cx)), int(round(cy)))
        entry = (cxy[0], cxy[1], rect_area, aspect)

        if passed_primary:
            aperture_candidates.append(entry)
            if in_proximity:
                near_candidates.append(entry)
        elif passed_fallback:
            fallback_candidates.append(entry)

        color = (0, 200, 0) if (passed_primary and in_proximity) else \
                (0, 255, 180) if passed_primary else \
                ((0, 165, 255) if passed_fallback else (0, 0, 200))
        _ann_items.append((box, color, cxy))

    # ------------------------------------------------------------------
    # Step 3: Select best aperture candidate
    #
    # Priority order:
    #   1. LED present + near aperture candidates (within 200 px of LED) found
    #      → pick by aspect-ratio closeness to _SFP_ASPECT_RATIO.
    #      These are on the NIC card, most likely the actual port face/bezel.
    #   2. LED present + no near candidates → pick best far aperture candidate
    #      by aspect ratio. LED_GUIDE ≠ port (40-50 mm offset) so avoid using it.
    #   3. No LED → return None. Require green LED anchor for reliable detection.
    #      Caller tries left/right cameras or falls back to blind-start XY.
    # ------------------------------------------------------------------
    best_centroid: tuple[int, int] | None = None

    if led_guide is not None:
        # Near aperture candidates: within LED proximity gate (200 px).
        # The physical SFP port face is 40-50 mm from the LED; at NIC-card
        # camera depth this maps to ~200-400 px. Near candidates are contours
        # ON the NIC card, most likely the actual port aperture or bezel.
        # Far candidates (> 200 px) consistently pick wrong board features
        # (panel rivets, SC port frames) that happen to pass the aspect filter.
        if near_candidates:
            best_nc = min(near_candidates, key=lambda c: abs(c[3] - _SFP_ASPECT_RATIO))
            best_centroid = (best_nc[0], best_nc[1])
            _log.info(
                "_detect_sfp: aperture pick (near candidate dist_to_led=%.1f "
                "area=%.0f aspect=%.2f)=%s",
                float(np.hypot(best_nc[0] - led_guide[0], best_nc[1] - led_guide[1])),
                best_nc[2], best_nc[3], best_centroid,
            )
        else:
            # No near aperture candidate within 200 px of LED.
            # Try any aperture candidate in the upper region (primary filter).
            # LED_GUIDE ≠ port centre (40-50 mm offset), so using it directly
            # causes ~0.07 m XY error. A far candidate at least has the right
            # aspect ratio and often falls on the NIC card face.
            # Far aperture candidates: within 500 px of LED_GUIDE only.
            # Run 28: (839,548) was 573 px from LED — a board element far from
            # the NIC card. 500 px cap excludes those while keeping real candidates
            # (trial 2: 111 px from LED, trial 1 port: ~200-400 px from LED).
            _FAR_MAX_PX = 500
            far_in_range = [
                c for c in aperture_candidates
                if np.hypot(c[0] - led_guide[0], c[1] - led_guide[1]) <= _FAR_MAX_PX
            ]
            if far_in_range:
                best_fc = min(far_in_range, key=lambda c: abs(c[3] - _SFP_ASPECT_RATIO))
                best_centroid = (best_fc[0], best_fc[1])
                _log.info(
                    "_detect_sfp: no near candidates — far aperture pick "
                    "(dist_to_led=%.1f area=%.0f aspect=%.2f)=%s",
                    float(np.hypot(best_fc[0] - led_guide[0], best_fc[1] - led_guide[1])),
                    best_fc[2], best_fc[3], best_centroid,
                )
            else:
                best_centroid = led_guide
                _log.info(
                    "_detect_sfp: no near or far candidates — using LED_GUIDE %s",
                    best_centroid,
                )
        # ONNX override within the LED path: trained specifically on oblique prepass
        # images so it reliably outperforms the aperture contour picker there.
        # At hover distance the geometry differs enough that confidence stays below
        # 0.45, so this naturally stays silent during the visual servo phase.
        onnx_pick = _detect_sfp_onnx(img, _UPPER_REGION_Y)
        if onnx_pick is not None:
            best_centroid = onnx_pick
            _log.info("_detect_sfp: ONNX override (LED path) pick=%s", onnx_pick)
    else:
        # No green LED found — run ML/color fallback chain.
        # Priority: ONNX detector → blue cage color → template match → None.
        _log.info("_detect_sfp: no green LED — trying ML/color fallback chain")

        # --- Fallback 1: ONNX YOLOv8n detector (if model file is present) ---
        onnx_pick = _detect_sfp_onnx(img, _UPPER_REGION_Y)
        if onnx_pick is not None:
            best_centroid = onnx_pick
            _log.info("_detect_sfp: ONNX pick=%s", best_centroid)

        # --- Fallback 2: blue SFP cage color detection ----------------------
        if best_centroid is None:
            blue_pick = _detect_sfp_cage_blue(img, _UPPER_REGION_Y, _EDGE_MARGIN_X)
            if blue_pick is not None:
                best_centroid = blue_pick
                _log.info("_detect_sfp: blue-cage fallback pick=%s", best_centroid)

        # --- Fallback 3: multi-scale template matching ----------------------
        if best_centroid is None:
            tmpl_pick = _detect_sfp_template_match(
                cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), _UPPER_REGION_Y
            )
            if tmpl_pick is not None:
                best_centroid = tmpl_pick
                _log.info("_detect_sfp: template-match fallback pick=%s", best_centroid)

        if best_centroid is None:
            _log.info(
                "_detect_sfp: all fallbacks exhausted — returning None"
            )

    if debug_tag:
        ann = img.copy()
        cv2.line(ann, (0, _UPPER_REGION_Y), (w_img, _UPPER_REGION_Y), (0, 200, 255), 1)
        for box, color, centroid in _ann_items:
            cv2.drawContours(ann, [box], 0, color, 2)
            if centroid is not None:
                cv2.circle(ann, centroid, 5, color, -1)
        cv2.rectangle(ann, (_EDGE_MARGIN_X, _EDGE_MARGIN_Y),
                      (w_img - _EDGE_MARGIN_X, _UPPER_REGION_Y), (255, 255, 0), 1)
        if led_guide:
            cv2.circle(ann, led_guide, 10, (0, 255, 128), 2)
            # Draw the proximity gate circle so we can see which contours qualify
            cv2.circle(ann, led_guide, _SFP_LED_PROXIMITY_PX, (0, 255, 128), 1)
            cv2.putText(ann, f"LED {led_guide}", (led_guide[0] + 12, led_guide[1] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 128), 1)
        if best_centroid is not None:
            cv2.circle(ann, best_centroid, 14, (0, 0, 255), 3)
            cv2.putText(ann, f"APERTURE {best_centroid}", (best_centroid[0] + 15, best_centroid[1]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        _dbg(debug_tag, "5_aperture_annotated", ann)

    if best_centroid is None:
        _log.info(
            "_detect_sfp: no aperture found (n_contours=%d, n_led=%d)",
            len(contours), len(led_candidates),
        )
    return best_centroid


def _detect_sc(img: np.ndarray, debug_tag: str = "") -> tuple[int, int] | None:
    """SC ferrule / port housing detection.

    Algorithm
    ---------
    Primary: blue HSV blob detection.
      The SC port housing on the task board is a distinctive blue plastic
      adapter.  Candidates are restricted to the UPPER half of the frame
      (_SC_UPPER_REGION_Y = 0.50 * h) because the board-mounted port appears
      in the upper frame while the cable connector held by the gripper drifts
      into the lower frame and would otherwise generate false positives.

    Fallback: Hough Circle Transform.
      Also restricted to cy < _SC_UPPER_REGION_Y so circles from the cable
      connector / arm artefacts in the lower half are rejected.
    """
    global _debug_call_counter
    if debug_tag:
        _debug_call_counter += 1

    if debug_tag:
        _dbg(debug_tag, "1_raw", img)

    h_img, w_img = img.shape[:2]
    # SC port housing is on the board — appears in the upper half.
    # Cable connector (held by gripper) appears in the lower half → exclude it.
    _SC_UPPER_REGION_Y = int(0.50 * h_img)
    _SC_X_MARGIN = int(0.20 * w_img)

    # ------------------------------------------------------------------
    # Primary: blue HSV detection — upper region only
    # ------------------------------------------------------------------
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    # OpenCV H range 0-179; blue: ~H 100-130, moderate-to-high S, any V.
    blue_mask = cv2.inRange(hsv, (95, 60, 20), (135, 255, 255))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_CLOSE, kernel)
    blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_OPEN, kernel)

    if debug_tag:
        _dbg(debug_tag, "2_blue_mask", blue_mask)

    blue_contours, _ = cv2.findContours(
        blue_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    blue_pick: tuple[int, int] | None = None
    if blue_contours:
        # Filter to upper region before taking the largest blob
        upper_contours = []
        for cnt in blue_contours:
            M = cv2.moments(cnt)
            if M["m00"] < 1:
                continue
            cy_blob = M["m01"] / M["m00"]
            if cy_blob <= _SC_UPPER_REGION_Y:
                upper_contours.append(cnt)

        if upper_contours:
            best_cnt = max(upper_contours, key=cv2.contourArea)
            best_area = cv2.contourArea(best_cnt)
            if best_area >= 50:
                M = cv2.moments(best_cnt)
                if M["m00"] > 0:
                    cx = int(round(M["m10"] / M["m00"]))
                    cy = int(round(M["m01"] / M["m00"]))
                    blue_pick = (cx, cy)
                    _log.info(
                        "_detect_sc: blue-HSV primary pick=%s (area=%.0f, upper_region_only)",
                        blue_pick, best_area,
                    )
        else:
            _log.info(
                "_detect_sc: blue blobs exist but all below _SC_UPPER_REGION_Y=%d "
                "(likely cable connector) — rejecting, falling through to Hough",
                _SC_UPPER_REGION_Y,
            )

    if debug_tag:
        ann = img.copy()
        cv2.line(ann, (0, _SC_UPPER_REGION_Y), (w_img, _SC_UPPER_REGION_Y), (0, 200, 255), 1)
        for cnt in blue_contours:
            cv2.drawContours(ann, [cnt], 0, (255, 100, 0), 2)
        if blue_pick:
            cv2.circle(ann, blue_pick, 14, (255, 255, 0), 3)
            cv2.putText(ann, f"BLUE {blue_pick}", (blue_pick[0] + 16, blue_pick[1]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        _dbg(debug_tag, "3_blue_annotated", ann)

    if blue_pick is not None:
        return blue_pick

    # ------------------------------------------------------------------
    # Fallback: Hough circle transform — upper region only
    # ------------------------------------------------------------------
    _log.info("_detect_sc: no upper-region blue blob found — falling back to Hough circles")
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (9, 9), 2.0)

    circles = cv2.HoughCircles(
        blurred,
        cv2.HOUGH_GRADIENT,
        dp=1.2,
        minDist=h_img / 8,
        param1=60,
        param2=20,
        minRadius=_SC_HOUGH_RADIUS_MIN_PX,
        maxRadius=_SC_HOUGH_RADIUS_MAX_PX,
    )

    if circles is None:
        _log.debug("_detect_sc: Hough fallback found no candidates")
        if debug_tag:
            _dbg(debug_tag, "4_hough_annotated_fallback", img.copy())
        return None

    circles = np.round(circles[0]).astype(int)
    ideal_r = (_SC_HOUGH_RADIUS_MIN_PX + _SC_HOUGH_RADIUS_MAX_PX) / 2.0
    best_idx = None
    best_r_err = float("inf")
    for i, (cx_c, cy_c, r_c) in enumerate(circles):
        # Restrict to upper region (board-mounted port) and x-margin band
        if cy_c > _SC_UPPER_REGION_Y:
            continue
        if not (_SC_X_MARGIN <= cx_c <= w_img - _SC_X_MARGIN):
            continue
        r_err = abs(float(r_c) - ideal_r)
        if r_err < best_r_err:
            best_r_err = r_err
            best_idx = i

    if debug_tag:
        ann = img.copy()
        cv2.line(ann, (0, _SC_UPPER_REGION_Y), (w_img, _SC_UPPER_REGION_Y), (0, 200, 255), 1)
        cv2.line(ann, (_SC_X_MARGIN, 0), (_SC_X_MARGIN, h_img), (255, 255, 0), 1)
        cv2.line(ann, (w_img - _SC_X_MARGIN, 0), (w_img - _SC_X_MARGIN, h_img), (255, 255, 0), 1)
        for i, (cx_c, cy_c, r_c) in enumerate(circles):
            in_band = (_SC_X_MARGIN <= cx_c <= w_img - _SC_X_MARGIN and cy_c <= _SC_UPPER_REGION_Y)
            color = (0, 255, 0) if in_band else (0, 0, 255)
            cv2.circle(ann, (int(cx_c), int(cy_c)), int(r_c), color, 2)
        if best_idx is not None:
            cx_w, cy_w, r_w = circles[best_idx]
            cv2.circle(ann, (int(cx_w), int(cy_w)), int(r_w), (255, 255, 0), 3)
            cv2.putText(ann, f"HOUGH ({cx_w},{cy_w})", (int(cx_w) + int(r_w) + 3, int(cy_w) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        _dbg(debug_tag, "4_hough_annotated_fallback", ann)

    if best_idx is None:
        return None
    cx, cy, _ = circles[best_idx]
    return (int(cx), int(cy))


# ===========================================================================
# 2. backproject_pixel
# ===========================================================================

def backproject_pixel(
    col: int,
    row: int,
    camera_info_msg,
    board_z_world: float,
    T_base_to_cam: np.ndarray,
) -> np.ndarray | None:
    """Back-project a pixel to a 3-D point on a known horizontal plane.

    Uses a ray–plane intersection: the camera ray for pixel (col, row) is
    computed from the pinhole intrinsic matrix K, transformed to base_link,
    and intersected with the horizontal plane z = board_z_world.

    Parameters
    ----------
    col, row:
        Pixel column and row (u, v) in image coordinates.
    camera_info_msg:
        A ``sensor_msgs/CameraInfo`` message.  Only the ``K`` field (the 3×3
        intrinsic matrix, stored as a flat 9-element array, row-major) is
        used.  Lens distortion is **not** corrected here.

        TODO(Eng D): Add undistortion using camera_info_msg.D and
        camera_info_msg.distortion_model before unprojection so that the
        geometric error from lens distortion (can reach 5–10 px at corners)
        is eliminated.

    board_z_world:
        Z coordinate of the board surface (port face plane) in the
        ``base_link`` frame, in metres.

        TODO(Eng CD): Wire this from the YAML config loader rather than
        hard-coding.  Sample value from sample_config.yaml: z=1.14 m for
        the task board pose; add the board-to-port-face offset (~0 for
        front-facing ports).

    T_base_to_cam:
        4×4 homogeneous transform from **camera** frame to **base_link**
        frame (i.e. applies T_base_to_cam @ p_cam = p_base).

        TODO(Eng CD): Populate from tf2 static lookup of
        ``base_link`` → ``camera_link`` at startup, converted to a 4×4
        numpy matrix.

    Returns
    -------
    np.ndarray | None
        ``[x, y, z]`` coordinates in ``base_link`` (z ≈ board_z_world), or
        ``None`` if the ray is nearly parallel to the horizontal plane (no
        useful intersection).
    """
    # Validate inputs
    if T_base_to_cam.shape != (4, 4):
        _log.error("backproject_pixel: T_base_to_cam must be 4×4, got %s", T_base_to_cam.shape)
        return None

    # --- Build intrinsic matrix from flat K array (row-major, 9 elements) ---
    K_flat = np.array(camera_info_msg.k, dtype=float)  # ROS uses lowercase .k
    if K_flat.shape != (9,):
        _log.error("backproject_pixel: camera_info_msg.k has unexpected shape %s", K_flat.shape)
        return None
    K = K_flat.reshape((3, 3))

    fx = K[0, 0]
    fy = K[1, 1]
    cx = K[0, 2]
    cy = K[1, 2]

    if fx == 0.0 or fy == 0.0:
        _log.error("backproject_pixel: degenerate intrinsics (fx=%.3f, fy=%.3f)", fx, fy)
        return None

    # --- Unproject pixel to unit ray in camera frame -------------------------
    # d_cam = K^{-1} * [col, row, 1]^T  (unnormalized direction)
    d_cam = np.array(
        [(col - cx) / fx, (row - cy) / fy, 1.0], dtype=float
    )
    # Normalize to unit length
    d_cam /= np.linalg.norm(d_cam)

    # --- Transform ray origin and direction to base_link --------------------
    # Camera origin in base_link:
    o_base = T_base_to_cam[:3, 3]  # translation column
    # Camera direction in base_link (rotation only, no translation for direction):
    R_base_to_cam = T_base_to_cam[:3, :3]
    d_base = R_base_to_cam @ d_cam

    # --- Intersect with horizontal plane z = board_z_world ------------------
    # Parametric ray: P(t) = o_base + t * d_base
    # z-component: o_z + t * d_z = board_z_world  =>  t = (board_z_world - o_z) / d_z
    dz = d_base[2]
    _PARALLEL_TOL = 1e-6
    if abs(dz) < _PARALLEL_TOL:
        _log.warning(
            "backproject_pixel: ray is nearly parallel to the board plane "
            "(d_base_z=%.3e); cannot intersect", dz
        )
        return None

    t = (board_z_world - o_base[2]) / dz
    if t < 0.0:
        _log.warning(
            "backproject_pixel: intersection is behind the camera (t=%.3f); "
            "check T_base_to_cam or board_z_world sign", t
        )
        return None

    p_base = o_base + t * d_base

    # Diagnostic: log intrinsics, camera world position, and ray depth so
    # callers can verify backprojection accuracy against known ground truth.
    _log.info(
        "backproject_pixel: pixel=(%d,%d) K=(fx=%.1f fy=%.1f cx=%.1f cy=%.1f) "
        "cam_origin=(%.4f, %.4f, %.4f) board_z=%.4f t=%.4f -> p=(%.4f, %.4f, %.4f)",
        col, row, fx, fy, cx, cy,
        o_base[0], o_base[1], o_base[2],
        board_z_world, t,
        p_base[0], p_base[1], p_base[2],
    )

    return p_base  # shape (3,): [x, y, z]


# ===========================================================================
# 3. move_to_hover
# ===========================================================================

def move_to_hover(
    policy,
    move_robot,
    port_xy_base: np.ndarray,
    port_z: float,
    orientation: tuple,
    hover_offset_m: float = 0.015,
    deadline=None,
) -> None:
    """Command the robot TCP to a hover pose directly above the detected port.

    Constructs a ``geometry_msgs/Pose`` with the TCP positioned so that the
    plug tip sits ``hover_offset_m`` above ``port_z`` in base_link, then
    calls ``policy.set_pose_target()`` and blocks for 2 s to let the robot
    settle.

    The design doc (Day 11 scope, Section 3.1 Step 4) specifies 15 mm hover
    with moderate stiffness [90, 90, 90, 50, 50, 50]; ``set_pose_target``
    already applies those defaults.

    Parameters
    ----------
    policy:
        Any object implementing the ``Policy`` base class interface, i.e.
        has ``set_pose_target(move_robot, pose)`` and ``sleep_for(sec)``.
    move_robot:
        The ``MoveRobotCallback`` received from the AIC engine.
    port_xy_base:
        ``[x, y]`` or ``[x, y, z]`` port center in ``base_link`` (metres).
        Only the first two elements are used for the XY position; Z comes
        from ``port_z + hover_offset_m``.
    port_z:
        Z coordinate of the port face in ``base_link`` (metres).

        Callers should pass ``BOARD_Z_DEFAULT_M`` (1.14 m from
        sample_config.yaml) unless a measured board-surface offset is
        available from the task config.

    orientation:
        Quaternion ``(ox, oy, oz, ow)`` for the TCP, typically taken from
        the current gripper TCP pose so the approach direction is preserved.
    hover_offset_m:
        Height above the port face for the hover position (default 15 mm).
        Callers should pass a value corrected for the TCP-to-plug-tip ΔZ
        offset using ``GraspCalibration.corrected_hover_z()`` so the plug
        tip — not the TCP origin — sits at the correct hover height.
    """
    # Import geometry_msgs locally to keep this module importable in contexts
    # where the ROS node isn't fully initialised (e.g. unit tests with mocks).
    from geometry_msgs.msg import Point, Pose, Quaternion  # type: ignore[import]

    target_z = port_z + hover_offset_m

    ox, oy, oz, ow = orientation
    pose = Pose(
        position=Point(
            x=float(port_xy_base[0]),
            y=float(port_xy_base[1]),
            z=float(target_z),
        ),
        orientation=Quaternion(x=float(ox), y=float(oy), z=float(oz), w=float(ow)),
    )

    _log.info(
        "move_to_hover: commanding TCP to (%.4f, %.4f, %.4f) — "
        "hover_offset=%.3f m above port_z=%.4f",
        port_xy_base[0], port_xy_base[1], target_z,
        hover_offset_m, port_z,
    )

    policy.set_pose_target(move_robot=move_robot, pose=pose)

    # Allow 2 s for the arm to reach the hover pose (interruptible).
    # TODO(Eng D): Replace with a convergence check (|current_pose - target|
    # < threshold) once the get_observation() joint_states readout is plumbed
    # in. Hard-coded sleep matches CheatCode.py pattern for Day 11.
    # Interruptible 2.0s settle — break early if deadline approached or wall clock exceeded
    _settle_wall = time.monotonic()
    for _ in range(10):
        if deadline is not None and not policy._has_time(deadline):
            break
        if time.monotonic() - _settle_wall > 3.0:
            break
        policy.sleep_for(0.2)


# ===========================================================================
# 4. visual_servo_loop
# ===========================================================================

def visual_servo_loop(
    policy,
    get_observation,
    move_robot,
    send_feedback,
    port_type: str,
    camera_info_msg,
    T_base_to_cam: np.ndarray,
    board_z: float,
    current_pose,
    n_iter: int = 5,
    gain: float = 0.3,
    deadline=None,
    tip_offset_world: tuple[float, float] = (0.0, 0.0),
    pixel_servo: bool = False,
    max_drift_m: float | None = None,
) -> tuple[float, float] | None:
    """Closed-loop XY alignment of the plug tip above a detected port.

    Mirrors the PI integrator pattern in ``CheatCode._calc_gripper_pose()``
    but replaces TF ground-truth with perception:

    * The error signal is the XY distance between the back-projected port
      centroid and the current TCP XY position.
    * A proportional correction (scaled by ``gain``) is added to the current
      pose at each iteration.
    * No integral term is used at Day 11 (proportional-only, matching design
      doc Section 3.2 "P=0.3").  An integral accumulator is included but
      zeroed — ready to be activated for Day 12.

    Parameters
    ----------
    policy:
        Policy instance (provides ``set_pose_target``, ``sleep_for``).
    get_observation:
        Zero-argument callable returning the current ``Observation`` message.
        Must be the ``GetObservationCallback`` passed in from the engine.
    move_robot:
        ``MoveRobotCallback`` from the engine.
    send_feedback:
        ``SendFeedbackCallback`` from the engine; used to emit per-iteration
        status strings visible in the AIC UI.
    port_type:
        ``"SFP"`` or ``"SC"`` — forwarded to ``detect_port_center()``.
    camera_info_msg:
        CameraInfo for the image used (center camera).
    T_base_to_cam:
        4×4 camera-to-base_link transform (see ``backproject_pixel``).
    board_z:
        Board-surface Z in base_link (metres).  From sample_config.yaml:
        ``z: 1.14`` for the task board pose.

        TODO(Eng CD): Read from loaded YAML config at policy init rather than
        passing as a literal here.

    current_pose:
        The gripper's current ``geometry_msgs/Pose`` (position + orientation
        in base_link).  Used as the starting point for incremental corrections
        and to preserve orientation throughout the servo loop.
    n_iter:
        Maximum number of servo iterations (default 5 for Day 11).
        Design doc allows up to 10 for Day 12.
    gain:
        Proportional gain on XY error (default 0.3, i.e. 30 % correction per
        step).  Matches design doc "P=0.3".

    Returns
    -------
    tuple[float, float] | None
        ``(port_x, port_y)`` — best estimate of port center in base_link
        after the loop.  Returns the best estimate even if convergence was
        not achieved (residual ≥ 0.5 mm), so the caller can decide whether
        to fall back to force probing.  Returns ``None`` only if port
        detection failed on every iteration.

    Notes
    -----
    The loop follows the same structure as CheatCode's insertion descent
    (``while True`` + break condition) but with a finite iteration budget
    to stay within the Day 11 time budget (~3 s for 5 iterations at 0.5 s/iter).

    TODO(Eng D): Add an integral accumulator term (i_gain * integrator) once
    the system is calibrated — mirrors CheatCode._tip_x/y_error_integrator.
    For Day 12, enable it with a windup clamp of ±0.05 m (same as CheatCode).
    """
    from geometry_msgs.msg import Point, Pose, Quaternion  # type: ignore[import]

    # Track the best result across all iterations
    best_port_xy: tuple[float, float] | None = None
    best_residual: float = float("inf")

    # Extract current TCP pose as mutable working position
    tcp_x: float = current_pose.position.x
    tcp_y: float = current_pose.position.y
    tcp_z: float = current_pose.position.z
    orient = current_pose.orientation  # preserve throughout loop

    _start_x: float = tcp_x
    _start_y: float = tcp_y
    _MAX_SERVO_STEP_M: float = 0.015   # 15 mm cap per iteration
    # Drift guard: caller passes max_drift_m to override defaults.
    # SC pixel_servo needs 200 mm (starts far when board_z is wrong).
    # SFP pixel_servo starts within ~50 mm of port; 60 mm cap prevents runaway.
    # Non-pixel-servo backprojection path: 40 mm (port XY is already backprojected).
    if max_drift_m is not None:
        _MAX_SERVO_DRIFT_M: float = float(max_drift_m)
    elif pixel_servo:
        _MAX_SERVO_DRIFT_M = 0.200   # SC default; SFP overrides via max_drift_m
    else:
        _MAX_SERVO_DRIFT_M = 0.040

    for iteration in range(n_iter):
        if deadline is not None and not policy._has_time(deadline):
            send_feedback(f"[servo] deadline reached at iter {iteration}/{n_iter} — stopping")
            break
        # ------------------------------------------------------------------ #
        # Step A: Capture fresh observation
        # ------------------------------------------------------------------ #
        obs = get_observation()

        # Use center camera; fall back to direct /center_camera/image_raw
        # subscription if obs.center_image is None (aic_adapter sync gate).
        image_msg = (
            obs.center_image
            if (obs is not None and obs.center_image is not None)
            else None
        )
        if image_msg is None:
            image_msg = getattr(
                getattr(policy, '_parent_node', None),
                '_center_image_direct',
                None,
            )

        # ------------------------------------------------------------------ #
        # Step B: Detect port centroid in image
        # ------------------------------------------------------------------ #
        detection = detect_port_center(image_msg, port_type)
        if detection is None:
            _log.warning(
                "visual_servo_loop iter %d/%d: port not detected in center image",
                iteration + 1, n_iter,
            )
            send_feedback(
                f"[visual_servo iter {iteration+1}/{n_iter}] "
                f"port NOT detected — skipping correction"
            )
            continue

        pixel_col, pixel_row = detection

        # ------------------------------------------------------------------ #
        # Pixel-centering servo path (pixel_servo=True, e.g. SC)
        # Computes corrections from pixel error (col - cx, row - cy) scaled by
        # camera depth, avoiding board_z dependency that breaks backprojection
        # when board_z is off by 20-30 mm.
        #
        # DEPTH FIX (Bug 3): cam_origin_p[2] is the camera Z in base_link.
        # For SC the board surface may be at a very different Z than 1.14m,
        # so (cam_z - board_z) can be wildly wrong.  Instead use tcp_z as
        # the camera depth proxy (camera is mounted ~50-100 mm above TCP);
        # this gives a stable ~0.15-0.25 m depth regardless of board_z.
        # We still clamp to [0.05, 0.50] m for sanity.
        # ------------------------------------------------------------------ #
        if pixel_servo:
            K_flat = np.array(camera_info_msg.k, dtype=float)
            _fx_p, _fy_p = K_flat[0], K_flat[4]
            _cx_p, _cy_p = K_flat[2], K_flat[5]
            cam_origin_p = T_base_to_cam[:3, 3]
            R_p = T_base_to_cam[:3, :3]

            # Depth = camera Z above board plane (from TF camera origin).
            # tcp_z − board_z was tried but is the TCP-to-board gap (~57mm),
            # not the camera-to-board distance (~150-200mm); it made corrections
            # 2.8× too small so the servo never converged in 7 steps.
            # cam_z (= T_base_to_cam[2,3]) is the camera optical centre Z in
            # base_link, which is ~150-200mm above board_z — correct depth.
            _depth_p = float(np.clip(cam_origin_p[2] - board_z, 0.05, 2.0))

            epx = float(pixel_col) - _cx_p
            epy = float(pixel_row) - _cy_p
            pixel_residual = float(np.hypot(epx, epy))

            # Best estimate: port center is at current TCP (servo converges
            # when detected pixel reaches image center).
            best_port_xy = (tcp_x, tcp_y)

            send_feedback(
                f"[pixel_servo {iteration+1}/{n_iter}] "
                f"det=({pixel_col},{pixel_row}) "
                f"target=({_cx_p:.0f},{_cy_p:.0f}) "
                f"err_px=({epx:.0f},{epy:.0f}) "
                f"res_px={pixel_residual:.0f} "
                f"depth={_depth_p*1000:.0f}mm"
            )

            if pixel_residual < 15.0:
                send_feedback(f"[pixel_servo] CONVERGED iter {iteration+1}")
                return best_port_xy

            # Correction in camera optical frame → rotate to base_link
            d_cam_p = np.array(
                [epx / _fx_p * _depth_p, epy / _fy_p * _depth_p, 0.0]
            )
            d_base_p = R_p @ d_cam_p
            correction_x = float(
                np.clip(gain * d_base_p[0], -_MAX_SERVO_STEP_M, _MAX_SERVO_STEP_M)
            )
            correction_y = float(
                np.clip(gain * d_base_p[1], -_MAX_SERVO_STEP_M, _MAX_SERVO_STEP_M)
            )

            tcp_x += correction_x
            tcp_y += correction_y

            total_drift = np.hypot(tcp_x - _start_x, tcp_y - _start_y)
            if total_drift > _MAX_SERVO_DRIFT_M:
                send_feedback(
                    f"[pixel_servo] DRIFT ABORT {total_drift*1000:.0f}mm > "
                    f"{_MAX_SERVO_DRIFT_M*1000:.0f}mm — returning best estimate"
                )
                return best_port_xy

            corrected_pose_p = Pose(
                position=Point(x=float(tcp_x), y=float(tcp_y), z=float(tcp_z)),
                orientation=Quaternion(
                    x=float(orient.x), y=float(orient.y),
                    z=float(orient.z), w=float(orient.w),
                ),
            )
            policy.set_pose_target(move_robot=move_robot, pose=corrected_pose_p)
            time.sleep(0.5)
            continue  # back to detection on updated TCP position

        # ------------------------------------------------------------------ #
        # Step C: Back-project pixel to 3-D port position in base_link
        # ------------------------------------------------------------------ #
        port_3d = backproject_pixel(
            col=pixel_col,
            row=pixel_row,
            camera_info_msg=camera_info_msg,
            board_z_world=board_z,
            T_base_to_cam=T_base_to_cam,
        )
        if port_3d is None:
            _log.warning(
                "visual_servo_loop iter %d/%d: backproject_pixel failed",
                iteration + 1, n_iter,
            )
            send_feedback(
                f"[visual_servo iter {iteration+1}/{n_iter}] "
                f"back-projection failed — skipping correction"
            )
            continue

        port_x, port_y = float(port_3d[0]), float(port_3d[1])

        # ------------------------------------------------------------------ #
        # Step D: Compute XY error and update integrators
        # ------------------------------------------------------------------ #
        # Target = corrected_xy(port_center): where TCP must be so the plug
        # tip lands at the port center (tip_offset_world = world-frame offset).
        target_x = port_x - tip_offset_world[0]
        target_y = port_y - tip_offset_world[1]
        error_x = target_x - tcp_x
        error_y = target_y - tcp_y
        residual = np.hypot(error_x, error_y)

        _log.info(
            "visual_servo_loop iter %d/%d: port=(%.4f, %.4f) "
            "tcp=(%.4f, %.4f) err=(%.4f, %.4f) residual=%.4f m",
            iteration + 1, n_iter,
            port_x, port_y,
            tcp_x, tcp_y,
            error_x, error_y,
            residual,
        )
        send_feedback(
            f"[visual_servo iter {iteration+1}/{n_iter}] "
            f"port=({port_x:.4f},{port_y:.4f}) "
            f"err=({error_x:.4f},{error_y:.4f}) "
            f"residual={residual*1000:.2f} mm"
        )

        # Track best estimate
        if residual < best_residual:
            best_residual = residual
            best_port_xy = (port_x, port_y)

        # ------------------------------------------------------------------ #
        # Step E: Issue proportional correction
        # ------------------------------------------------------------------ #
        raw_correction_x = gain * error_x
        raw_correction_y = gain * error_y
        correction_x = float(np.clip(raw_correction_x, -_MAX_SERVO_STEP_M, _MAX_SERVO_STEP_M))
        correction_y = float(np.clip(raw_correction_y, -_MAX_SERVO_STEP_M, _MAX_SERVO_STEP_M))

        tcp_x += correction_x
        tcp_y += correction_y

        total_drift = np.hypot(tcp_x - _start_x, tcp_y - _start_y)
        if total_drift > _MAX_SERVO_DRIFT_M:
            send_feedback(
                f"[visual_servo] drift {total_drift*1000:.0f}mm > {_MAX_SERVO_DRIFT_M*1000:.0f}mm limit — "
                f"aborting, returning best pre-drift estimate"
            )
            _log.warning(
                "visual_servo_loop: total drift %.3f m exceeds limit %.3f m — aborting",
                total_drift, _MAX_SERVO_DRIFT_M,
            )
            return best_port_xy if best_port_xy is not None else None

        corrected_pose = Pose(
            position=Point(
                x=float(tcp_x),
                y=float(tcp_y),
                z=float(tcp_z),
            ),
            orientation=Quaternion(
                x=float(orient.x),
                y=float(orient.y),
                z=float(orient.z),
                w=float(orient.w),
            ),
        )
        policy.set_pose_target(move_robot=move_robot, pose=corrected_pose)

        # Allow ~0.5 s for the arm to execute the correction before next capture
        time.sleep(0.5)

        # ------------------------------------------------------------------ #
        # Step F: Check convergence
        # ------------------------------------------------------------------ #
        if residual < _SERVO_CONVERGE_M:
            _log.info(
                "visual_servo_loop: converged at iter %d, residual=%.4f m (< %.4f m)",
                iteration + 1, residual, _SERVO_CONVERGE_M,
            )
            send_feedback(
                f"[visual_servo] CONVERGED at iter {iteration+1} — "
                f"residual={residual*1000:.2f} mm"
            )
            return best_port_xy

    # ------------------------------------------------------------------ #
    # Loop exhausted without convergence
    # ------------------------------------------------------------------ #
    if best_port_xy is not None:
        _log.warning(
            "visual_servo_loop: did not converge after %d iterations "
            "(best residual=%.4f m); returning best estimate",
            n_iter, best_residual,
        )
        send_feedback(
            f"[visual_servo] NOT converged after {n_iter} iters — "
            f"best residual={best_residual*1000:.2f} mm; "
            f"consider force-probing fallback"
        )
        return best_port_xy
    else:
        _log.error(
            "visual_servo_loop: port detection failed on ALL %d iterations; "
            "returning None",
            n_iter,
        )
        send_feedback(
            f"[visual_servo] FAILED — no detection in {n_iter} iterations"
        )
        return None
