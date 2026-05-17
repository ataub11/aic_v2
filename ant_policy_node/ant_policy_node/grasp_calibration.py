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
grasp_calibration.py — AIC v2 Day 3 grasp calibration (Eng C)

Implements GraspCalibration: the nominal TCP-to-plug-tip offset for the
two plug types used in the AIC competition (SFP module, SC connector).

Nominal offsets are hardcoded from sample_config.yaml:
  cables.cable_0.pose.gripper_offset  (trial_1, SFP end):
    x: 0.0,  y: 0.015385,  z: 0.04245
  cables.cable_1.pose.gripper_offset  (trial_3, SC end):
    x: 0.0,  y: 0.015385,  z: 0.04045

Design reference: /home/ataub/Repos/aic_v2/day1_outputs/EngCD_design_doc.md
  §1.1 – What "Grasp Calibration" Means Here
  §1.4 – Hardcoded Fallback
"""

from __future__ import annotations

import logging

_log = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Nominal TCP-to-plug-tip offsets (metres) sourced verbatim from
# sample_config.yaml.
#
# SFP: cables.cable_0.pose.gripper_offset (trial_1, lines 132-135)
#   x: 0.0, y: 0.015385, z: 0.04245
#
# SC:  cables.cable_1.pose.gripper_offset (trial_3, lines 308-311)
#   x: 0.0, y: 0.015385, z: 0.04045
#
# Convention: the offset vector points FROM the TCP origin TO the plug tip,
# expressed in the TCP (gripper) frame.  A positive dz means the plug tip
# protrudes beyond the TCP along the tool Z-axis.
# ---------------------------------------------------------------------------
_NOMINAL_OFFSETS: dict[str, tuple[float, float, float]] = {
    #          dx       dy          dz
    "sfp": (0.0,    0.015385,  0.04245),   # sample_config.yaml lines 132-135
    "sc":  (0.0,    0.015385,  0.04045),   # sample_config.yaml lines 308-311
}

# Sanity bound: if a runtime calibration delta exceeds this, reject it and
# fall back to the nominal offset (matches design doc §1.4: 4 mm bound).
_CALIB_SANITY_BOUND_M: float = 0.004  # 4 mm


class GraspCalibration:
    """Plug-tip-to-TCP offset for grasp correction.

    Stores the (dx, dy, dz) vector from the TCP origin to the physical plug
    tip in the TCP frame.  Initialised with nominal values from
    sample_config.yaml; can be updated at runtime via ``update_from_delta()``.

    Parameters
    ----------
    plug_type:
        ``"sfp"`` (Small Form-factor Pluggable module) or
        ``"sc"``  (Subscriber Connector plug).
        Case-insensitive; normalised to lowercase internally.

    Raises
    ------
    ValueError
        If ``plug_type`` is not one of the supported types.
    """

    def __init__(self, plug_type: str = "sfp") -> None:
        plug_type = plug_type.lower()
        if plug_type not in _NOMINAL_OFFSETS:
            raise ValueError(
                f"GraspCalibration: unsupported plug_type '{plug_type}'. "
                f"Expected one of: {sorted(_NOMINAL_OFFSETS.keys())}"
            )
        self._plug_type: str = plug_type
        dx, dy, dz = _NOMINAL_OFFSETS[plug_type]
        self._dx: float = dx
        self._dy: float = dy
        self._dz: float = dz
        _log.info(
            "GraspCalibration(%s): nominal offset dx=%.5f dy=%.5f dz=%.5f m",
            plug_type, dx, dy, dz,
        )

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def tcp_to_tip_offset(self) -> tuple[float, float, float]:
        """Return (dx, dy, dz) offset from TCP to plug tip in TCP frame (metres).

        Positive dz means the tip extends beyond the TCP along the tool Z-axis.
        Positive dy means the tip is offset in the tool Y-axis (lateral).
        """
        return (self._dx, self._dy, self._dz)

    def corrected_hover_z(
        self,
        port_z: float,
        base_hover_m: float = 0.015,
    ) -> float:
        """Return the TCP Z that positions the PLUG TIP at base_hover_m above port_z.

        The goal is:
            plug_tip_z = port_z + base_hover_m

        The TCP is ABOVE the plug tip by dz (tip protrudes beyond TCP along
        tool Z).  To place the tip at plug_tip_z the TCP must be higher:
            TCP_z = plug_tip_z + dz
                  = port_z + base_hover_m + dz

        Parameters
        ----------
        port_z:
            Z coordinate of the port face in base_link (metres).
            For the AIC task board this is approximately 1.14 m
            (sample_config.yaml lines 62-64, ``task_board.pose.z: 1.14``).
        base_hover_m:
            Desired clearance between plug tip and port face (metres).
            Default 15 mm matches design doc §3.1 Step 4 and
            ANT.py HOVER_OFFSET_M constant.

        Returns
        -------
        float
            TCP Z command value (base_link frame, metres).

        Examples
        --------
        >>> calib = GraspCalibration("sfp")
        >>> calib.corrected_hover_z(port_z=1.14, base_hover_m=0.015)
        1.19745   # = 1.14 + 0.015 + 0.04245
        """
        tcp_z = port_z + base_hover_m + self._dz
        _log.debug(
            "corrected_hover_z(%s): port_z=%.4f base_hover=%.4f dz=%.5f → tcp_z=%.5f",
            self._plug_type, port_z, base_hover_m, self._dz, tcp_z,
        )
        return tcp_z

    def corrected_xy(
        self,
        tcp_x: float,
        tcp_y: float,
    ) -> tuple[float, float]:
        """Return corrected TCP XY that places the plug tip on-axis with the port.

        The plug tip is offset from the TCP by (dx, dy) in the TCP frame.
        Subtracting these offsets from the target TCP position ensures the
        tip — not the TCP origin — aligns with the detected port centre.

            TCP_x_cmd = port_x - dx
            TCP_y_cmd = port_y - dy

        In the current nominal config both SFP and SC have dx=0.0, so the
        X correction is zero; dy=0.015385 m shifts the Y command.

        Parameters
        ----------
        tcp_x:
            Desired plug-tip X coordinate in base_link (metres); typically
            the port centre X from backproject_pixel() or visual_servo_loop().
        tcp_y:
            Desired plug-tip Y coordinate in base_link (metres).

        Returns
        -------
        tuple[float, float]
            ``(corrected_tcp_x, corrected_tcp_y)`` — the TCP commands that
            place the tip at (tcp_x, tcp_y).
        """
        corrected_x = tcp_x - self._dx
        corrected_y = tcp_y - self._dy
        _log.debug(
            "corrected_xy(%s): tip_target=(%.4f, %.4f) "
            "dx=%.5f dy=%.5f → tcp=(%.4f, %.4f)",
            self._plug_type, tcp_x, tcp_y,
            self._dx, self._dy,
            corrected_x, corrected_y,
        )
        return (corrected_x, corrected_y)

    def update_from_delta(
        self,
        delta_x: float,
        delta_y: float,
        delta_z: float,
    ) -> bool:
        """Apply a runtime calibration correction to the stored offset.

        Used after visual or tactile calibration (design doc §1.2/§1.3) to
        refine the nominal values.  The delta is the measured deviation of
        the actual tip from the nominal tip position, expressed in TCP frame.

        If the magnitude of the delta vector exceeds _CALIB_SANITY_BOUND_M
        (4 mm, design doc §1.4), the update is rejected and the nominal
        offset is preserved.

        Parameters
        ----------
        delta_x, delta_y, delta_z:
            Measured position error (metres) of the actual tip relative to
            the nominal tip position in TCP frame.

        Returns
        -------
        bool
            ``True`` if the update was accepted; ``False`` if rejected as
            implausibly large (sanity bound exceeded).
        """
        import math
        magnitude = math.sqrt(delta_x**2 + delta_y**2 + delta_z**2)
        if magnitude > _CALIB_SANITY_BOUND_M:
            _log.warning(
                "GraspCalibration.update_from_delta(%s): delta magnitude "
                "%.4f m exceeds sanity bound %.4f m — REJECTING, keeping nominal",
                self._plug_type, magnitude, _CALIB_SANITY_BOUND_M,
            )
            return False

        old = (self._dx, self._dy, self._dz)
        self._dx += delta_x
        self._dy += delta_y
        self._dz += delta_z
        _log.info(
            "GraspCalibration.update_from_delta(%s): accepted "
            "delta=(%.4f, %.4f, %.4f) m | "
            "offset: (%.5f, %.5f, %.5f) → (%.5f, %.5f, %.5f)",
            self._plug_type,
            delta_x, delta_y, delta_z,
            old[0], old[1], old[2],
            self._dx, self._dy, self._dz,
        )
        return True

    def __repr__(self) -> str:
        return (
            f"GraspCalibration(plug_type={self._plug_type!r}, "
            f"dx={self._dx:.5f}, dy={self._dy:.5f}, dz={self._dz:.5f})"
        )


if __name__ == "__main__":
    c = GraspCalibration("sfp")
    z = c.corrected_hover_z(1.14, 0.015)
    assert abs(z - 1.19745) < 1e-5, f"SFP hover Z wrong: {z}"
    c2 = GraspCalibration("sc")
    z2 = c2.corrected_hover_z(1.14, 0.015)
    assert abs(z2 - 1.19545) < 1e-5, f"SC hover Z wrong: {z2}"
    print("grasp_calibration self-test PASSED")
