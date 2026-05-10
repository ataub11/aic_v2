#
#  Copyright (C) 2026 Intrinsic Innovation LLC
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#

"""MinDescent: Day-1 minimum scripted policy for AIC Qualification.

Goal: ship something T1-clean that *attempts* an insertion using only
observation channels available during evaluation (no /tf to scoring frames,
no ground-truth dependency).

Strategy:
  1. Wait for first observation.
  2. Read current TCP pose from controller_state.tcp_pose.
  3. Descend in base_link -Z at descent_speed m/s while monitoring wrist
     wrench Z. Cut off on force_cutoff_n.
  4. Hold position briefly to stabilize.
  5. Return.

This is intentionally simple. It exists to:
  - Validate the cloud submission pipeline on Day 1.
  - Establish a per-trial floor of *proximity* points.
  - Characterize controller stiffness empirically (Eng A's Day 1 task)
    by logging commanded-vs-actual pose and wrench during descent.
"""

import math

from aic_control_interfaces.msg import (
    JointMotionUpdate,
    MotionUpdate,
    TrajectoryGenerationMode,
)
from aic_model.policy import (
    GetObservationCallback,
    MoveRobotCallback,
    Policy,
    SendFeedbackCallback,
)
from aic_model_interfaces.msg import Observation
from aic_task_interfaces.msg import Task
from geometry_msgs.msg import Point, Pose, Quaternion


# Tunables. Conservative values for Day 1; Eng A tunes from observed data.
DESCENT_SPEED_M_S = 0.005       # 5 mm/s
COMMAND_PERIOD_S = 0.05         # 20 Hz command stream
MAX_DESCENT_M = 0.12            # hard cap on Z travel; safety envelope
FORCE_CUTOFF_N = 5.0            # abort descent if |Fz| exceeds this
OBSERVATION_TIMEOUT_S = 5.0     # how long we wait for first observation
HOLD_AFTER_CONTACT_S = 2.0      # stabilization hold


class MinDescent(Policy):
    def __init__(self, parent_node):
        super().__init__(parent_node)
        self.get_logger().info("MinDescent.__init__()")

    def _wait_for_observation(
        self, get_observation: GetObservationCallback
    ) -> Observation | None:
        deadline = self.time_now() + _seconds(OBSERVATION_TIMEOUT_S)
        while self.time_now() < deadline:
            obs = get_observation()
            if obs is not None and obs.controller_state is not None:
                return obs
            self.sleep_for(0.05)
        self.get_logger().error("MinDescent: no observation within timeout")
        return None

    def _wrist_force_z(self, obs: Observation) -> float:
        """Magnitude of wrist Z force from the observation. Tared at startup."""
        return abs(obs.wrist_wrench.wrench.force.z)

    def _command_pose(
        self,
        move_robot: MoveRobotCallback,
        target: Pose,
    ) -> None:
        # Use the parent Policy.set_pose_target defaults (soft Cartesian
        # impedance). Day 2+ may override stiffness.
        self.set_pose_target(move_robot=move_robot, pose=target)

    def insert_cable(
        self,
        task: Task,
        get_observation: GetObservationCallback,
        move_robot: MoveRobotCallback,
        send_feedback: SendFeedbackCallback,
    ) -> bool:
        self.get_logger().info(f"MinDescent.insert_cable() task: {task}")
        send_feedback("MinDescent: waiting for observation")

        obs = self._wait_for_observation(get_observation)
        if obs is None:
            return False

        start_pose = obs.controller_state.tcp_pose
        sx, sy, sz = (
            start_pose.position.x,
            start_pose.position.y,
            start_pose.position.z,
        )
        # Lock orientation to the starting orientation throughout the descent.
        # The task documentation guarantees the robot starts within a few cm
        # of the target with reasonable initial alignment.
        ox, oy, oz, ow = (
            start_pose.orientation.x,
            start_pose.orientation.y,
            start_pose.orientation.z,
            start_pose.orientation.w,
        )
        send_feedback(
            f"MinDescent: descending from ({sx:.3f},{sy:.3f},{sz:.3f}) at "
            f"{DESCENT_SPEED_M_S * 1000:.1f} mm/s"
        )

        traveled = 0.0
        contact_detected = False

        while traveled < MAX_DESCENT_M:
            obs = get_observation()
            if obs is not None:
                fz = self._wrist_force_z(obs)
                if fz > FORCE_CUTOFF_N:
                    self.get_logger().info(
                        f"MinDescent: force cutoff hit at Fz={fz:.2f} N "
                        f"after {traveled * 1000:.1f} mm"
                    )
                    send_feedback(f"contact at {traveled * 1000:.1f} mm")
                    contact_detected = True
                    break

            traveled += DESCENT_SPEED_M_S * COMMAND_PERIOD_S
            target = Pose(
                position=Point(x=sx, y=sy, z=sz - traveled),
                orientation=Quaternion(x=ox, y=oy, z=oz, w=ow),
            )
            self._command_pose(move_robot, target)
            self.sleep_for(COMMAND_PERIOD_S)

        # Hold at the final descended pose so the plug settles into the
        # port if it's near the entrance.
        hold_target = Pose(
            position=Point(x=sx, y=sy, z=sz - traveled),
            orientation=Quaternion(x=ox, y=oy, z=oz, w=ow),
        )
        hold_deadline = self.time_now() + _seconds(HOLD_AFTER_CONTACT_S)
        while self.time_now() < hold_deadline:
            self._command_pose(move_robot, hold_target)
            self.sleep_for(COMMAND_PERIOD_S)

        send_feedback(
            f"MinDescent: done. traveled={traveled * 1000:.1f} mm "
            f"contact={contact_detected}"
        )
        return True


def _seconds(s: float):
    """Build an rclpy Duration without importing it at module top
    (keeps the module importable even if rclpy import semantics change)."""
    from rclpy.duration import Duration
    return Duration(seconds=s)
