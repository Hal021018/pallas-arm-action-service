#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS 2 统一机械臂动作节点（单文件、单臂/双臂两种能力模式）。

右臂通用动作、双臂抱拳/伸懒腰、状态机、恢复与断开逻辑全部包含在本文件。
必须使用 ``PALLAS_ARM_MODE=single|dual`` 显式指定能力。
未设置或配置无效时拒绝启动，不根据管理网 IP 或网络连通性猜测机型。
"""

import json
import math
import os
import re
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String
from aid_robot_msgs.srv import StatusChange

from PallasSDK import ComPort, Controller, LocationJ, Profile


RIGHT_ARM_IP = "192.168.3.100"
LEFT_ARM_IP = "10.251.251.100"
# Canonical action interface shared by the single-arm and dual-arm variants.
# A dual-arm host runs only the unified service; a single-arm host uses the
# same pair and reports single_not_support for dual-only actions.
TOPIC_NAME = "/dual_arm_xcdl_action"
STATUS_TOPIC = "/dual_arm_xcdl_action_status"
E_STOP_TOPIC = "/e_stop"


def detect_arm_mode() -> str:
    """Require explicit capability configuration; never infer it from networking."""
    configured = os.environ.get("PALLAS_ARM_MODE", "").strip().lower()
    if configured not in {"single", "dual"}:
        raise RuntimeError(
            "PALLAS_ARM_MODE must be explicitly configured as 'single' or 'dual'; "
            f"got {configured!r}. Set it in start_dual_arm_motion.sh before starting."
        )
    return configured


ARM_MODE = detect_arm_mode()
DUAL_ARM_ENABLED = ARM_MODE == "dual"
SPEED = 100
# Cleanup is allowed to disconnect an owned SDK session only after the SDK has
# accepted a power-disable request.  A short bounded retry handles transient
# command failures without silently disconnecting a still-enabled controller.
POWER_DISABLE_RETRY_COUNT = 3
POWER_DISABLE_RETRY_INTERVAL_SEC = 0.5
# Keep the requested profile speed at 160.  Lower accel/decel and longer S-ramp
# times soften both the start and stop of every joint move.
ACTION_PROFILE = Profile(160, 0, 50, 50, 0.35, 0.35, -1, 0, 0, 1, 100)
# Never wrap move_wait_for_eom() in a Python timeout thread: the SDK call cannot
# be cancelled safely.  Instead, submit the two moves and poll pose/speed.
MOTION_WAIT_TIMEOUT_SEC = 35.0
MOTION_COMMAND_TIMEOUT_MS = 5000
DISPATCH_GATE_TIMEOUT_SEC = 2.0
DISPATCH_RETURN_GRACE_SEC = 1.0
MOTION_POLL_INTERVAL_SEC = 0.1
POSITION_TOLERANCE_DEG = 1.0
SPEED_TOLERANCE_RAD_S = 0.05
SETTLED_SAMPLES_REQUIRED = 3
ABORT_SETTLE_TIMEOUT_SEC = 5.0
LIMIT_CHECK_AXIS_COUNT = 7
RECOVERY_ALARM_SETTLE_SEC = 1.0
RECOVERY_POWER_SETTLE_SEC = 1.0
# After -20035, a dedicated worker probes only controller connection ownership.
# It never powers the arm, adds a robot, clears alarms, or sends motion.
HANDLE_RELEASE_PROBE_INTERVAL_SEC = 5.0
LIMIT_RECOVERY_MARGIN_DEG = 3.0
LIMIT_RECOVERY_JOG_SPEED = 15.0
LIMIT_RECOVERY_INITIAL_PULSE_SEC = 0.15
LIMIT_RECOVERY_MIN_PULSE_SEC = 0.10
LIMIT_RECOVERY_MAX_PULSE_SEC = 0.50
# Recovery is a closed loop: every bounded Jog pulse is followed by an encoder
# read-back, and the next pulse duration is adapted from the measured progress.
# The time/pulse caps are watchdogs only; they never authorize motion away from
# the configured limit or beyond the verified in-range target.
LIMIT_RECOVERY_MAX_DURATION_SEC = 90.0
LIMIT_RECOVERY_MAX_PULSES = 600
# Encoder-observed travel may exceed the initial distance to the safe target
# by at most this amount.  It is an independent hard guard against stale or
# inconsistent completion readings; reaching the safe target does not excuse
# exceeding this budget.
LIMIT_RECOVERY_MAX_EXTRA_TRAVEL_DEG = 1.0
LIMIT_RECOVERY_PROGRESS_WINDOW_SEC = 2.0
LIMIT_RECOVERY_MIN_WINDOW_PROGRESS_DEG = 0.02
LIMIT_RECOVERY_MAX_STAGNANT_WINDOWS = 4
LIMIT_RECOVERY_WRONG_DIRECTION_DEG = 0.10
LIMIT_RECOVERY_DESIRED_STEP_MIN_DEG = 0.05
LIMIT_RECOVERY_DESIRED_STEP_MAX_DEG = 0.50

# Both directional joint-limit alarms use the same verified recovery path.
# Recovery remains fail-closed: it only jogs an affected arm after the
# controller error and a measured joint position both prove it is within 3°
# of a configured limit.  -5031 is positive over-travel; -5032 is negative.
AUTO_LIMIT_RECOVERY_CODES = frozenset({-5031, -5032})
# Encoder-alarm clearing is diagnostic/non-blocking during verified limit
# recovery.  -5047 means the encoder-clear operation failed; -5059 means it
# was rejected because high power is already enabled.  Neither code proves
# that safe-direction Jog is unavailable, so recovery continues.  Any other
# clear_alarm failure remains fail-closed.
NON_BLOCKING_ENCODER_CLEAR_CODES = frozenset({-5047, -5059})
PHYSICAL_ALARM_CODES = frozenset({-5201, -135})
# -5029 is retained by check_error() even after the physical E-stop is
# released and strong power is restored.  It is an active E-stop only when the
# authoritative /e_stop topic is not explicitly released.
E_STOP_DIAGNOSTIC_CODES = frozenset({-5029})
POWER_NOT_READY_CODES = frozenset({-5176, -161, -20236})
# -20035 means another controller client (for example the handheld pendant)
# currently owns the arm. It is an availability state, not a transport fault.
CONTROLLER_BUSY_CODES = frozenset({-20035})
NETWORK_FATAL_CODES = frozenset({-20038, -20039})
INVALID_TARGET_CODES = frozenset({-5306})

GOZERO_COMMANDS = frozenset({"gozero", "go zero", "zero", "回零", "复位", "返回", "reset"})
STOP_COMMANDS = frozenset({"stop", "cancel", "停止", "急停", "emergency_stop", "emergency stop"})

RIGHT_ACTION_PREFIX = "right_"
RIGHT_ONLY_ACTIONS = frozenset({
    "like", "handshake", "forward_wave", "dance", "sway", "heart", "forward",
    "turn_grip", "doubt", "raise_head", "shakehand", "slight_raise",
    "diagonal_point", "chin_rest", "handover", "wave",
})
DUAL_ONLY_ACTIONS = frozenset({"fist", "stretch", "stretch_ready"})
# Only these actions own the /odom-based closed-loop chassis-yaw worker.
YAW_CONTROL_ACTIONS = frozenset({"right_dance", "right_sway", "right_heart", "right_turn_grip"})

ZERO = (0, 0, 0, 0, 0, 0, 0, 0, 0)
# 抱拳分为两段：先抬升，再仅用 J2/J3 靠近。
FIST_LIFT_RIGHT = (78, 14, -31, 91, 2, -1, -1, 0, 0)
FIST_LIFT_LEFT = (90, 16, -35, 93, 10, 0, 0, 0, 0)
FIST_NEAR_RIGHT = (81, 7, -39, 91, 2, -1, -1, 0, 0)
FIST_NEAR_LEFT = (87, 13, -43, 94.5, 18, 8, 0, 0, 0)
FIST_LIFT_TO_NEAR_DELAY_SEC = 0.01
FIST_NEAR_HOLD_SEC = 1.0
CHASSIS_POSE_STALE_TIMEOUT_SEC = 1.0
CHASSIS_PROGRESS_WINDOW_SEC = 2.0
CHASSIS_MIN_PROGRESS_RAD = math.radians(1.0)
# A yaw target is complete only after several consecutive in-tolerance control
# cycles.  Once complete, its original motion deadline must no longer be able
# to fail a deliberate ending-pose hold.  If the base later drifts outside the
# tolerance, give the closed loop a fresh, bounded interval to reacquire it.
CHASSIS_REACHED_STABLE_SAMPLES = 5
CHASSIS_REACQUIRE_TIMEOUT_SEC = 3.0
CHASSIS_REACQUIRE_COMMAND_SCALE = 1.5
CHASSIS_REACQUIRE_COMMAND_ALLOWANCE_RAD = math.radians(15.0)
CHASSIS_REACQUIRE_COMMAND_MAX_RAD = math.radians(60.0)
# Dance points are short alternating poses.  Do not inherit the generic 35s
# motion timeout: a silently rejected/stalled point otherwise makes the robot
# appear frozen while the action remains busy.
DANCE_ARM_POINT_TIMEOUT_SEC = 10.0
DANCE_ARM_STALL_TIMEOUT_SEC = 3.0
# Preserve the last chassis-dance bounds; changing feedback must not remove
# the independent time, speed and commanded-travel safety guards.
DANCE_ROTATION_TIMEOUT_SEC = 18.0
DANCE_ROTATION_MAX_ANGULAR_SPEED = 0.6
DANCE_ROTATION_COMMAND_ALLOWANCE_RAD = math.radians(180.0)
DANCE_FINAL_CORRECTION_TIMEOUT_SEC = 8.0
DANCE_FINAL_CORRECTION_MAX_RAD = math.radians(90.0)
DANCE_FINAL_CORRECTION_MAX_ANGULAR_SPEED = 0.4
DANCE_FINAL_CORRECTION_COMMAND_SCALE = 1.5
DANCE_FINAL_CORRECTION_COMMAND_ALLOWANCE_RAD = math.radians(15.0)
# Shutdown is deliberately bounded.  If a native SDK call remains inside the
# controller after this window, the process is terminated by ``main`` instead
# of destroying ROS objects or touching the same SDK handle from another
# thread.
SHUTDOWN_JOIN_TIMEOUT_SEC = 10.0
SHUTDOWN_MONITOR_JOIN_TIMEOUT_SEC = 2.0
# Stretch consists of two deliberately tuned static poses.  In the second pose
# both arms extend at J1=170 while retaining their independent J2 values.
STRETCH_READY_RIGHT = (60, 14, -30, 93, 63, 0, 0, 0, 0)
STRETCH_READY_LEFT = (60, 16, -30, 89, 63, 0, 0, 0, 0)
STRETCH_SECOND_RIGHT = (170, 24, -49.5, 17, 63, 0, 0, 0, 0)
STRETCH_SECOND_LEFT = (170, 26, -49.5, 17, 63, 0, 0, 0, 0)
STRETCH_READY_HOLD_SEC = 1.0
STRETCH_SECOND_HOLD_SEC = 2.0

LIKE_POSE = (103, 0, 0, 0, 0, 0, 0, 0, 0)
RAISE_HEAD_POSE = (167.707, 4.339, 0.263, 2.120, -2.257, 0, 0, 0, 0)
SLIGHT_RAISE_POSE = (21.868, -0.475, 0.497, -0.704, -0.704, 0, 0, 0, 0)
DIAGONAL_POINT_POSE = (92.804, 24.738, 0.263, 2.116, -61.737, 0, 0, 0, 0)
CHIN_REST_POSE = (54.008, 17.011, -14.100, 119.000, 12.958, 0, 0, 0, 0)
HANDOVER_POSE = (33.288, -0.085, 0.263, 47.481, 84.000, 0, 0, 0, 0)
DOUBT_POSE = (65, 35, -11, 116, 84, 0, 0, 0, 0)
DOUBT_ALT_POSE = (65, 35, -11, 116, 54, 0, 0, 0, 0)

WAVE = (
    (104, 20, -7, 73, -77, 0, 0, 0, 0),
    (104, 20, 21, 73, -77, 0, 0, 0, 0),
    (104, 20, -43, 73, -77, 0, 0, 0, 0),
    (104, 20, 21, 73, -77, 0, 0, 0, 0),
    (104, 20, -43, 73, -77, 0, 0, 0, 0),
    ZERO,
)
HANDSHAKE = (
    (76, 0, 0, 21, 0, 0, 0, 0, 0),
    (76, 0, 0, 15, 0, 0, 0, 0, 0),
    (76, 0, 0, 21, 0, 0, 0, 0, 0),
    (76, 0, 0, 15, 0, 0, 0, 0, 0),
    (76, 0, 0, 21, 0, 0, 0, 0, 0),
    (76, 0, 0, 15, 0, 0, 0, 0, 0),
    (76, 0, 0, 21, 0, 0, 0, 0, 0),
)

P1 = (18.0, 15.6, 2.8, 1.3, -1.0, -19.0, 18.0, 0, 0)
P2 = (18.0, 1.1, 2.8, 1.5, -1.1, -19.0, 17.0, 0, 0)
P3 = (80.0, 1.1, 3.2, 72.2, 20.0, 4.2, 0.6, 0, 0)
P4 = (80.0, -0.5, -27.8, 73.1, -9.8, 4.2, 0.6, 0, 0)
P5 = (123.0, 26.0, -32.2, 38.0, -40.1, 0.2, 0.2, 0, 0)
P6 = (123.0, 5.3, -32.6, 55.4, -40.1, 0.2, 0.2, 0, 0)
P7 = (153.0, 29.7, 0.3, 7.6, 0.0, 4.2, 0.6, 0, 0)
P8 = (12.5, 19.7, 0.3, 13.0, -9.8, 4.2, 0.6, 0, 0)
P_FINAL = (80.0, -0.5, -27.8, 73.1, -9.8, 4.2, 0.6, 0, 0)
STAGE_1 = (P2, P1, P2, P1, P2, P1)
STAGE_2 = (P3, P4, P3, P4, P3, P4)
STAGE_4 = (P7, P8, P_FINAL, ZERO)

# Keep the requested controller speed at 100 (set by Arm.connect) and use a
# profile maximum of 160 for all migrated right-arm actions.
DANCE_PROFILE = Profile(160, 0, 60, 60, 0.2, 0.2, -1, 0, 0, 1, 100)
P7_PROFILE = Profile(160, 0, 60, 60, 0.2, 0.2, -1, 0, 0, 1, 100)
NORMAL_PROFILE = Profile(160, 0, 80, 80, 0.1, 0.1, -1, 0, 0, 1, 80)
SMOOTH_PROFILE = Profile(160, 0, 50, 50, 0.1, 0.1, -1, 0, 0, 1, 50)


class RightArmActionLibrary:
    """Migrated single-arm behaviors backed by the unified safe motion core."""

    def __init__(self, arms: Any, chassis: Any) -> None:
        self.arms = arms
        self.chassis = chassis

    def run(self, action: str) -> None:
        actions: Dict[str, Any] = {
            "like": self.like,
            "handshake": self.handshake,
            "forward_wave": self.forward_wave,
            "dance": self.dance,
            "sway": self.sway,
            "heart": self.heart,
            "forward": self.forward,
            "turn_grip": self.turn_grip,
            "doubt": self.doubt,
            "raise_head": self.raise_head,
            "shakehand": self.shakehand,
            "slight_raise": self.slight_raise,
            "diagonal_point": self.diagonal_point,
            "chin_rest": self.chin_rest,
            "handover": self.handover,
            "wave": self.wave,
        }
        handler = actions.get(action)
        if handler is None:
            raise RuntimeError(f"unsupported migrated right-arm action: {action}")
        handler()

    def _hand(self) -> Any:
        if self.arms.hand is None:
            raise RuntimeError("right hand is not initialized")
        return self.arms.hand

    def _set_profile(self, profile: Profile, phase: str) -> None:
        self.arms._check_interruption(phase)
        if self.arms.right.robot is None:
            raise RuntimeError("right arm is not connected")
        self.arms.right.robot.set_profile(profile)

    def _prepare(self, poses: Sequence[Sequence[float]], phase: str, profile: Profile) -> Tuple[Tuple[float, ...], ...]:
        prepared = tuple(tuple(float(value) for value in pose) for pose in poses)
        self.arms.validate_right_targets(prepared, f"{phase} preflight")
        self._set_profile(profile, phase)
        return prepared

    def _move(
        self,
        pose: Sequence[float],
        phase: str,
        *,
        timeout_sec: Optional[float] = None,
        stall_timeout_sec: Optional[float] = None,
    ) -> None:
        self.arms.move_right(
            pose,
            phase,
            prevalidated=True,
            timeout_sec=timeout_sec,
            stall_timeout_sec=stall_timeout_sec,
        )

    def _wait(self, seconds: float, phase: str) -> None:
        self.arms._wait_interruptibly(seconds, phase)

    def _return_zero(self, phase: str, open_hand: bool = True) -> None:
        if open_hand and self.arms.hand is not None:
            self.arms.hand.open()
        self._move(ZERO, f"{phase} return zero")

    def _require_pose(self, action: str) -> float:
        if not self.chassis.has_pose():
            raise RuntimeError(f"{action} requires fresh /odom before it can run")
        return self.chassis.current_yaw()

    def _dance_move(self, pose: Sequence[float], phase: str) -> None:
        self._move(
            pose,
            phase,
            timeout_sec=DANCE_ARM_POINT_TIMEOUT_SEC,
            stall_timeout_sec=DANCE_ARM_STALL_TIMEOUT_SEC,
        )

    def _dance_dispatch(self, pose: Sequence[float], phase: str) -> None:
        """Dispatch one transitional dance point without waiting for settling.

        The validated legacy dance intentionally streams its intermediate
        points, with a short dwell between commands.  Requiring all seven axes
        to settle at every P1/P2/P3/P4/P5/P6 point changes that trajectory and
        can reject a valid transition before the next blended point is sent.
        Critical presentation and final-zero points still use _dance_move().
        """
        self.arms.dispatch_right(pose, phase, prevalidated=True)

    def _dance_wait_still(self, phase: str) -> None:
        """Use the legacy dance's EOM semantics without an unbounded SDK wait."""
        self.arms.wait_right_still(
            phase,
            timeout_sec=DANCE_ARM_POINT_TIMEOUT_SEC,
        )

    def _recover_dance_arm_after_failure(self, failure: Exception) -> None:
        """Best-effort zero return after a dance-only, non-safety failure.

        A user stop/gozero, a physical/controller fault, or an arm whose stop
        could not be confirmed must never be overridden.  For an ordinary
        Python/action-sequencing failure, return the healthy right arm to zero
        with the same bounded stall detection before the session disconnects.
        A chassis-owned cancellation is cleared only after dance stops the base.
        """
        try:
            intent = self.arms._intent_getter()
        except Exception as intent_exc:
            self.arms.warn(
                f"right dance failure cleanup skipped: cannot read intent: {intent_exc}"
            )
            return
        if intent != "none":
            self.arms.warn(
                f"right dance failure cleanup skipped for priority intent={intent}"
            )
            return
        if isinstance(failure, UnsafeToDisconnect) or not self.arms._safe_to_disconnect:
            self.arms.warn(
                "right dance failure cleanup skipped: arm stop was not safely confirmed"
            )
            return

        observed_codes = set()
        for code_set in self.arms._last_motion_error_codes.values():
            observed_codes.update(code_set)
        for code_set in self.arms._last_controller_error_codes.values():
            observed_codes.update(code_set)
        unsafe_codes = (
            PHYSICAL_ALARM_CODES
            | NETWORK_FATAL_CODES
            | AUTO_LIMIT_RECOVERY_CODES
            | POWER_NOT_READY_CODES
            | CONTROLLER_BUSY_CODES
            | INVALID_TARGET_CODES
        )
        if observed_codes & unsafe_codes:
            self.arms.warn(
                "right dance failure cleanup skipped for controller fault codes="
                f"{sorted(observed_codes & unsafe_codes)}"
            )
            return

        if self.chassis.chassis_failure_reason() is not None:
            self.arms.cancel_event.clear()
        saved_motion_codes = dict(self.arms._last_motion_error_codes)
        saved_controller_codes = dict(self.arms._last_controller_error_codes)
        saved_controller_text = dict(self.arms._last_controller_error_text)
        try:
            if self.arms.hand is not None:
                self.arms.hand.open()
            self.arms.move_right(
                ZERO,
                "right dance failure return zero",
                prevalidated=True,
                timeout_sec=DANCE_ARM_POINT_TIMEOUT_SEC,
                stall_timeout_sec=DANCE_ARM_STALL_TIMEOUT_SEC,
            )
            self.arms.info("right dance failed, but right arm safely returned to zero")
        except Exception as cleanup_exc:
            self.arms.warn(
                f"right dance failure return-zero failed: {cleanup_exc}; "
                f"original failure={failure}"
            )
        finally:
            # move_right resets per-motion diagnostics.  Keep both the
            # original failure and any cleanup failure available to _run's
            # final safety classification.
            for label, codes in self.arms._last_motion_error_codes.items():
                saved_motion_codes[label] = saved_motion_codes.get(
                    label,
                    frozenset(),
                ) | codes
            for label, codes in self.arms._last_controller_error_codes.items():
                saved_controller_codes[label] = saved_controller_codes.get(
                    label,
                    frozenset(),
                ) | codes
            saved_controller_text.update(self.arms._last_controller_error_text)
            self.arms._last_motion_error_codes = saved_motion_codes
            self.arms._last_controller_error_codes = saved_controller_codes
            self.arms._last_controller_error_text = saved_controller_text

    def like(self) -> None:
        phase = "right like"
        like_pose, zero = self._prepare((LIKE_POSE, ZERO), phase, NORMAL_PROFILE)
        self._move(like_pose, phase)
        self._hand().like()
        self._wait(2.5, f"{phase} gesture hold")
        self._return_zero(phase)

    def handshake(self) -> None:
        phase = "right handshake"
        poses = self._prepare((*HANDSHAKE, ZERO), phase, NORMAL_PROFILE)
        for index, pose in enumerate(poses[:-1], start=1):
            self._move(pose, f"{phase} point {index}")
        self._wait(3.0, f"{phase} presentation hold")
        self._return_zero(phase)

    def shakehand(self) -> None:
        phase = "right continuous handshake"
        poses = self._prepare((*HANDSHAKE, ZERO), phase, SMOOTH_PROFILE)
        for index, pose in enumerate(poses[:-1], start=1):
            self._move(pose, f"{phase} point {index}")
        self._wait(3.0, f"{phase} presentation hold")
        self._return_zero(phase)

    def wave(self) -> None:
        phase = "right wave"
        poses = self._prepare(WAVE, phase, NORMAL_PROFILE)
        self._hand().open()
        for index, pose in enumerate(poses, start=1):
            self._move(pose, f"{phase} point {index}")

    def doubt(self) -> None:
        phase = "right doubt"
        poses = [DOUBT_POSE]
        for _ in range(3):
            poses.extend((DOUBT_ALT_POSE, DOUBT_POSE))
        poses.append(ZERO)
        prepared = self._prepare(poses, phase, DANCE_PROFILE)
        self._move(prepared[0], f"{phase} initial")
        self._hand().point()
        for index, pose in enumerate(prepared[1:-1], start=1):
            self._move(pose, f"{phase} point {index}")
        self._return_zero(phase)

    def raise_head(self) -> None:
        phase = "right raise head"
        pose, _ = self._prepare((RAISE_HEAD_POSE, ZERO), phase, SMOOTH_PROFILE)
        self._move(pose, phase)
        self._hand().open()
        self._wait(3.0, f"{phase} hold")
        self._return_zero(phase)

    def slight_raise(self) -> None:
        phase = "right slight raise"
        pose, _ = self._prepare((SLIGHT_RAISE_POSE, ZERO), phase, SMOOTH_PROFILE)
        self._move(pose, phase)
        self._wait(2.0, f"{phase} hold")
        self._return_zero(phase)

    def diagonal_point(self) -> None:
        phase = "right diagonal point"
        pose, _ = self._prepare((DIAGONAL_POINT_POSE, ZERO), phase, SMOOTH_PROFILE)
        self._hand().open()
        self._wait(0.5, f"{phase} hand preparation")
        self._move(pose, phase)
        self._hand().point()
        self._wait(3.0, f"{phase} hold")
        self._return_zero(phase)

    def chin_rest(self) -> None:
        phase = "right chin rest"
        pose, _ = self._prepare((CHIN_REST_POSE, ZERO), phase, SMOOTH_PROFILE)
        self._hand().open()
        self._wait(0.5, f"{phase} hand preparation")
        self._move(pose, phase)
        self._hand().chin_rest()
        self._wait(3.0, f"{phase} hold")
        self._return_zero(phase)

    def handover(self) -> None:
        phase = "right handover"
        pose, _ = self._prepare((HANDOVER_POSE, ZERO), phase, SMOOTH_PROFILE)
        self._move(pose, phase)
        self._hand().open()
        self._wait(3.0, f"{phase} hold")
        self._return_zero(phase, open_hand=False)

    def sway(self) -> None:
        phase = "right sway"
        initial_yaw = self._require_pose(phase)
        poses = self._prepare(STAGE_1, phase, DANCE_PROFILE)
        self.chassis.set_mode("remote_control")
        self._wait(0.3, f"{phase} chassis preparation")
        self.chassis.start_yaw_control(self.arms.cancel_event)
        try:
            for index, pose in enumerate(poses):
                offset = 30.0 if index % 2 == 0 else -30.0
                self.chassis.set_target_yaw(initial_yaw + math.radians(offset))
                self._move(pose, f"{phase} point {index + 1}")
            self.chassis.set_target_yaw(initial_yaw)
            self._return_zero(phase)
        finally:
            self.chassis.stop_yaw_control()

    def heart(self) -> None:
        phase = "right heart"
        initial_yaw = self._require_pose(phase)
        poses = []
        for _ in range(3):
            for pose in (P3, P4):
                adjusted = list(pose)
                adjusted[0] += 10.0
                poses.append(tuple(adjusted))
        poses.append(ZERO)
        prepared = self._prepare(poses, phase, DANCE_PROFILE)
        self.chassis.set_mode("remote_control")
        self._wait(0.3, f"{phase} chassis preparation")
        self.chassis.start_yaw_control(self.arms.cancel_event, kp=2.6)
        try:
            self._hand().half_heart()
            for index, pose in enumerate(prepared[:-1]):
                offset = -10.0 if index % 2 == 0 else 10.0
                self.chassis.set_target_yaw(initial_yaw + math.radians(offset))
                self._move(pose, f"{phase} point {index + 1}")
                self._wait(0.4, f"{phase} dwell {index + 1}")
            self.chassis.set_target_yaw(initial_yaw)
            self._wait(3.0, f"{phase} hold")
            self._return_zero(phase)
        finally:
            self.chassis.stop_yaw_control()

    def turn_grip(self) -> None:
        phase = "right turn grip"
        initial_yaw = self._require_pose(phase)
        poses = self._prepare((P7, *WAVE[:-1], ZERO), phase, P7_PROFILE)
        self.chassis.set_mode("remote_control")
        self._wait(0.3, f"{phase} chassis preparation")
        self.chassis.start_yaw_control(self.arms.cancel_event, timeout_sec=30.0)
        try:
            self._hand().safe_fist()
            self._wait(0.5, f"{phase} hand preparation")
            self._move(poses[0], f"{phase} initial")
            self.chassis.set_target_yaw(initial_yaw + math.tau)
            index = 1
            while not self.chassis.reached() and index < 101:
                self._move(poses[index % (len(poses) - 1)], f"{phase} wave {index}")
                self._wait(0.3, f"{phase} dwell {index}")
                index += 1
            if not self.chassis.reached():
                raise RuntimeError(f"{phase} chassis target timeout")
            self._return_zero(phase)
        finally:
            self.chassis.stop_yaw_control()

    def forward(self) -> None:
        phase = "right forward push"
        poses = self._prepare((P5, P6), phase, DANCE_PROFILE)
        self.chassis.set_mode("remote_control")
        self._wait(0.3, f"{phase} chassis preparation")
        self._hand().open()
        linear_thread = self.chassis.start_linear_motion(self.arms.cancel_event, speed=0.2, distance=0.3)
        try:
            for cycle in range(3):
                self._move(poses[0], f"{phase} cycle {cycle + 1} outward")
                self._wait(0.3, f"{phase} cycle {cycle + 1} dwell")
                self._move(poses[1], f"{phase} cycle {cycle + 1} inward")
                self._wait(0.3, f"{phase} cycle {cycle + 1} dwell")
            self._return_zero(phase)
        finally:
            self.chassis.stop_linear_motion(linear_thread)
            self.chassis.set_mode("idle")

    def forward_wave(self) -> None:
        phase = "right forward wave"
        poses = self._prepare(WAVE, phase, SMOOTH_PROFILE)
        self.chassis.set_mode("remote_control")
        self._wait(0.3, f"{phase} chassis preparation")
        self._hand().open()
        linear_thread = self.chassis.start_linear_motion(self.arms.cancel_event, speed=0.2, distance=0.3)
        try:
            for index, pose in enumerate(poses, start=1):
                self._move(pose, f"{phase} point {index}")
                self._wait(0.2, f"{phase} dwell {index}")
        finally:
            self.chassis.stop_linear_motion(linear_thread)
            self.chassis.set_mode("idle")

    def dance(self) -> None:
        phase = "right dance"
        initial_yaw = self._require_pose(phase)
        preflight_poses = (*STAGE_1, *STAGE_2, P5, P6, *STAGE_4)
        self._prepare(preflight_poses, phase, DANCE_PROFILE)
        self.chassis.set_mode("remote_control")
        self._wait(0.5, f"{phase} chassis preparation")
        self.chassis.start_yaw_control(self.arms.cancel_event)
        try:
            self._set_profile(DANCE_PROFILE, phase)
            for index, pose in enumerate(STAGE_1):
                offset = 20.0 if index % 2 == 0 else -20.0
                self.chassis.set_target_yaw(initial_yaw + math.radians(offset))
                self._dance_dispatch(pose, f"{phase} stage 1 point {index + 1}")
                self._wait(0.3, f"{phase} stage 1 dwell")
            self._hand().half_heart()
            for index, pose in enumerate(STAGE_2):
                offset = -20.0 if index % 2 == 0 else 20.0
                self.chassis.set_target_yaw(initial_yaw + math.radians(offset))
                self._dance_dispatch(pose, f"{phase} stage 2 point {index + 1}")
                self._wait(0.3, f"{phase} stage 2 dwell")
            self._hand().open()
            rotation_target = self.chassis.current_yaw() + math.tau
            self.chassis.set_target_yaw(
                rotation_target,
                timeout_sec=DANCE_ROTATION_TIMEOUT_SEC,
                max_angular_speed=DANCE_ROTATION_MAX_ANGULAR_SPEED,
                max_commanded_travel_rad=(
                    math.tau + DANCE_ROTATION_COMMAND_ALLOWANCE_RAD
                ),
            )
            for index in range(34):
                self.chassis.raise_if_yaw_failed(f"{phase} full rotation")
                if self.chassis.reached():
                    break
                self._dance_dispatch(
                    P5 if index % 2 == 0 else P6,
                    f"{phase} rotate point {index + 1}",
                )
                self._wait(0.3, f"{phase} rotate dwell")
                self.chassis.raise_if_yaw_failed(f"{phase} full rotation")
            if not self.chassis.reached():
                raise RuntimeError(f"{phase}: chassis did not complete the full rotation")

            # Return to the physical starting heading after exactly one positive
            # revolution.  Using ceil(current_diff / tau) is wrong here: stage 2
            # ends at initial_yaw + 20deg, so a completed revolution is about
            # initial_yaw + 380deg and ceil selects +720deg, commanding another
            # almost-complete revolution.
            final_target = initial_yaw + math.tau
            final_correction = final_target - self.chassis.current_yaw()
            if abs(final_correction) > DANCE_FINAL_CORRECTION_MAX_RAD:
                raise ChassisMotionFailure(
                    f"{phase}: final heading correction "
                    f"{math.degrees(final_correction):.1f}deg exceeds "
                    f"{math.degrees(DANCE_FINAL_CORRECTION_MAX_RAD):.1f}deg guard"
                )
            self.chassis.set_target_yaw(
                final_target,
                timeout_sec=DANCE_FINAL_CORRECTION_TIMEOUT_SEC,
                max_angular_speed=DANCE_FINAL_CORRECTION_MAX_ANGULAR_SPEED,
                max_commanded_travel_rad=(
                    abs(final_correction)
                    * DANCE_FINAL_CORRECTION_COMMAND_SCALE
                    + DANCE_FINAL_CORRECTION_COMMAND_ALLOWANCE_RAD
                ),
            )
            for index, pose in enumerate(STAGE_4):
                self.chassis.raise_if_yaw_failed(f"{phase} final correction")
                if index in {0, 1, 2}:
                    self._dance_dispatch(
                        pose,
                        f"{phase} stage 4 point {index + 1}",
                    )
                    if index == 2:
                        self._dance_wait_still(
                            f"{phase} stage 4 point {index + 1} settle"
                        )
                else:
                    # ZERO must strictly settle at its requested coordinates
                    # before the action can publish completion.
                    self._dance_move(
                        pose,
                        f"{phase} stage 4 point {index + 1}",
                    )
                if index == 2:
                    self._hand().half_heart()
                    for _ in range(50):
                        self.chassis.raise_if_yaw_failed(
                            f"{phase} final correction"
                        )
                        if self.chassis.reached():
                            break
                        self._wait(0.1, f"{phase} chassis settle")
                    if not self.chassis.reached():
                        raise RuntimeError(f"{phase}: chassis did not return to the starting heading")
                    self._wait(2.0, f"{phase} finale hold")
                    self._hand().open()
                else:
                    self._wait(0.08, f"{phase} stage 4 dwell")
        except Exception as dance_failure:
            # Stop the base before considering any arm cleanup.  A dance
            # failure must not leave the arm indefinitely at P5/P6 when the
            # controller itself is healthy and the stop was confirmed.
            self.chassis.stop_yaw_control()
            self._recover_dance_arm_after_failure(dance_failure)
            raise
        finally:
            self.chassis.stop_yaw_control()



class MotionFailure(RuntimeError):
    """A motion command was rejected, failed, or did not reach its target."""


class UnsafeToDisconnect(MotionFailure):
    """The arm could not be confirmed stopped after an abort request."""


class ChassisMotionFailure(MotionFailure):
    """The chassis closed-loop controller failed or exceeded a safety guard."""


class ActionCancelled(MotionFailure):
    """A priority stop or gozero request interrupted the current action."""

    def __init__(self, intent: str, phase: str) -> None:
        self.intent = intent
        super().__init__(f"{phase}：收到优先级 {intent} 请求")


@dataclass
class MotionSnapshot:
    position: List[float]
    speed: List[float]
    max_error_deg: float
    max_speed_rad_s: float


def _require_finite_axes(
    values: Iterable[float],
    label: str,
    minimum_axes: int = LIMIT_CHECK_AXIS_COUNT,
) -> List[float]:
    """Return a finite feedback/target vector or fail closed.

    PallasSDK normally reports seven arm joints, but an empty, truncated, or
    non-finite response must never be reduced to zero by a safety predicate.
    Keeping this check in one helper makes every position/speed/limit caller
    use the same minimum-axis and finite-value contract.
    """
    try:
        converted = [float(value) for value in values]
    except (TypeError, ValueError) as exc:
        raise MotionFailure(f"{label}：反馈包含不可解析的关节值") from exc
    if len(converted) < minimum_axes:
        raise MotionFailure(
            f"{label}：反馈轴数不足（收到 {len(converted)}，至少需要 {minimum_axes}）"
        )
    if not all(math.isfinite(value) for value in converted):
        raise MotionFailure(f"{label}：反馈包含 NaN/Inf 等非有限关节值")
    return converted


@dataclass
class ActionSession:
    """Cross-thread request state; only the worker thread may access the SDK."""

    command: str
    action: str
    scope: str = "dual"
    cancel_event: threading.Event = field(default_factory=threading.Event)
    intent: str = "none"
    zeroing: bool = False
    thread: Optional[threading.Thread] = None


def extract_error_codes(value: object) -> frozenset:
    """Collect structured SDK error codes and codes embedded in diagnostics."""
    codes = set()
    code = getattr(value, "code", None)
    try:
        if code is not None:
            codes.add(int(code))
    except (TypeError, ValueError):
        pass
    get_id = getattr(value, "get_id", None)
    if callable(get_id):
        try:
            codes.add(int(get_id()))
        except Exception:
            pass
    codes.update(int(item) for item in re.findall(r"(?<!\d)-\d{2,6}(?!\d)", str(value)))
    return frozenset(codes)


class DexterousHand:
    """V3.0 灵巧手协议；每只手接在所属机械臂控制器的 com2。"""

    def __init__(self, controller: Controller, label: str) -> None:
        self.controller = controller
        self.label = label

    def _send(self, command: int, data: bytes = b"") -> None:
        frame = bytearray((0x55, 0xAA, 0x02, 0x01, command, len(data)))
        frame.extend(data)
        checksum = 0
        for value in frame[2:]:
            checksum ^= value
        frame.append(checksum)
        self.controller.com_send("com2", bytes(frame).hex().upper())

    def _positions(self, values: Iterable[float], speed: int = 120) -> None:
        payload = bytearray()
        for value in values:
            position = int(max(0.0, min(10.0, value)) * 65535 / 10)
            payload.extend(position.to_bytes(2, "little"))
            payload.append(speed)
        self._send(0x50, payload)

    def open(self) -> None:
        self._positions((0, 0, 0, 0, 0, 6))

    def safe_fist(self) -> None:
        # 拇指略留余量，避免与食指硬碰撞。
        self._positions((10, 10, 10, 10, 10, 5.5))

    def hold_stretch_grip(self) -> None:
        """Keep the stretch grip independent from the fist action API."""
        self._positions((10, 10, 10, 10, 10, 5.5))

    def half_heart(self) -> None:
        self._positions((2, 3, 3, 3, 3, 8), speed=150)

    def like(self) -> None:
        self._positions((0, 10, 10, 10, 10, 0), speed=150)

    def point(self) -> None:
        self._positions((4, 0, 10, 10, 10, 6), speed=150)

    def chin_rest(self) -> None:
        self._positions((4, 2, 2, 2, 2, 6), speed=150)


class Arm:
    def __init__(self, ip: str, label: str) -> None:
        self.ip, self.label = ip, label
        self.controller = None
        self.robot = None
        self.is_connected = False

    def connect(self, enable_power: bool = True) -> None:
        self.controller = Controller()
        try:
            self.controller.connect(self.ip)
        except Exception:
            # A rejected connect (notably -20035 while the handheld pendant
            # owns the controller) did not create a session owned by this
            # process.  Retaining the wrapper would make close() issue invalid
            # power/disconnect commands and turn a normal busy result into
            # -5013 plus a systemd restart.
            self.controller = None
            self.robot = None
            self.is_connected = False
            raise
        # Mark ownership as soon as connect succeeds.  If a later setup call
        # fails, close() still has to release this real session.
        self.is_connected = True
        if enable_power:
            self.controller.set_power_enable(True)
        self.robot = self.controller.add_robot(1)
        # A controller-only caller may explicitly defer power and motion
        # setup.  Normal actions keep the default powered path.
        if enable_power:
            self.robot.set_speed(SPEED)
            self.robot.set_profile(ACTION_PROFILE)

    def close(self) -> List[Exception]:
        """Power-disable, then release every controller session we own.

        This is called only after the dual-arm session has confirmed both arms
        are stationary.  A rejected external-owner connection is never marked
        as owned, so this method cannot alter the handheld pendant's session.
        ``disconnect`` is forbidden unless ``set_power_enable(False)`` has
        returned successfully.  If all power-disable attempts fail, retain the
        owned session references so the caller can report a failed cleanup.
        """
        controller = self.controller
        errors: List[Exception] = []
        if controller is None or not self.is_connected:
            return errors

        last_power_error: Optional[Exception] = None
        for attempt in range(1, POWER_DISABLE_RETRY_COUNT + 1):
            try:
                controller.set_power_enable(False)
                last_power_error = None
                break
            except Exception as exc:
                last_power_error = exc
                if attempt < POWER_DISABLE_RETRY_COUNT:
                    time.sleep(POWER_DISABLE_RETRY_INTERVAL_SEC)

        if last_power_error is not None:
            errors.append(
                RuntimeError(
                    f"{self.label}去使能连续失败 "
                    f"{POWER_DISABLE_RETRY_COUNT} 次；禁止 disconnect："
                    f"{last_power_error}"
                )
            )
            return errors

        try:
            controller.disconnect()
        except Exception as exc:
            errors.append(exc)
        finally:
            self.controller = None
            self.robot = None
            self.is_connected = False
        return errors

    def move_to(self, pose: Sequence[float]) -> None:
        if self.robot is None:
            raise RuntimeError(f"{self.label} 未连接")
        # Do not allow a malformed target to reach the native SDK.  The first
        # seven values are the arm joints; any auxiliary values are also
        # required to be finite before constructing LocationJ.
        _require_finite_axes(pose, f"{self.label} 目标点")
        self.robot.move_j(
            LocationJ(*[float(v) for v in pose]),
            timeout=MOTION_COMMAND_TIMEOUT_MS,
        )

    def snapshot(self, target: Sequence[float]) -> MotionSnapshot:
        if self.robot is None:
            raise RuntimeError(f"{self.label} 未连接")
        target_values = _require_finite_axes(target, f"{self.label} 目标点")
        position = _require_finite_axes(
            self.robot.get_joint_pos(timeout=1000).toList(),
            f"{self.label} 位置反馈",
        )
        speed = _require_finite_axes(
            self.robot.get_joint_speed(timeout=1000),
            f"{self.label} 速度反馈",
        )
        axis_count = LIMIT_CHECK_AXIS_COUNT
        max_error = max(
            abs(position[index] - target_values[index])
            for index in range(axis_count)
        )
        max_speed = max(
            abs(speed[index]) for index in range(axis_count)
        )
        return MotionSnapshot(position, speed, max_error, max_speed)


class DualArmActions:
    def __init__(
        self,
        info: Callable[[str], None],
        warn: Callable[[str], None],
        cancel_event: Optional[threading.Event] = None,
        intent_getter: Optional[Callable[[], str]] = None,
        dual_enabled: bool = True,
    ) -> None:
        self.right = Arm(RIGHT_ARM_IP, "右臂")
        self.left = Arm(LEFT_ARM_IP, "左臂")
        self.dual_enabled = bool(dual_enabled)
        self.hand = None
        self.left_hand = None
        self.info = info
        self.warn = warn
        self.cancel_event = cancel_event if cancel_event is not None else threading.Event()
        self._intent_getter = intent_getter or (lambda: "none")
        self._safe_to_disconnect = True
        self._motion_active = False
        self._last_recovery_codes = frozenset()
        self._last_motion_error_codes: Dict[str, frozenset] = {}
        self._last_controller_error_codes: Dict[str, frozenset] = {}
        # Preserve the controller diagnostic from the original failure.  A
        # subsequent clear/read can omit the ``Axis:N`` detail needed to make
        # a safe, single-axis limit recovery decision.
        self._last_controller_error_text: Dict[str, str] = {}
        # ``move_j`` is dispatched from per-arm worker threads.  Keep an
        # explicit native-call ledger so timeout/error cleanup can prove that
        # no SDK handle is touched while a worker is still inside native code.
        self._native_call_lock = threading.Lock()
        self._native_calls_in_flight: Dict[Tuple[int, str], str] = {}

    @property
    def active_arms(self) -> Tuple[Arm, ...]:
        """Controllers owned by this host capability."""
        return (self.right, self.left) if self.dual_enabled else (self.right,)

    def _native_call_started(self, arm: Arm, operation: str) -> None:
        key = (threading.get_ident(), arm.label)
        with self._native_call_lock:
            self._native_calls_in_flight[key] = operation

    def _native_call_finished(self, arm: Arm) -> None:
        key = (threading.get_ident(), arm.label)
        with self._native_call_lock:
            self._native_calls_in_flight.pop(key, None)

    def native_call_details(self) -> Tuple[str, ...]:
        with self._native_call_lock:
            return tuple(
                f"{label}:{operation}"
                for (_, label), operation in self._native_calls_in_flight.items()
            )

    def native_call_in_flight(self) -> bool:
        with self._native_call_lock:
            return bool(self._native_calls_in_flight)

    def _invoke_sdk_when_idle(self, callback: Callable[[], Any]) -> Tuple[bool, Any]:
        """Run a diagnostic/stop SDK call only when no native worker is live.

        The ledger lock is held across the callback.  Thus a worker cannot
        enter ``move_j`` between the idle check and a cleanup call, while a
        live worker makes the caller fail closed without touching the SDK.
        """
        with self._native_call_lock:
            if self._native_calls_in_flight:
                return False, None
            return True, callback()

    def connect(
        self,
        enable_power: bool = True,
        initialize_hand: bool = True,
        open_hand: bool = True,
    ) -> None:
        if not self.dual_enabled:
            self.connect_right(
                enable_power=enable_power,
                initialize_hand=initialize_hand,
                open_hand=open_hand,
            )
            return
        self.right.connect(enable_power=enable_power)
        try:
            self._check_interruption("右臂连接完成")
            self.left.connect(enable_power=enable_power)
            self._check_interruption("双臂连接完成")
            if not initialize_hand:
                return
            # Right hand supports fist and all migrated right-only actions.
            # The left hand is initialized lazily by stretch only, so an
            # unrelated action does not acquire or alter the left-hand port.
            try:
                self.right.controller.com_close("com2")
            except Exception:
                pass
            self.right.controller.com_open("com2", ComPort.Com_485, 115200, 8, 1, 0, True)
            self._check_interruption("右臂灵巧手串口初始化完成")
            self.hand = DexterousHand(self.right.controller, "右臂灵巧手")
            if open_hand:
                self.hand.open()
            self._check_interruption("双臂动作初始化完成")
        except Exception:
            # A cancellation or hand-initialization error can arrive after the
            # left controller connects.  Close both sessions symmetrically.
            self.left.close()
            self.right.close()
            raise

    def connect_right(
        self,
        enable_power: bool = True,
        initialize_hand: bool = True,
        open_hand: bool = True,
    ) -> None:
        """Open only the right-arm session for a migrated single-arm action."""
        self.right.connect(enable_power=enable_power)
        try:
            self._check_interruption("right arm connected")
            if not initialize_hand:
                return
            try:
                self.right.controller.com_close("com2")
            except Exception:
                pass
            self.right.controller.com_open("com2", ComPort.Com_485, 115200, 8, 1, 0, True)
            self._check_interruption("right hand serial initialized")
            self.hand = DexterousHand(self.right.controller, "右臂灵巧手")
            if open_hand:
                self.hand.open()
            self._check_interruption("right-only action initialized")
        except Exception:
            self.right.close()
            raise

    def close(self, release_hand: bool = True) -> bool:
        if self.native_call_in_flight():
            self._safe_to_disconnect = False
            self.warn(
                "原生 SDK 调用仍未返回，禁止灵巧手/去使能/disconnect；"
                f"等待进程级安全退出：{self.native_call_details()}"
            )
            return False
        if not self._safe_to_disconnect:
            self.warn("未确认双臂静止，跳过 disconnect，交由 systemd 重启释放 SDK 资源")
            return False

        errors = []
        try:
            if self.hand is not None:
                if release_hand:
                    self.hand.open()
                    if self.left_hand is not None:
                        self.left_hand.open()
                    time.sleep(0.2)
                self.right.controller.com_close("com2")
                if self.left_hand is not None:
                    self.left.controller.com_close("com2")
        except Exception as exc:
            errors.append(exc)
            self.warn(f"关闭灵巧手时出错：{exc}")
        finally:
            self.hand = None
            self.left_hand = None
            for arm in reversed(self.active_arms):
                was_connected = arm.is_connected
                arm_errors = arm.close()
                for exc in arm_errors:
                    errors.append(exc)
                    self.warn(f"关闭{arm.label}控制器时出错：{exc}")
                if was_connected and not arm_errors:
                    self.info(f"{arm.label}控制器 disconnect 完成")
        return not errors

    def prepare_error_disconnect(self, reason: str) -> bool:
        """Make every error path converge on a safe SDK disconnect.

        If motion may still be active, stop it and verify all seven joint speeds
        before allowing controller.disconnect().  A native SDK call that never
        returned cannot be disconnected safely from another thread; returning
        False makes the caller terminate the process so the OS closes every
        remaining socket and systemd starts a clean instance.
        """
        if self.native_call_in_flight():
            self._safe_to_disconnect = False
            self.warn(
                f"错误清理：{reason}；原生 SDK 调用仍未返回，"
                f"禁止 abort/读反馈/去使能/disconnect：{self.native_call_details()}"
            )
            return False
        if not any(arm.is_connected for arm in self.active_arms):
            return True
        if self._motion_active:
            self.warn(f"错误清理：{reason}；先停止机械臂并确认静止，再 disconnect")
            if not self._abort_and_confirm_stopped(f"错误清理：{reason}"):
                return False
        return self._safe_to_disconnect

    def _controller_errors(self, arm: Arm) -> str:
        if arm.controller is None:
            return "controller not connected"
        try:
            allowed, result = self._invoke_sdk_when_idle(
                lambda: arm.controller.check_error(timeout=1000)
            )
            if not allowed:
                return (
                    "SDK call in flight; diagnostics deferred: "
                    + ", ".join(self.native_call_details())
                )
            return repr(result)
        except Exception as exc:
            return f"read failed: {exc}"

    def _priority_intent(self) -> str:
        """Return a safe intent even if the cross-thread state is unavailable."""
        try:
            intent = self._intent_getter()
        except Exception as exc:
            self.warn(f"读取优先级请求失败，将按停止处理：{exc}")
            return "stop"
        return intent if intent in {"gozero", "stop"} else "stop"

    def _check_interruption(self, phase: str) -> None:
        """Handle priority requests only from the SDK-owning action thread."""
        if not self.cancel_event.is_set():
            return
        intent = self._priority_intent()
        self.warn(f"{phase}：收到优先级 {intent} 请求")
        if self._motion_active and not self._abort_and_confirm_stopped(
            f"{phase}：优先级 {intent} 请求",
        ):
            raise UnsafeToDisconnect(f"{phase}：优先级 {intent} 后未确认静止")
        raise ActionCancelled(intent, phase)

    def _wait_interruptibly(self, seconds: float, phase: str) -> None:
        """Wait for a stage dwell while allowing gozero/stop to pre-empt it."""
        if seconds > 0 and self.cancel_event.wait(seconds):
            self._check_interruption(phase)
        self._check_interruption(phase)

    def _log_snapshot(self, phase: str, arm: Arm, snapshot: MotionSnapshot) -> None:
        joints = ", ".join(
            f"J{index + 1}={value:.2f}"
            for index, value in enumerate(snapshot.position[:LIMIT_CHECK_AXIS_COUNT])
        )
        self.info(
            f"{phase} {arm.label}: max_error={snapshot.max_error_deg:.3f}deg, "
            f"max_speed={snapshot.max_speed_rad_s:.4f}rad/s, {joints}"
        )

    def _validate_targets(
        self,
        targets: Sequence[Tuple[Arm, Sequence[float]]],
        phase: str,
    ) -> None:
        """Reject an invalid pose before either arm receives a move command."""
        self._check_interruption(phase)
        violations = []
        for arm, pose in targets:
            self._check_interruption(phase)
            if arm.robot is None:
                raise RuntimeError(f"{phase}：{arm.label} 未连接")
            pose_values = _require_finite_axes(pose, f"{phase}：{arm.label} 目标点")
            checked_axis_count = LIMIT_CHECK_AXIS_COUNT
            for axis in range(1, checked_axis_count + 1):
                self._check_interruption(phase)
                raw_limits = _require_finite_axes(
                    arm.robot.get_limit(axis, timeout=1000),
                    f"{phase}：{arm.label} J{axis} 限位反馈",
                    minimum_axes=2,
                )
                lower, upper = min(raw_limits), max(raw_limits)
                target = pose_values[axis - 1]
                if target < lower or target > upper:
                    violations.append(
                        f"{arm.label} J{axis}={target:.3f} 超出 [{lower:.3f}, {upper:.3f}]"
                    )
        if violations:
            raise MotionFailure(f"{phase} 点位预检失败：" + "; ".join(violations))
        self._check_interruption(phase)
        self.info(f"{phase}：两臂点位预检通过")

    def _abort_and_confirm_stopped(self, reason: str) -> bool:
        """Stop both arms without racing a live SDK call, then verify low speed."""
        if self.native_call_in_flight():
            self._safe_to_disconnect = False
            self.warn(
                f"{reason}：原生 SDK 调用仍未返回，禁止 abort/读反馈；"
                f"{self.native_call_details()}"
            )
            return False
        self.warn(f"运动异常，正在停止双臂：{reason}")
        for arm in self.active_arms:
            if arm.robot is None:
                continue
            try:
                allowed, _ = self._invoke_sdk_when_idle(
                    lambda: arm.robot.abort(timeout=MOTION_COMMAND_TIMEOUT_MS)
                )
                if not allowed:
                    self._safe_to_disconnect = False
                    self.warn(
                        f"{arm.label} abort 被原生 SDK 调用占用；"
                        f"{self.native_call_details()}"
                    )
                    return False
                self.info(f"{arm.label} abort 已发送")
            except Exception as exc:
                self.warn(f"{arm.label} abort 失败：{exc}; errors={self._controller_errors(arm)}")

        # Normal actions never queue motion.  Do not flush controller buffers:
        # an idle controller can report -135, which must not block a priority
        # gozero or be mistaken for an emergency-stop fault.

        deadline = time.monotonic() + ABORT_SETTLE_TIMEOUT_SEC
        settled_samples = 0
        while time.monotonic() < deadline:
            # An abort can report an error when the controller was already idle;
            # measured low joint speeds are the authority for safe disconnect.
            quiet = True
            for arm in self.active_arms:
                if arm.robot is None:
                    continue
                try:
                    allowed, raw_speed = self._invoke_sdk_when_idle(
                        lambda: arm.robot.get_joint_speed(timeout=1000)
                    )
                    if not allowed:
                        self._safe_to_disconnect = False
                        self.warn(
                            f"{arm.label} 停止确认被原生 SDK 调用占用；"
                            f"{self.native_call_details()}"
                        )
                        return False
                    speed = _require_finite_axes(
                        raw_speed,
                        f"{arm.label} 停止确认速度反馈",
                    )
                    max_speed = max(abs(value) for value in speed[:LIMIT_CHECK_AXIS_COUNT])
                    if max_speed > SPEED_TOLERANCE_RAD_S:
                        quiet = False
                except Exception as exc:
                    quiet = False
                    self.warn(f"{arm.label} 停止后读取关节速度失败：{exc}")
            if quiet:
                settled_samples += 1
                if settled_samples >= 2:
                    self._motion_active = False
                    self.info("双臂已确认静止")
                    return True
            else:
                settled_samples = 0
            time.sleep(MOTION_POLL_INTERVAL_SEC)

        self._safe_to_disconnect = False
        self.warn("无法确认双臂已静止；禁止 disconnect")
        return False

    def _fail_motion(self, reason: str, exc: Exception) -> None:
        self.warn(f"{reason}: {exc}")
        diagnostics = []
        for arm in self.active_arms:
            errors = self._controller_errors(arm)
            self._last_controller_error_text[arm.label] = errors
            self._last_controller_error_codes[arm.label] = extract_error_codes(errors)
            diagnostics.append(f"{arm.label} errors={errors}")
            self.warn(f"{arm.label} controller_errors={errors}")
        if not self._abort_and_confirm_stopped(reason):
            raise UnsafeToDisconnect(
                f"{reason}; abort 后未确认静止; {'; '.join(diagnostics)}"
            ) from exc
        raise MotionFailure(f"{reason}: {exc}; {'; '.join(diagnostics)}") from exc

    def _wait_for_targets(
        self,
        targets: Sequence[Tuple[Arm, Sequence[float]]],
        phase: str,
        timeout_sec: Optional[float] = None,
        stall_timeout_sec: Optional[float] = None,
    ) -> None:
        wait_timeout = (
            MOTION_WAIT_TIMEOUT_SEC
            if timeout_sec is None
            else max(float(timeout_sec), MOTION_POLL_INTERVAL_SEC)
        )
        deadline = time.monotonic() + wait_timeout
        settled_samples = 0
        next_log_time = 0.0
        stationary_off_target_since: Optional[float] = None
        while time.monotonic() < deadline:
            self._check_interruption(phase)
            try:
                snapshots = [(arm, arm.snapshot(target)) for arm, target in targets]
            except Exception as exc:
                self._fail_motion(f"{phase} 读取运动状态失败", exc)
                return

            if time.monotonic() >= next_log_time:
                for arm, snapshot in snapshots:
                    self._log_snapshot(phase, arm, snapshot)
                next_log_time = time.monotonic() + 1.0

            in_position_and_still = all(
                snapshot.max_error_deg <= POSITION_TOLERANCE_DEG
                and snapshot.max_speed_rad_s <= SPEED_TOLERANCE_RAD_S
                for _, snapshot in snapshots
            )
            if in_position_and_still:
                settled_samples += 1
                if settled_samples >= SETTLED_SAMPLES_REQUIRED:
                    self.info(f"{phase}：双臂已到位")
                    self._motion_active = False
                    self._check_interruption(phase)
                    return
            else:
                settled_samples = 0

            if stall_timeout_sec is not None:
                off_target = any(
                    snapshot.max_error_deg > POSITION_TOLERANCE_DEG
                    for _, snapshot in snapshots
                )
                effectively_stationary = all(
                    snapshot.max_speed_rad_s <= SPEED_TOLERANCE_RAD_S
                    for _, snapshot in snapshots
                )
                if off_target and effectively_stationary:
                    now = time.monotonic()
                    if stationary_off_target_since is None:
                        stationary_off_target_since = now
                    elif now - stationary_off_target_since >= float(stall_timeout_sec):
                        detail = ", ".join(
                            f"{arm.label} error={snapshot.max_error_deg:.2f}deg "
                            f"speed={snapshot.max_speed_rad_s:.3f}rad/s"
                            for arm, snapshot in snapshots
                        )
                        self._fail_motion(
                            f"{phase} 停滞超过 {float(stall_timeout_sec):.1f}s（{detail}）",
                            TimeoutError(phase),
                        )
                else:
                    stationary_off_target_since = None
            self._wait_interruptibly(MOTION_POLL_INTERVAL_SEC, phase)

        self._check_interruption(phase)
        summary = ", ".join(
            f"{arm.label} errors={self._controller_errors(arm)}" for arm, _ in targets
        )
        self._fail_motion(
            f"{phase} 到位超时（{wait_timeout:.0f}s；{summary}）",
            TimeoutError(phase),
        )

    def _dispatch_moves_concurrently(
        self,
        targets: Sequence[Tuple[Arm, Sequence[float]]],
        phase: str,
    ) -> None:
        """Use a barrier to release the two independent controllers together.

        No controller is touched again until both ``move_j`` calls have returned.
        This is essential: aborting, flushing, or disconnecting a controller from
        another thread while its SDK call is live can corrupt the native SDK.
        """
        self._check_interruption(phase)
        self._last_motion_error_codes = {}
        self._last_controller_error_codes = {}
        self._last_controller_error_text = {}
        gate = threading.Barrier(
            len(targets) + 1,
            timeout=DISPATCH_GATE_TIMEOUT_SEC,
        )
        started_ns: Dict[str, int] = {}
        errors: Dict[str, Exception] = {}
        workers: List[threading.Thread] = []

        def submit(arm: Arm, pose: Sequence[float]) -> None:
            try:
                gate.wait()
            except threading.BrokenBarrierError:
                errors[arm.label] = MotionFailure(
                    f"{phase}：{arm.label} 同步下发栅栏超时"
                )
                return

            # The callback may only set this Event.  If it was set before the
            # native move_j call begins, avoid dispatching another move.
            if self.cancel_event.is_set():
                return
            try:
                self._native_call_started(arm, f"{phase} move_j")
                try:
                    # Register before the timestamp/SDK call so timeout
                    # cleanup can never observe a live worker as idle during
                    # this short Python hand-off window.
                    started_ns[arm.label] = time.monotonic_ns()
                    arm.move_to(pose)
                finally:
                    self._native_call_finished(arm)
            except Exception as exc:
                errors[arm.label] = exc

        for arm, pose in targets:
            worker = threading.Thread(
                target=submit,
                args=(arm, tuple(pose)),
                name=f"{phase}-{arm.label}-move-j",
                daemon=True,
            )
            worker.start()
            workers.append(worker)

        try:
            # Release both worker threads only after both are waiting at the gate.
            gate.wait()
        except threading.BrokenBarrierError:
            pass

        deadline = time.monotonic() + (
            MOTION_COMMAND_TIMEOUT_MS / 1000.0 + DISPATCH_RETURN_GRACE_SEC
        )
        for worker in workers:
            worker.join(max(0.0, deadline - time.monotonic()))

        still_running = [worker.name for worker in workers if worker.is_alive()]
        if still_running:
            # Do not call abort/flush/disconnect while a worker is inside the SDK.
            self._motion_active = True
            self._safe_to_disconnect = False
            raise UnsafeToDisconnect(
                f"{phase}：move_j 在 "
                f"{MOTION_COMMAND_TIMEOUT_MS / 1000.0 + DISPATCH_RETURN_GRACE_SEC:.1f}s "
                f"内未返回：{', '.join(still_running)}"
            )

        # Workers have all returned, so the action thread may now safely abort
        # anything that did start before the priority request arrived.
        if self.cancel_event.is_set():
            self._motion_active = bool(started_ns)
            self._check_interruption(phase)

        if errors:
            self._last_motion_error_codes = {
                label: extract_error_codes(exc) for label, exc in errors.items()
            }
            detail = "; ".join(
                f"{label}={exc}" for label, exc in errors.items()
            )
            if started_ns:
                # Both SDK calls have returned, so the normal safe-stop path is valid.
                self._fail_motion(
                    f"{phase}：双臂同步下发失败",
                    MotionFailure(detail),
                )
            raise MotionFailure(f"{phase}：双臂同步下发失败：{detail}")

        if len(started_ns) != len(targets):
            raise MotionFailure(f"{phase}：未能完成双臂同步下发")

        skew_ms = (max(started_ns.values()) - min(started_ns.values())) / 1_000_000.0
        self._motion_active = True
        self.info(f"{phase}：双臂 move_j 已并发接受，主机下发偏差 {skew_ms:.3f}ms")

    def move_both(
        self,
        right_pose: Sequence[float],
        left_pose: Sequence[float],
        phase: str,
        prevalidated: bool = False,
    ) -> None:
        """Validate, synchronously dispatch, then poll both arms to completion."""
        self._check_interruption(phase)
        targets = ((self.right, right_pose), (self.left, left_pose))
        if prevalidated:
            self.info(f"{phase}：复用动作开始时已通过的点位预检")
        else:
            self._validate_targets(targets, phase)
        for arm, pose in targets:
            self.info(f"{phase}：准备向{arm.label}下发目标 {list(pose)}")
        self._dispatch_moves_concurrently(targets, phase)
        self._wait_for_targets(targets, phase)

    def dispatch_right(
        self,
        pose: Sequence[float],
        phase: str,
        prevalidated: bool = False,
    ) -> None:
        """Submit one right-arm point without imposing a settle barrier.

        This is reserved for validated, intentionally streamed trajectories
        such as dance.  Cancellation is checked before every SDK call; final
        presentation/zero points still use move_right() and strict polling.
        """
        self._check_interruption(phase)
        if not prevalidated:
            self._validate_targets(((self.right, pose),), phase)
        else:
            self.info(f"{phase}: reusing validated right-arm target")
        self._last_motion_error_codes = {}
        self._last_controller_error_codes = {}
        self._last_controller_error_text = {}
        self.info(f"{phase}: dispatching right-arm target {list(pose)}")
        try:
            # This call runs on the action worker itself, so it cannot race
            # another SDK cleanup thread.  Keep the same ledger for shutdown
            # diagnostics and for consistency with concurrent dispatch.
            self._native_call_started(self.right, f"{phase} move_j")
            try:
                self.right.move_to(pose)
            finally:
                self._native_call_finished(self.right)
        except Exception as exc:
            self._last_motion_error_codes = {
                self.right.label: extract_error_codes(exc),
            }
            self._fail_motion(f"{phase}: right-arm dispatch failed", exc)
        self._motion_active = True
        self.info(f"{phase}: right-arm move_j accepted")

    def wait_right_still(self, phase: str, timeout_sec: float) -> None:
        """Bounded, interruptible equivalent of the legacy move_wait_for_eom.

        Transitional dance coordinates are streamed and the controller, rather
        than every intermediate coordinate, defines end-of-motion.  Poll all
        seven reported joint speeds so stop/gozero remains responsive and a
        native SDK wait can never block the worker indefinitely.
        """
        if self.right.robot is None:
            raise RuntimeError(f"{phase}: right arm is not connected")
        deadline = time.monotonic() + max(
            float(timeout_sec),
            MOTION_POLL_INTERVAL_SEC,
        )
        settled_samples = 0
        while time.monotonic() < deadline:
            self._check_interruption(phase)
            try:
                speed = _require_finite_axes(
                    self.right.robot.get_joint_speed(timeout=1000),
                    f"{phase}: joint-speed feedback",
                )
            except Exception as exc:
                self._fail_motion(f"{phase}: failed to read joint speed", exc)
                return
            max_speed = max(abs(value) for value in speed[:LIMIT_CHECK_AXIS_COUNT])
            if max_speed <= SPEED_TOLERANCE_RAD_S:
                settled_samples += 1
                if settled_samples >= SETTLED_SAMPLES_REQUIRED:
                    self._motion_active = False
                    self.info(
                        f"{phase}: all seven joints stopped "
                        f"(max_speed={max_speed:.4f}rad/s)"
                    )
                    return
            else:
                settled_samples = 0
            self._wait_interruptibly(MOTION_POLL_INTERVAL_SEC, phase)

        self._fail_motion(
            f"{phase}: joint-speed settle timeout ({float(timeout_sec):.1f}s)",
            TimeoutError(phase),
        )

    def move_right(
        self,
        pose: Sequence[float],
        phase: str,
        prevalidated: bool = False,
        timeout_sec: Optional[float] = None,
        stall_timeout_sec: Optional[float] = None,
    ) -> None:
        """Run one right-arm point through the safe dispatch/poll path."""
        self.dispatch_right(pose, phase, prevalidated=prevalidated)
        targets = ((self.right, pose),)
        self._wait_for_targets(
            targets,
            phase,
            timeout_sec=timeout_sec,
            stall_timeout_sec=stall_timeout_sec,
        )

    def validate_right_targets(self, poses: Sequence[Sequence[float]], phase: str) -> None:
        self._validate_targets(
            tuple((self.right, pose) for pose in poses),
            phase,
        )

    def gozero_right(self) -> None:
        """Return only the right arm to zero after a right-only action."""
        self._check_interruption("right-arm gozero")
        if self.hand is not None:
            self.hand.open()
        self.move_right(ZERO, "right-arm gozero")

    def fist(self) -> None:
        lift_targets = ((self.right, FIST_LIFT_RIGHT), (self.left, FIST_LIFT_LEFT))
        near_targets = ((self.right, FIST_NEAR_RIGHT), (self.left, FIST_NEAR_LEFT))
        # Validate both static joint targets before the lift, so the requested
        # lift-to-near dwell is not extended by controller limit queries.
        self._validate_targets(lift_targets, "抱拳-上升（预检）")
        self._validate_targets(near_targets, "抱拳-靠近（预检）")
        if self.hand:
            # The hand controller shares the right-arm Controller.  Send its
            # asynchronous serial frame immediately before the lift dispatch,
            # never concurrently with a right-arm SDK call.
            self.info("抱拳-上升：右臂灵巧手开始握拳（与上升动作重叠）")
            try:
                self.hand.safe_fist()
            except Exception as exc:
                raise MotionFailure(f"抱拳-上升：右臂灵巧手握拳失败：{exc}") from exc
        self.move_both(
            FIST_LIFT_RIGHT,
            FIST_LIFT_LEFT,
            "抱拳-上升",
            prevalidated=True,
        )
        self.info(f"抱拳-上升：已到位，{FIST_LIFT_TO_NEAR_DELAY_SEC:.2f}s 后进入靠近")
        self._wait_interruptibly(FIST_LIFT_TO_NEAR_DELAY_SEC, "抱拳-上升到靠近间隔")
        self.move_both(
            FIST_NEAR_RIGHT,
            FIST_NEAR_LEFT,
            "抱拳-靠近",
            prevalidated=True,
        )
        self._wait_interruptibly(FIST_NEAR_HOLD_SEC, "抱拳-靠近停留")
        self._return_zero()

    def _hold_stretch_grip(self, phase: str) -> None:
        """Close both stretch hands before either arm is allowed to move."""
        self._check_interruption(phase)
        if self.hand is None or self.left.controller is None:
            raise MotionFailure(f"{phase}：双灵巧手未完整初始化，禁止在未紧握状态下执行 stretch")
        if self.left_hand is None:
            try:
                self.left.controller.com_close("com2")
            except Exception:
                pass
            try:
                self.left.controller.com_open("com2", ComPort.Com_485, 115200, 8, 1, 0, True)
                self.left_hand = DexterousHand(self.left.controller, "左臂灵巧手")
            except Exception as exc:
                raise MotionFailure(f"{phase}：左臂灵巧手串口初始化失败：{exc}") from exc
        self._check_interruption(f"{phase}：双灵巧手串口初始化完成")
        self.info(f"{phase}：左右灵巧手保持紧握")
        try:
            self.hand.hold_stretch_grip()
            self.left_hand.hold_stretch_grip()
        except Exception as exc:
            raise MotionFailure(f"{phase}：双灵巧手紧握失败：{exc}") from exc

    def stretch(self) -> None:
        ready_targets = ((self.right, STRETCH_READY_RIGHT), (self.left, STRETCH_READY_LEFT))
        second_targets = ((self.right, STRETCH_SECOND_RIGHT), (self.left, STRETCH_SECOND_LEFT))
        # Preflight both static stages before the hand closes or either arm moves.
        self._validate_targets(ready_targets, "伸懒腰第一段（预检）")
        self._validate_targets(second_targets, "伸懒腰第二段（预检）")
        self._hold_stretch_grip("伸懒腰第一段")
        self.move_both(
            STRETCH_READY_RIGHT,
            STRETCH_READY_LEFT,
            "伸懒腰第一段",
            prevalidated=True,
        )
        self._wait_interruptibly(STRETCH_READY_HOLD_SEC, "伸懒腰第一段停留")
        self.move_both(
            STRETCH_SECOND_RIGHT,
            STRETCH_SECOND_LEFT,
            "伸懒腰第二段",
            prevalidated=True,
        )
        self._wait_interruptibly(STRETCH_SECOND_HOLD_SEC, "伸懒腰第二段停留")
        self.move_both(
            STRETCH_READY_RIGHT,
            STRETCH_READY_LEFT,
            "伸懒腰回收",
            prevalidated=True,
        )
        # The grip stays closed through the return-to-ready and return-to-zero
        # legs.  Normal completion releases it only in close().
        self._return_zero(release_hand=False)

    def stretch_ready(self) -> None:
        """Move only to the stretch ready pose and keep it for point tuning."""
        ready_targets = ((self.right, STRETCH_READY_RIGHT), (self.left, STRETCH_READY_LEFT))
        self._validate_targets(ready_targets, "伸懒腰准备测试（预检）")
        self._hold_stretch_grip("伸懒腰准备测试")
        self.move_both(
            STRETCH_READY_RIGHT,
            STRETCH_READY_LEFT,
            "伸懒腰准备测试",
            prevalidated=True,
        )

    def gozero(self) -> None:
        """Return every arm provided by the configured host capability."""
        if self.dual_enabled:
            self._return_zero()
        else:
            self.gozero_right()

    def _return_zero(self, release_hand: bool = True) -> None:
        self._check_interruption("回零")
        if release_hand and self.hand:
            self.hand.open()
        self.move_both(ZERO, ZERO, "回零")

    def _limit_candidates(
        self,
        arm: Arm,
        *,
        include_near_limit: bool,
    ) -> List[Tuple[int, float, float, float, float]]:
        """Return joints that can only be Jogged away from a configured limit."""
        if arm.robot is None:
            return []
        joints = _require_finite_axes(
            arm.robot.get_joint_pos(timeout=1000).toList(),
            f"{arm.label} 限位恢复位置反馈",
        )
        candidates = []
        checked_axis_count = LIMIT_CHECK_AXIS_COUNT
        for axis in range(1, checked_axis_count + 1):
            raw_limits = _require_finite_axes(
                arm.robot.get_limit(axis, timeout=1000),
                f"{arm.label} J{axis} 限位反馈",
                minimum_axes=2,
            )
            lower, upper = min(raw_limits), max(raw_limits)
            current = joints[axis - 1]
            if current < lower:
                candidates.append((axis, 1.0, current, lower, upper))
            elif current > upper:
                candidates.append((axis, -1.0, current, lower, upper))
            elif include_near_limit and current <= lower + LIMIT_RECOVERY_MARGIN_DEG:
                candidates.append((axis, 1.0, current, lower, upper))
            elif include_near_limit and current >= upper - LIMIT_RECOVERY_MARGIN_DEG:
                candidates.append((axis, -1.0, current, lower, upper))
        return candidates

    @staticmethod
    def _reported_limit_axes(diagnostic: str) -> Tuple[int, ...]:
        """Extract controller-reported axes such as ``Robot:1,Axis:4``.

        Axis information only narrows a candidate. Position and configured
        limit validation are still mandatory before any Jog is sent.
        """
        axes = set()
        for raw_axis in re.findall(
            r"Robot\s*:\s*\d+\s*,\s*Axis\s*:\s*(\d+)",
            diagnostic,
            flags=re.IGNORECASE,
        ):
            axis = int(raw_axis)
            if 1 <= axis <= LIMIT_CHECK_AXIS_COUNT:
                axes.add(axis)
        return tuple(sorted(axes))

    def _restore_motion_settings(self, arm: Arm) -> bool:
        """Stop Jog and restore normal joint-mode settings after recovery.

        A failed cleanup is never treated as a recovered limit: leaving a
        controller in Jog or the wrong coordinate frame would make the next
        command unsafe to interpret.
        """
        if arm.robot is None:
            self.warn(f"{arm.label} -5032 恢复后无法还原：robot 未连接")
            return False
        failures = []
        try:
            arm.robot.move_stop_jog(timeout=MOTION_COMMAND_TIMEOUT_MS)
        except Exception as exc:
            failures.append(exc)
            self.warn(f"{arm.label} -5032 恢复后停止 Jog 失败：{exc}")
        try:
            arm.robot.set_jog_mode(1, False)
            arm.robot.set_frame_type(2)
            arm.robot.set_speed(SPEED)
            arm.robot.set_profile(ACTION_PROFILE)
        except Exception as exc:
            failures.append(exc)
            self.warn(f"{arm.label} -5032 恢复后还原运动模式失败：{exc}")
        if failures:
            codes = set(self._last_recovery_codes)
            for failure in failures:
                codes.update(extract_error_codes(failure))
            self._last_recovery_codes = frozenset(codes)
            return False
        return True

    def _recover_axis_into_limit(
        self,
        arm: Arm,
        axis: int,
        direction: float,
        current: float,
        lower: float,
        upper: float,
    ) -> bool:
        """Closed-loop Jog one verified axis back into its safe limit range.

        ``direction`` is derived exclusively from the measured overrun/limit
        side.  The method never reverses it.  Each Jog pulse is stopped before
        position is read, so completion, interruption and no-progress handling
        all leave the axis with an explicit stop command.
        """
        if arm.robot is None:
            return False

        target = (
            lower + LIMIT_RECOVERY_MARGIN_DEG
            if direction > 0
            else upper - LIMIT_RECOVERY_MARGIN_DEG
        )

        def reached(value: float) -> bool:
            return value >= target if direction > 0 else value <= target

        if reached(current):
            return True

        start_position = current
        planned_travel = abs(target - start_position)
        max_allowed_travel = (
            planned_travel + LIMIT_RECOVERY_MAX_EXTRA_TRAVEL_DEG
        )
        started = time.monotonic()
        window_started = started
        window_position = current
        last_current = current
        pulse_sec = LIMIT_RECOVERY_INITIAL_PULSE_SEC
        stagnant_windows = 0
        pulse_count = 0

        while pulse_count < LIMIT_RECOVERY_MAX_PULSES:
            self._check_interruption(f"{arm.label} J{axis} 限位恢复")
            elapsed = time.monotonic() - started
            if elapsed >= LIMIT_RECOVERY_MAX_DURATION_SEC:
                self.warn(
                    f"{arm.label} J{axis} 自适应脱限超时："
                    f"{elapsed:.1f}s，当前位置 {current:.3f}°，目标 {target:.3f}°"
                )
                return False

            self._motion_active = True
            try:
                arm.robot.move_along(
                    f"J{axis}",
                    direction * LIMIT_RECOVERY_JOG_SPEED,
                    timeout=MOTION_COMMAND_TIMEOUT_MS,
                )
                self._wait_interruptibly(
                    pulse_sec,
                    f"{arm.label} J{axis} 限位恢复脉冲",
                )
            finally:
                try:
                    arm.robot.move_stop_jog(timeout=MOTION_COMMAND_TIMEOUT_MS)
                finally:
                    self._motion_active = False

            pulse_count += 1
            recovered_position = _require_finite_axes(
                arm.robot.get_joint_pos(timeout=1000).toList(),
                f"{arm.label} J{axis} 限位恢复位置反馈",
            )
            current = recovered_position[axis - 1]
            actual_travel = abs(current - start_position)
            step_progress = direction * (current - last_current)
            total_progress = direction * (current - window_position)
            now = time.monotonic()

            if actual_travel >= max_allowed_travel:
                self.warn(
                    f"{arm.label} J{axis} 超过自适应脱限角度硬限制："
                    f"累计 {actual_travel:.3f}° >= "
                    f"允许 {max_allowed_travel:.3f}° "
                    f"(计划 {planned_travel:.3f}° + "
                    f"余量 {LIMIT_RECOVERY_MAX_EXTRA_TRAVEL_DEG:.3f}°)；"
                    "立即停止并拒绝自动完成"
                )
                return False

            if step_progress < -LIMIT_RECOVERY_WRONG_DIRECTION_DEG:
                self.warn(
                    f"{arm.label} J{axis} 实测向错误方向移动 "
                    f"{step_progress:.3f}°；立即停止自适应脱限"
                )
                return False

            if reached(current):
                self.info(
                    f"{arm.label} J{axis} 已回到限位内安全区："
                    f"{current:.3f}°，目标 {target:.3f}°，"
                    f"脉冲 {pulse_count} 次，用时 {now - started:.1f}s"
                )
                return True

            # Adapt the next pulse using actual encoder progress.  Small but
            # positive motion is not a stall: it asks for a longer bounded
            # pulse, which fixes the old 0.1°-per-pulse false positive.
            if step_progress > 0.001:
                remaining = max(0.0, direction * (target - current))
                desired_step = min(
                    LIMIT_RECOVERY_DESIRED_STEP_MAX_DEG,
                    max(
                        LIMIT_RECOVERY_DESIRED_STEP_MIN_DEG,
                        remaining * 0.25,
                    ),
                )
                pulse_sec = min(
                    LIMIT_RECOVERY_MAX_PULSE_SEC,
                    max(
                        LIMIT_RECOVERY_MIN_PULSE_SEC,
                        pulse_sec * desired_step / step_progress,
                    ),
                )

            if now - window_started >= LIMIT_RECOVERY_PROGRESS_WINDOW_SEC:
                if total_progress < LIMIT_RECOVERY_MIN_WINDOW_PROGRESS_DEG:
                    stagnant_windows += 1
                    pulse_sec = min(
                        LIMIT_RECOVERY_MAX_PULSE_SEC,
                        max(
                            LIMIT_RECOVERY_MIN_PULSE_SEC,
                            pulse_sec * 1.5,
                        ),
                    )
                    self.warn(
                        f"{arm.label} J{axis} 脱限进展缓慢："
                        f"窗口位移 {total_progress:.3f}°，"
                        f"下一脉冲 {pulse_sec:.2f}s，"
                        f"无进展窗口 {stagnant_windows}/"
                        f"{LIMIT_RECOVERY_MAX_STAGNANT_WINDOWS}"
                    )
                else:
                    stagnant_windows = 0

                if stagnant_windows >= LIMIT_RECOVERY_MAX_STAGNANT_WINDOWS:
                    self.warn(
                        f"{arm.label} J{axis} 连续 "
                        f"{LIMIT_RECOVERY_MAX_STAGNANT_WINDOWS} 个时间窗口"
                        "无有效位移；停止脱限，避免持续顶住机构"
                    )
                    return False

                window_started = now
                window_position = current

            last_current = current

        self.warn(
            f"{arm.label} J{axis} 自适应脱限达到脉冲上限 "
            f"{LIMIT_RECOVERY_MAX_PULSES}；当前位置 {current:.3f}°，"
            f"目标 {target:.3f}°"
        )
        return False

    def recover_verified_limit(self) -> bool:
        """Jog only an arm proven to be at a directional software limit.

        This deliberately does not resume the interrupted action or issue gozero.
        If controller diagnostics do not identify -5031/-5032 and a measured
        near-limit joint, it fails closed and asks for manual inspection.
        """
        self._last_recovery_codes = frozenset()
        if self._motion_active and not self._abort_and_confirm_stopped(
            "-5032 限位恢复前停止",
        ):
            raise UnsafeToDisconnect("-5032 限位恢复前未确认双臂静止")

        affected: List[Tuple[Arm, List[Tuple[int, float, float, float, float]]]] = []
        for arm in self.active_arms:
            diagnostic = self._controller_errors(arm)
            previous_diagnostic = self._last_controller_error_text.get(arm.label, "")
            diagnostic_text = "; ".join(
                text for text in (previous_diagnostic, diagnostic) if text
            )
            self._last_controller_error_text[arm.label] = diagnostic_text
            diagnostic_codes = extract_error_codes(diagnostic_text)
            self._last_controller_error_codes[arm.label] = diagnostic_codes
            source_codes = (
                self._last_motion_error_codes.get(arm.label, frozenset())
                | self._last_controller_error_codes.get(arm.label, frozenset())
            )
            limit_codes = source_codes & AUTO_LIMIT_RECOVERY_CODES
            if not limit_codes:
                continue
            try:
                actual_overruns = self._limit_candidates(
                    arm,
                    include_near_limit=False,
                )
                near_limit_candidates = self._limit_candidates(
                    arm,
                    include_near_limit=True,
                )
            except Exception as exc:
                self._last_recovery_codes = extract_error_codes(exc)
                self.warn(f"{arm.label} 读取 -5031/-5032 限位状态失败：{exc}")
                return False
            # A measured out-of-range joint is unambiguous: it may be
            # recovered in the sole direction that leads back into range even
            # when the controller alarm omits Axis detail.  Near-limit joints
            # are deliberately ignored in this branch.  If several joints are
            # actually beyond different bounds, recover each one toward its
            # own safe direction instead of treating the two alarm codes as a
            # contradiction.
            if actual_overruns:
                self.warn(
                    f"{arm.label} -5031/-5032 恢复：实际越界轴 "
                    f"{[candidate[0] for candidate in actual_overruns]}，"
                    "将按安全方向逐轴脱限"
                )
                affected.append((arm, actual_overruns))
                continue

            # Without a real overrun, keep the original fail-closed rule:
            # use a reported Axis, or exactly one directional near-limit axis.
            # -5031 is a positive over-travel (upper bound), -5032 is the
            # mirror image at the lower bound.
            if limit_codes == frozenset({-5031}):
                direction = -1.0
            elif limit_codes == frozenset({-5032}):
                direction = 1.0
            else:
                self.warn(
                    f"{arm.label} received contradictory directional limit codes "
                    f"{sorted(limit_codes)} without a measured overrun; "
                    "refusing automatic Jog"
                )
                return False
            candidates = [
                candidate
                for candidate in near_limit_candidates
                if candidate[1] == direction
            ]
            reported_axes = self._reported_limit_axes(diagnostic_text)
            if len(reported_axes) > 1:
                self.warn(
                    f"{arm.label} limit alarm reports multiple axes "
                    f"{reported_axes}; refusing automatic Jog"
                )
                return False
            if reported_axes:
                candidates = [
                    candidate for candidate in candidates if candidate[0] in reported_axes
                ]
            elif len(candidates) != 1:
                self.warn(
                    f"{arm.label} limit alarm has no Axis detail and "
                    f"{len(candidates)} near-limit candidates; refusing automatic Jog"
                )
                return False
            if not candidates:
                self.warn(
                    f"{arm.label} 收到 -5031/-5032，但实测关节不在软件限位 "
                    f"{LIMIT_RECOVERY_MARGIN_DEG:.1f}° 范围内；不自动移动"
                )
                return False
            affected.append((arm, candidates))

        if not affected:
            self.warn("收到 -5032，但无法确认故障臂及实际限位关节；不自动移动")
            return False

        for arm, candidates in affected:
            try:
                self._check_interruption(f"{arm.label} -5032 限位恢复")
                latched_errors = arm.controller.check_error(timeout=1000)
                if latched_errors:
                    try:
                        arm.controller.clear_alarm(
                            robot_index=1,
                            axis_index=0,
                            error_type=1,
                        )
                    except Exception as clear_exc:
                        clear_codes = extract_error_codes(clear_exc)
                        if clear_codes and clear_codes.issubset(
                            NON_BLOCKING_ENCODER_CLEAR_CODES
                        ):
                            self.warn(
                                f"{arm.label} -5031/-5032 恢复：编码器清警"
                                f"返回 {sorted(clear_codes)}；仅记录，"
                                "不阻断重新上电和安全方向 Jog"
                            )
                        else:
                            raise
                else:
                    self.info(
                        f"{arm.label} -5032 恢复：无已锁定报警，跳过 clear_alarm"
                    )
                self._wait_interruptibly(RECOVERY_ALARM_SETTLE_SEC, f"{arm.label} -5032 清警等待")
                arm.controller.set_power_enable(True, robot_id=1)
                self._wait_interruptibly(RECOVERY_POWER_SETTLE_SEC, f"{arm.label} -5032 上电等待")
                arm.robot.emi_enable(False)
                arm.robot.set_speed(LIMIT_RECOVERY_JOG_SPEED)
                arm.robot.set_frame_type(1)
                arm.robot.set_jog_mode(0, True)
                escaped_all = True
                for axis, direction, current, lower, upper in candidates:
                    self.warn(
                        f"{arm.label} -5031/-5032 验证：J{axis}={current:.2f}，"
                        f"限位 [{lower:.2f}, {upper:.2f}]；"
                        "启动闭环自适应安全方向 Jog"
                    )
                    escaped = self._recover_axis_into_limit(
                        arm,
                        axis,
                        direction,
                        current,
                        lower,
                        upper,
                    )
                    if not escaped:
                        escaped_all = False
                        self.warn(
                            f"{arm.label} J{axis} 未能安全回到限位内；"
                            "停止后续自动运动"
                        )
                        break
                self._motion_active = False
                if not self._restore_motion_settings(arm):
                    if not self._abort_and_confirm_stopped(f"{arm.label} -5032 恢复后模式还原失败"):
                        raise UnsafeToDisconnect(
                            f"{arm.label} -5032 恢复后模式还原失败且未确认静止"
                        )
                    return False
                if not escaped_all:
                    return False
            except ActionCancelled:
                self._motion_active = False
                self._restore_motion_settings(arm)
                raise
            except Exception as exc:
                self._last_recovery_codes = extract_error_codes(exc)
                self.warn(f"{arm.label} -5032 限位恢复失败：{exc}")
                self._motion_active = False
                self._restore_motion_settings(arm)
                if not self._abort_and_confirm_stopped(
                    f"{arm.label} -5032 限位恢复异常",
                ):
                    raise UnsafeToDisconnect(
                        f"{arm.label} -5032 限位恢复异常后未确认静止"
                    ) from exc
                return False

        self.info(
            "-5031/-5032 限位恢复完成；原动作已终止，"
            "不会自动续做，请重新发送下一条指令"
        )
        return True


class DualArmActionNode(Node):
    def __init__(self) -> None:
        super().__init__("unified_right_dual_arm_actions")
        self.arm_mode = ARM_MODE
        self.dual_enabled = DUAL_ARM_ENABLED
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(String, STATUS_TOPIC, status_qos)
        self.subscription = self.create_subscription(String, TOPIC_NAME, self._on_command, 10)
        self.e_stop_subscription = self.create_subscription(
            Int32,
            E_STOP_TOPIC,
            self._on_e_stop,
            status_qos,
        )
        self._state_lock = threading.Lock()
        self._status_lock = threading.Lock()
        self._e_stop_lock = threading.Lock()
        self._chassis_lock = threading.Lock()
        self._shutting_down = False
        self._shutdown_event = threading.Event()
        self._current_status = "ready"
        self._session: Optional[ActionSession] = None
        self._handle_release_monitor_active = False
        self._handle_release_monitor_thread: Optional[threading.Thread] = None
        self._physical_alarm_latched = False
        self._e_stop_pressed: Optional[bool] = None
        self._e_stop_recover_required = False
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_remote_ctrl", 10)
        self.mode_client = self.create_client(StatusChange, "/mode_set")
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )
        self._previous_yaw: Optional[float] = None
        self._continuous_yaw = 0.0
        self._last_pose_update_monotonic: Optional[float] = None
        self._target_yaw: Optional[float] = None
        self._chassis_reached = True
        self._chassis_reached_samples = 0
        self._chassis_active = False
        self._chassis_cancel_event: Optional[threading.Event] = None
        # Separate lifecycle events prevent a normal action cleanup from
        # relying on the shared action-cancel event.  In particular, a linear
        # worker must stop before its final zero command is published.
        self._chassis_stop_event = threading.Event()
        self._chassis_deadline: Optional[float] = None
        self._chassis_target_timeout_sec = 45.0
        self._chassis_kp = 1.3
        self._chassis_max_angular_speed = 1.0
        self._chassis_max_commanded_travel_rad: Optional[float] = None
        self._chassis_commanded_travel_rad = 0.0
        self._chassis_last_control_monotonic = time.monotonic()
        self._chassis_progress_window_started = time.monotonic()
        self._chassis_progress_window_yaw = 0.0
        self._chassis_failure_reason: Optional[str] = None
        self._chassis_thread: Optional[threading.Thread] = None
        self._linear_workers_lock = threading.Lock()
        self._linear_workers: Dict[int, Tuple[threading.Thread, threading.Event]] = {}
        self.actions: Dict[str, str] = {
            "fist": "fist", "抱拳": "fist",
            "stretch": "stretch", "伸懒腰": "stretch",
            "stretch_ready": "stretch_ready", "伸懒腰准备": "stretch_ready",
            "recover": "recover", "power_recover": "recover", "恢复": "recover", "恢复上电": "recover",
            "like": "right_like", "点赞": "right_like",
            "handshake": "right_handshake", "握手": "right_handshake",
            "forward_wave": "right_forward_wave", "forward+wave": "right_forward_wave",
            "dance": "right_dance", "跳舞": "right_dance",
            "sway": "right_sway", "左右摇摆": "right_sway",
            "heart": "right_heart", "比心": "right_heart",
            "forward": "right_forward", "前进推行": "right_forward",
            "turn_grip": "right_turn_grip", "P7": "right_turn_grip", "P7动作": "right_turn_grip",
            "doubt": "right_doubt", "疑问": "right_doubt",
            "raise_head": "right_raise_head", "举手过头": "right_raise_head",
            "shakehand": "right_shakehand", "连续握手": "right_shakehand",
            "slight_raise": "right_slight_raise", "微抬": "right_slight_raise",
            "diagonal_point": "right_diagonal_point", "斜前方指": "right_diagonal_point",
            "chin_rest": "right_chin_rest", "托腮": "right_chin_rest",
            "handover": "right_handover", "前伸递物": "right_handover",
            "wave": "right_wave", "挥手": "right_wave",
            # Product alias: bnzf intentionally reuses the exact wave
            # coordinates and implementation; no duplicate pose table.
            "bnzf": "right_wave",
        }
        self.status_timer = self.create_timer(1.0, self._republish_status)
        self.get_logger().info(
            f"Unified arm node ready: mode={self.arm_mode}, right={RIGHT_ARM_IP}, "
            f"left={LEFT_ARM_IP if self.dual_enabled else 'disabled'}, topic={TOPIC_NAME}"
        )
        self._status("ready")
        self.get_logger().info(
            f"统一节点已启动：能力={self.arm_mode}；"
            f"双臂专属动作={'启用' if self.dual_enabled else '禁用（返回 single_not_support）'}"
        )

    def _status(self, text: str) -> None:
        """Atomically commit and publish a state outside caller-specific races."""
        with self._state_lock:
            self._status_locked(text)

    def _status_locked(self, text: str) -> None:
        """Commit/publish status while ``_state_lock`` is already held."""
        if self._shutting_down:
            return
        with self._status_lock:
            self._current_status = text
            message = String()
            message.data = text
            self.publisher.publish(message)

    def _republish_status(self) -> None:
        # Take the same lock order as _status/_status_locked.  A timer sample
        # therefore cannot be published after a newer session transition.
        with self._state_lock:
            if self._shutting_down:
                return
            with self._status_lock:
                text = self._current_status
                # handle_busy is an availability transition, not a periodic
                # retry trigger.  Repeating it every second creates a command/
                # status feedback loop in clients that retry on this state.
                if text == "handle_busy":
                    return
                message = String()
                message.data = text
                self.publisher.publish(message)

    def shutdown(self, timeout_sec: float = SHUTDOWN_JOIN_TIMEOUT_SEC) -> bool:
        """Stop owned workers before ROS destruction, with a bounded fallback.

        The main thread never cleans an SDK handle owned by the action worker.
        It first rejects new commands, asks the current session and chassis
        workers to stop, then waits for the action worker's own ``finally`` to
        power-disable/disconnect.  A blocked native call is not force-aborted;
        ``main`` terminates the process after this bounded wait so systemd can
        restart a clean instance.
        """
        with self._state_lock:
            if not self._shutting_down:
                self._shutting_down = True
                self._shutdown_event.set()
            session = self._session
            monitor = self._handle_release_monitor_thread
            self._handle_release_monitor_active = False
            if session is not None:
                session.intent = "stop"
                session.cancel_event.set()

        # Stop ROS-only chassis workers before waiting for the action worker.
        # They have independent events and never touch PallasSDK handles.
        yaw_stopped = self.stop_yaw_control() is not False
        linear_stopped = self.stop_all_linear_motion()

        deadline = time.monotonic() + max(float(timeout_sec), 0.0)
        if monitor is not None and monitor is not threading.current_thread():
            monitor.join(
                timeout=max(
                    0.0,
                    min(
                        SHUTDOWN_MONITOR_JOIN_TIMEOUT_SEC,
                        deadline - time.monotonic(),
                    ),
                )
            )
        worker = session.thread if session is not None else None
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=max(0.0, deadline - time.monotonic()))

        # An action's finally may have stopped a chassis worker while it was
        # unwinding; make the final zero idempotently after the join as well.
        yaw_stopped = (self.stop_yaw_control() is not False) and yaw_stopped
        linear_stopped = self.stop_all_linear_motion() and linear_stopped
        worker_alive = worker is not None and worker.is_alive()
        monitor_alive = monitor is not None and monitor.is_alive()
        if worker_alive or monitor_alive or not linear_stopped or not yaw_stopped:
            self.get_logger().error(
                "shutdown 在有界等待内未完成："
                f"action_alive={worker_alive} monitor_alive={monitor_alive} "
                f"linear_stopped={linear_stopped} yaw_stopped={yaw_stopped}；"
                "禁止提前销毁 ROS/SDK 资源"
            )
            return False
        return True

    def _prepare_handle_release_monitor_locked(self) -> Optional[threading.Thread]:
        """Reserve SDK ownership probing while holding ``_state_lock``."""
        if self._shutting_down or self._handle_release_monitor_active:
            return None
        self._handle_release_monitor_active = True
        worker = threading.Thread(
            target=self._monitor_handle_release,
            name="pallas-handle-release-monitor",
            daemon=True,
        )
        self._handle_release_monitor_thread = worker
        return worker

    def _monitor_handle_release(self) -> None:
        """Publish ready only after every configured controller accepts connect.

        This worker is mutually exclusive with action sessions.  A successful
        probe performs no robot, profile, alarm, or motion calls; after a
        successful connect it power-disables and disconnects according to the
        service-wide ownership rule.  -20035 keeps external ownership active.
        """
        arm_targets = [("右臂", RIGHT_ARM_IP)]
        if self.dual_enabled:
            arm_targets.append(("左臂", LEFT_ARM_IP))

        while rclpy.ok() and not self._shutdown_event.is_set():
            with self._state_lock:
                if not self._handle_release_monitor_active:
                    return
                if self._session is not None:
                    # This should be unreachable because callbacks reject new
                    # sessions while the monitor owns the connection gate.
                    self.get_logger().error("handle release monitor/session ownership conflict")
                    return
                if self._physical_alarm_latched:
                    self._handle_release_monitor_active = False
                    self._handle_release_monitor_thread = None
                    return

            all_available = True
            unexpected_error: Optional[Exception] = None
            for label, ip in arm_targets:
                probe = Arm(ip, label)
                probe.controller = Controller()
                try:
                    # Probe ownership only: no add_robot, power-on or profile.
                    probe.controller.connect(ip)
                    probe.is_connected = True
                except Exception as exc:
                    codes = extract_error_codes(exc)
                    if codes & CONTROLLER_BUSY_CODES:
                        all_available = False
                    else:
                        unexpected_error = exc
                    break
                finally:
                    # All owned sessions use the same power-off -> disconnect
                    # implementation; a rejected connect performs neither call.
                    for exc in probe.close():
                        unexpected_error = exc
                        all_available = False
                        self.get_logger().warn(
                            f"{label} handle release probe close failed: {exc}"
                        )

            if all_available and unexpected_error is None:
                with self._state_lock:
                    if not self._handle_release_monitor_active:
                        return
                    if self._session is not None or self._physical_alarm_latched:
                        return
                    self._handle_release_monitor_active = False
                    self._handle_release_monitor_thread = None
                    # Publish while the connection gate is still held, so a
                    # newly accepted command can only publish busy after ready.
                    self._status_locked("ready")
                self.get_logger().info(
                    "外部控制连接已释放；探测连接已去使能并断连，发布 ready"
                )
                return

            if unexpected_error is not None:
                self.get_logger().warn(
                    "外部控制释放探测遇到非 -20035 错误；保持 handle_busy："
                    f"{unexpected_error}"
                )
            self._shutdown_event.wait(HANDLE_RELEASE_PROBE_INTERVAL_SEC)

    def _e_stop_status(self) -> Optional[str]:
        """Return the externally observed E-stop state without touching SDK."""
        with self._e_stop_lock:
            if self._e_stop_pressed is True:
                return "physical_alarm"
            if self._e_stop_recover_required:
                return "recover_required"
        return None

    def _clear_e_stop_recover_requirement(self) -> None:
        with self._e_stop_lock:
            self._e_stop_recover_required = False

    def _on_e_stop(self, message: Int32) -> None:
        """Latch external E-stop events; never invoke the SDK from this callback."""
        value = int(message.data)
        if value not in (0, 1):
            self.get_logger().warn(f"Ignoring invalid {E_STOP_TOPIC} value: {value}")
            return
        pressed = value == 1
        with self._e_stop_lock:
            previous = self._e_stop_pressed
            self._e_stop_pressed = pressed
            released_after_press = previous is True and not pressed
            if pressed:
                self._e_stop_recover_required = False
            elif released_after_press:
                self._e_stop_recover_required = True

        if pressed:
            self._latch_physical_alarm()
            # This only sets an action-worker cancellation event.  It does not
            # call abort, clear alarms, power-enable, or move from the ROS
            # callback thread.
            self._request_priority("e_stop", "stop")
            self._publish_chassis_speed(0.0, 0.0)
            self.get_logger().warn(
                "External E-stop engaged; motion is latched and any active action "
                "has been asked to stop safely."
            )
            self._status("physical_alarm")
        elif released_after_press:
            self._latch_physical_alarm()
            self.get_logger().warn(
                "External E-stop released. Inspect the robot, then send recover; "
                "no automatic clear, power-enable, or motion will occur."
            )
            self._status("recover_required")

    @staticmethod
    def _decode_command(raw_data: str) -> Tuple[str, str]:
        """Accept legacy text and optional targeted JSON action envelopes."""
        raw = raw_data.strip()
        if not raw:
            return "", "auto"
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError, json.JSONDecodeError):
            return raw, "auto"
        if not isinstance(payload, dict) or not isinstance(payload.get("command"), str):
            return raw, "auto"
        target = payload.get("target", "auto")
        return payload["command"].strip(), str(target).strip().lower()

    def _scope_for_action(self, action: str) -> str:
        if action.startswith(RIGHT_ACTION_PREFIX):
            return "right"
        if action == "recover":
            return "system"
        return "dual" if self.dual_enabled else "right"

    def _start_session_locked(self, command: str, action: str) -> ActionSession:
        """Create a worker session while holding _state_lock."""
        session = ActionSession(
            command=command,
            action=action,
            scope=self._scope_for_action(action),
        )
        worker = threading.Thread(
            target=self._run,
            args=(session,),
            name=f"unified-arm-{action}",
            daemon=True,
        )
        session.thread = worker
        self._session = session
        worker.start()
        return session

    # Chassis helpers are deliberately ROS-only.  They never access a Pallas
    # SDK object, while all arm SDK calls remain in the action worker.
    def _on_odom(self, message: Odometry) -> None:
        q = message.pose.pose.orientation
        values = (q.x, q.y, q.z, q.w)
        if not all(math.isfinite(value) for value in values):
            return
        norm = math.hypot(*values)
        if norm < 1e-12:
            return
        x, y, z, w = (value / norm for value in values)
        yaw = math.atan2(
            2.0 * (w * z + x * y),
            1.0 - 2.0 * (y * y + z * z),
        )
        with self._chassis_lock:
            self._last_pose_update_monotonic = time.monotonic()
            if self._previous_yaw is None:
                self._previous_yaw = yaw
                self._continuous_yaw = yaw
                return
            delta = (yaw - self._previous_yaw + math.pi) % (2.0 * math.pi) - math.pi
            self._continuous_yaw += delta
            self._previous_yaw = yaw

    def has_pose(self) -> bool:
        with self._chassis_lock:
            return (
                self._previous_yaw is not None
                and self._last_pose_update_monotonic is not None
                and time.monotonic() - self._last_pose_update_monotonic
                <= CHASSIS_POSE_STALE_TIMEOUT_SEC
            )

    def current_yaw(self) -> float:
        with self._chassis_lock:
            return self._continuous_yaw

    def set_target_yaw(
        self,
        target: float,
        *,
        timeout_sec: Optional[float] = None,
        max_angular_speed: Optional[float] = None,
        max_commanded_travel_rad: Optional[float] = None,
    ) -> None:
        now = time.monotonic()
        with self._chassis_lock:
            if self._chassis_failure_reason is not None:
                raise ChassisMotionFailure(self._chassis_failure_reason)
            current = self._continuous_yaw
            self._target_yaw = float(target)
            self._chassis_reached = False
            self._chassis_reached_samples = 0
            if timeout_sec is not None:
                self._chassis_target_timeout_sec = float(timeout_sec)
            if max_angular_speed is not None:
                self._chassis_max_angular_speed = abs(float(max_angular_speed))
            self._chassis_max_commanded_travel_rad = (
                None
                if max_commanded_travel_rad is None
                else abs(float(max_commanded_travel_rad))
            )
            self._chassis_commanded_travel_rad = 0.0
            self._chassis_last_control_monotonic = now
            self._chassis_progress_window_started = now
            self._chassis_progress_window_yaw = current
            # Each heading target gets its own timeout.  A timeout is now a
            # terminal chassis failure, not merely a silent worker exit.
            if self._chassis_active:
                self._chassis_deadline = now + self._chassis_target_timeout_sec
            timeout_value = self._chassis_target_timeout_sec
            speed_value = self._chassis_max_angular_speed
            command_limit = self._chassis_max_commanded_travel_rad
        self.get_logger().info(
            "chassis yaw target: "
            f"current={current:.3f}rad target={float(target):.3f}rad "
            f"error={float(target) - current:.3f}rad "
            f"timeout={timeout_value:.1f}s max_speed={speed_value:.2f}rad/s "
            f"command_limit={command_limit}"
        )

    def reached(self) -> bool:
        with self._chassis_lock:
            return self._chassis_reached

    def chassis_failure_reason(self) -> Optional[str]:
        with self._chassis_lock:
            return self._chassis_failure_reason

    def raise_if_yaw_failed(self, phase: str) -> None:
        reason = self.chassis_failure_reason()
        if reason is not None:
            raise ChassisMotionFailure(f"{phase}: {reason}")

    def set_mode(self, mode: str) -> None:
        if self.mode_client.wait_for_service(timeout_sec=1.0):
            request = StatusChange.Request()
            request.action = mode
            self.mode_client.call_async(request)

    def _publish_chassis_speed(self, linear_x: float = 0.0, angular_z: float = 0.0) -> None:
        message = Twist()
        message.linear.x = float(linear_x)
        message.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(message)

    def start_yaw_control(
        self,
        cancel_event: threading.Event,
        timeout_sec: float = 45.0,
        kp: float = 1.3,
    ) -> None:
        with self._chassis_lock:
            self._chassis_active = True
            self._chassis_cancel_event = cancel_event
            self._chassis_target_timeout_sec = float(timeout_sec)
            self._chassis_deadline = time.monotonic() + self._chassis_target_timeout_sec
            self._chassis_kp = float(kp)
            self._chassis_max_angular_speed = 1.0
            self._chassis_max_commanded_travel_rad = None
            self._chassis_commanded_travel_rad = 0.0
            self._chassis_reached_samples = 0
            self._chassis_last_control_monotonic = time.monotonic()
            self._chassis_progress_window_started = time.monotonic()
            self._chassis_progress_window_yaw = self._continuous_yaw
            self._chassis_failure_reason = None
            self._chassis_stop_event = threading.Event()
            self._chassis_thread = threading.Thread(
                target=self._yaw_control_task,
                name="unified-yaw-control",
                daemon=True,
            )
            worker = self._chassis_thread
        worker.start()

    def _yaw_control_task(self) -> None:
        try:
            while True:
                now = time.monotonic()
                failure_reason = None
                command = 0.0
                reached_target = None
                reacquire_target = None
                with self._chassis_lock:
                    active = self._chassis_active
                    cancel_event = self._chassis_cancel_event
                    stop_event = getattr(self, "_chassis_stop_event", None)
                    deadline = self._chassis_deadline
                    target = self._target_yaw
                    current = self._continuous_yaw
                    kp = self._chassis_kp
                    if (
                        not active
                        or cancel_event is None
                        or cancel_event.is_set()
                        or (stop_event is not None and stop_event.is_set())
                    ):
                        break
                    if target is not None:
                        error = target - current
                        if abs(error) <= 0.05:
                            self._chassis_reached_samples += 1
                            if (
                                self._chassis_reached_samples
                                >= CHASSIS_REACHED_STABLE_SAMPLES
                            ):
                                if not self._chassis_reached:
                                    reached_target = (current, target)
                                self._chassis_reached = True
                                # This target has completed.  Keep the heading
                                # controller alive during presentation holds,
                                # but retire the old motion deadline so it
                                # cannot report a false timeout after arrival.
                                self._chassis_deadline = None
                                deadline = None
                                # The integrated-command hard limit belongs to
                                # the acquisition that just completed.  Retire
                                # it as well as the deadline; otherwise tiny
                                # heading corrections during ending-pose hold
                                # accumulate until they falsely trip the old
                                # budget after the target is already reached.
                                self._chassis_max_commanded_travel_rad = None
                                self._chassis_commanded_travel_rad = 0.0
                                self._chassis_progress_window_started = now
                                self._chassis_progress_window_yaw = current
                            elif deadline is not None and now >= deadline:
                                failure_reason = (
                                    "chassis yaw target timed out before stable arrival: "
                                    f"current={current:.3f}rad target={target}"
                                )
                            self._chassis_last_control_monotonic = now
                        else:
                            was_reached = self._chassis_reached
                            self._chassis_reached = False
                            self._chassis_reached_samples = 0
                            if was_reached:
                                # A completed target has drifted out of the
                                # tolerance.  Start a new bounded acquisition
                                # window instead of reviving its expired
                                # original deadline.
                                deadline = now + CHASSIS_REACQUIRE_TIMEOUT_SEC
                                self._chassis_deadline = deadline
                                reacquire_budget = min(
                                    CHASSIS_REACQUIRE_COMMAND_MAX_RAD,
                                    abs(error) * CHASSIS_REACQUIRE_COMMAND_SCALE
                                    + CHASSIS_REACQUIRE_COMMAND_ALLOWANCE_RAD,
                                )
                                self._chassis_max_commanded_travel_rad = reacquire_budget
                                self._chassis_commanded_travel_rad = 0.0
                                self._chassis_progress_window_started = now
                                self._chassis_progress_window_yaw = current
                                reacquire_target = (error, reacquire_budget)
                            pose_updated = self._last_pose_update_monotonic
                            if deadline is not None and now >= deadline:
                                failure_reason = (
                                    "chassis yaw target timed out: "
                                    f"current={current:.3f}rad target={target}"
                                )
                            elif (
                                pose_updated is None
                                or now - pose_updated > CHASSIS_POSE_STALE_TIMEOUT_SEC
                            ):
                                failure_reason = (
                                    "/odom feedback stale while turning: "
                                    f"age={None if pose_updated is None else now - pose_updated}"
                                )
                            elif (
                                now - self._chassis_progress_window_started
                                >= CHASSIS_PROGRESS_WINDOW_SEC
                            ):
                                window_progress = abs(
                                    current - self._chassis_progress_window_yaw
                                )
                                if window_progress < CHASSIS_MIN_PROGRESS_RAD:
                                    failure_reason = (
                                        "/odom yaw made no useful progress: "
                                        f"{math.degrees(window_progress):.2f}deg in "
                                        f"{CHASSIS_PROGRESS_WINDOW_SEC:.1f}s"
                                    )
                                else:
                                    self._chassis_progress_window_started = now
                                    self._chassis_progress_window_yaw = current

                            if failure_reason is None:
                                speed_limit = self._chassis_max_angular_speed
                                command = max(
                                    min(kp * error, speed_limit),
                                    -speed_limit,
                                )
                                elapsed = max(
                                    0.0,
                                    now - self._chassis_last_control_monotonic,
                                )
                                proposed_travel = (
                                    self._chassis_commanded_travel_rad
                                    + abs(command) * elapsed
                                )
                                command_limit = (
                                    self._chassis_max_commanded_travel_rad
                                )
                                if (
                                    command_limit is not None
                                    and proposed_travel >= command_limit
                                ):
                                    failure_reason = (
                                        "chassis commanded-angle hard limit reached: "
                                        f"{math.degrees(proposed_travel):.1f}deg >= "
                                        f"{math.degrees(command_limit):.1f}deg"
                                    )
                                else:
                                    self._chassis_commanded_travel_rad = proposed_travel
                                    self._chassis_last_control_monotonic = now
                    if failure_reason is not None:
                        self._chassis_failure_reason = failure_reason
                        self._chassis_active = False
                        self._chassis_reached = False
                        cancel_event.set()

                if failure_reason is not None:
                    self.get_logger().error(f"chassis yaw control failed: {failure_reason}")
                    break
                if reached_target is not None:
                    reached_current, reached_requested = reached_target
                    self.get_logger().info(
                        "chassis yaw target reached and stable: "
                        f"current={reached_current:.3f}rad "
                        f"target={reached_requested:.3f}rad"
                    )
                if reacquire_target is not None:
                    reacquire_error, reacquire_budget = reacquire_target
                    self.get_logger().warn(
                        "chassis heading drifted after stable arrival; "
                        "starting bounded reacquisition: "
                        f"error={math.degrees(reacquire_error):.2f}deg "
                        f"command_limit={math.degrees(reacquire_budget):.1f}deg"
                    )
                self._publish_chassis_speed(0.0, command)
                time.sleep(0.03)
        finally:
            self._publish_chassis_speed(0.0, 0.0)

    def stop_yaw_control(self) -> bool:
        with self._chassis_lock:
            self._chassis_active = False
            stop_event = getattr(self, "_chassis_stop_event", None)
            if stop_event is not None:
                stop_event.set()
            worker = self._chassis_thread
            self._chassis_thread = None
            self._chassis_deadline = None
            self._target_yaw = None
            self._chassis_reached_samples = 0
            self._chassis_max_commanded_travel_rad = None
            self._chassis_commanded_travel_rad = 0.0
        if worker is not None and worker.is_alive():
            worker.join(timeout=2.0)
            if worker.is_alive():
                self.get_logger().warn("chassis yaw worker did not exit within 2s")
        alive = worker is not None and worker.is_alive()
        # Publish zero only after the worker has observed its private stop
        # event.  This prevents a final non-zero command from racing the stop.
        self._publish_chassis_speed(0.0, 0.0)
        self.set_mode("idle")
        return not alive

    def start_linear_motion(
        self,
        cancel_event: threading.Event,
        speed: float,
        distance: float,
    ) -> threading.Thread:
        duration = abs(float(distance) / float(speed))
        stop_event = threading.Event()

        def run_linear() -> None:
            try:
                deadline = time.monotonic() + duration
                while (
                    not cancel_event.is_set()
                    and not stop_event.is_set()
                    and time.monotonic() < deadline
                ):
                    self._publish_chassis_speed(speed, 0.0)
                    stop_event.wait(0.05)
            finally:
                self._publish_chassis_speed(0.0, 0.0)
                with self._linear_workers_lock:
                    self._linear_workers.pop(id(threading.current_thread()), None)

        worker = threading.Thread(target=run_linear, name="unified-linear-control", daemon=True)
        # Keep the public return type compatible with existing action code,
        # while attaching a private cancellation handle for stop/shutdown.
        worker._linear_stop_event = stop_event  # type: ignore[attr-defined]
        with self._linear_workers_lock:
            self._linear_workers[id(worker)] = (worker, stop_event)
        worker.start()
        return worker

    def stop_linear_motion(self, worker: threading.Thread) -> bool:
        stop_event = getattr(worker, "_linear_stop_event", None)
        if isinstance(stop_event, threading.Event):
            stop_event.set()
        if worker.is_alive():
            worker.join(timeout=2.0)
        alive = worker.is_alive()
        if alive:
            self.get_logger().warn("chassis linear worker did not exit within 2s")
        # The worker's finally block and this final write are both after the
        # cancellation/join, so no later non-zero command from this worker can
        # overwrite the stop request.
        self._publish_chassis_speed(0.0, 0.0)
        with self._linear_workers_lock:
            self._linear_workers.pop(id(worker), None)
        return not alive

    def stop_all_linear_motion(self) -> bool:
        """Cancel and join every linear worker owned by this chassis object."""
        with self._linear_workers_lock:
            workers = [worker for worker, _ in self._linear_workers.values()]
        all_stopped = True
        for worker in workers:
            if not self.stop_linear_motion(worker):
                all_stopped = False
        if workers:
            self._publish_chassis_speed(0.0, 0.0)
        return all_stopped

    def _session_intent(self, session: ActionSession) -> str:
        with self._state_lock:
            if self._session is not session:
                return "stop"
            return session.intent

    def _consume_priority_gozero(self, session: ActionSession) -> bool:
        """Give a pending gozero exactly one clean action-thread execution."""
        with self._state_lock:
            if self._session is not session or session.intent != "gozero":
                return False
            session.zeroing = True
            session.intent = "none"
            # Any later stop request sets this event again and pre-empts zero.
            session.cancel_event.clear()
            return True

    def _request_priority(self, command: str, intent: str) -> None:
        """Request stop/gozero without ever touching an SDK object in the callback."""
        with self._state_lock:
            session = self._session
            if session is not None:
                if intent == "stop":
                    session.intent = "stop"
                    session.cancel_event.set()
                    status = "busy"
                    log = f"已请求停止当前动作（来自 {command}），由动作线程安全处理"
                elif session.intent == "stop":
                    status = "busy"
                    log = "停止请求已在处理中，忽略新的 gozero 请求"
                elif session.zeroing:
                    status = "busy"
                    log = "gozero 已在执行，合并重复请求"
                else:
                    session.intent = "gozero"
                    session.cancel_event.set()
                    status = "busy"
                    log = f"已请求 gozero 抢占当前动作（来自 {command}）"
            elif intent == "stop":
                # With no active SDK-owning session there is nothing safe to
                # abort.  In particular, do not connect an idle controller
                # merely to process a software stop or external E-stop event.
                status = "ready"
                log = "当前无执行会话；停止请求完成，无需连接控制器"
            elif self._physical_alarm_latched:
                status = "physical_alarm"
                log = "物理报警已锁定；请先解除急停/碰撞后发送 recover，禁止自动回零"
            else:
                self._start_session_locked(command, "gozero")
                status = "busy"
                log = "开始执行 gozero"
            # Commit the availability transition while the session gate is
            # still held.  The worker cannot publish a terminal state before
            # this busy sample, and a competing command cannot overtake it.
            self._status_locked(status)
        self.get_logger().warn(log)

    def _diagnostic_codes(self, arms: DualArmActions, exc: Exception) -> frozenset:
        codes = set(extract_error_codes(exc))
        for arm_codes in arms._last_motion_error_codes.values():
            codes.update(arm_codes)
        for arm_codes in arms._last_controller_error_codes.values():
            codes.update(arm_codes)
        if arms.native_call_in_flight():
            self.get_logger().warn(
                "原生 SDK 调用仍未返回；延后 controller diagnostics，"
                f"避免跨线程访问句柄：{arms.native_call_details()}"
            )
            return frozenset(codes)
        for arm in arms.active_arms:
            codes.update(extract_error_codes(arms._controller_errors(arm)))
        return frozenset(codes)

    def _latch_physical_alarm(self) -> None:
        with self._state_lock:
            self._physical_alarm_latched = True

    def _clear_physical_alarm_latch(self) -> None:
        with self._state_lock:
            self._physical_alarm_latched = False

    def _active_physical_alarm_codes(self, codes: Iterable[int]) -> frozenset:
        """Return currently active physical alarms, filtering stale -5029."""
        code_set = set(codes)
        active = code_set & PHYSICAL_ALARM_CODES
        stale_or_active_estop = code_set & E_STOP_DIAGNOSTIC_CODES
        if stale_or_active_estop:
            with self._e_stop_lock:
                e_stop_pressed = self._e_stop_pressed
            if e_stop_pressed is not False:
                # Unknown is deliberately fail-safe until /e_stop explicitly
                # reports release; True is a confirmed active E-stop.
                active.update(stale_or_active_estop)
            else:
                self.get_logger().info(
                    "忽略 check_error 中历史 -5029：/e_stop 已明确为 0，"
                    "不锁定动作、不发布 physical_alarm"
                )
        return frozenset(active)

    def _classify_failure(
        self,
        arms: DualArmActions,
        exc: Exception,
        context: str,
    ) -> Tuple[str, bool, bool]:
        """Return (outcome, release_hand, force_process_restart)."""
        codes = self._diagnostic_codes(arms, exc)
        self.get_logger().error(f"{context} 失败 (codes={sorted(codes)})：{exc}")

        active_physical_codes = self._active_physical_alarm_codes(codes)
        if active_physical_codes:
            self._latch_physical_alarm()
            self.get_logger().warn(
                f"物理报警 (codes={sorted(active_physical_codes)})；请检查碰撞和急停按钮。"
                "服务不会自动清警、移动、回零或松开灵巧手。"
            )
            return "physical_alarm", False, False

        if codes & POWER_NOT_READY_CODES:
            self.get_logger().warn(
                f"强电未就绪 (codes={sorted(codes)})；请确认急停已解除后发送 recover。"
            )
            return "power_not_ready", False, False

        if codes & CONTROLLER_BUSY_CODES:
            # Publish the confirmed external-ownership state immediately.  The
            # earlier busy only means that a command session started; this one
            # is the durable result that tells clients the pendant owns the arm.
            self._status("handle_busy")
            self.get_logger().info(
                f"控制器已被手柄或其他客户端占用 (codes={sorted(codes)})；发布 handle_busy，"
                "不重启服务、不清警、不发送运动指令。"
            )
            return "handle_busy", False, False

        if codes & AUTO_LIMIT_RECOVERY_CODES:
            try:
                recovered = arms.recover_verified_limit()
            except ActionCancelled:
                raise
            recovery_codes = set(arms._last_recovery_codes)
            active_recovery_physical = self._active_physical_alarm_codes(recovery_codes)
            if active_recovery_physical:
                self._latch_physical_alarm()
                self.get_logger().warn(
                    f"-5032 恢复期间出现物理报警 "
                    f"(codes={sorted(active_recovery_physical)})；"
                    "已锁定动作，禁止自动回零或松开灵巧手。"
                )
                return "physical_alarm", False, False
            if recovery_codes & CONTROLLER_BUSY_CODES:
                self._status("handle_busy")
                self.get_logger().info(
                    f"限位恢复期间控制器被其他客户端占用 "
                    f"(codes={sorted(recovery_codes)})；发布 handle_busy。"
                )
                return "handle_busy", False, False
            if recovery_codes & NETWORK_FATAL_CODES:
                self.get_logger().fatal(
                    f"-5032 恢复期间发生网络故障 (codes={sorted(recovery_codes)})；"
                    "服务将退出并由 systemd 重启"
                )
                return "fatal_network", False, True
            if recovery_codes & POWER_NOT_READY_CODES:
                self.get_logger().warn(
                    f"-5032 恢复期间强电未就绪 (codes={sorted(recovery_codes)})；"
                    "请人工确认急停解除后发送 recover。"
                )
                return "power_not_ready", False, False
            if recovery_codes & INVALID_TARGET_CODES:
                self.get_logger().warn(
                    f"-5032 恢复期间收到无效目标状态 (codes={sorted(recovery_codes)})；"
                    "已停止，不自动继续。"
                )
                return "limit_recovery_failed", False, False
            return ("limit_recovered" if recovered else "limit_recovery_failed"), False, False

        if codes & NETWORK_FATAL_CODES:
            self.get_logger().fatal(
                f"网络/端口致命故障 (codes={sorted(codes)})；"
                "服务将退出并由 systemd 重启"
            )
            return "fatal_network", False, True

        if codes & INVALID_TARGET_CODES:
            self.get_logger().warn(
                f"目标关节点位无效 (codes={sorted(codes)})；不自动 Jog 或回零，请检查点位/标定。"
            )
            return "invalid_target", False, False

        if isinstance(exc, UnsafeToDisconnect):
            return "unsafe_stop", False, True
        return "failed", False, False

    def _handle_cancelled(
        self,
        session: ActionSession,
        arms: DualArmActions,
        cancelled: ActionCancelled,
    ) -> Tuple[str, bool, bool]:
        e_stop_state = self._e_stop_status()
        if e_stop_state is not None:
            self.get_logger().warn(
                f"{cancelled}；外部急停状态为 {e_stop_state}，"
                "不发送新的运动指令"
            )
            return e_stop_state, False, False
        if cancelled.intent != "gozero":
            self.get_logger().warn(f"{cancelled}；当前动作已停止，不发送新的运动指令")
            return "stopped", False, False

        required_arms_connected = all(arm.is_connected for arm in arms.active_arms)
        if not required_arms_connected:
            # A gozero can arrive while connect() is still in progress.  The
            # connect path then unwinds and closes its partial SDK handles.
            # Never call gozero on those cleared handles; retain the intent so
            # finally can start a clean, newly connected zeroing session.
            self.get_logger().info(
                "优先级 gozero 到达时控制器尚未完成连接；"
                "先完成当前会话清理，再建立新的 gozero 会话"
            )
            return "gozero_deferred", False, False

        if not self._consume_priority_gozero(session):
            self.get_logger().warn("优先级 gozero 已被更高优先级请求取代")
            return "stopped", False, False

        controller_codes = self._diagnostic_codes(arms, cancelled)
        blocking_faults = (
            PHYSICAL_ALARM_CODES
            | NETWORK_FATAL_CODES
            | AUTO_LIMIT_RECOVERY_CODES
            | POWER_NOT_READY_CODES
            | CONTROLLER_BUSY_CODES
            | INVALID_TARGET_CODES
        )
        if controller_codes & blocking_faults:
            # Do not even open the hand for a priority zero if the stop left a
            # controller-reported fault.  Classify it first and fail closed.
            return self._classify_failure(arms, cancelled, "优先级 gozero 预检")

        self.get_logger().info("当前动作已安全停止，开始执行优先级 gozero")
        self._status("busy")
        try:
            if session.scope == "right":
                arms.gozero_right()
            else:
                arms.gozero()
        except ActionCancelled as zero_cancelled:
            self.get_logger().warn(f"优先级 gozero 被中止：{zero_cancelled}")
            return "stopped", False, False
        except Exception as zero_exc:
            try:
                return self._classify_failure(arms, zero_exc, "优先级 gozero")
            except ActionCancelled as nested_cancelled:
                self.get_logger().warn(f"优先级 gozero 被新的请求中止：{nested_cancelled}")
                return "stopped", False, False
        return "gozero_completed", True, False

    def _on_command(self, message: String) -> None:
        command, target = self._decode_command(message.data)
        if not command:
            return
        common_targets = {"auto", "all", "right"}
        mode_targets = {"dual", "dual_arm"} if self.dual_enabled else {"single", "single_arm"}
        action = self.actions.get(command)
        # A single-arm host must explicitly answer a known dual-only request,
        # including one targeted as dual, without connecting either controller.
        if not self.dual_enabled and action in DUAL_ONLY_ACTIONS:
            with self._state_lock:
                if self._shutting_down:
                    return
                busy = self._session is not None
                status = "busy" if busy else "single_not_support"
                self._status_locked(status)
            self.get_logger().info(
                f"单臂能力收到双臂专属动作 {command!r}：返回 {status}"
            )
            return
        if target not in common_targets | mode_targets:
            self.get_logger().info(
                f"Command target {target!r} is not this {self.arm_mode}-arm node"
            )
            return
        with self._state_lock:
            handle_release_pending = self._handle_release_monitor_active
        if handle_release_pending:
            # Do not republish handle_busy here: clients may treat that status
            # as a retry trigger.  The monitor owns all connection attempts
            # until it proves the external controller has released the arm.
            self.get_logger().info(
                f"外部控制仍在释放监测中；暂不接受指令 {command!r}，保持 handle_busy"
            )
            return
        if command in STOP_COMMANDS:
            self._request_priority(command, "stop")
            return
        if command in GOZERO_COMMANDS:
            self._request_priority(command, "gozero")
            return
        e_stop_state = self._e_stop_status()
        if action == "recover":
            with self._e_stop_lock:
                e_stop_pressed = self._e_stop_pressed
            if e_stop_pressed is not False:
                if e_stop_pressed is True:
                    self.get_logger().warn("外部急停仍处于触发状态；拒绝 recover")
                    self._status("physical_alarm")
                else:
                    self.get_logger().warn("尚未收到明确的 /e_stop=0；拒绝 recover")
                    self._status("recover_required")
                return
        with self._state_lock:
            if self._shutting_down:
                return
            if self._session is not None:
                log = "机械臂动作正在执行；普通新指令被拒绝"
                status = "busy"
            elif action is None:
                log = f"忽略未知动作指令：{command}"
                status = "unknown_command"
            elif action != "recover" and self._physical_alarm_latched:
                log = "物理报警已锁定；请先人工排除后发送 recover"
                status = e_stop_state or "physical_alarm"
            else:
                self._start_session_locked(command, action)
                log = f"开始执行 {self.arm_mode} 能力动作：{command}"
                status = "busy"
            # Publish under the same session lock.  A fast worker cannot
            # finish and publish ready before this command's busy sample.
            self._status_locked(status)
        self.get_logger().info(log)

    def _run(self, session: ActionSession) -> None:
        command, action = session.command, session.action
        arms = DualArmActions(
            self.get_logger().info,
            self.get_logger().warn,
            cancel_event=session.cancel_event,
            intent_getter=lambda: self._session_intent(session),
            dual_enabled=self.dual_enabled,
        )
        outcome = "failed"
        release_hand = False
        force_process_restart = False
        try:
            if action == "recover":
                # /e_stop=0 is authoritative for controller recovery.  This
                # command only acknowledges that released state in the service;
                # it must not connect, clear alarms, power-enable, or move.
                self._clear_physical_alarm_latch()
                self._clear_e_stop_recover_requirement()
                self.get_logger().info(
                    "recover 完成：已确认 /e_stop=0 并清除服务急停锁定；"
                    "未连接控制器、未清警、未上电、未发送运动"
                )
                outcome, release_hand = "recovered", False
            elif action == "gozero":
                # gozero is a system action rather than a migrated right_*
                # library action.  Apply it to the configured host capability.
                if self.dual_enabled:
                    arms.connect()
                    arms.gozero()
                else:
                    arms.connect_right()
                    arms.gozero_right()
                outcome, release_hand = "completed", True
            elif session.scope == "right":
                arms.connect_right()
                RightArmActionLibrary(arms, self).run(action[len(RIGHT_ACTION_PREFIX):])
                outcome, release_hand = "completed", True
            else:
                arms.connect()
                getattr(arms, action)()
                outcome, release_hand = "completed", True
        except ActionCancelled as cancelled:
            chassis_failure = (
                self.chassis_failure_reason()
                if action in YAW_CONTROL_ACTIONS
                else None
            )
            if chassis_failure is not None and session.intent == "none":
                # The yaw worker uses the shared Event to interrupt an arm
                # point immediately.  That internal safety trip is not a user
                # stop request and must not be translated to ``stopped`` /
                # ``ready``; report a terminal failure and release the session.
                self.get_logger().error(
                    f"{command} 底盘控制失败：{chassis_failure}"
                )
                outcome, release_hand, force_process_restart = "failed", False, False
            else:
                outcome, release_hand, force_process_restart = self._handle_cancelled(
                    session,
                    arms,
                    cancelled,
                )
        except Exception as exc:
            chassis_failure = (
                self.chassis_failure_reason()
                if action in YAW_CONTROL_ACTIONS
                else None
            )
            if chassis_failure is not None and session.intent == "none":
                self.get_logger().error(
                    f"{command} 底盘控制失败：{chassis_failure}; action_error={exc}"
                )
                outcome, release_hand, force_process_restart = "failed", False, False
            else:
                failure_codes = self._diagnostic_codes(arms, exc)
                # A gozero request wins over ordinary failures, but never masks a
                # controller-reported physical alarm, invalid target, or limit fault.
                blocking_faults = (
                    PHYSICAL_ALARM_CODES
                    | NETWORK_FATAL_CODES
                    | AUTO_LIMIT_RECOVERY_CODES
                    | POWER_NOT_READY_CODES
                    | CONTROLLER_BUSY_CODES
                    | INVALID_TARGET_CODES
                )
                if session.cancel_event.is_set() and not (failure_codes & blocking_faults):
                    try:
                        arms._check_interruption(f"{command} 异常后的优先级检查")
                    except ActionCancelled as cancelled:
                        outcome, release_hand, force_process_restart = self._handle_cancelled(
                            session,
                            arms,
                            cancelled,
                        )
                    else:
                        outcome, release_hand, force_process_restart = self._classify_failure(
                            arms,
                            exc,
                            command,
                        )
                else:
                    try:
                        outcome, release_hand, force_process_restart = self._classify_failure(
                            arms,
                            exc,
                            command,
                        )
                    except ActionCancelled as cancelled:
                        outcome, release_hand, force_process_restart = self._handle_cancelled(
                            session,
                            arms,
                            cancelled,
                        )
        finally:
            terminal_state = (
                "ready"
                if outcome in {
                    "completed",
                    "gozero_completed",
                    "gozero_deferred",
                    "stopped",
                    "recovered",
                }
                else outcome
            )
            error_outcome = outcome not in {
                "completed",
                "gozero_completed",
                "gozero_deferred",
                "stopped",
                "recovered",
                "busy",
                "handle_busy",
            }
            if error_outcome and not arms.prepare_error_disconnect(
                f"action={command}, outcome={outcome}"
            ):
                force_process_restart = True

            # Service-wide ownership rule: every controller session actually
            # owned by this process is power-disabled before disconnect.  A
            # rejected -20035 connect has no owned session, so close() performs
            # no power or disconnect operation against the handheld pendant.
            closed = arms.close(release_hand=release_hand)
            if force_process_restart or not closed:
                self.get_logger().fatal(
                    "未能通过 SDK 安全完成 disconnect；进程将退出，"
                    "由操作系统关闭全部连接并由 systemd 启动干净实例"
                )
                # Never touch an SDK handle here: close() can be false because
                # a native move_j call is still live.  A cross-thread abort at
                # this point would race that call and can corrupt the SDK heap.
                os._exit(1)
            deferred_gozero = False
            handle_monitor_worker: Optional[threading.Thread] = None
            with self._state_lock:
                if self._session is session:
                    # A gozero that lands after the motion has completed but
                    # while SDK resources are being closed must not be lost or
                    # race that close.  Run it as a clean new connection only
                    # after a normal completion; faults stay fail-closed.
                    deferred_gozero = (
                        outcome in {"completed", "gozero_deferred"}
                        and session.intent == "gozero"
                        and not self._shutting_down
                    )
                    self._session = None
                    if deferred_gozero:
                        self._start_session_locked("gozero", "gozero")
                        # Keep the new session's busy state ahead of any
                        # terminal publication from this old worker.
                        self._status_locked("busy")
                    elif outcome == "handle_busy" and not self._physical_alarm_latched:
                        handle_monitor_worker = self._prepare_handle_release_monitor_locked()
                        self._status_locked("handle_busy")
                    else:
                        # The session identity check is essential: an old
                        # worker must never publish ready/failed after another
                        # session has taken ownership of the state gate.
                        self._status_locked(
                            self._e_stop_status() or terminal_state
                        )
            if deferred_gozero:
                self.get_logger().info("完成阶段收到的 gozero 请求已排入新的安全会话")
            elif handle_monitor_worker is not None:
                # Publish once after the rejected action session has released
                # all owned resources, then let the dedicated worker determine
                # the real handle-disconnect transition.
                handle_monitor_worker.start()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DualArmActionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Let the action worker own its SDK cleanup.  ROS resources are
        # destroyed only after the bounded shutdown handshake; if a native
        # call is still blocked, terminate without cross-thread SDK access so
        # systemd can restart a clean process.
        if not node.shutdown():
            node.get_logger().fatal(
                "动作线程未能在退出期限内收尾；进程将退出，避免跨线程清理 SDK"
            )
            os._exit(1)
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
