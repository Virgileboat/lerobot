#!/usr/bin/env python

from __future__ import annotations

import importlib
import logging
from functools import cached_property
from typing import Any

from lerobot.processor import RobotAction, RobotObservation
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from ..robot import Robot
from .config_lerobot_humanoid_sim import LeRobotHumanoidSimConfig

logger = logging.getLogger(__name__)


JOINT_ORDER = [
    "left_hipz",
    "left_hipx",
    "left_hipy",
    "left_knee",
    "left_ankle_pitch",
    "left_ankle_roll",
    "right_hipz",
    "right_hipx",
    "right_hipy",
    "right_knee",
    "right_ankle_pitch",
    "right_ankle_roll",
]


class LeRobotHumanoidSim(Robot):
    config_class = LeRobotHumanoidSimConfig
    name = "lerobot_humanoid_sim"

    def __init__(self, config: LeRobotHumanoidSimConfig):
        super().__init__(config)
        self.config = config
        self._controller = self._make_controller(config)

        self._joint_to_motor_direct = {
            "left_hipz": 1,
            "left_hipx": 2,
            "left_hipy": 3,
            "left_knee": 4,
            "right_hipz": 7,
            "right_hipx": 8,
            "right_hipy": 9,
            "right_knee": 10,
        }

    def _make_controller(self, config: LeRobotHumanoidSimConfig) -> Any:
        sim_module = importlib.import_module("robots.sim_robot")
        SimBipedalRobotController = getattr(sim_module, "SimBipedalRobotController")
        return SimBipedalRobotController(
            mjcf_path=config.mjcf_path,
            control_hz=float(config.control_hz),
            sim_dt=float(config.sim_dt),
            initial_height_m=float(config.base_height_m),
            use_lerobot_reference=bool(config.use_lerobot_reference),
            fixed_base=bool(config.fixed_base),
            fixed_base_height_m=float(config.base_height_m),
            hardcode_mjlab_spawn=bool(config.hardcode_spawn_state),
            hardcode_mjlab_spawn_with_qvel=bool(config.hardcode_spawn_with_qvel),
            auto_reset_on_divergence=bool(config.auto_reset_on_divergence),
            auto_reset_on_flip=bool(config.auto_reset_on_flip),
            flip_reset_angle_rad=float(config.flip_reset_angle_rad),
            reset_hold_s=float(config.reset_hold_s),
        )

    @property
    def is_connected(self) -> bool:
        return bool(getattr(self._controller, "_running", False))

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        return

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {f"{joint}.pos": float for joint in JOINT_ORDER}

    @cached_property
    def observation_features(self) -> dict[str, type]:
        obs = {}
        for joint in JOINT_ORDER:
            obs[f"{joint}.pos"] = float
            obs[f"{joint}.vel"] = float
            obs[f"{joint}.torque"] = float
        obs["base.orientation.x"] = float
        obs["base.orientation.y"] = float
        obs["base.orientation.z"] = float
        obs["base.orientation.w"] = float
        obs["base.ang_vel.x"] = float
        obs["base.ang_vel.y"] = float
        obs["base.ang_vel.z"] = float
        return obs

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        del calibrate
        self.configure()
        self._controller.start(mode="control", auto_enable=True)
        if self.config.launch_viewer_on_connect:
            try:
                self._controller.start_viewer()
            except Exception as e:
                logger.warning("Failed to launch MuJoCo viewer: %s", e)
        logger.info("%s connected", self)

    def configure(self) -> None:
        return

    def _joint_observation_from_snapshot(self, snapshot: dict[str, Any]) -> dict[str, float]:
        motors = snapshot["motors"]
        raw_pos = {mid: float(motors[mid]["position_deg"]) for mid in range(1, 13)}
        raw_vel = {mid: float(motors[mid]["velocity_deg_s"]) for mid in range(1, 13)}
        raw_tau = {mid: float(motors[mid]["torque_nm"]) for mid in range(1, 13)}

        q_pos = self._controller.motor_state_to_joint_state(raw_pos, output_radians=False, nq=12)
        q_vel = self._controller.motor_velocity_to_joint_velocity(raw_vel, output_radians=False, nq=12)
        q_tau = self._controller._motor_tau_raw_to_joint_tau(raw_tau)  # noqa: SLF001

        out: dict[str, float] = {}
        for i, joint in enumerate(JOINT_ORDER):
            out[f"{joint}.pos"] = float(q_pos[i])
            out[f"{joint}.vel"] = float(q_vel[i])
            out[f"{joint}.torque"] = float(q_tau[i])
        return out

    @check_if_not_connected
    def get_observation(self) -> RobotObservation:
        snapshot = self._controller.get_combined_state_snapshot(include_joint_state=False)
        obs = self._joint_observation_from_snapshot(snapshot)

        imu = snapshot.get("imu") or {}
        quat = imu.get("quaternion_xyzw", (0.0, 0.0, 0.0, 1.0))
        gyro = imu.get("gyro_rads", (0.0, 0.0, 0.0))
        if not (isinstance(quat, (list, tuple)) and len(quat) == 4):
            quat = (0.0, 0.0, 0.0, 1.0)
        if not (isinstance(gyro, (list, tuple)) and len(gyro) == 3):
            gyro = (0.0, 0.0, 0.0)

        obs["base.orientation.x"] = float(quat[0])
        obs["base.orientation.y"] = float(quat[1])
        obs["base.orientation.z"] = float(quat[2])
        obs["base.orientation.w"] = float(quat[3])
        obs["base.ang_vel.x"] = float(gyro[0])
        obs["base.ang_vel.y"] = float(gyro[1])
        obs["base.ang_vel.z"] = float(gyro[2])
        return obs

    @check_if_not_connected
    def send_action(self, action: RobotAction) -> RobotAction:
        left: dict[str, float] = {}
        right: dict[str, float] = {}
        touched: dict[str, float] = {}

        for key, value in action.items():
            if not key.endswith(".pos"):
                continue
            joint = key[:-4]
            if joint.startswith("left_"):
                short = joint.removeprefix("left_")
                if short in {"hipz", "hipx", "hipy", "knee", "ankle_pitch", "ankle_roll"}:
                    left[short] = float(value)
                    touched[joint] = float(value)
            elif joint.startswith("right_"):
                short = joint.removeprefix("right_")
                if short in {"hipz", "hipx", "hipy", "knee", "ankle_pitch", "ankle_roll"}:
                    right[short] = float(value)
                    touched[joint] = float(value)

        self._controller.set_action(left=left, right=right)
        obs = self.get_observation()
        return {f"{joint}.pos": float(obs[f"{joint}.pos"]) for joint in touched}

    @check_if_not_connected
    def disconnect(self) -> None:
        self._controller.stop(disable_motors=True)
        logger.info("%s disconnected", self)
