#!/usr/bin/env python

from dataclasses import dataclass
from pathlib import Path

from ..config import RobotConfig


@RobotConfig.register_subclass("lerobot_humanoid_mjwarp")
@dataclass
class LeRobotHumanoidMJWarpConfig(RobotConfig):
    # Default to the known-good shared scene.
    mjcf_path: Path = Path("robots/models/mjcf/sim_scene_safe.xml")

    # Batched simulation.
    nworld: int = 128
    sim_dt: float = 0.005
    physics_substeps_per_action: int = 1
    # "world_pd": per-world joint params (custom torque loop),
    # "mujoco_actuator": MuJoCo native position actuator behavior.
    control_mode: str = "world_pd"
    fixed_base: bool = False
    base_height_m: float = 0.77

    # Device used by torch/warp arrays ("cuda" or "cpu").
    device: str = "cuda"

    # Optional reset to initial state on connect.
    reset_on_connect: bool = True
