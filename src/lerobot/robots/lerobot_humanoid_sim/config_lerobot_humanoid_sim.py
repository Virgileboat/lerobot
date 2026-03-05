#!/usr/bin/env python

from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ..config import RobotConfig


@RobotConfig.register_subclass("lerobot_humanoid_sim")
@dataclass
class LeRobotHumanoidSimConfig(RobotConfig):
    # MuJoCo model path
    mjcf_path: Path = Path("robots/models/mjcf/sim_scene_safe.xml")

    # Timing
    control_hz: float = 100.0
    sim_dt: float = 0.005

    # Spawn and reset behavior (mirrors robots/sim_robot.py options)
    # Shared base height used both for floating-base spawn and fixed-base lock height.
    base_height_m: float = 0.77
    use_lerobot_reference: bool = True
    fixed_base: bool = False
    hardcode_spawn_state: bool = True
    hardcode_spawn_with_qvel: bool = False
    auto_reset_on_divergence: bool = False
    auto_reset_on_flip: bool = True
    flip_reset_angle_rad: float = 1.2217304763960306
    reset_hold_s: float = 0.0

    # Optional viewer
    launch_viewer_on_connect: bool = False

    @classmethod
    def from_real_config(cls, real_cfg: Any, **overrides: Any) -> "LeRobotHumanoidSimConfig":
        """
        Build a sim config from a real humanoid config-like object.
        Only shared fields are copied; everything else keeps sim defaults.
        """
        kwargs: dict[str, Any] = {}
        if hasattr(real_cfg, "control_hz"):
            kwargs["control_hz"] = float(real_cfg.control_hz)
        if hasattr(real_cfg, "fixed_base"):
            kwargs["fixed_base"] = bool(real_cfg.fixed_base)
        if hasattr(real_cfg, "fixed_base_height_m"):
            kwargs["base_height_m"] = float(real_cfg.fixed_base_height_m)
        kwargs.update(overrides)
        return cls(**kwargs)
