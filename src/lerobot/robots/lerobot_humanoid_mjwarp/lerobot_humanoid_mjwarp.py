#!/usr/bin/env python

from __future__ import annotations

import logging
from functools import cached_property
from typing import Any, Iterable, Sequence

import numpy as np

from lerobot.processor import RobotAction, RobotObservation
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from ..robot import Robot
from .config_lerobot_humanoid_mjwarp import LeRobotHumanoidMJWarpConfig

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

_MJ_JOINT_NAME_BY_KEY = {
    "left_hipz": "hipz_left",
    "left_hipx": "hipx_left",
    "left_hipy": "hipy_left",
    "left_knee": "knee_left",
    "left_ankle_pitch": "ankley_left",
    "left_ankle_roll": "anklex_left",
    "right_hipz": "hipz_right",
    "right_hipx": "hipx_right",
    "right_hipy": "hipy_right",
    "right_knee": "knee_right",
    "right_ankle_pitch": "ankley_right",
    "right_ankle_roll": "anklex_right",
}

_MJ_ACTUATOR_NAME_BY_KEY = {
    "left_hipz": "m_hipz_left",
    "left_hipx": "m_hipx_left",
    "left_hipy": "m_hipy_left",
    "left_knee": "m_knee_left",
    "left_ankle_pitch": "m_ankley_left",
    "left_ankle_roll": "m_anklex_left",
    "right_hipz": "m_hipz_right",
    "right_hipx": "m_hipx_right",
    "right_hipy": "m_hipy_right",
    "right_knee": "m_knee_right",
    "right_ankle_pitch": "m_ankley_right",
    "right_ankle_roll": "m_anklex_right",
}


class LeRobotHumanoidMJWarp(Robot):
    config_class = LeRobotHumanoidMJWarpConfig
    name = "lerobot_humanoid_mjwarp"

    def __init__(self, config: LeRobotHumanoidMJWarpConfig):
        super().__init__(config)
        self.config = config
        self._connected = False

        try:
            import mujoco
            try:
                from mujoco import mjwarp as mjw
            except Exception:
                import mujoco_warp as mjw
            import torch
            import warp as wp
        except Exception as e:  # pragma: no cover - runtime dependency
            raise RuntimeError(
                "LeRobotHumanoidMJWarp requires mujoco + (mujoco.mjwarp or mujoco_warp) + warp + torch "
                "in the active environment"
            ) from e

        self._mujoco = mujoco
        self._mjw = mjw
        self._torch = torch
        self._wp = wp

        self._device = str(config.device)
        self._mjm = mujoco.MjModel.from_xml_path(str(config.mjcf_path))
        self._mjm.opt.timestep = float(config.sim_dt)
        self._control_mode = str(config.control_mode).strip().lower()
        if self._control_mode not in {"world_pd", "mujoco_actuator"}:
            raise ValueError(f"Unsupported control_mode '{config.control_mode}', expected 'world_pd' or 'mujoco_actuator'")

        self._nworld = int(config.nworld)
        self._substeps = int(max(1, config.physics_substeps_per_action))
        self._has_free_base = bool(int(self._mjm.nq) >= 7 and int(self._mjm.nv) >= 6)
        self._fixed_base = bool(config.fixed_base and self._has_free_base)
        self._base_height_m = float(config.base_height_m)

        self._joint_qpos_idx: list[int] = []
        self._joint_qvel_idx: list[int] = []
        self._actuator_idx: list[int] = []
        self._joint_name_to_idx: dict[str, int] = {}
        self._body_name_to_idx: dict[str, int] = {}

        self._build_indices()

        self._m = self._mjw.put_model(self._mjm)
        self._d = self._mjw.make_data(self._mjm, nworld=self._nworld)
        self._mjw.reset_data(self._m, self._d)

        self._ctrl = torch.zeros((self._nworld, self._mjm.nu), device=self._device, dtype=torch.float32)
        self._desired_pos_rad = torch.zeros((self._nworld, len(JOINT_ORDER)), device=self._device, dtype=torch.float32)

        default_kp = torch.tensor(
            [float(self._mjm.actuator_gainprm[aid, 0]) for aid in self._actuator_idx],
            device=self._device,
            dtype=torch.float32,
        )
        default_kd = torch.tensor(
            [float(-self._mjm.actuator_biasprm[aid, 2]) for aid in self._actuator_idx],
            device=self._device,
            dtype=torch.float32,
        )
        self._kp_world = default_kp.unsqueeze(0).repeat(self._nworld, 1).clone()
        self._kd_world = default_kd.unsqueeze(0).repeat(self._nworld, 1).clone()
        self._friction_static_world = torch.zeros((self._nworld, len(JOINT_ORDER)), device=self._device, dtype=torch.float32)
        self._friction_viscous_world = torch.zeros((self._nworld, len(JOINT_ORDER)), device=self._device, dtype=torch.float32)
        self._armature_world = torch.zeros((self._nworld, len(JOINT_ORDER)), device=self._device, dtype=torch.float32)
        self._last_dq_world = torch.zeros((self._nworld, len(JOINT_ORDER)), device=self._device, dtype=torch.float32)

        if self._control_mode == "world_pd":
            # Use world-specific PD + friction compensation in qfrc_applied.
            # Disable actuator internal gains to avoid double-PD.
            for aid in self._actuator_idx:
                self._mjm.actuator_gainprm[aid, 0] = 0.0
                self._mjm.actuator_biasprm[aid, 1] = 0.0
                self._mjm.actuator_biasprm[aid, 2] = 0.0
            self._sync_device_model()

    def _build_indices(self) -> None:
        mj = self._mujoco

        for j in JOINT_ORDER:
            joint_name = _MJ_JOINT_NAME_BY_KEY[j]
            jid = int(mj.mj_name2id(self._mjm, mj.mjtObj.mjOBJ_JOINT, joint_name))
            if jid < 0:
                raise RuntimeError(f"Missing joint in MJCF: {joint_name}")
            self._joint_name_to_idx[joint_name] = jid
            self._joint_qpos_idx.append(int(self._mjm.jnt_qposadr[jid]))
            self._joint_qvel_idx.append(int(self._mjm.jnt_dofadr[jid]))

            actuator_name = _MJ_ACTUATOR_NAME_BY_KEY[j]
            aid = int(mj.mj_name2id(self._mjm, mj.mjtObj.mjOBJ_ACTUATOR, actuator_name))
            if aid < 0:
                raise RuntimeError(f"Missing actuator in MJCF: {actuator_name}")
            self._actuator_idx.append(aid)

        for bid in range(int(self._mjm.nbody)):
            body_name = mj.mj_id2name(self._mjm, mj.mjtObj.mjOBJ_BODY, bid)
            if body_name:
                self._body_name_to_idx[body_name] = bid

    def _sync_device_model(self) -> None:
        # Model parameters changed on host -> rebuild device model handle.
        self._m = self._mjw.put_model(self._mjm)

    def _step(self, nstep: int) -> None:
        torch = self._torch
        if self._fixed_base:
            self._lock_base()
        if self._control_mode == "mujoco_actuator":
            self._d.ctrl = self._wp.from_torch(self._ctrl, dtype=self._wp.float32)
            for _ in range(int(max(1, nstep))):
                self._mjw.step(self._m, self._d)
                if self._fixed_base:
                    self._lock_base()
            return

        for _ in range(int(max(1, nstep))):
            qpos = self._wp.to_torch(self._d.qpos)
            qvel = self._wp.to_torch(self._d.qvel)

            q = torch.stack([qpos[:, idx] for idx in self._joint_qpos_idx], dim=1)
            dq = torch.stack([qvel[:, idx] for idx in self._joint_qvel_idx], dim=1)
            dt = float(self._mjm.opt.timestep)
            qdd = (dq - self._last_dq_world) / max(dt, 1e-9)
            self._last_dq_world = dq.clone()
            err = self._desired_pos_rad - q
            tau_joint = self._kp_world * err - self._kd_world * dq
            tau_joint = tau_joint - self._friction_static_world * torch.tanh(dq / 1e-3)
            tau_joint = tau_joint - self._friction_viscous_world * dq
            tau_joint = tau_joint - self._armature_world * qdd

            tau_full = torch.zeros((self._nworld, int(self._mjm.nv)), device=self._device, dtype=torch.float32)
            for j, dof_idx in enumerate(self._joint_qvel_idx):
                tau_full[:, dof_idx] = tau_joint[:, j]

            self._d.ctrl = self._wp.from_torch(self._ctrl, dtype=self._wp.float32)
            self._d.qfrc_applied = self._wp.from_torch(tau_full, dtype=self._wp.float32)
            self._mjw.step(self._m, self._d)
            if self._fixed_base:
                self._lock_base()

    @property
    def num_worlds(self) -> int:
        return self._nworld

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        return

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {f"{j}.pos": float for j in JOINT_ORDER}

    @cached_property
    def observation_features(self) -> dict[str, type]:
        obs = {}
        for j in JOINT_ORDER:
            obs[f"{j}.pos"] = float
            obs[f"{j}.vel"] = float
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
        if self.config.reset_on_connect:
            self._mjw.reset_data(self._m, self._d)
        if self._fixed_base:
            self._lock_base()
        self._connected = True
        logger.info("%s connected (nworld=%d, device=%s)", self, self._nworld, self._device)

    def configure(self) -> None:
        return

    @check_if_not_connected
    def send_action_tensor(self, action_deg: Any, step: bool = True) -> Any:
        """
        Tensorized action send.
        action_deg: shape (nworld, 12) or (12,) in degrees.
        """
        torch = self._torch
        action = torch.as_tensor(action_deg, dtype=torch.float32, device=self._device)
        if action.ndim == 1:
            if int(action.shape[0]) != len(JOINT_ORDER):
                raise ValueError(f"Expected 12 joints, got {tuple(action.shape)}")
            action = action.unsqueeze(0).repeat(self._nworld, 1)
        if tuple(action.shape) != (self._nworld, len(JOINT_ORDER)):
            raise ValueError(f"Expected action shape {(self._nworld, len(JOINT_ORDER))}, got {tuple(action.shape)}")

        action_rad = action * (np.pi / 180.0)
        self._desired_pos_rad = action_rad
        for col, aid in enumerate(self._actuator_idx):
            self._ctrl[:, aid] = action_rad[:, col]

        if step:
            self._step(self._substeps)
        return action

    @check_if_not_connected
    def get_observation_tensor(self) -> dict[str, Any]:
        """
        Tensorized observation for all worlds.
        Returned tensors live on self.config.device.
        """
        torch = self._torch
        qpos = self._wp.to_torch(self._d.qpos)
        qvel = self._wp.to_torch(self._d.qvel)

        pos_deg = torch.stack([qpos[:, idx] for idx in self._joint_qpos_idx], dim=1) * (180.0 / np.pi)
        vel_deg = torch.stack([qvel[:, idx] for idx in self._joint_qvel_idx], dim=1) * (180.0 / np.pi)

        out = {
            "joint_pos_deg": pos_deg,
            "joint_vel_deg_s": vel_deg,
        }

        if int(self._mjm.nq) >= 7:
            # qpos quaternion is [w, x, y, z]. Export xyzw for consistency.
            q = qpos[:, 3:7]
            out["base_orientation_xyzw"] = torch.stack([q[:, 1], q[:, 2], q[:, 3], q[:, 0]], dim=1)
        else:
            out["base_orientation_xyzw"] = torch.zeros((self._nworld, 4), dtype=torch.float32, device=self._device)

        if int(self._mjm.nv) >= 6:
            out["base_ang_vel_xyz"] = qvel[:, 3:6]
        else:
            out["base_ang_vel_xyz"] = torch.zeros((self._nworld, 3), dtype=torch.float32, device=self._device)

        return out

    @check_if_not_connected
    def get_observation(self) -> RobotObservation:
        obs_t = self.get_observation_tensor()
        p = obs_t["joint_pos_deg"][0]
        v = obs_t["joint_vel_deg_s"][0]
        q = obs_t["base_orientation_xyzw"][0]
        w = obs_t["base_ang_vel_xyz"][0]

        out: RobotObservation = {}
        for i, j in enumerate(JOINT_ORDER):
            out[f"{j}.pos"] = float(p[i])
            out[f"{j}.vel"] = float(v[i])
        out["base.orientation.x"] = float(q[0])
        out["base.orientation.y"] = float(q[1])
        out["base.orientation.z"] = float(q[2])
        out["base.orientation.w"] = float(q[3])
        out["base.ang_vel.x"] = float(w[0])
        out["base.ang_vel.y"] = float(w[1])
        out["base.ang_vel.z"] = float(w[2])
        return out

    @check_if_not_connected
    def send_action(self, action: RobotAction) -> RobotAction:
        obs0 = self.get_observation()
        vec = [float(obs0[f"{j}.pos"]) for j in JOINT_ORDER]
        for k, v in action.items():
            if not k.endswith(".pos"):
                continue
            joint = k[:-4]
            if joint in JOINT_ORDER:
                vec[JOINT_ORDER.index(joint)] = float(v)
        self.send_action_tensor(vec, step=True)

        sent: RobotAction = {}
        for k in action:
            if k.endswith(".pos") and k[:-4] in JOINT_ORDER:
                sent[k] = float(vec[JOINT_ORDER.index(k[:-4])])
        return sent

    @check_if_not_connected
    def disconnect(self) -> None:
        self._connected = False
        logger.info("%s disconnected", self)

    @check_if_not_connected
    def set_actuator_gains(
        self,
        kp: float | Iterable[float] | None = None,
        kd: float | Iterable[float] | None = None,
        joint_keys: Iterable[str] | None = None,
    ) -> None:
        if joint_keys is None:
            ids = list(range(len(JOINT_ORDER)))
        else:
            ids = [JOINT_ORDER.index(j) for j in joint_keys]

        kp_vals = self._expand_param(kp, len(ids), "kp") if kp is not None else None
        kd_vals = self._expand_param(kd, len(ids), "kd") if kd is not None else None

        if kp_vals is not None:
            if self._control_mode == "world_pd":
                for i, idx in enumerate(ids):
                    self._kp_world[:, idx] = float(kp_vals[i])
            else:
                for i, idx in enumerate(ids):
                    aid = self._actuator_idx[idx]
                    kpv = float(kp_vals[i])
                    self._mjm.actuator_gainprm[aid, 0] = kpv
                    self._mjm.actuator_biasprm[aid, 1] = -kpv
        if kd_vals is not None:
            if self._control_mode == "world_pd":
                for i, idx in enumerate(ids):
                    self._kd_world[:, idx] = float(kd_vals[i])
            else:
                for i, idx in enumerate(ids):
                    aid = self._actuator_idx[idx]
                    self._mjm.actuator_biasprm[aid, 2] = -float(kd_vals[i])
        if self._control_mode != "world_pd":
            self._sync_device_model()

    @check_if_not_connected
    def set_joint_friction(
        self,
        frictionloss: float | Iterable[float],
        joint_keys: Iterable[str] | None = None,
    ) -> None:
        if joint_keys is None:
            ids = list(range(len(JOINT_ORDER)))
        else:
            ids = [JOINT_ORDER.index(j) for j in joint_keys]
        values = self._expand_param(frictionloss, len(ids), "frictionloss")

        if self._control_mode == "world_pd":
            for i, idx in enumerate(ids):
                self._friction_static_world[:, idx] = float(values[i])
        else:
            for i, idx in enumerate(ids):
                dof_idx = self._joint_qvel_idx[idx]
                self._mjm.dof_frictionloss[dof_idx] = float(values[i])
            self._sync_device_model()

    @check_if_not_connected
    def set_joint_viscous_friction(
        self,
        viscous: float | Iterable[float],
        joint_keys: Iterable[str] | None = None,
    ) -> None:
        if self._control_mode != "world_pd":
            raise NotImplementedError("Per-joint viscous friction tuning is only available in control_mode='world_pd'.")
        if joint_keys is None:
            ids = list(range(len(JOINT_ORDER)))
        else:
            ids = [JOINT_ORDER.index(j) for j in joint_keys]
        values = self._expand_param(viscous, len(ids), "viscous")
        for i, idx in enumerate(ids):
            self._friction_viscous_world[:, idx] = float(values[i])

    @check_if_not_connected
    def set_joint_armature(
        self,
        armature: float | Iterable[float],
        joint_keys: Iterable[str] | None = None,
    ) -> None:
        if joint_keys is None:
            ids = list(range(len(JOINT_ORDER)))
        else:
            ids = [JOINT_ORDER.index(j) for j in joint_keys]
        values = self._expand_param(armature, len(ids), "armature")

        if self._control_mode == "world_pd":
            for i, idx in enumerate(ids):
                self._armature_world[:, idx] = float(values[i])
        else:
            for i, idx in enumerate(ids):
                dof_idx = self._joint_qvel_idx[idx]
                self._mjm.dof_armature[dof_idx] = float(values[i])
            self._sync_device_model()

    @check_if_not_connected
    def set_body_dynamics(
        self,
        body_name: str,
        *,
        friction: float | tuple[float, float, float] | None = None,
        inertia: tuple[float, float, float] | None = None,
        mass: float | None = None,
        com: tuple[float, float, float] | None = None,
        world_idx: int | None = None,
    ) -> None:
        if world_idx is not None:
            raise NotImplementedError(
                "Per-world body mass/inertia/com/friction is not supported with a single MJWarp model. "
                "Use separate robot instances if worlds need different rigid-body parameters."
            )
        bid = self._body_name_to_idx.get(body_name)
        if bid is None:
            raise ValueError(f"Unknown body '{body_name}'")

        if mass is not None:
            self._mjm.body_mass[bid] = float(mass)
        if inertia is not None:
            arr = np.asarray(inertia, dtype=float).reshape(3)
            self._mjm.body_inertia[bid, :] = arr
        if com is not None:
            arr = np.asarray(com, dtype=float).reshape(3)
            self._mjm.body_ipos[bid, :] = arr

        if friction is not None:
            if isinstance(friction, (float, int)):
                f = np.array([float(friction), float(friction), float(friction)], dtype=float)
            else:
                f = np.asarray(friction, dtype=float).reshape(3)
            gadr = int(self._mjm.body_geomadr[bid])
            gnum = int(self._mjm.body_geomnum[bid])
            for gi in range(gadr, gadr + gnum):
                self._mjm.geom_friction[gi, :] = f

        self._sync_device_model()

    @check_if_not_connected
    def set_joint_params_by_world(
        self,
        *,
        world_idx: int | Sequence[int],
        joint_key: str | Sequence[str],
        kp: float | Sequence[float] | None = None,
        kd: float | Sequence[float] | None = None,
        frictionloss: float | Sequence[float] | None = None,
        viscous_friction: float | Sequence[float] | None = None,
        armature: float | Sequence[float] | None = None,
    ) -> None:
        if self._control_mode != "world_pd":
            raise NotImplementedError(
                "Per-world joint parameters are only available in control_mode='world_pd'."
            )
        world_ids = [int(world_idx)] if isinstance(world_idx, int) else [int(i) for i in world_idx]
        joint_ids = [JOINT_ORDER.index(joint_key)] if isinstance(joint_key, str) else [JOINT_ORDER.index(j) for j in joint_key]

        nslot = len(world_ids) * len(joint_ids)
        kp_vals = self._expand_param(kp, nslot, "kp") if kp is not None else None
        kd_vals = self._expand_param(kd, nslot, "kd") if kd is not None else None
        fr_vals = self._expand_param(frictionloss, nslot, "frictionloss") if frictionloss is not None else None
        vis_vals = self._expand_param(viscous_friction, nslot, "viscous_friction") if viscous_friction is not None else None
        arm_vals = self._expand_param(armature, nslot, "armature") if armature is not None else None

        ptr = 0
        for wid in world_ids:
            if wid < 0 or wid >= self._nworld:
                raise ValueError(f"world_idx out of range: {wid}, expected [0, {self._nworld - 1}]")
            for jid in joint_ids:
                if kp_vals is not None:
                    self._kp_world[wid, jid] = float(kp_vals[ptr])
                if kd_vals is not None:
                    self._kd_world[wid, jid] = float(kd_vals[ptr])
                if fr_vals is not None:
                    self._friction_static_world[wid, jid] = float(fr_vals[ptr])
                if vis_vals is not None:
                    self._friction_viscous_world[wid, jid] = float(vis_vals[ptr])
                if arm_vals is not None:
                    self._armature_world[wid, jid] = float(arm_vals[ptr])
                ptr += 1

    @staticmethod
    def _expand_param(values: float | Iterable[float], n: int, name: str) -> list[float]:
        if isinstance(values, (float, int)):
            return [float(values)] * n
        out = [float(v) for v in values]
        if len(out) != n:
            raise ValueError(f"{name} length mismatch: expected {n}, got {len(out)}")
        return out

    def _lock_base(self) -> None:
        if not self._has_free_base:
            return
        torch = self._torch
        qpos = self._wp.to_torch(self._d.qpos)
        qvel = self._wp.to_torch(self._d.qvel)

        # freejoint qpos: x y z qw qx qy qz
        qpos[:, 0] = 0.0
        qpos[:, 1] = 0.0
        qpos[:, 2] = float(self._base_height_m)
        qpos[:, 3] = 1.0
        qpos[:, 4] = 0.0
        qpos[:, 5] = 0.0
        qpos[:, 6] = 0.0

        # freejoint qvel: vx vy vz wx wy wz
        qvel[:, 0:6] = 0.0

        self._d.qpos = self._wp.from_torch(qpos, dtype=self._wp.float32)
        self._d.qvel = self._wp.from_torch(qvel, dtype=self._wp.float32)
