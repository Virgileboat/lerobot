#!/usr/bin/env python

from __future__ import annotations

from dataclasses import replace
from functools import cached_property
import multiprocessing as mp
from pathlib import Path
from typing import Any, Iterable, Mapping

import numpy as np

from lerobot.processor import RobotAction, RobotObservation
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from ..robot import Robot
from .config_lerobot_humanoid_mjwarp import LeRobotHumanoidMJWarpConfig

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
JOINT_INDEX = {j: i for i, j in enumerate(JOINT_ORDER)}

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


def _normalize_device(device: str) -> str:
    d = str(device).strip().lower()
    if d == "gpu":
        return "cuda"
    return d


def _resolve_mjcf_path(mjcf_path: Path, fixed_base: bool) -> Path:
    base = Path(mjcf_path)
    if not base.is_absolute():
        base = Path.cwd() / base
    if fixed_base:
        if base.name.endswith("_fixed_base.xml"):
            p = base
        else:
            p = base.with_name(f"{base.stem}_fixed_base{base.suffix}")
    else:
        p = base
    if not p.exists():
        raise FileNotFoundError(f"Expected MJCF file not found: {p}")
    return p


class LeRobotHumanoidMJWarp(Robot):
    """
    Minimal MJWarp humanoid wrapper:
    - one shared MuJoCo model
    - nworld parallel simulation data
    - actuator-position control only (ctrl = desired joint position in rad)
    """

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
        except Exception as e:  # pragma: no cover
            raise RuntimeError(
                "LeRobotHumanoidMJWarp requires mujoco + (mujoco.mjwarp or mujoco_warp) + warp + torch"
            ) from e

        self._mujoco = mujoco
        self._mjw = mjw
        self._torch = torch
        self._wp = wp

        self._device = _normalize_device(config.device)
        try:
            wp.set_device(self._device)
        except Exception:
            pass

        self._mjcf_path = _resolve_mjcf_path(Path(config.mjcf_path), bool(config.fixed_base))
        self._mjm = mujoco.MjModel.from_xml_path(str(self._mjcf_path))
        self._mjm.opt.timestep = float(config.sim_dt)

        self._nworld = int(max(1, config.nworld))
        self._substeps = int(max(1, config.physics_substeps_per_action))

        self._joint_qpos_idx: list[int] = []
        self._joint_qvel_idx: list[int] = []
        self._actuator_idx: list[int] = []
        self._body_name_to_idx: dict[str, int] = {}
        self._build_indices()

        self._m = self._mjw.put_model(self._mjm)
        self._d = self._mjw.make_data(self._mjm, nworld=self._nworld)
        self._mjw.reset_data(self._m, self._d)

        self._ctrl = torch.zeros((self._nworld, int(self._mjm.nu)), device=self._device, dtype=torch.float32)
        self._sim_dt_s = float(self._mjm.opt.timestep)
        self._sim_time_s = 0.0

    def _build_indices(self) -> None:
        mj = self._mujoco
        for j in JOINT_ORDER:
            joint_name = _MJ_JOINT_NAME_BY_KEY[j]
            jid = int(mj.mj_name2id(self._mjm, mj.mjtObj.mjOBJ_JOINT, joint_name))
            if jid < 0:
                raise RuntimeError(f"Missing joint in MJCF: {joint_name}")
            self._joint_qpos_idx.append(int(self._mjm.jnt_qposadr[jid]))
            self._joint_qvel_idx.append(int(self._mjm.jnt_dofadr[jid]))

            actuator_name = _MJ_ACTUATOR_NAME_BY_KEY[j]
            aid = int(mj.mj_name2id(self._mjm, mj.mjtObj.mjOBJ_ACTUATOR, actuator_name))
            if aid < 0:
                raise RuntimeError(f"Missing actuator in MJCF: {actuator_name}")
            self._actuator_idx.append(aid)

        for bid in range(int(self._mjm.nbody)):
            bname = mj.mj_id2name(self._mjm, mj.mjtObj.mjOBJ_BODY, bid)
            if bname:
                self._body_name_to_idx[bname] = bid

    def _sync_device_model(self) -> None:
        self._m = self._mjw.put_model(self._mjm)

    def _set_position_targets_deg(self, action_deg: Any) -> Any:
        torch = self._torch
        action = torch.as_tensor(action_deg, dtype=torch.float32, device=self._device)
        if action.ndim == 1:
            if int(action.shape[0]) != len(JOINT_ORDER):
                raise ValueError(f"Expected 12 joints, got {tuple(action.shape)}")
            action = action.unsqueeze(0).repeat(self._nworld, 1)
        if tuple(action.shape) != (self._nworld, len(JOINT_ORDER)):
            raise ValueError(f"Expected action shape {(self._nworld, len(JOINT_ORDER))}, got {tuple(action.shape)}")

        action_rad = action * (np.pi / 180.0)
        for col, aid in enumerate(self._actuator_idx):
            self._ctrl[:, aid] = action_rad[:, col]
        return action

    def _get_current_targets_deg(self) -> Any:
        torch = self._torch
        cols = [self._ctrl[:, aid] for aid in self._actuator_idx]
        return torch.stack(cols, dim=1) * (180.0 / np.pi)

    @property
    def num_worlds(self) -> int:
        return self._nworld

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_calibrated(self) -> bool:
        return True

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
            self._reset_sim_state()
        else:
            self._sim_time_s = 0.0
        self._connected = True

    def configure(self) -> None:
        return

    def calibrate(self) -> None:
        return

    def _reset_sim_state(self) -> None:
        self._mjw.reset_data(self._m, self._d)
        self._ctrl.zero_()
        self._sim_time_s = 0.0

    @check_if_not_connected
    def reset(self) -> None:
        self._reset_sim_state()

    @check_if_not_connected
    def step(self, nstep: int = 1) -> None:
        n = int(max(1, nstep))
        self._d.ctrl = self._wp.from_torch(self._ctrl, dtype=self._wp.float32)
        for _ in range(n):
            self._mjw.step(self._m, self._d)
        self._sim_time_s += float(self._sim_dt_s) * float(n)

    @check_if_not_connected
    def get_sim_time_s(self) -> float:
        return float(self._sim_time_s)

    @staticmethod
    def _joint_from_action_key(key: Any) -> str | None:
        if not isinstance(key, str):
            return None
        if "." not in key:
            return None
        joint, field = key.rsplit(".", 1)
        if field != "pos":
            return None
        if joint not in JOINT_INDEX:
            return None
        return joint

    @check_if_not_connected
    def send_action_tensor(self, action_deg: Any, step: bool = True) -> Any:
        action = self._set_position_targets_deg(action_deg)
        if step:
            self.step(self._substeps)
        return action

    @check_if_not_connected
    def get_observation_tensor(self) -> dict[str, Any]:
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
    def get_observation(self, format: str = "auto") -> RobotObservation | list[RobotObservation] | dict[str, Any]:
        """
        Observation formats:
        - "auto": dict for nworld==1, else list[dict] for all worlds
        - "dict": dict for world 0
        - "list": list[dict] for all worlds
        - "tensor": raw tensor dict from get_observation_tensor()
        """
        if format == "tensor":
            return self.get_observation_tensor()

        obs_t = self.get_observation_tensor()
        p = obs_t["joint_pos_deg"].detach().cpu().numpy()
        v = obs_t["joint_vel_deg_s"].detach().cpu().numpy()
        q = obs_t["base_orientation_xyzw"].detach().cpu().numpy()
        w = obs_t["base_ang_vel_xyz"].detach().cpu().numpy()

        out_all: list[RobotObservation] = []
        for wid in range(self._nworld):
            out: RobotObservation = {}
            for i, j in enumerate(JOINT_ORDER):
                out[f"{j}.pos"] = float(p[wid, i])
                out[f"{j}.vel"] = float(v[wid, i])
            out["base.orientation.x"] = float(q[wid, 0])
            out["base.orientation.y"] = float(q[wid, 1])
            out["base.orientation.z"] = float(q[wid, 2])
            out["base.orientation.w"] = float(q[wid, 3])
            out["base.ang_vel.x"] = float(w[wid, 0])
            out["base.ang_vel.y"] = float(w[wid, 1])
            out["base.ang_vel.z"] = float(w[wid, 2])
            out_all.append(out)

        if format == "dict":
            return out_all[0]
        if format == "list":
            return out_all
        if format != "auto":
            raise ValueError(f"Unknown format '{format}'. Expected auto|dict|list|tensor.")
        return out_all[0] if self._nworld == 1 else out_all

    @check_if_not_connected
    def send_action(
        self,
        action: RobotAction | list[RobotAction] | Any,
        step: bool = True,
    ) -> RobotAction | list[RobotAction] | Any:
        """
        Accepted action formats:
        - dict: one env command (applied to env 0; replicated by send_action_tensor)
        - list[dict]: one command dict per env (len must be nworld)
        - tensor/array/list numeric: passed to send_action_tensor directly
        """
        if isinstance(action, Mapping):
            base = self._get_current_targets_deg()[0].detach().cpu().numpy().astype(np.float32, copy=True)
            for k, v in action.items():
                joint = self._joint_from_action_key(k)
                if joint is None:
                    continue
                base[JOINT_INDEX[joint]] = float(v)
            self.send_action_tensor(base, step=step)
            sent: RobotAction = {}
            for k in action:
                joint = self._joint_from_action_key(k)
                if joint is not None:
                    sent[k] = float(base[JOINT_INDEX[joint]])
            return sent

        if isinstance(action, (list, tuple)) and len(action) > 0 and isinstance(action[0], Mapping):
            if len(action) != self._nworld:
                raise ValueError(f"Expected {self._nworld} action dicts, got {len(action)}")
            action_env = self._get_current_targets_deg().detach().cpu().numpy().astype(np.float32, copy=True)
            sent_all: list[RobotAction] = []
            for wid, act in enumerate(action):
                sent: RobotAction = {}
                for k, v in act.items():
                    joint = self._joint_from_action_key(k)
                    if joint is None:
                        continue
                    jidx = JOINT_INDEX[joint]
                    action_env[wid, jidx] = float(v)
                    sent[k] = float(action_env[wid, jidx])
                sent_all.append(sent)
            self.send_action_tensor(action_env, step=step)
            return sent_all

        return self.send_action_tensor(action, step=step)

    @check_if_not_connected
    def disconnect(self) -> None:
        self._connected = False

    @check_if_not_connected
    def set_joint_armature(self, armature: float | Iterable[float], joint_keys: Iterable[str] | None = None) -> None:
        ids = list(range(len(JOINT_ORDER))) if joint_keys is None else [JOINT_ORDER.index(j) for j in joint_keys]
        vals = self._expand_param(armature, len(ids), "armature")
        for i, idx in enumerate(ids):
            self._mjm.dof_armature[self._joint_qvel_idx[idx]] = float(vals[i])
        self._sync_device_model()

    @check_if_not_connected
    def set_joint_viscous_friction(self, viscous: float | Iterable[float], joint_keys: Iterable[str] | None = None) -> None:
        ids = list(range(len(JOINT_ORDER))) if joint_keys is None else [JOINT_ORDER.index(j) for j in joint_keys]
        vals = self._expand_param(viscous, len(ids), "viscous")
        for i, idx in enumerate(ids):
            self._mjm.dof_damping[self._joint_qvel_idx[idx]] = float(vals[i])
        self._sync_device_model()

    @check_if_not_connected
    def set_joint_friction(self, frictionloss: float | Iterable[float], joint_keys: Iterable[str] | None = None) -> None:
        ids = list(range(len(JOINT_ORDER))) if joint_keys is None else [JOINT_ORDER.index(j) for j in joint_keys]
        vals = self._expand_param(frictionloss, len(ids), "frictionloss")
        for i, idx in enumerate(ids):
            self._mjm.dof_frictionloss[self._joint_qvel_idx[idx]] = float(vals[i])
        self._sync_device_model()

    @check_if_not_connected
    def set_actuator_gains(
        self,
        kp: float | Iterable[float] | None = None,
        kd: float | Iterable[float] | None = None,
        joint_keys: Iterable[str] | None = None,
    ) -> None:
        ids = list(range(len(JOINT_ORDER))) if joint_keys is None else [JOINT_ORDER.index(j) for j in joint_keys]
        kp_vals = self._expand_param(kp, len(ids), "kp") if kp is not None else None
        kd_vals = self._expand_param(kd, len(ids), "kd") if kd is not None else None

        if kp_vals is not None:
            for i, idx in enumerate(ids):
                aid = self._actuator_idx[idx]
                kpv = float(kp_vals[i])
                self._mjm.actuator_gainprm[aid, 0] = kpv
                self._mjm.actuator_biasprm[aid, 1] = -kpv
        if kd_vals is not None:
            for i, idx in enumerate(ids):
                aid = self._actuator_idx[idx]
                self._mjm.actuator_biasprm[aid, 2] = -float(kd_vals[i])
        self._sync_device_model()

    @check_if_not_connected
    def set_body_mass(self, mass: float | Iterable[float], body_names: Iterable[str]) -> None:
        names = [str(n) for n in body_names]
        vals = self._expand_param(mass, len(names), "mass")
        for i, bname in enumerate(names):
            bid = self._body_name_to_idx.get(bname)
            if bid is None:
                raise ValueError(f"Unknown body name '{bname}'")
            self._mjm.body_mass[bid] = float(vals[i])
        self._sync_device_model()

    @check_if_not_connected
    def set_body_com(self, com_xyz: Iterable[Iterable[float]], body_names: Iterable[str]) -> None:
        names = [str(n) for n in body_names]
        com_arr = np.asarray(list(com_xyz), dtype=np.float64)
        if com_arr.shape != (len(names), 3):
            raise ValueError(f"Expected com_xyz shape {(len(names), 3)}, got {com_arr.shape}")
        for i, bname in enumerate(names):
            bid = self._body_name_to_idx.get(bname)
            if bid is None:
                raise ValueError(f"Unknown body name '{bname}'")
            self._mjm.body_ipos[bid, :] = com_arr[i, :]
        self._sync_device_model()

    @staticmethod
    def _expand_param(values: float | Iterable[float], n: int, name: str) -> list[float]:
        if isinstance(values, (float, int)):
            return [float(values)] * n
        out = [float(v) for v in values]
        if len(out) != n:
            raise ValueError(f"{name} length mismatch: expected {n}, got {len(out)}")
        return out


def _extract_actions_deg_from_dataset(dataset: Any) -> np.ndarray:
    # Supported dataset formats:
    # - ndarray/list with shape (T, 12)
    # - dict containing "actions_deg" or "action_deg"
    # - object with attribute "actions_deg" or "action_deg"
    if isinstance(dataset, dict):
        if "actions_deg" in dataset:
            arr = dataset["actions_deg"]
        elif "action_deg" in dataset:
            arr = dataset["action_deg"]
        else:
            raise ValueError("Dataset dict must contain 'actions_deg' or 'action_deg'.")
    elif hasattr(dataset, "actions_deg"):
        arr = getattr(dataset, "actions_deg")
    elif hasattr(dataset, "action_deg"):
        arr = getattr(dataset, "action_deg")
    else:
        arr = dataset
    out = np.asarray(arr, dtype=np.float32)
    if out.ndim != 2 or out.shape[1] != len(JOINT_ORDER):
        raise ValueError(
            f"Each dataset must provide actions with shape (T, {len(JOINT_ORDER)}), got {out.shape}"
        )
    return out


def _extract_timestamps_s_from_dataset(dataset: Any) -> np.ndarray | None:
    # Supported timestamp formats:
    # - dict containing "timestamps_s" or "timestamp_s"
    # - object with attribute "timestamps_s" or "timestamp_s"
    ts = None
    if isinstance(dataset, dict):
        if "timestamps_s" in dataset:
            ts = dataset["timestamps_s"]
        elif "timestamp_s" in dataset:
            ts = dataset["timestamp_s"]
    elif hasattr(dataset, "timestamps_s"):
        ts = getattr(dataset, "timestamps_s")
    elif hasattr(dataset, "timestamp_s"):
        ts = getattr(dataset, "timestamp_s")

    if ts is None:
        return None
    arr = np.asarray(ts, dtype=np.float64)
    if arr.ndim != 1 or arr.size < 2:
        return None
    return arr


def _extract_observed_pos_deg_from_dataset(dataset: Any) -> np.ndarray | None:
    # Supported observed position formats:
    # - dict containing "observed_pos_deg"
    # - object with attribute "observed_pos_deg"
    obs = None
    if isinstance(dataset, dict):
        if "observed_pos_deg" in dataset:
            obs = dataset["observed_pos_deg"]
    elif hasattr(dataset, "observed_pos_deg"):
        obs = getattr(dataset, "observed_pos_deg")

    if obs is None:
        return None
    arr = np.asarray(obs, dtype=np.float32)
    if arr.ndim != 2 or arr.shape[1] != len(JOINT_ORDER) or arr.shape[0] < 1:
        return None
    return arr


def _replay_datasets_actions_single_model(
    model: LeRobotHumanoidMJWarp,
    datasets: list[Any],
    *,
    reset_before: bool = True,
    initialize_from_first_action: bool = True,
    action_repeat: int | None = None,
) -> dict[str, np.ndarray]:
    nworld = int(model.num_worlds)
    if len(datasets) != nworld:
        raise ValueError(f"Expected {nworld} datasets (one per env), got {len(datasets)}")

    actions_by_env = [_extract_actions_deg_from_dataset(ds) for ds in datasets]
    ts_by_env = [_extract_timestamps_s_from_dataset(ds) for ds in datasets]
    observed_by_env = [_extract_observed_pos_deg_from_dataset(ds) for ds in datasets]
    lengths = np.asarray([a.shape[0] for a in actions_by_env], dtype=np.int64)
    tmax = int(np.max(lengths)) if lengths.size > 0 else 0

    if action_repeat is None:
        dt_candidates = []
        for ts in ts_by_env:
            if ts is not None:
                d = np.diff(ts)
                d = d[np.isfinite(d) & (d > 0)]
                if d.size > 0:
                    dt_candidates.append(float(np.median(d)))
        if len(dt_candidates) > 0:
            dt_data = float(np.median(np.asarray(dt_candidates, dtype=np.float64)))
            nrep = int(max(1, round(dt_data / max(float(model._sim_dt_s), 1e-9))))
        else:
            nrep = 1
    else:
        nrep = int(max(1, action_repeat))

    if reset_before:
        model.reset()

    if initialize_from_first_action and tmax > 0:
        # Prefer measured q0 from observation when available.
        init_deg = np.zeros((nworld, len(JOINT_ORDER)), dtype=np.float32)
        for wid, acts in enumerate(actions_by_env):
            obs = observed_by_env[wid]
            if obs is not None and obs.shape[0] > 0:
                init_deg[wid, :] = obs[0, :]
            elif acts.shape[0] > 0:
                init_deg[wid, :] = acts[0, :]
        init_rad = init_deg * (np.pi / 180.0)
        qpos = model._wp.to_torch(model._d.qpos)
        qvel = model._wp.to_torch(model._d.qvel)
        init_t = model._torch.as_tensor(init_rad, device=qpos.device, dtype=qpos.dtype)
        for j, qpos_idx in enumerate(model._joint_qpos_idx):
            qpos[:, qpos_idx] = init_t[:, j]
        for _, qvel_idx in enumerate(model._joint_qvel_idx):
            qvel[:, qvel_idx] = 0.0
        model._d.qpos = model._wp.from_torch(qpos, dtype=model._wp.float32)
        model._d.qvel = model._wp.from_torch(qvel, dtype=model._wp.float32)

    # For joints that are not actively commanded (constant action), hold q0 target.
    hold_mask_by_env: list[np.ndarray] = []
    hold_q0_by_env: list[np.ndarray] = []
    for wid, acts in enumerate(actions_by_env):
        astd = np.std(acts, axis=0)
        hold_mask = astd < 1e-8
        obs = observed_by_env[wid]
        if obs is not None and obs.shape[0] > 0:
            hold_q0 = obs[0, :].astype(np.float32, copy=False)
        elif acts.shape[0] > 0:
            hold_q0 = acts[0, :].astype(np.float32, copy=False)
        else:
            hold_q0 = np.zeros((len(JOINT_ORDER),), dtype=np.float32)
        hold_mask_by_env.append(hold_mask)
        hold_q0_by_env.append(np.asarray(hold_q0, dtype=np.float32))

    pos_hist = np.zeros((nworld, tmax, len(JOINT_ORDER)), dtype=np.float32)
    vel_hist = np.zeros((nworld, tmax, len(JOINT_ORDER)), dtype=np.float32)
    action_hist = np.zeros((nworld, tmax, len(JOINT_ORDER)), dtype=np.float32)
    valid_mask = np.zeros((nworld, tmax), dtype=bool)
    sim_time_s = np.zeros((tmax,), dtype=np.float64)

    for t in range(tmax):
        action_env = np.zeros((nworld, len(JOINT_ORDER)), dtype=np.float32)
        for wid, acts in enumerate(actions_by_env):
            if t < acts.shape[0]:
                action_env[wid, :] = acts[t, :]
                valid_mask[wid, t] = True
            elif acts.shape[0] > 0:
                action_env[wid, :] = acts[-1, :]
            hold_mask = hold_mask_by_env[wid]
            if np.any(hold_mask):
                action_env[wid, hold_mask] = hold_q0_by_env[wid][hold_mask]

        model.send_action_tensor(action_env, step=False)
        model.step(nstep=nrep)
        action_hist[:, t, :] = action_env
        obs = model.get_observation_tensor()

        pos_t = obs["joint_pos_deg"]
        vel_t = obs["joint_vel_deg_s"]
        if hasattr(pos_t, "detach"):
            pos_hist[:, t, :] = pos_t.detach().cpu().numpy().astype(np.float32, copy=False)
        else:
            pos_hist[:, t, :] = np.asarray(pos_t, dtype=np.float32)
        if hasattr(vel_t, "detach"):
            vel_hist[:, t, :] = vel_t.detach().cpu().numpy().astype(np.float32, copy=False)
        else:
            vel_hist[:, t, :] = np.asarray(vel_t, dtype=np.float32)
        sim_time_s[t] = float(model.get_sim_time_s())

    return {
        "joint_pos_deg": pos_hist,
        "joint_vel_deg_s": vel_hist,
        "action_deg": action_hist,
        "sim_time_s": sim_time_s,
        "valid_mask": valid_mask,
        "lengths": lengths,
        "action_repeat_used": int(nrep),
    }


def _worker_readonly_snapshot(model: LeRobotHumanoidMJWarp) -> dict[str, Any]:
    mj = model._mujoco
    out: dict[str, Any] = {
        "armature": np.asarray([float(model._mjm.dof_armature[d]) for d in model._joint_qvel_idx], dtype=np.float64),
        "viscous": np.asarray([float(model._mjm.dof_damping[d]) for d in model._joint_qvel_idx], dtype=np.float64),
        "dry": np.asarray([float(model._mjm.dof_frictionloss[d]) for d in model._joint_qvel_idx], dtype=np.float64),
        "kp": np.asarray([float(model._mjm.actuator_gainprm[a, 0]) for a in model._actuator_idx], dtype=np.float64),
        "kv": np.asarray([float(-model._mjm.actuator_biasprm[a, 2]) for a in model._actuator_idx], dtype=np.float64),
        "body_name_by_joint": {},
        "body_mass_by_joint": {},
        "body_com_by_joint": {},
    }
    for j in JOINT_ORDER:
        mj_joint_name = _MJ_JOINT_NAME_BY_KEY[j]
        jid = int(mj.mj_name2id(model._mjm, mj.mjtObj.mjOBJ_JOINT, mj_joint_name))
        if jid < 0:
            continue
        bid = int(model._mjm.jnt_bodyid[jid])
        bname = mj.mj_id2name(model._mjm, mj.mjtObj.mjOBJ_BODY, bid)
        if not bname:
            continue
        out["body_name_by_joint"][j] = str(bname)
        out["body_mass_by_joint"][j] = float(model._mjm.body_mass[bid])
        out["body_com_by_joint"][j] = np.asarray(model._mjm.body_ipos[bid], dtype=np.float64).copy()
    return out


def _model_worker_loop(conn: Any, config: LeRobotHumanoidMJWarpConfig) -> None:
    model = LeRobotHumanoidMJWarp(config)
    model.connect()
    conn.send({"ok": True})
    while True:
        msg = conn.recv()
        cmd = msg.get("cmd")
        payload = msg.get("payload", {})
        try:
            if cmd == "disconnect":
                if model.is_connected:
                    model.disconnect()
                conn.send({"ok": True})
                break
            if cmd == "reset":
                model.reset()
                conn.send({"ok": True})
                continue
            if cmd == "step":
                model.step(nstep=int(payload["nstep"]))
                conn.send({"ok": True})
                continue
            if cmd == "send_action_tensor":
                model.send_action_tensor(payload["action_deg"], step=bool(payload.get("step", True)))
                conn.send({"ok": True})
                continue
            if cmd == "get_observation_tensor":
                obs = model.get_observation_tensor()
                conn.send(
                    {
                        "ok": True,
                        "obs": {
                            "joint_pos_deg": obs["joint_pos_deg"].detach().cpu().numpy().astype(np.float32, copy=False),
                            "joint_vel_deg_s": obs["joint_vel_deg_s"].detach().cpu().numpy().astype(np.float32, copy=False),
                            "base_orientation_xyzw": obs["base_orientation_xyzw"]
                            .detach()
                            .cpu()
                            .numpy()
                            .astype(np.float32, copy=False),
                            "base_ang_vel_xyz": obs["base_ang_vel_xyz"].detach().cpu().numpy().astype(np.float32, copy=False),
                        },
                    }
                )
                continue
            if cmd == "set_joint_armature":
                model.set_joint_armature(armature=payload["armature"], joint_keys=payload.get("joint_keys"))
                conn.send({"ok": True})
                continue
            if cmd == "set_joint_viscous":
                model.set_joint_viscous_friction(viscous=payload["viscous"], joint_keys=payload.get("joint_keys"))
                conn.send({"ok": True})
                continue
            if cmd == "set_joint_static":
                model.set_joint_friction(frictionloss=payload["frictionloss"], joint_keys=payload.get("joint_keys"))
                conn.send({"ok": True})
                continue
            if cmd == "set_joint_gains":
                model.set_actuator_gains(kp=payload.get("kp"), kd=payload.get("kv"), joint_keys=payload.get("joint_keys"))
                conn.send({"ok": True})
                continue
            if cmd == "set_body_mass":
                model.set_body_mass(mass=payload["mass"], body_names=payload["body_names"])
                conn.send({"ok": True})
                continue
            if cmd == "set_body_com":
                model.set_body_com(com_xyz=payload["com_xyz"], body_names=payload["body_names"])
                conn.send({"ok": True})
                continue
            if cmd == "replay":
                replay = _replay_datasets_actions_single_model(
                    model,
                    payload["datasets"],
                    reset_before=bool(payload.get("reset_before", True)),
                    initialize_from_first_action=bool(payload.get("initialize_from_first_action", True)),
                    action_repeat=payload.get("action_repeat"),
                )
                conn.send({"ok": True, "replay": replay})
                continue
            if cmd == "snapshot":
                conn.send({"ok": True, "snapshot": _worker_readonly_snapshot(model)})
                continue
            if cmd == "runtime_joint_params":
                jidx = int(payload["joint_idx"])
                qd = model._joint_qvel_idx[jidx]
                aid = model._actuator_idx[jidx]
                conn.send(
                    {
                        "ok": True,
                        "params": {
                            "armature": float(model._mjm.dof_armature[qd]),
                            "viscous": float(model._mjm.dof_damping[qd]),
                            "dry": float(model._mjm.dof_frictionloss[qd]),
                            "kp": float(model._mjm.actuator_gainprm[aid, 0]),
                            "kv": float(-model._mjm.actuator_biasprm[aid, 2]),
                        },
                    }
                )
                continue
            conn.send({"ok": False, "error": f"Unknown worker command: {cmd}"})
        except Exception as exc:
            conn.send({"ok": False, "error": f"{type(exc).__name__}: {exc}"})


class LeRobotHumanoidMJWarpModelPool:
    """
    First-layer parallel abstraction:
    - n_model independent MJWarp models
    - each model runs nworld environments in parallel
    """

    def __init__(
        self,
        config: LeRobotHumanoidMJWarpConfig,
        n_model: int,
        *,
        use_multiprocessing: bool = False,
        mp_start_method: str = "spawn",
    ):
        self.n_model = int(max(1, n_model))
        self.nworld = int(max(1, config.nworld))
        self._base_config = replace(config)
        self._use_multiprocessing = bool(use_multiprocessing)
        self._mp_start_method = str(mp_start_method)
        self._model_cfgs: list[LeRobotHumanoidMJWarpConfig] = []
        for i in range(self.n_model):
            cfg_i = replace(config)
            cfg_i.id = f"{config.id}_model{i:03d}"
            self._model_cfgs.append(cfg_i)
        self._models: list[LeRobotHumanoidMJWarp] = []
        self._workers: list[tuple[Any, mp.Process]] = []
        if not self._use_multiprocessing:
            self._models = [LeRobotHumanoidMJWarp(cfg) for cfg in self._model_cfgs]
        self._sim_time_s = 0.0

    @property
    def models(self) -> list[LeRobotHumanoidMJWarp]:
        if self._use_multiprocessing:
            raise RuntimeError("`models` is unavailable in multiprocessing mode. Use snapshot/runtime getters.")
        return self._models

    @property
    def is_connected(self) -> bool:
        if self._use_multiprocessing:
            return len(self._workers) == self.n_model and all(proc.is_alive() for _, proc in self._workers)
        return all(m.is_connected for m in self._models)

    def _rpc_one(self, mid: int, cmd: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        conn, proc = self._workers[mid]
        if not proc.is_alive():
            raise RuntimeError(f"Worker process {mid} is not alive.")
        conn.send({"cmd": cmd, "payload": payload or {}})
        reply = conn.recv()
        if not bool(reply.get("ok", False)):
            raise RuntimeError(f"Worker {mid} command '{cmd}' failed: {reply.get('error', 'unknown error')}")
        return reply

    def _rpc_all(self, cmd: str, payload: dict[str, Any] | None = None, payload_by_model: list[dict[str, Any]] | None = None) -> list[dict[str, Any]]:
        if payload_by_model is not None and len(payload_by_model) != self.n_model:
            raise ValueError(f"payload_by_model must have {self.n_model} items, got {len(payload_by_model)}")
        # Broadcast first so workers execute in parallel, then collect all replies.
        for mid, (conn, proc) in enumerate(self._workers):
            if not proc.is_alive():
                raise RuntimeError(f"Worker process {mid} is not alive.")
            p = payload_by_model[mid] if payload_by_model is not None else (payload or {})
            conn.send({"cmd": cmd, "payload": p})
        replies: list[dict[str, Any]] = []
        for mid in range(self.n_model):
            conn, _ = self._workers[mid]
            reply = conn.recv()
            if not bool(reply.get("ok", False)):
                raise RuntimeError(f"Worker {mid} command '{cmd}' failed: {reply.get('error', 'unknown error')}")
            replies.append(reply)
        return replies

    def connect(self) -> None:
        if self._use_multiprocessing:
            if self.is_connected:
                self._sim_time_s = 0.0
                return
            ctx = mp.get_context(self._mp_start_method)
            self._workers = []
            for cfg in self._model_cfgs:
                parent_conn, child_conn = ctx.Pipe()
                proc = ctx.Process(target=_model_worker_loop, args=(child_conn, cfg), daemon=True)
                proc.start()
                child_conn.close()
                ready = parent_conn.recv()
                if not bool(ready.get("ok", False)):
                    raise RuntimeError(f"Worker startup failed: {ready.get('error', 'unknown error')}")
                self._workers.append((parent_conn, proc))
        else:
            for m in self._models:
                if not m.is_connected:
                    m.connect()
        self._sim_time_s = 0.0

    def disconnect(self) -> None:
        if self._use_multiprocessing:
            if not self._workers:
                return
            for mid in range(len(self._workers)):
                conn, proc = self._workers[mid]
                if proc.is_alive():
                    try:
                        conn.send({"cmd": "disconnect", "payload": {}})
                    except Exception:
                        pass
            for conn, proc in self._workers:
                if proc.is_alive():
                    try:
                        _ = conn.recv()
                    except Exception:
                        pass
                    proc.join(timeout=2.0)
                    if proc.is_alive():
                        proc.terminate()
                try:
                    conn.close()
                except Exception:
                    pass
            self._workers = []
        else:
            for m in self._models:
                if m.is_connected:
                    m.disconnect()

    def reset(self) -> None:
        if self._use_multiprocessing:
            self._rpc_all("reset")
        else:
            for m in self._models:
                m.reset()
        self._sim_time_s = 0.0

    def step(self, nstep: int = 1) -> None:
        n = int(max(1, nstep))
        if self._use_multiprocessing:
            self._rpc_all("step", payload={"nstep": n})
            dt = float(self._base_config.sim_dt)
        else:
            for m in self._models:
                m.step(nstep=n)
            dt = float(self._models[0]._sim_dt_s)
        self._sim_time_s += dt * float(n)

    def get_sim_time_s(self) -> float:
        return float(self._sim_time_s)

    def send_action_tensor(self, action_deg: Any, step: bool = True) -> Any:
        """
        action_deg shapes accepted:
        - (n_model, nworld, 12): per-model, per-env actions
        - (n_model, 12): per-model actions replicated across envs
        """
        arr = np.asarray(action_deg, dtype=np.float32)
        if arr.ndim == 2 and arr.shape == (self.n_model, len(JOINT_ORDER)):
            arr = np.repeat(arr[:, None, :], self.nworld, axis=1)
        if arr.ndim != 3 or arr.shape != (self.n_model, self.nworld, len(JOINT_ORDER)):
            raise ValueError(
                f"Expected action shape {(self.n_model, self.nworld, len(JOINT_ORDER))} "
                f"or {(self.n_model, len(JOINT_ORDER))}, got {arr.shape}"
            )
        if self._use_multiprocessing:
            payloads = [{"action_deg": arr[i], "step": False} for i in range(self.n_model)]
            self._rpc_all("send_action_tensor", payload_by_model=payloads)
        else:
            for i, m in enumerate(self._models):
                m.send_action_tensor(arr[i], step=False)
        if step:
            self.step(nstep=1)
        return arr

    def get_observation_tensor(self) -> dict[str, Any]:
        """
        Returns tensor dict with a leading model axis:
        key tensor shape: (n_model, nworld, ...)
        """
        if self._use_multiprocessing:
            replies = self._rpc_all("get_observation_tensor")
            out: dict[str, Any] = {}
            first = replies[0]["obs"]
            for k in first.keys():
                out[k] = np.stack([np.asarray(rep["obs"][k]) for rep in replies], axis=0)
            return out
        obs_by_model = [m.get_observation_tensor() for m in self._models]
        torch = self._models[0]._torch
        out: dict[str, Any] = {}
        for k in obs_by_model[0].keys():
            out[k] = torch.stack([obs[k] for obs in obs_by_model], dim=0)
        return out

    def get_model_snapshot(self, model_index: int = 0) -> dict[str, Any]:
        mid = int(model_index)
        if mid < 0 or mid >= self.n_model:
            raise ValueError(f"model_index out of bounds: {mid}")
        if self._use_multiprocessing:
            return self._rpc_one(mid, "snapshot")["snapshot"]
        return _worker_readonly_snapshot(self._models[mid])

    def get_runtime_joint_params(self, *, joint: str, model_indices: Iterable[int] | None = None) -> list[dict[str, float]]:
        if joint not in JOINT_INDEX:
            raise ValueError(f"Unknown joint '{joint}'")
        mids = list(range(self.n_model)) if model_indices is None else [int(i) for i in model_indices]
        jidx = JOINT_INDEX[joint]
        out: list[dict[str, float]] = []
        if self._use_multiprocessing:
            for mid in mids:
                out.append(self._rpc_one(mid, "runtime_joint_params", {"joint_idx": jidx})["params"])
            return out
        for mid in mids:
            m = self._models[mid]
            qd = m._joint_qvel_idx[jidx]
            aid = m._actuator_idx[jidx]
            out.append(
                {
                    "armature": float(m._mjm.dof_armature[qd]),
                    "viscous": float(m._mjm.dof_damping[qd]),
                    "dry": float(m._mjm.dof_frictionloss[qd]),
                    "kp": float(m._mjm.actuator_gainprm[aid, 0]),
                    "kv": float(-m._mjm.actuator_biasprm[aid, 2]),
                }
            )
        return out

    @staticmethod
    def _as_model_matrix(values: Any, n_model: int, width: int, name: str) -> np.ndarray:
        arr = np.asarray(values, dtype=np.float64)
        if arr.ndim == 0:
            arr = np.full((n_model, width), float(arr), dtype=np.float64)
        elif arr.ndim == 1:
            if arr.size == width:
                arr = np.repeat(arr[None, :], n_model, axis=0)
            elif arr.size == n_model and width == 1:
                arr = arr.reshape(n_model, 1)
            else:
                raise ValueError(f"{name}: expected shape ({width},) or ({n_model},{width}), got {arr.shape}")
        elif arr.ndim == 2 and arr.shape == (n_model, width):
            pass
        else:
            raise ValueError(f"{name}: expected shape ({n_model},{width}), got {arr.shape}")
        return arr

    def set_joint_gains_per_model(
        self,
        *,
        kp: Any | None = None,
        kv: Any | None = None,
        joint_keys: Iterable[str] | None = None,
    ) -> None:
        if joint_keys is None:
            keys = list(JOINT_ORDER)
        else:
            keys = [str(j) for j in joint_keys]
        width = len(keys)
        kp_mat = None if kp is None else self._as_model_matrix(kp, self.n_model, width, "kp")
        kv_mat = None if kv is None else self._as_model_matrix(kv, self.n_model, width, "kv")
        if self._use_multiprocessing:
            payloads = []
            for i in range(self.n_model):
                payloads.append(
                    {
                        "kp": None if kp_mat is None else kp_mat[i, :].tolist(),
                        "kv": None if kv_mat is None else kv_mat[i, :].tolist(),
                        "joint_keys": keys,
                    }
                )
            self._rpc_all("set_joint_gains", payload_by_model=payloads)
        else:
            for i, m in enumerate(self._models):
                kp_i = None if kp_mat is None else kp_mat[i, :].tolist()
                kv_i = None if kv_mat is None else kv_mat[i, :].tolist()
                m.set_actuator_gains(kp=kp_i, kd=kv_i, joint_keys=keys)

    def set_joint_armature_per_model(self, armature: Any, joint_keys: Iterable[str] | None = None) -> None:
        keys = list(JOINT_ORDER) if joint_keys is None else [str(j) for j in joint_keys]
        mat = self._as_model_matrix(armature, self.n_model, len(keys), "armature")
        if self._use_multiprocessing:
            self._rpc_all(
                "set_joint_armature",
                payload_by_model=[{"armature": mat[i, :].tolist(), "joint_keys": keys} for i in range(self.n_model)],
            )
        else:
            for i, m in enumerate(self._models):
                m.set_joint_armature(armature=mat[i, :].tolist(), joint_keys=keys)

    def set_joint_viscous_friction_per_model(self, viscous: Any, joint_keys: Iterable[str] | None = None) -> None:
        keys = list(JOINT_ORDER) if joint_keys is None else [str(j) for j in joint_keys]
        mat = self._as_model_matrix(viscous, self.n_model, len(keys), "viscous")
        if self._use_multiprocessing:
            self._rpc_all(
                "set_joint_viscous",
                payload_by_model=[{"viscous": mat[i, :].tolist(), "joint_keys": keys} for i in range(self.n_model)],
            )
        else:
            for i, m in enumerate(self._models):
                m.set_joint_viscous_friction(viscous=mat[i, :].tolist(), joint_keys=keys)

    def set_joint_static_friction_per_model(self, frictionloss: Any, joint_keys: Iterable[str] | None = None) -> None:
        keys = list(JOINT_ORDER) if joint_keys is None else [str(j) for j in joint_keys]
        mat = self._as_model_matrix(frictionloss, self.n_model, len(keys), "frictionloss")
        if self._use_multiprocessing:
            self._rpc_all(
                "set_joint_static",
                payload_by_model=[{"frictionloss": mat[i, :].tolist(), "joint_keys": keys} for i in range(self.n_model)],
            )
        else:
            for i, m in enumerate(self._models):
                m.set_joint_friction(frictionloss=mat[i, :].tolist(), joint_keys=keys)

    def set_body_mass_per_model(self, mass: Any, body_names: Iterable[str]) -> None:
        names = [str(b) for b in body_names]
        mat = self._as_model_matrix(mass, self.n_model, len(names), "mass")
        if self._use_multiprocessing:
            self._rpc_all(
                "set_body_mass",
                payload_by_model=[{"mass": mat[i, :].tolist(), "body_names": names} for i in range(self.n_model)],
            )
        else:
            for i, m in enumerate(self._models):
                m.set_body_mass(mass=mat[i, :].tolist(), body_names=names)

    def set_body_com_per_model(self, com_xyz: Any, body_names: Iterable[str]) -> None:
        names = [str(b) for b in body_names]
        arr = np.asarray(com_xyz, dtype=np.float64)
        if arr.ndim == 2 and arr.shape == (len(names), 3):
            arr = np.repeat(arr[None, :, :], self.n_model, axis=0)
        if arr.shape != (self.n_model, len(names), 3):
            raise ValueError(f"com_xyz: expected shape {(self.n_model, len(names), 3)}, got {arr.shape}")
        if self._use_multiprocessing:
            self._rpc_all(
                "set_body_com",
                payload_by_model=[{"com_xyz": arr[i], "body_names": names} for i in range(self.n_model)],
            )
        else:
            for i, m in enumerate(self._models):
                m.set_body_com(com_xyz=arr[i], body_names=names)

    def replay_datasets_actions(
        self,
        datasets: list[Any],
        *,
        reset_before: bool = True,
        initialize_from_first_action: bool = True,
        action_repeat: int | None = None,
    ) -> dict[str, np.ndarray]:
        """
        Replay dataset actions on each sub-env for all models in parallel.
        - len(datasets) must equal nworld.
        - dataset i drives sub-env i for every model.

        Returns:
            {
              "joint_pos_deg": (n_model, nworld, T, 12),
              "joint_vel_deg_s": (n_model, nworld, T, 12),
              "sim_time_s": (T,),
              "valid_mask": (nworld, T),
              "lengths": (nworld,),
            }
        """
        if len(datasets) != self.nworld:
            raise ValueError(f"Expected {self.nworld} datasets (one per env), got {len(datasets)}")
        if not self.is_connected:
            raise RuntimeError("Pool is not connected. Call connect() first.")
        if self._use_multiprocessing:
            payload = {
                "datasets": datasets,
                "reset_before": bool(reset_before),
                "initialize_from_first_action": bool(initialize_from_first_action),
                "action_repeat": action_repeat,
            }
            replies = self._rpc_all("replay", payload=payload)
            per_model = [rep["replay"] for rep in replies]
        else:
            per_model = [
                _replay_datasets_actions_single_model(
                    m,
                    datasets,
                    reset_before=reset_before,
                    initialize_from_first_action=initialize_from_first_action,
                    action_repeat=action_repeat,
                )
                for m in self._models
            ]

        pos_hist = np.stack([np.asarray(r["joint_pos_deg"], dtype=np.float32) for r in per_model], axis=0)
        vel_hist = np.stack([np.asarray(r["joint_vel_deg_s"], dtype=np.float32) for r in per_model], axis=0)
        action_hist = np.stack([np.asarray(r["action_deg"], dtype=np.float32) for r in per_model], axis=0)
        sim_time_s = np.asarray(per_model[0]["sim_time_s"], dtype=np.float64)
        valid_mask = np.asarray(per_model[0]["valid_mask"], dtype=bool)
        lengths = np.asarray(per_model[0]["lengths"], dtype=np.int64)
        action_repeat_used = int(per_model[0]["action_repeat_used"])
        self._sim_time_s = float(sim_time_s[-1]) if sim_time_s.size > 0 else 0.0
        return {
            "joint_pos_deg": pos_hist,
            "joint_vel_deg_s": vel_hist,
            "action_deg": action_hist,
            "sim_time_s": sim_time_s,
            "valid_mask": valid_mask,
            "lengths": lengths,
            "action_repeat_used": action_repeat_used,
        }


def replay_datasets_in_pool(
    datasets: list[Any],
    pool: LeRobotHumanoidMJWarpModelPool,
    *,
    reset_before: bool = True,
    initialize_from_first_action: bool = True,
    action_repeat: int | None = None,
) -> dict[str, np.ndarray]:
    """Function wrapper for pool replay API."""
    return pool.replay_datasets_actions(
        datasets=datasets,
        reset_before=reset_before,
        initialize_from_first_action=initialize_from_first_action,
        action_repeat=action_repeat,
    )
