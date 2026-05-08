import json
import math
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = ROOT / "models" / "tonypi_simple.xml"
LEG_ONLY_MODEL_PATH = ROOT / "models" / "tonypi_leg_only.xml"
MOTIONS_DIR = ROOT / "motions"
JOINT_MAPPING_PATH = ROOT / "docs" / "joint_mapping.json"

JOINT_ORDER = [
    "head_yaw",
    "head_pitch",
    "left_shoulder_pitch",
    "left_shoulder_roll",
    "left_elbow_pitch",
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_elbow_pitch",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee_pitch",
    "left_ankle_pitch",
    "left_ankle_roll",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee_pitch",
    "right_ankle_pitch",
    "right_ankle_roll",
]

JOINT_LIMITS_DEG = {
    "head_yaw": (-60.0, 60.0),
    "head_pitch": (-35.0, 35.0),
    "left_shoulder_pitch": (-90.0, 90.0),
    "left_shoulder_roll": (-60.0, 60.0),
    "left_elbow_pitch": (-90.0, 20.0),
    "right_shoulder_pitch": (-90.0, 90.0),
    "right_shoulder_roll": (-60.0, 60.0),
    "right_elbow_pitch": (-90.0, 20.0),
    "left_hip_roll": (-35.0, 35.0),
    "left_hip_pitch": (-60.0, 60.0),
    "left_knee_pitch": (-100.0, 20.0),
    "left_ankle_pitch": (-45.0, 45.0),
    "left_ankle_roll": (-30.0, 30.0),
    "right_hip_roll": (-35.0, 35.0),
    "right_hip_pitch": (-60.0, 60.0),
    "right_knee_pitch": (-100.0, 20.0),
    "right_ankle_pitch": (-45.0, 45.0),
    "right_ankle_roll": (-30.0, 30.0),
}

STAND_POSE_DEG = {
    "head_yaw": 0.0,
    "head_pitch": 0.0,
    "left_shoulder_pitch": 0.0,
    "left_shoulder_roll": -12.0,
    "left_elbow_pitch": -20.0,
    "right_shoulder_pitch": 0.0,
    "right_shoulder_roll": 12.0,
    "right_elbow_pitch": -20.0,
    "left_hip_roll": 0.0,
    "left_hip_pitch": -8.0,
    "left_knee_pitch": -20.0,
    "left_ankle_pitch": -10.0,
    "left_ankle_roll": 0.0,
    "right_hip_roll": 0.0,
    "right_hip_pitch": -8.0,
    "right_knee_pitch": -20.0,
    "right_ankle_pitch": -10.0,
    "right_ankle_roll": 0.0,
}

BALANCE_JOINTS = (
    "left_hip_pitch",
    "right_hip_pitch",
    "left_knee_pitch",
    "right_knee_pitch",
    "left_ankle_pitch",
    "right_ankle_pitch",
    "left_hip_roll",
    "right_hip_roll",
    "left_ankle_roll",
    "right_ankle_roll",
)

BALANCE_CONFIG = {
    "stand": {
        "hip_pitch_gain": 0.22,
        "hip_pitch_clip": 0.06,
        "ankle_pitch_gain": 0.55,
        "ankle_pitch_clip": 0.11,
        "knee_height_gain": 1.2,
        "knee_clip": 0.05,
        "hip_roll_gain": 0.18,
        "hip_roll_clip": 0.04,
        "ankle_roll_gain": 0.45,
        "ankle_roll_clip": 0.08,
        "filter_alpha": 0.12,
    },
    "march": {
        "hip_pitch_gain": 0.0,
        "hip_pitch_clip": 0.0,
        "ankle_pitch_gain": 0.0,
        "ankle_pitch_clip": 0.0,
        "knee_height_gain": 0.4,
        "knee_clip": 0.015,
        "hip_roll_gain": 0.14,
        "hip_roll_clip": 0.035,
        "ankle_roll_gain": 0.32,
        "ankle_roll_clip": 0.07,
        "filter_alpha": 0.14,
    },
    "walk": {
        "hip_pitch_gain": 0.0,
        "hip_pitch_clip": 0.0,
        "ankle_pitch_gain": 0.0,
        "ankle_pitch_clip": 0.0,
        "knee_height_gain": 0.4,
        "knee_clip": 0.015,
        "hip_roll_gain": 0.0,
        "hip_roll_clip": 0.0,
        "ankle_roll_gain": 0.18,
        "ankle_roll_clip": 0.05,
        "filter_alpha": 0.12,
    },
}

BALANCE_SETTLE_STEPS = 120

GAIT_CONFIG = {
    "march": {
        "phase_rate": 1.10,
        "hip_pitch_amp_deg": 5.5,
        "knee_pitch_amp_deg": 15.0,
        "ankle_pitch_amp_deg": 3.5,
        "shift_amp_deg": 4.5,
        "shoulder_pitch_amp_deg": 10.0,
        "pitch_bias_deg": -0.8,
        "head_pitch_deg": -3.5,
        "push_amp_deg": 0.0,
        "stance_knee_deg": 0.0,
        "foot_push_ratio": 0.0,
    },
    "walk": {
        "phase_rate": 1.10,
        "hip_pitch_amp_deg": 10.0,
        "knee_pitch_amp_deg": 15.0,
        "ankle_pitch_amp_deg": 6.5,
        "shift_amp_deg": 4.0,
        "shoulder_pitch_amp_deg": 14.0,
        "pitch_bias_deg": -2.4,
        "head_pitch_deg": -6.0,
        "push_amp_deg": 1.5,
        "stance_knee_deg": 3.0,
        "foot_push_ratio": 0.4,
    },
}


def actuator_name(joint_name: str) -> str:
    return f"{joint_name}_servo"


def build_model(model_path: str | Path | None = None) -> tuple[mujoco.MjModel, mujoco.MjData]:
    path = Path(model_path) if model_path is not None else MODEL_PATH
    if not path.is_absolute():
        path = ROOT / path
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    return model, data


def clip_pose_deg(pose_deg: dict[str, float]) -> dict[str, float]:
    clipped = {}
    for joint_name in JOINT_ORDER:
        low, high = JOINT_LIMITS_DEG[joint_name]
        clipped[joint_name] = float(np.clip(pose_deg.get(joint_name, 0.0), low, high))
    return clipped


def pose_deg_to_ctrl_rad(model: mujoco.MjModel, pose_deg: dict[str, float]) -> np.ndarray:
    ctrl = np.zeros(model.nu)
    for joint_name in JOINT_ORDER:
        actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name(joint_name))
        ctrl[actuator_id] = math.radians(pose_deg[joint_name])
    return np.clip(ctrl, model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1])


def pose_deg_to_qpos(model: mujoco.MjModel, data: mujoco.MjData, pose_deg: dict[str, float]) -> None:
    for joint_name in JOINT_ORDER:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        qpos_adr = int(model.jnt_qposadr[joint_id])
        data.qpos[qpos_adr] = math.radians(pose_deg[joint_name])


def lowest_geom_point(model: mujoco.MjModel, data: mujoco.MjData, geom_name: str) -> float:
    geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, geom_name)
    geom_center = data.geom_xpos[geom_id]
    geom_rot = data.geom_xmat[geom_id].reshape(3, 3)
    geom_half_size = model.geom_size[geom_id]
    z_extent = float(np.abs(geom_rot[2]).dot(geom_half_size))
    return float(geom_center[2] - z_extent)


def set_root_pose_for_stand(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    root_qpos_adr = int(model.jnt_qposadr[0])
    data.qpos[root_qpos_adr : root_qpos_adr + 3] = np.array([0.0, 0.0, 0.0])
    data.qpos[root_qpos_adr + 3 : root_qpos_adr + 7] = np.array([1.0, 0.0, 0.0, 0.0])
    mujoco.mj_forward(model, data)

    left_bottom = lowest_geom_point(model, data, "left_foot_geom")
    right_bottom = lowest_geom_point(model, data, "right_foot_geom")
    stand_height = -min(left_bottom, right_bottom) + 0.001
    data.qpos[root_qpos_adr : root_qpos_adr + 3] = np.array([0.0, 0.0, stand_height])
    mujoco.mj_forward(model, data)


def initialize_standing_state(model: mujoco.MjModel, data: mujoco.MjData, pose_deg: dict[str, float] | None = None) -> None:
    pose = clip_pose_deg(pose_deg or STAND_POSE_DEG)
    mujoco.mj_resetData(model, data)
    pose_deg_to_qpos(model, data, pose)
    set_root_pose_for_stand(model, data)
    data.ctrl[:] = pose_deg_to_ctrl_rad(model, pose)
    mujoco.mj_forward(model, data)


def load_motion(motion_path: str | Path) -> dict:
    path = Path(motion_path)
    if not path.is_absolute():
        path = ROOT / path
    motion = json.loads(path.read_text(encoding="utf-8"))

    if "frames" not in motion or not motion["frames"]:
        raise ValueError(f"Motion file {path} does not define any frames.")

    normalized_frames = []
    current_pose = STAND_POSE_DEG.copy()
    for frame in sorted(motion["frames"], key=lambda item: float(item["time"])):
        current_pose.update(frame.get("joints", {}))
        normalized_frames.append(
            {
                "time": float(frame["time"]),
                "joints": clip_pose_deg(current_pose),
            }
        )

    motion["path"] = str(path)
    motion["frames"] = normalized_frames
    motion["joint_order"] = motion.get("joint_order", JOINT_ORDER)
    return motion


def load_joint_mapping() -> dict:
    return json.loads(JOINT_MAPPING_PATH.read_text(encoding="utf-8"))


def stand_pulse_by_joint(mapping: dict | None = None) -> dict[str, float]:
    joint_mapping = mapping or load_joint_mapping()
    stand_pulse = joint_mapping.get("official_stand_pulse_by_servo_id", {})
    joint_to_servo = joint_mapping["joint_to_servo_id_tentative"]
    return {
        joint_name: float(stand_pulse[str(joint_to_servo[joint_name])])
        for joint_name in JOINT_ORDER
    }


def motion_duration(motion: dict) -> float:
    return float(motion["frames"][-1]["time"])


def sample_motion_deg(motion: dict, sim_time: float, loop: bool = False) -> dict[str, float]:
    frames = motion["frames"]
    total = motion_duration(motion)
    if loop and total > 0.0:
        sim_time = sim_time % total
    else:
        sim_time = min(sim_time, total)

    if sim_time <= frames[0]["time"]:
        return frames[0]["joints"].copy()

    for left_frame, right_frame in zip(frames[:-1], frames[1:]):
        if sim_time <= right_frame["time"]:
            left_time = left_frame["time"]
            right_time = right_frame["time"]
            alpha = 0.0 if right_time == left_time else (sim_time - left_time) / (right_time - left_time)
            return {
                joint_name: (1.0 - alpha) * left_frame["joints"][joint_name] + alpha * right_frame["joints"][joint_name]
                for joint_name in JOINT_ORDER
            }

    return frames[-1]["joints"].copy()


def blend_pose_with_stand(pose_deg: dict[str, float], scale: float) -> dict[str, float]:
    if scale == 1.0:
        return pose_deg.copy()
    return {
        joint_name: STAND_POSE_DEG[joint_name] + scale * (pose_deg[joint_name] - STAND_POSE_DEG[joint_name])
        for joint_name in JOINT_ORDER
    }


def torso_pitch_roll(data: mujoco.MjData, torso_body_id: int) -> tuple[float, float]:
    torso_rot = data.xmat[torso_body_id].reshape(3, 3)
    pitch = math.atan2(float(torso_rot[0, 2]), float(torso_rot[2, 2]))
    roll = math.atan2(float(-torso_rot[1, 2]), float(torso_rot[2, 2]))
    return pitch, roll


class TonyPiController:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, mode: str) -> None:
        self.model = model
        self.data = data
        self.mode = mode
        self.actuator_ids = {
            joint_name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name(joint_name))
            for joint_name in JOINT_ORDER
        }
        self.torso_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")
        self.left_foot_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "left_foot_geom")
        self.right_foot_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "right_foot_geom")
        self.base_pose_deg = clip_pose_deg(STAND_POSE_DEG)
        self.base_ctrl = np.zeros(model.nu)
        self.nominal_torso_height = 0.0
        self.nominal_pitch = 0.0
        self.nominal_roll = 0.0
        self.settled_qpos = np.zeros(model.nq)
        self.settled_qvel = np.zeros(model.nv)
        self.settled_act = np.zeros(model.na)
        self.balance_state = {joint_name: 0.0 for joint_name in BALANCE_JOINTS}
        self.reset()

    def reset(self) -> None:
        self.base_ctrl = pose_deg_to_ctrl_rad(self.model, self.base_pose_deg)
        self._capture_settled_stand_state()
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self.settled_qpos
        self.data.qvel[:] = self.settled_qvel
        self.data.act[:] = self.settled_act
        self.data.ctrl[:] = self.base_ctrl
        self.data.time = 0.0
        mujoco.mj_forward(self.model, self.data)
        self.balance_state = {joint_name: 0.0 for joint_name in BALANCE_JOINTS}

    def step(self, sim_time: float, gait_scale: float = 1.0, gait_phase_time: float | None = None) -> None:
        ctrl = np.array(self.base_ctrl, copy=True)
        phase_time = sim_time if gait_phase_time is None else gait_phase_time
        for joint_name, offset_rad in self._gait_offsets(phase_time, gait_scale).items():
            ctrl[self.actuator_ids[joint_name]] += offset_rad
        for joint_name, offset_rad in self._balance_offsets().items():
            ctrl[self.actuator_ids[joint_name]] += offset_rad
        self.data.ctrl[:] = np.clip(ctrl, self.model.actuator_ctrlrange[:, 0], self.model.actuator_ctrlrange[:, 1])

    def _balance_offsets(self) -> dict[str, float]:
        config = BALANCE_CONFIG[self.mode]
        pitch, roll = torso_pitch_roll(self.data, self.torso_body_id)
        torso_height = float(self.data.xpos[self.torso_body_id, 2])
        pitch_error = pitch - self.nominal_pitch
        roll_error = roll - self.nominal_roll
        height_error = self.nominal_torso_height - torso_height

        targets = {
            "left_hip_pitch": float(
                np.clip(
                    config["hip_pitch_gain"] * pitch_error,
                    -config["hip_pitch_clip"],
                    config["hip_pitch_clip"],
                )
            ),
            "right_hip_pitch": float(
                np.clip(
                    config["hip_pitch_gain"] * pitch_error,
                    -config["hip_pitch_clip"],
                    config["hip_pitch_clip"],
                )
            ),
            "left_knee_pitch": float(
                np.clip(
                    config["knee_height_gain"] * height_error,
                    -config["knee_clip"],
                    config["knee_clip"],
                )
            ),
            "right_knee_pitch": float(
                np.clip(
                    config["knee_height_gain"] * height_error,
                    -config["knee_clip"],
                    config["knee_clip"],
                )
            ),
            "left_ankle_pitch": float(
                np.clip(
                    config["ankle_pitch_gain"] * pitch_error,
                    -config["ankle_pitch_clip"],
                    config["ankle_pitch_clip"],
                )
            ),
            "right_ankle_pitch": float(
                np.clip(
                    config["ankle_pitch_gain"] * pitch_error,
                    -config["ankle_pitch_clip"],
                    config["ankle_pitch_clip"],
                )
            ),
            "left_hip_roll": float(
                np.clip(
                    config["hip_roll_gain"] * roll_error,
                    -config["hip_roll_clip"],
                    config["hip_roll_clip"],
                )
            ),
            "right_hip_roll": float(
                np.clip(
                    config["hip_roll_gain"] * roll_error,
                    -config["hip_roll_clip"],
                    config["hip_roll_clip"],
                )
            ),
            "left_ankle_roll": float(
                np.clip(
                    config["ankle_roll_gain"] * roll_error,
                    -config["ankle_roll_clip"],
                    config["ankle_roll_clip"],
                )
            ),
            "right_ankle_roll": float(
                np.clip(
                    config["ankle_roll_gain"] * roll_error,
                    -config["ankle_roll_clip"],
                    config["ankle_roll_clip"],
                )
            ),
        }
        alpha = config["filter_alpha"]
        for joint_name in BALANCE_JOINTS:
            self.balance_state[joint_name] += alpha * (targets[joint_name] - self.balance_state[joint_name])
        return self.balance_state.copy()

    def _capture_settled_stand_state(self) -> None:
        probe = mujoco.MjData(self.model)
        initialize_standing_state(self.model, probe, self.base_pose_deg)
        probe.ctrl[:] = self.base_ctrl
        for _ in range(BALANCE_SETTLE_STEPS):
            mujoco.mj_step(self.model, probe)

        self.settled_qpos = np.array(probe.qpos, copy=True)
        self.settled_qpos[0] = 0.0
        self.settled_qpos[1] = 0.0
        self.settled_qvel = np.array(probe.qvel, copy=True)
        self.settled_act = np.array(probe.act, copy=True)
        self.nominal_pitch, self.nominal_roll = torso_pitch_roll(probe, self.torso_body_id)
        self.nominal_torso_height = float(probe.xpos[self.torso_body_id, 2])

    def _gait_offsets(self, sim_time: float, gait_scale: float = 1.0) -> dict[str, float]:
        if self.mode == "stand" or gait_scale <= 0.0:
            return {}

        config = GAIT_CONFIG[self.mode]
        phase_rate = config["phase_rate"]
        phase = 2.0 * math.pi * phase_rate * sim_time
        left_swing = math.sin(phase)
        right_swing = math.sin(phase + math.pi)
        left_lift = max(0.0, left_swing)
        right_lift = max(0.0, right_swing)
        left_push = max(0.0, -left_swing)
        right_push = max(0.0, -right_swing)

        gait_scale = float(np.clip(gait_scale, 0.0, 1.0))
        hip_pitch_amp = gait_scale * math.radians(config["hip_pitch_amp_deg"])
        knee_amp = gait_scale * math.radians(config["knee_pitch_amp_deg"])
        ankle_pitch_amp = gait_scale * math.radians(config["ankle_pitch_amp_deg"])
        shift_amp = gait_scale * math.radians(config["shift_amp_deg"])
        shoulder_pitch_amp = gait_scale * math.radians(config["shoulder_pitch_amp_deg"])
        shoulder_roll_bias = math.radians(6.0)
        pitch_bias = gait_scale * math.radians(config["pitch_bias_deg"])
        push_amp = gait_scale * math.radians(config["push_amp_deg"])
        stance_knee = gait_scale * math.radians(config["stance_knee_deg"])
        foot_push_ratio = gait_scale * config["foot_push_ratio"]

        return {
            "left_hip_pitch": pitch_bias - hip_pitch_amp * left_swing + push_amp * left_push,
            "right_hip_pitch": pitch_bias - hip_pitch_amp * right_swing + push_amp * right_push,
            "left_knee_pitch": -knee_amp * left_lift - stance_knee * left_push,
            "right_knee_pitch": -knee_amp * right_lift - stance_knee * right_push,
            "left_ankle_pitch": 0.65 * pitch_bias + ankle_pitch_amp * left_swing + 0.35 * knee_amp * left_lift - foot_push_ratio * push_amp * left_push,
            "right_ankle_pitch": 0.65 * pitch_bias + ankle_pitch_amp * right_swing + 0.35 * knee_amp * right_lift - foot_push_ratio * push_amp * right_push,
            "left_hip_roll": -shift_amp * right_swing,
            "right_hip_roll": -shift_amp * left_swing,
            "left_ankle_roll": shift_amp * right_swing,
            "right_ankle_roll": shift_amp * left_swing,
            "left_shoulder_pitch": shoulder_pitch_amp * right_swing,
            "right_shoulder_pitch": shoulder_pitch_amp * left_swing,
            "left_shoulder_roll": -gait_scale * shoulder_roll_bias,
            "right_shoulder_roll": gait_scale * shoulder_roll_bias,
            "head_pitch": gait_scale * math.radians(config["head_pitch_deg"]),
        }


def collect_stability_stats(model: mujoco.MjModel, data: mujoco.MjData, torso_body_id: int) -> dict[str, float]:
    pitch, roll = torso_pitch_roll(data, torso_body_id)
    return {
        "pitch_deg": math.degrees(pitch),
        "roll_deg": math.degrees(roll),
        "torso_height_m": float(data.xpos[torso_body_id, 2]),
        "com_x_m": float(data.subtree_com[torso_body_id, 0]),
        "com_y_m": float(data.subtree_com[torso_body_id, 1]),
    }
