#!/usr/bin/env python3
"""Convert recorded Xsens + TB100 sequences to the IMUHOI sequence format.

The realtime recordings contain one physical TB100 IMU on the racket and an
Xsens SMPL-H pose stream.  They do not contain six physical body IMUs.  This
converter therefore derives the six IMUHOI body channels from the Xsens
kinematics using IMUHOI's own ``_build_human_imu_root`` implementation, and
stores the TB100 stream as ``obj_imu_real``.

The output is one IMUHOI-compatible sequence PT per realtime recording:

    output/imuhoi_realtime/20260730_201248.pt

Object translation is not directly measured by the available sensors.  The
default ``right_palm`` mode follows the Xsens right-palm anchor while the
pressure mat reports contact, and holds the last position otherwise.  This is
an explicit approximation for initialization/visualization, not ground truth.
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import torch
from scipy.spatial.transform import Rotation, Slerp


PROJECT_ROOT = Path(__file__).resolve().parent
DEFAULT_BODY_MODEL = PROJECT_ROOT.parents[1] / "datasets/smpl_models/smplh/neutral/model.npz"
DEFAULT_IMUHOI_ROOT = PROJECT_ROOT.parent / "IMUHOI"
DEFAULT_OBJECT_MESH = PROJECT_ROOT / "obj/badminton_racket/Racket.obj"
DEFAULT_SEQUENCES = (
    "20260730_201248",
    "20260730_202329",
    "20260730_202440",
)
TARGET_FPS = 30.0
GRAVITY = 9.80665
OBJECT_GRAVITY_CALIBRATION_S = 2.0
DEFAULT_OBJECT_INITIAL_POSITION = np.array([0.0, 0.0, 0.3], dtype=np.float32)
PRESSURE_TIMEOUT_S = 0.5
PRESSURE_THRESHOLD_G = 100.0

# Exact initial racket-to-human rotation from
# run_dual_sensor_sage.build_racket_init_to_human_rot(): +90 degrees about
# the SMPL Y-up axis.  The realtime CSV is already expressed in this human
# frame; keeping the constant here also lets us remove tiny first-frame drift
# without discarding the intended racket mounting orientation.
RACKET_INIT_TO_HUMAN = np.array(
    [
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0],
    ],
    dtype=np.float32,
)


def _import_imuhoi_helpers(imuhoi_root: Path):
    """Import the exact IMUHOI feature builder without requiring installation."""
    root = str(imuhoi_root.resolve())
    if root not in sys.path:
        sys.path.insert(0, root)

    from configs import (  # type: ignore
        FRAME_RATE,
        _SENSOR_POS_INDICES,
        _SENSOR_ROT_INDICES,
    )
    from dataset.dataset_IMUHOI import _build_human_imu_root  # type: ignore

    return (
        float(FRAME_RATE),
        list(_SENSOR_POS_INDICES),
        list(_SENSOR_ROT_INDICES),
        _build_human_imu_root,
    )


def _as_numpy(value, dtype=np.float32) -> np.ndarray:
    if isinstance(value, torch.Tensor):
        value = value.detach().cpu().numpy()
    return np.asarray(value, dtype=dtype)


def _sorted_unique_time(
    time_s: np.ndarray,
    *arrays: np.ndarray,
) -> Tuple[np.ndarray, ...]:
    """Sort a stream by time and remove repeated timestamps."""
    time_s = np.asarray(time_s, dtype=np.float64).reshape(-1)
    order = np.argsort(time_s, kind="stable")
    time_s = time_s[order]
    sorted_arrays = [np.asarray(array)[order] for array in arrays]
    finite = np.isfinite(time_s)
    time_s = time_s[finite]
    sorted_arrays = [array[finite] for array in sorted_arrays]
    if time_s.size == 0:
        raise ValueError("A timestamped stream contains no finite timestamps.")
    keep = np.concatenate(([True], np.diff(time_s) > 1e-9))
    return (time_s[keep], *(array[keep] for array in sorted_arrays))


def _load_xsens_pt(path: Path) -> Dict[str, np.ndarray]:
    if not path.exists():
        raise FileNotFoundError(f"Xsens PT not found: {path}")
    data = torch.load(path, map_location="cpu")
    if not isinstance(data, dict):
        raise ValueError(f"Expected a dictionary PT: {path}")

    if data.get("pose") is not None:
        pose = _as_numpy(data["pose"])
    else:
        pose = np.concatenate(
            [
                _as_numpy(data["root_orient"]),
                _as_numpy(data["pose_body"]),
                _as_numpy(data["pose_hand"]),
            ],
            axis=1,
        )
    if pose.ndim != 2 or pose.shape[1] != 156:
        raise ValueError(f"Expected Xsens pose [T,156], got {pose.shape}")

    time_s = _as_numpy(data["host_wall_ts_s"], dtype=np.float64)
    raw_time_s = time_s.copy()
    source_frame_count = pose.shape[0]
    trans = _as_numpy(data["trans"])
    if trans.shape != (source_frame_count, 3):
        raise ValueError(f"Expected Xsens trans [{source_frame_count},3], got {trans.shape}")

    time_s, pose, trans = _sorted_unique_time(time_s, pose, trans)
    betas_value = data.get("betas")
    if betas_value is None:
        betas = np.zeros((pose.shape[0], 16), dtype=np.float32)
    else:
        betas = _as_numpy(betas_value)
        if betas.ndim == 1:
            betas = np.repeat(betas[None, :], pose.shape[0], axis=0)
        elif betas.ndim == 2 and betas.shape[0] == 1:
            betas = np.repeat(betas, pose.shape[0], axis=0)
        elif betas.ndim == 2 and betas.shape[0] == source_frame_count:
            _, betas = _sorted_unique_time(raw_time_s, betas)
        elif betas.ndim != 2:
            raise ValueError(f"Unsupported Xsens betas shape: {betas.shape}")
        if betas.shape[0] != pose.shape[0]:
            betas = np.repeat(betas[:1], pose.shape[0], axis=0)

    return {
        "time_s": time_s,
        "pose": pose,
        "trans": trans,
        "betas": betas.astype(np.float32, copy=False),
        "source_fps": np.asarray(float(data.get("fps", 0.0)), dtype=np.float32),
    }


def _load_object_imu_csv(path: Path) -> Dict[str, np.ndarray]:
    if not path.exists():
        raise FileNotFoundError(f"Object IMU CSV not found: {path}")

    time_s: List[float] = []
    acc_g: List[List[float]] = []
    quat_wxyz: List[List[float]] = []
    with path.open("r", newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        required = {
            "imu_host_wall_ts_s",
            "imu_ax_g",
            "imu_ay_g",
            "imu_az_g",
            "imu_qw",
            "imu_qx",
            "imu_qy",
            "imu_qz",
        }
        missing = sorted(required.difference(reader.fieldnames or []))
        if missing:
            raise ValueError(f"{path} is missing IMU columns: {missing}")
        for row in reader:
            try:
                if row.get("imu_crc_ok", "1") not in ("", "1", "True", "true"):
                    continue
                values = [
                    float(row["imu_host_wall_ts_s"]),
                    float(row["imu_ax_g"]),
                    float(row["imu_ay_g"]),
                    float(row["imu_az_g"]),
                    float(row["imu_qw"]),
                    float(row["imu_qx"]),
                    float(row["imu_qy"]),
                    float(row["imu_qz"]),
                ]
            except (TypeError, ValueError):
                continue
            if not np.isfinite(values).all():
                continue
            time_s.append(values[0])
            acc_g.append(values[1:4])
            quat_wxyz.append(values[4:8])

    if not time_s:
        raise ValueError(f"No valid object IMU rows found in {path}")
    time_s_np, acc_np, quat_np = _sorted_unique_time(
        np.asarray(time_s, dtype=np.float64),
        np.asarray(acc_g, dtype=np.float32),
        np.asarray(quat_wxyz, dtype=np.float32),
    )
    return {
        "time_s": time_s_np,
        # run_xsens_dual_sensor_sage_realtime.py has already rotated these
        # samples from the TB100 sensor frame into the SMPL human/world frame.
        # They are still accelerometer readings in g and include gravity.
        "acc_human_g": acc_np,
        "quat_wxyz": quat_np,
    }


def _calibrate_object_imu_to_human_frame(
    time_s: np.ndarray,
    rotations_human: np.ndarray,
    acceleration_human_g: np.ndarray,
    gravity_calibration_s: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float, np.ndarray]:
    """Reproduce the realtime racket calibration and return linear acceleration.

    ``dual_sensor/imu.csv`` already stores ``rot_human`` and
    ``rot_human @ acc_sensor`` from ``run_xsens_dual_sensor_sage_realtime.py``.
    Its first orientation should therefore be the fixed +90-degree racket
    mounting rotation.  A constant correction maps the measured first frame
    exactly onto that convention and is applied to both orientation and
    acceleration so they remain in one Y-up right-handed frame.

    The CSV acceleration includes gravity.  The recordings begin with the
    racket stationary, so a robust median over the initial calibration window
    estimates the signed gravity/bias vector.  Subtracting it yields linear
    acceleration in m/s^2.
    """
    if rotations_human.shape[0] != acceleration_human_g.shape[0]:
        raise ValueError("Object orientation/acceleration lengths do not match.")
    if rotations_human.shape[0] == 0:
        raise ValueError("Object IMU stream is empty.")

    frame_correction = np.matmul(RACKET_INIT_TO_HUMAN, rotations_human[0].T)
    rotations_calibrated = np.matmul(frame_correction[None, :, :], rotations_human)
    acceleration_calibrated_g = np.einsum(
        "ij,tj->ti", frame_correction, acceleration_human_g
    ).astype(np.float32)

    calibration_mask = time_s <= float(time_s[0]) + float(gravity_calibration_s)
    if not np.any(calibration_mask):
        calibration_mask = np.zeros(time_s.shape[0], dtype=bool)
        calibration_mask[0] = True
    calibration_acc = acceleration_calibrated_g[calibration_mask]
    gravity_g = np.median(calibration_acc, axis=0).astype(np.float32)
    gravity_norm_g = float(np.linalg.norm(gravity_g))
    if not 0.8 <= gravity_norm_g <= 1.2:
        raise ValueError(
            "Object gravity calibration is implausible: "
            f"vector={gravity_g.tolist()} norm={gravity_norm_g:.4f}g. "
            "The initial calibration window must contain a stationary racket."
        )

    linear_acc_mps2 = (acceleration_calibrated_g - gravity_g[None, :]) * GRAVITY
    correction_angle_deg = float(
        np.degrees(Rotation.from_matrix(frame_correction).magnitude())
    )
    calibration_std_g = calibration_acc.std(axis=0).astype(np.float32)
    return (
        rotations_calibrated.astype(np.float32),
        linear_acc_mps2.astype(np.float32),
        gravity_g,
        correction_angle_deg,
        calibration_std_g,
    )


def _load_pressure_csv(path: Path) -> Dict[str, np.ndarray]:
    if not path.exists():
        return {
            "time_s": np.empty(0, dtype=np.float64),
            "peak_g": np.empty(0, dtype=np.float32),
        }

    time_s: List[float] = []
    peak_g: List[float] = []
    with path.open("r", newline="", encoding="utf-8-sig") as fp:
        reader = csv.reader(fp)
        header = next(reader, None)
        if not header:
            return {"time_s": np.empty(0), "peak_g": np.empty(0)}
        for row in reader:
            try:
                if len(row) < 4 or row[2] not in ("", "1", "True", "true"):
                    continue
                values = np.asarray([float(value) for value in row[3:259]], dtype=np.float32)
                timestamp = float(row[1])
            except (TypeError, ValueError):
                continue
            if values.size != 256 or not np.isfinite(values).all():
                continue
            time_s.append(timestamp)
            peak_g.append(float(values.max()))

    if not time_s:
        return {"time_s": np.empty(0), "peak_g": np.empty(0)}
    time_np, peak_np = _sorted_unique_time(
        np.asarray(time_s, dtype=np.float64),
        np.asarray(peak_g, dtype=np.float32),
    )
    return {"time_s": time_np, "peak_g": peak_np}


def _resample_linear(source_time: np.ndarray, values: np.ndarray, target_time: np.ndarray) -> np.ndarray:
    values = np.asarray(values)
    if source_time.size == 1:
        return np.repeat(values[:1], target_time.size, axis=0).astype(np.float32)
    clipped = np.clip(target_time, source_time[0], source_time[-1])
    flat = values.reshape(values.shape[0], -1)
    result = np.empty((target_time.size, flat.shape[1]), dtype=np.float32)
    for column in range(flat.shape[1]):
        result[:, column] = np.interp(clipped, source_time, flat[:, column])
    return result.reshape((target_time.size,) + values.shape[1:])


def _integrate_acceleration_source(
    time_s: np.ndarray,
    acceleration_mps2: np.ndarray,
    initial_position: Sequence[float],
    initial_velocity: Optional[Sequence[float]] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Integrate TB100 acceleration at its native timestamps.

    The result is deliberately computed before any 30 Hz resampling.  The
    acceleration remains the measured TB100 signal; only the derived position
    and velocity are later sampled on IMUHOI's target timeline.
    """
    time_s = np.asarray(time_s, dtype=np.float64).reshape(-1)
    acceleration = np.asarray(acceleration_mps2, dtype=np.float64)
    if acceleration.shape != (time_s.size, 3):
        raise ValueError(
            f"Expected acceleration [{time_s.size},3], got {acceleration.shape}."
        )
    if time_s.size < 2 or not np.isfinite(time_s).all() or not (np.diff(time_s) > 0.0).all():
        raise ValueError("TB100 timestamps must be finite and strictly increasing.")
    if not np.isfinite(acceleration).all():
        raise ValueError("TB100 acceleration contains non-finite values.")

    position = np.zeros_like(acceleration, dtype=np.float64)
    velocity = np.zeros_like(acceleration, dtype=np.float64)
    position[0] = np.asarray(initial_position, dtype=np.float64)
    if initial_velocity is not None:
        velocity[0] = np.asarray(initial_velocity, dtype=np.float64)
    dt = np.diff(time_s)
    for index in range(1, time_s.size):
        velocity[index] = velocity[index - 1] + 0.5 * (
            acceleration[index - 1] + acceleration[index]
        ) * dt[index - 1]
        position[index] = position[index - 1] + 0.5 * (
            velocity[index - 1] + velocity[index]
        ) * dt[index - 1]
    return position.astype(np.float32), velocity.astype(np.float32)


def _resample_rotvec(source_time: np.ndarray, rotvec: np.ndarray, target_time: np.ndarray) -> np.ndarray:
    rotvec = np.asarray(rotvec, dtype=np.float64)
    if source_time.size == 1:
        return np.repeat(rotvec[:1], target_time.size, axis=0).astype(np.float32)
    clipped = np.clip(target_time, source_time[0], source_time[-1])
    result = np.empty((target_time.size,) + rotvec.shape[1:], dtype=np.float32)
    for joint_index in range(rotvec.shape[1]):
        rotations = Rotation.from_rotvec(rotvec[:, joint_index, :])
        result[:, joint_index, :] = Slerp(source_time, rotations)(clipped).as_rotvec().astype(np.float32)
    return result


def _quat_wxyz_to_matrix(quat_wxyz: np.ndarray) -> np.ndarray:
    quat_wxyz = np.asarray(quat_wxyz, dtype=np.float64)
    norms = np.linalg.norm(quat_wxyz, axis=1, keepdims=True)
    safe = np.where(norms > 1e-8, quat_wxyz / norms, np.array([1.0, 0.0, 0.0, 0.0]))
    # scipy uses [x, y, z, w].
    return Rotation.from_quat(safe[:, [1, 2, 3, 0]]).as_matrix().astype(np.float32)


def _resample_matrix(source_time: np.ndarray, matrices: np.ndarray, target_time: np.ndarray) -> np.ndarray:
    if source_time.size == 1:
        return np.repeat(matrices[:1], target_time.size, axis=0).astype(np.float32)
    clipped = np.clip(target_time, source_time[0], source_time[-1])
    rotations = Slerp(source_time, Rotation.from_matrix(matrices))(clipped)
    return rotations.as_matrix().astype(np.float32)


def _global_rotations(local_rotations: np.ndarray, parents: Sequence[int]) -> np.ndarray:
    global_rotations = np.empty_like(local_rotations, dtype=np.float32)
    global_rotations[:, 0] = local_rotations[:, 0]
    for joint_index in range(1, local_rotations.shape[1]):
        parent = int(parents[joint_index])
        if parent < 0:
            global_rotations[:, joint_index] = local_rotations[:, joint_index]
        else:
            global_rotations[:, joint_index] = np.matmul(
                global_rotations[:, parent], local_rotations[:, joint_index]
            )
    return global_rotations


def _forward_smplh(
    body_model,
    pose_local_axis_angle: np.ndarray,
    trans: np.ndarray,
    betas: np.ndarray,
    device: torch.device,
    batch_size: int,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return joints, local rotations, and the 22-joint global rotations."""
    from pytorch3d.transforms import axis_angle_to_matrix

    pose_tensor = torch.from_numpy(pose_local_axis_angle).to(device=device, dtype=torch.float32)
    local_rotations = axis_angle_to_matrix(pose_tensor).detach().cpu().numpy().astype(np.float32)
    local_rotations_22 = local_rotations[:, :22]
    # SMPL-H's first 22 joints use the standard SMPL kinematic tree.
    parents = [-1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19, 20, 21]
    global_rotations = _global_rotations(local_rotations_22, parents)

    trans_tensor = torch.from_numpy(trans).to(device=device, dtype=torch.float32)
    betas_tensor = torch.from_numpy(betas).to(device=device, dtype=torch.float32)
    joints_chunks: List[np.ndarray] = []
    with torch.no_grad():
        for start in range(0, pose_local_axis_angle.shape[0], batch_size):
            end = min(start + batch_size, pose_local_axis_angle.shape[0])
            out = body_model(
                pose_body=pose_tensor[start:end, 1:22].reshape(end - start, 63),
                pose_hand=pose_tensor[start:end, 22:].reshape(end - start, 90),
                betas=betas_tensor[start:end],
                root_orient=pose_tensor[start:end, 0],
                trans=trans_tensor[start:end],
            )
            joints = getattr(out, "Jtr", None)
            if joints is None:
                joints = getattr(out, "joints", None)
            if joints is None:
                raise AttributeError("SMPL-H output does not contain Jtr/joints.")
            # Keep the full SMPL-H joints here: the IMUHOI GT fields use the
            # first 22 joints, while the realtime racket anchor uses hand
            # metacarpal joints beyond that range.
            joints_chunks.append(joints.detach().cpu().numpy().astype(np.float32))
    return np.concatenate(joints_chunks, axis=0), local_rotations, global_rotations


def _pressure_active(
    target_time: np.ndarray,
    pressure_time: np.ndarray,
    pressure_peak: np.ndarray,
    threshold_g: float,
    timeout_s: float,
) -> np.ndarray:
    active = np.zeros(target_time.shape[0], dtype=bool)
    if pressure_time.size == 0:
        return active
    indices = np.searchsorted(pressure_time, target_time, side="right") - 1
    valid = indices >= 0
    valid_indices = np.maximum(indices, 0)
    age = target_time - pressure_time[valid_indices]
    valid &= age >= 0.0
    valid &= age <= timeout_s
    active[valid] = pressure_peak[valid_indices[valid]] >= threshold_g
    return active


def _right_palm_position(joints: np.ndarray) -> np.ndarray:
    # Same stable anchor used by capture_xsens_mvn_smplh_realtime.py.
    return joints[:, [21, 37, 40, 43, 46], :].mean(axis=1).astype(np.float32)


def _build_object_translation(
    palm_position: np.ndarray,
    active: np.ndarray,
    mode: str,
    initial_position: Optional[Sequence[float]],
) -> np.ndarray:
    if initial_position is None:
        initial = palm_position[0].copy()
    else:
        initial = np.asarray(initial_position, dtype=np.float32)
    if mode == "zero":
        initial = np.zeros(3, dtype=np.float32)

    result = np.repeat(initial[None, :], palm_position.shape[0], axis=0)
    if mode == "constant" or mode == "zero":
        return result
    last = initial.copy()
    for index, is_active in enumerate(active):
        if bool(is_active):
            last = palm_position[index]
        result[index] = last
    return result.astype(np.float32)


def _load_object_points(path: Optional[Path], sample_count: int) -> Tuple[np.ndarray, float, str]:
    if path is None or not path.exists():
        return np.zeros((sample_count, 3), dtype=np.float32), 1.0, ""
    vertices: List[List[float]] = []
    with path.open("r", encoding="utf-8", errors="ignore") as fp:
        for line in fp:
            if line.startswith("v "):
                fields = line.split()
                if len(fields) >= 4:
                    try:
                        vertices.append([float(fields[1]), float(fields[2]), float(fields[3])])
                    except ValueError:
                        pass
    if not vertices:
        return np.zeros((sample_count, 3), dtype=np.float32), 1.0, str(path.resolve())
    # Racket.obj documents centimetres; IMUHOI uses metres.
    points = np.asarray(vertices, dtype=np.float32) * 0.01
    points -= points.mean(axis=0, keepdims=True)
    if points.shape[0] >= sample_count:
        indices = np.linspace(0, points.shape[0] - 1, sample_count).astype(np.int64)
        points = points[indices]
    else:
        points = np.concatenate(
            [points, np.repeat(points[-1:], sample_count - points.shape[0], axis=0)], axis=0
        )
    return points.astype(np.float32), 0.01, str(path.resolve())


def _make_target_time(xsens_time: np.ndarray, object_time: np.ndarray, fps: float) -> np.ndarray:
    start = max(float(xsens_time[0]), float(object_time[0]))
    end = min(float(xsens_time[-1]), float(object_time[-1]))
    if end <= start:
        raise ValueError(
            f"Xsens/object streams do not overlap: Xsens [{xsens_time[0]}, {xsens_time[-1]}], "
            f"object [{object_time[0]}, {object_time[-1]}]"
        )
    count = int(np.floor((end - start) * fps)) + 1
    return start + np.arange(count, dtype=np.float64) / fps


def convert_sequence(
    source_dir: Path,
    output_path: Path,
    body_model,
    body_model_path: Path,
    device: torch.device,
    batch_size: int,
    target_fps: float,
    imuhoi_fps: float,
    pressure_threshold_g: float,
    pressure_timeout_s: float,
    object_gravity_calibration_s: float,
    object_position_mode: str,
    object_initial_position: Optional[Sequence[float]],
    object_points: np.ndarray,
    object_mesh_path: str,
    object_mesh_scale: float,
    sensor_pos_indices: Sequence[int],
    sensor_rot_indices: Sequence[int],
    build_human_imu,
) -> None:
    xsens = _load_xsens_pt(source_dir / "xsens_mvn_udp/xsens_mvn_smplh_realtime.pt")
    object_imu = _load_object_imu_csv(source_dir / "dual_sensor/imu.csv")
    pressure = _load_pressure_csv(source_dir / "dual_sensor/pressure.csv")
    target_time = _make_target_time(xsens["time_s"], object_imu["time_s"], target_fps)

    pose_source = xsens["pose"].reshape(xsens["pose"].shape[0], 52, 3)
    pose_target = _resample_rotvec(xsens["time_s"], pose_source, target_time)
    trans_target = _resample_linear(xsens["time_s"], xsens["trans"], target_time)
    betas_target = np.repeat(xsens["betas"][:1], target_time.size, axis=0)

    joints_full, local_rotations, global_rotations = _forward_smplh(
        body_model,
        pose_target,
        trans_target,
        betas_target,
        device,
        batch_size,
    )
    joints = joints_full[:, :22]
    human_imu = build_human_imu(
        torch.from_numpy(joints),
        torch.from_numpy(global_rotations),
        sensor_pos_indices,
        sensor_rot_indices,
        float(imuhoi_fps),
    ).cpu().float()

    object_rot_csv = _quat_wxyz_to_matrix(object_imu["quat_wxyz"])
    (
        object_rot_source,
        object_linear_acc_source,
        object_gravity_g,
        object_frame_correction_deg,
        object_gravity_std_g,
    ) = _calibrate_object_imu_to_human_frame(
        object_imu["time_s"],
        object_rot_csv,
        object_imu["acc_human_g"],
        object_gravity_calibration_s,
    )
    object_rot_target = _resample_matrix(object_imu["time_s"], object_rot_source, target_time)
    object_acc_target = _resample_linear(
        object_imu["time_s"], object_linear_acc_source, target_time
    ).astype(np.float32)
    from pytorch3d.transforms import matrix_to_rotation_6d

    # Object features stay in the calibrated SMPL world frame.  Do not apply
    # another first-frame normalization here: doing so would erase the fixed
    # racket-to-human mounting rotation saved by the realtime capture and make
    # obj_imu orientation inconsistent with obj_rot.
    object_rot6d = matrix_to_rotation_6d(torch.from_numpy(object_rot_target)).cpu().numpy()
    object_imu_features = np.concatenate([object_acc_target, object_rot6d], axis=-1).astype(np.float32)
    print(
        f"[OBJECT_IMU] {source_dir.name} frame_correction={object_frame_correction_deg:.6f}deg "
        f"gravity_g={object_gravity_g.tolist()} std_g={object_gravity_std_g.tolist()}"
    )

    active = _pressure_active(
        target_time,
        pressure["time_s"],
        pressure["peak_g"],
        pressure_threshold_g,
        pressure_timeout_s,
    )
    palm_position = _right_palm_position(joints_full)
    if object_initial_position is None:
        initial_object_position = DEFAULT_OBJECT_INITIAL_POSITION.copy()
    else:
        initial_object_position = np.asarray(object_initial_position, dtype=np.float32)
    object_translation_offset = np.zeros(3, dtype=np.float32)
    object_velocity_target = None
    if object_position_mode == "imu_integrated":
        object_position_source, object_velocity_source = _integrate_acceleration_source(
            object_imu["time_s"],
            object_linear_acc_source,
            initial_object_position,
            (0.0, 0.0, 0.0),
        )
        object_translation = _resample_linear(
            object_imu["time_s"], object_position_source, target_time
        )
        object_velocity_target = _resample_linear(
            object_imu["time_s"], object_velocity_source, target_time
        )
        # The Xsens/object overlap can begin after the first TB100 sample.
        # Re-anchor the sampled trajectory without changing its displacement or
        # velocity, so obj_trans_init is exactly the requested initial point.
        object_translation_offset = initial_object_position - object_translation[0]
        object_translation = object_translation + object_translation_offset[None, :]
    else:
        object_translation = _build_object_translation(
            palm_position,
            active,
            object_position_mode,
            object_initial_position,
        )

    joints_tensor = torch.from_numpy(joints)
    # Keep foot labels compatible with IMUHOI's preprocess.py implementation.
    from process.preprocess import compute_foot_contact_labels  # type: ignore

    lfoot_contact, rfoot_contact = compute_foot_contact_labels(joints_tensor)
    rotation_local_6d = matrix_to_rotation_6d(
        torch.from_numpy(local_rotations[:, :22])
    ).reshape(target_time.size, 132)
    pose_body = pose_target[:, 1:22].reshape(target_time.size, 63)
    pose_66 = np.concatenate([pose_target[:, 0], pose_body], axis=1).astype(np.float32)

    hand_contact = torch.from_numpy(active)
    obj_rotation_tensor = torch.from_numpy(object_rot_target)
    data = {
        "seq_name": source_dir.name,
        "dataset": "badminton_realtime_timeline_sync",
        "subject_id": "xsens",
        "gender": "neutral",
        "source_frame_rate": float(xsens["source_fps"]),
        "mocap_frame_rate": float(target_fps),
        "frame_rate": float(imuhoi_fps),
        "host_wall_ts_s": torch.from_numpy(target_time),
        "rotation_local_full_gt_list": rotation_local_6d.float(),
        "position_global_full_gt_world": joints_tensor.float(),
        "rotation_global": torch.from_numpy(global_rotations).float(),
        "trans": torch.from_numpy(trans_target).float(),
        "pose": torch.from_numpy(pose_66).float(),
        "betas": torch.from_numpy(betas_target).float(),
        # These are kinematically synthesized from Xsens, not six physical IMUs.
        "human_imu_real": human_imu,
        "human_imu_source": "Xsens SMPL-H kinematic synthesis at IMUHOI sensor joints",
        # This is the physical TB100 stream after the realtime coordinate correction.
        "obj_imu_real": torch.from_numpy(object_imu_features).float(),
        "obj_imu_source": (
            "dual_sensor/imu.csv (TB100 calibrated SMPL Y-up human/world frame; "
            "initial gravity removed)"
        ),
        "obj_imu_coordinate_system": "SMPL Y-up right-handed human/world frame",
        "obj_imu_orientation_normalization": (
            "absolute calibrated racket orientation; no extra first-frame/root normalization"
        ),
        "obj_imu_acceleration_unit": "m/s^2",
        "obj_imu_acceleration_type": "linear acceleration (initial stationary gravity/bias removed)",
        "obj_imu_gravity_g": torch.from_numpy(object_gravity_g).float(),
        "obj_imu_gravity_calibration_s": float(object_gravity_calibration_s),
        "obj_imu_gravity_calibration_std_g": torch.from_numpy(object_gravity_std_g).float(),
        "obj_imu_frame_correction_deg": float(object_frame_correction_deg),
        "obj_imu_racket_init_to_human": torch.from_numpy(RACKET_INIT_TO_HUMAN).float(),
        "has_object": True,
        "obj_name": object_mesh_path or "badminton_racket",
        "obj_mesh_path": object_mesh_path,
        "obj_scale": torch.full((target_time.size,), float(object_mesh_scale)),
        "obj_trans": torch.from_numpy(object_translation).float(),
        "obj_com_pos": torch.from_numpy(object_translation).float(),
        "obj_rot": obj_rotation_tensor.float(),
        "obj_contact": hand_contact.clone(),
        "obj_contact_raw": hand_contact.clone(),
        "lhand_contact": torch.zeros_like(hand_contact),
        "lhand_contact_raw": torch.zeros_like(hand_contact),
        "rhand_contact": hand_contact.clone(),
        "rhand_contact_raw": hand_contact.clone(),
        "lfoot_contact": lfoot_contact.float(),
        "rfoot_contact": rfoot_contact.float(),
        "obj_points_canonical": torch.from_numpy(object_points).float(),
        "obj_points_sample_count": int(object_points.shape[0]),
        "contact_source": "pressure peak threshold, assigned to right hand",
        "pressure_threshold_g": float(pressure_threshold_g),
        "pressure_timeout_s": float(pressure_timeout_s),
        "object_translation_source": object_position_mode,
        "object_translation_is_ground_truth": False,
        "obj_trans_init": torch.from_numpy(object_translation[0]).float(),
        "obj_translation_acceleration_source": (
            "obj_imu_real[:, :3] TB100 linear acceleration"
            if object_position_mode == "imu_integrated"
            else "not used"
        ),
        "obj_translation_acceleration_unit": "m/s^2",
        "obj_translation_initial_velocity_assumption": torch.zeros(3),
        "obj_translation_offset": torch.from_numpy(object_translation_offset).float(),
        "source_files": {
            "xsens_pt": str((source_dir / "xsens_mvn_udp/xsens_mvn_smplh_realtime.pt").resolve()),
            "object_imu_csv": str((source_dir / "dual_sensor/imu.csv").resolve()),
        "pressure_csv": str((source_dir / "dual_sensor/pressure.csv").resolve()),
        },
    }
    if object_velocity_target is not None:
        data["obj_vel_integrated"] = torch.from_numpy(object_velocity_target).float()
        data["obj_translation_integration_method"] = (
            "native TB100 timestamps, trapezoidal double integration, then linear resampling to 30 Hz; "
            "no drift correction"
        )
    else:
        data["obj_translation_integration_method"] = "not integrated"
    output_path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(data, output_path)
    print(
        f"[SAVE] {output_path} | frames={target_time.size} | "
        f"human_imu={tuple(human_imu.shape)} obj_imu={tuple(object_imu_features.shape)} | "
        f"pressure_contact={int(active.sum())}"
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sequence",
        nargs="+",
        default=list(DEFAULT_SEQUENCES),
        help="Realtime sequence directory names under --input-root.",
    )
    parser.add_argument("--input-root", type=Path, default=PROJECT_ROOT / "output/realtime_timeline_sync")
    parser.add_argument("--output-dir", type=Path, default=PROJECT_ROOT / "output/imuhoi_realtime")
    parser.add_argument("--body-model", type=Path, default=DEFAULT_BODY_MODEL)
    parser.add_argument("--imuhoi-root", type=Path, default=DEFAULT_IMUHOI_ROOT)
    parser.add_argument("--object-mesh", type=Path, default=DEFAULT_OBJECT_MESH)
    parser.add_argument("--object-points", type=int, default=256)
    parser.add_argument("--device", choices=("cpu", "cuda", "auto"), default="cpu")
    parser.add_argument("--batch-size", type=int, default=512)
    parser.add_argument("--target-fps", type=float, default=TARGET_FPS)
    parser.add_argument("--pressure-threshold-g", type=float, default=PRESSURE_THRESHOLD_G)
    parser.add_argument("--pressure-timeout-s", type=float, default=PRESSURE_TIMEOUT_S)
    parser.add_argument(
        "--object-gravity-calibration-s",
        type=float,
        default=OBJECT_GRAVITY_CALIBRATION_S,
        help="Initial stationary TB100 interval used to estimate gravity/bias.",
    )
    parser.add_argument(
        "--object-position-mode",
        choices=("imu_integrated", "right_palm", "constant", "zero"),
        default="imu_integrated",
        help="Object translation source; imu_integrated uses native-rate TB100 acceleration.",
    )
    parser.add_argument(
        "--object-initial-position",
        type=float,
        nargs=3,
        default=DEFAULT_OBJECT_INITIAL_POSITION.tolist(),
        metavar=("X", "Y", "Z"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.target_fps <= 0.0:
        raise SystemExit("--target-fps must be positive")
    if args.batch_size <= 0:
        raise SystemExit("--batch-size must be positive")
    if args.object_gravity_calibration_s <= 0.0:
        raise SystemExit("--object-gravity-calibration-s must be positive")
    if not args.imuhoi_root.exists():
        raise FileNotFoundError(f"IMUHOI repository not found: {args.imuhoi_root}")
    if not args.body_model.exists():
        raise FileNotFoundError(f"SMPL-H body model not found: {args.body_model}")

    imuhoi_fps, sensor_pos_indices, sensor_rot_indices, build_human_imu = _import_imuhoi_helpers(
        args.imuhoi_root
    )
    if not np.isclose(args.target_fps, imuhoi_fps):
        raise SystemExit(
            f"--target-fps must match IMUHOI FRAME_RATE ({imuhoi_fps:g}); "
            f"got {args.target_fps:g}."
        )
    device = torch.device(
        "cuda" if args.device == "auto" and torch.cuda.is_available() else args.device
    )
    if args.device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA requested but unavailable.")
    print(f"[CONFIG] device={device} target_fps={args.target_fps} imuhoi_fps={imuhoi_fps}")
    print(f"[CONFIG] body_model={args.body_model}")
    print(f"[CONFIG] sensor_pos_indices={sensor_pos_indices} sensor_rot_indices={sensor_rot_indices}")

    from human_body_prior.body_model.body_model import BodyModel
    from xsens_mvn_csv_to_smplh import instantiate_body_model

    model = instantiate_body_model(BodyModel, args.body_model, 16).to(device).eval()
    for parameter in model.parameters():
        parameter.requires_grad_(False)

    object_points, object_mesh_scale, object_mesh_path = _load_object_points(
        args.object_mesh,
        max(1, args.object_points),
    )
    for sequence_name in args.sequence:
        source_dir = args.input_root / sequence_name
        if not source_dir.exists():
            raise FileNotFoundError(f"Realtime sequence directory not found: {source_dir}")
        output_path = args.output_dir / f"{sequence_name}.pt"
        convert_sequence(
            source_dir=source_dir,
            output_path=output_path,
            body_model=model,
            body_model_path=args.body_model,
            device=device,
            batch_size=args.batch_size,
            target_fps=args.target_fps,
            imuhoi_fps=imuhoi_fps,
            pressure_threshold_g=args.pressure_threshold_g,
            pressure_timeout_s=args.pressure_timeout_s,
            object_gravity_calibration_s=args.object_gravity_calibration_s,
            object_position_mode=args.object_position_mode,
            object_initial_position=args.object_initial_position,
            object_points=object_points,
            object_mesh_path=object_mesh_path,
            object_mesh_scale=object_mesh_scale,
            sensor_pos_indices=sensor_pos_indices,
            sensor_rot_indices=sensor_rot_indices,
            build_human_imu=build_human_imu,
        )


if __name__ == "__main__":
    main()
