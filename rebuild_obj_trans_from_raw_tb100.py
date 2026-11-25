#!/usr/bin/env python3
"""Rebuild existing IMUHOI object trajectories from native-rate TB100 data."""

from __future__ import annotations

import argparse
import hashlib
import os
import tempfile
from pathlib import Path

import numpy as np
import torch

from convert_realtime_timeline_to_imuhoi import (
    _calibrate_object_imu_to_human_frame,
    _integrate_acceleration_source,
    _load_object_imu_csv,
    _quat_wxyz_to_matrix,
    _resample_linear,
)


def _sha256_tensor(tensor: torch.Tensor) -> str:
    array = tensor.detach().cpu().contiguous().numpy()
    return hashlib.sha256(array.tobytes()).hexdigest()


def _atomic_save(data: dict, output: Path) -> None:
    output.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary_name = tempfile.mkstemp(
        prefix=f".{output.name}.", suffix=".tmp", dir=str(output.parent)
    )
    os.close(fd)
    temporary = Path(temporary_name)
    try:
        torch.save(data, temporary)
        temporary.replace(output)
    finally:
        if temporary.exists():
            temporary.unlink()


def _process(path: Path, initial_position: np.ndarray) -> None:
    data = torch.load(path, map_location="cpu")
    if not isinstance(data, dict):
        raise ValueError(f"{path} does not contain a dictionary.")
    target_time_t = data.get("host_wall_ts_s")
    obj_imu = data.get("obj_imu_real")
    source_files = data.get("source_files")
    if not isinstance(target_time_t, torch.Tensor) or target_time_t.ndim != 1:
        raise ValueError(f"{path}: host_wall_ts_s must have shape [T].")
    if not isinstance(obj_imu, torch.Tensor) or obj_imu.ndim != 2 or obj_imu.shape[1] != 9:
        raise ValueError(f"{path}: obj_imu_real must have shape [T,9].")
    if not isinstance(source_files, dict) or not source_files.get("object_imu_csv"):
        raise ValueError(f"{path}: source_files.object_imu_csv is missing.")

    target_time = target_time_t.detach().cpu().numpy().astype(np.float64)
    if not np.all(np.diff(target_time) > 0.0):
        raise ValueError(f"{path}: target time must be strictly increasing.")
    csv_path = Path(source_files["object_imu_csv"])
    object_imu = _load_object_imu_csv(csv_path)
    object_rot_csv = _quat_wxyz_to_matrix(object_imu["quat_wxyz"])
    _, acceleration_source, gravity_g, _, gravity_std_g = _calibrate_object_imu_to_human_frame(
        object_imu["time_s"],
        object_rot_csv,
        object_imu["acc_human_g"],
        float(data.get("obj_imu_gravity_calibration_s", 2.0)),
    )
    if target_time[0] < object_imu["time_s"][0] or target_time[-1] > object_imu["time_s"][-1]:
        raise ValueError(
            f"{path}: target time [{target_time[0]}, {target_time[-1]}] is outside TB100 "
            f"[{object_imu['time_s'][0]}, {object_imu['time_s'][-1]}]."
        )

    position_source, velocity_source = _integrate_acceleration_source(
        object_imu["time_s"],
        acceleration_source,
        initial_position,
        (0.0, 0.0, 0.0),
    )
    position_target = _resample_linear(object_imu["time_s"], position_source, target_time)
    velocity_target = _resample_linear(object_imu["time_s"], velocity_source, target_time)
    acceleration_target = _resample_linear(
        object_imu["time_s"], acceleration_source, target_time
    )
    translation_offset = initial_position - position_target[0]
    position_target = position_target + translation_offset[None, :]

    updated_imu = obj_imu.clone()
    updated_imu[:, :3] = torch.from_numpy(acceleration_target).to(dtype=updated_imu.dtype)
    data["obj_imu_real"] = updated_imu
    data["obj_trans"] = torch.from_numpy(position_target).float()
    data["obj_com_pos"] = data["obj_trans"].clone()
    data["obj_trans_init"] = torch.from_numpy(initial_position).float()
    data["obj_vel_integrated"] = torch.from_numpy(velocity_target).float()
    data["obj_vel_init"] = torch.zeros(3)
    data["object_translation_source"] = "imu_integrated"
    data["object_translation_is_ground_truth"] = False
    data["obj_translation_acceleration_source"] = "obj_imu_real[:, :3] TB100 linear acceleration"
    data["obj_translation_acceleration_unit"] = "m/s^2"
    data["obj_translation_initial_velocity_assumption"] = torch.zeros(3)
    data["obj_translation_offset"] = torch.from_numpy(translation_offset).float()
    data["obj_translation_integration_method"] = (
        "native TB100 timestamps, trapezoidal double integration, then linear resampling to 30 Hz; "
        "no drift correction"
    )
    data["obj_translation_acceleration_sha256"] = _sha256_tensor(updated_imu[:, :3])
    data["obj_translation_raw_sample_count"] = int(object_imu["time_s"].size)
    data["obj_translation_raw_median_fps"] = float(
        1.0 / np.median(np.diff(object_imu["time_s"]))
    )
    data["obj_imu_gravity_g"] = torch.from_numpy(gravity_g).float()
    data["obj_imu_gravity_calibration_std_g"] = torch.from_numpy(gravity_std_g).float()
    data["obj_translation_net_displacement_m"] = data["obj_trans"][-1] - data["obj_trans"][0]
    data["obj_translation_end_velocity_mps"] = data["obj_vel_integrated"][-1].clone()

    _atomic_save(data, path)
    print(
        f"[SAVE] {path} T={len(target_time)} raw_samples={object_imu['time_s'].size} "
        f"raw_median_fps={data['obj_translation_raw_median_fps']:.3f} "
        f"end_pos={data['obj_trans'][-1].tolist()}"
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path)
    parser.add_argument(
        "--obj-trans-init",
        type=float,
        nargs=3,
        default=(0.0, 0.0, 0.3),
        metavar=("X", "Y", "Z"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    initial_position = np.asarray(args.obj_trans_init, dtype=np.float32)
    for path in args.paths:
        if not path.is_file():
            raise FileNotFoundError(f"PT not found: {path}")
        _process(path, initial_position)


if __name__ == "__main__":
    main()
