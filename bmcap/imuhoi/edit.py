"""Slice / crop prepared IMUHOI sequences and re-anchor the racket translation."""

from __future__ import annotations

import hashlib
import os
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

import numpy as np
import torch


def _slice_time_value(value: Any, start: int, stop: int, frame_count: int) -> Any:
    if isinstance(value, torch.Tensor) and value.ndim > 0 and value.shape[0] == frame_count:
        return value[start:stop].clone()
    if isinstance(value, np.ndarray) and value.ndim > 0 and value.shape[0] == frame_count:
        return value[start:stop].copy()
    return value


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


NOMINAL_MESH_TO_SENSOR = torch.tensor(
    [
        [0.0, 0.0, -1.0],
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
    ],
    dtype=torch.float32,
)
MESH_HANDLE_TO_HEAD = torch.tensor([-1.0, 0.0, 0.0], dtype=torch.float32)
TARGET_INITIAL_HANDLE_TO_HEAD = torch.tensor([-1.0, 0.0, 0.0], dtype=torch.float32)


def _minimal_rotation_between(source: torch.Tensor, target: torch.Tensor) -> torch.Tensor:
    """Return the smallest active rotation mapping one unit vector to another."""
    source = source / source.norm().clamp_min(1e-8)
    target = target / target.norm().clamp_min(1e-8)
    cross = torch.linalg.cross(source, target)
    cosine = torch.dot(source, target).clamp(-1.0, 1.0)
    sine = cross.norm()
    eye = torch.eye(3, dtype=source.dtype, device=source.device)
    if float(sine) < 1e-7:
        if float(cosine) > 0.0:
            return eye
        basis = torch.tensor([0.0, 1.0, 0.0], dtype=source.dtype, device=source.device)
        if abs(float(torch.dot(source, basis))) > 0.9:
            basis = torch.tensor([0.0, 0.0, 1.0], dtype=source.dtype, device=source.device)
        axis = torch.linalg.cross(source, basis)
        axis = axis / axis.norm().clamp_min(1e-8)
        return 2.0 * torch.outer(axis, axis) - eye
    x, y, z = cross
    skew = torch.stack(
        (
            torch.stack((x.new_zeros(()), -z, y)),
            torch.stack((z, x.new_zeros(()), -x)),
            torch.stack((-y, x, x.new_zeros(()))),
        )
    )
    return eye + skew + skew @ skew * ((1.0 - cosine) / (sine * sine))


def _load_sequence(input_path: Path) -> dict:
    if not input_path.is_file():
        raise FileNotFoundError(f"Input PT not found: {input_path}")
    source = torch.load(input_path, map_location="cpu")
    if not isinstance(source, dict):
        raise ValueError("Input PT must contain a dictionary.")
    return source


def _reanchor_obj_trans(result: dict, obj_trans_init: Sequence[float]) -> torch.Tensor:
    """Shift obj_trans (and obj_com_pos) so the first frame sits at obj_trans_init; return the offset."""
    obj_trans = result.get("obj_trans")
    if not isinstance(obj_trans, torch.Tensor) or obj_trans.shape[-1] != 3:
        raise ValueError("obj_trans must have shape [T,3].")
    target_init = torch.tensor(obj_trans_init, dtype=obj_trans.dtype)
    translation_offset = target_init - obj_trans[0]
    result["obj_trans"] = obj_trans + translation_offset
    if isinstance(result.get("obj_com_pos"), torch.Tensor):
        result["obj_com_pos"] = result["obj_com_pos"] + translation_offset
    result["obj_trans_init"] = target_init.clone()
    return translation_offset


def slice_and_calibrate_sequence(
    input_path: Path,
    start: int,
    end: int,
    output: Optional[Path] = None,
    obj_trans_init: Sequence[float] = (0.0, 0.0, 0.3),
) -> Path:
    """Slice a freshly converted sequence to [start, end] (inclusive) and attach the racket-mesh calibration.

    Defaults to writing ``<input>_f<start>_<end>.pt`` next to the input.
    """
    from pytorch3d.transforms import matrix_to_rotation_6d

    source = _load_sequence(input_path)
    if not isinstance(source.get("host_wall_ts_s"), torch.Tensor):
        raise ValueError("Input PT is missing tensor field host_wall_ts_s.")

    frame_count = int(source["host_wall_ts_s"].shape[0])
    if start < 0 or end < start or end >= frame_count:
        raise ValueError(f"Invalid inclusive frame range [{start}, {end}] for T={frame_count}.")
    stop = end + 1
    result = {key: _slice_time_value(value, start, stop, frame_count) for key, value in source.items()}

    obj_rot_sensor = result.get("obj_rot")
    obj_imu = result.get("obj_imu_real")
    if not isinstance(obj_rot_sensor, torch.Tensor) or obj_rot_sensor.shape[-2:] != (3, 3):
        raise ValueError("obj_rot must have shape [T,3,3].")
    if not isinstance(obj_imu, torch.Tensor) or obj_imu.shape[-1] != 9:
        raise ValueError("obj_imu_real must have shape [T,9].")

    nominal_extrinsic = NOMINAL_MESH_TO_SENSOR.to(dtype=obj_rot_sensor.dtype)
    handle_axis = MESH_HANDLE_TO_HEAD.to(dtype=obj_rot_sensor.dtype)
    target_axis = TARGET_INITIAL_HANDLE_TO_HEAD.to(dtype=obj_rot_sensor.dtype)
    nominal_first_rot = obj_rot_sensor[0] @ nominal_extrinsic
    nominal_first_direction = nominal_first_rot @ handle_axis
    initial_axis_correction = _minimal_rotation_between(nominal_first_direction, target_axis)
    target_first_rot = initial_axis_correction @ nominal_first_rot
    # Solve R_sensor(0) @ R_mesh_to_sensor = R_object_target(0).  This keeps the
    # correction on the local/object side, so world-frame acceleration remains
    # in the same SMPL coordinate system.
    mesh_to_sensor = obj_rot_sensor[0].transpose(-1, -2) @ target_first_rot
    obj_rot_mesh = torch.matmul(obj_rot_sensor, mesh_to_sensor)
    obj_imu = obj_imu.clone()
    obj_imu[:, 3:] = matrix_to_rotation_6d(obj_rot_mesh)
    result["obj_rot"] = obj_rot_mesh
    result["obj_imu_real"] = obj_imu

    translation_offset = _reanchor_obj_trans(result, obj_trans_init)

    old_name = str(source.get("seq_name", input_path.stem))
    result["seq_name"] = f"{old_name}_f{start}_{end}"
    result["source_sequence_path"] = str(input_path.resolve())
    result["source_frame_range_zero_based_inclusive"] = torch.tensor([start, end], dtype=torch.int64)
    result["source_frame_count"] = frame_count
    result["obj_mesh_to_sensor_rotation"] = mesh_to_sensor.clone()
    result["obj_mesh_to_sensor_nominal_rotation"] = nominal_extrinsic.clone()
    result["obj_initial_axis_correction_world"] = initial_axis_correction.clone()
    result["obj_mesh_native_handle_to_head"] = MESH_HANDLE_TO_HEAD.clone()
    result["obj_initial_handle_to_head_target_world"] = TARGET_INITIAL_HANDLE_TO_HEAD.clone()
    result["obj_translation_offset"] = translation_offset.clone()
    result["obj_imu_orientation_normalization"] = (
        "absolute calibrated racket-mesh orientation in SMPL Y-up world frame; "
        "sensor orientation right-multiplied by fixed mesh-to-sensor extrinsic"
    )

    if output is None:
        output = input_path.with_name(f"{input_path.stem}_f{start}_{end}.pt")
    output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(result, output)

    first_direction = obj_rot_mesh[0] @ MESH_HANDLE_TO_HEAD.to(obj_rot_mesh)
    correction_cos = ((torch.trace(initial_axis_correction) - 1.0) / 2.0).clamp(-1.0, 1.0)
    correction_deg = torch.rad2deg(torch.acos(correction_cos))
    print(f"[SAVE] {output.resolve()}")
    print(f"[FRAMES] source={frame_count} range=[{start},{end}] output={stop-start}")
    print(f"[OBJ_TRANS_INIT] {result['obj_trans'][0].tolist()}")
    print(f"[FIRST_HANDLE_TO_HEAD] {first_direction.tolist()}")
    print(f"[INITIAL_AXIS_CORRECTION] {float(correction_deg):.6f}deg")
    return output


def crop_prepared_sequence(
    input_path: Path,
    start: int,
    end: int,
    output: Optional[Path] = None,
    obj_trans_init: Sequence[float] = (0.0, 0.0, 0.3),
) -> Path:
    """Re-crop an already sliced sequence; start/end are frame numbers of the ORIGINAL recording.

    Defaults to an atomic in-place replacement of the input file.
    """
    source = _load_sequence(input_path)
    host_time = source.get("host_wall_ts_s")
    if not isinstance(host_time, torch.Tensor) or host_time.ndim != 1:
        raise ValueError("Input PT is missing host_wall_ts_s [T].")
    frame_count = int(host_time.shape[0])

    old_range = source.get("source_frame_range_zero_based_inclusive")
    if isinstance(old_range, torch.Tensor) and old_range.numel() == 2:
        old_start = int(old_range.reshape(-1)[0].item())
        old_end = int(old_range.reshape(-1)[1].item())
    else:
        old_start, old_end = 0, frame_count - 1
    if old_end - old_start + 1 != frame_count:
        raise ValueError(f"Metadata range [{old_start},{old_end}] does not match T={frame_count}.")
    if start < old_start or end > old_end or end < start:
        raise ValueError(f"Requested range [{start},{end}] is outside [{old_start},{old_end}].")

    local_start = start - old_start
    local_stop = end - old_start + 1
    result = {
        key: _slice_time_value(value, local_start, local_stop, frame_count)
        for key, value in source.items()
    }

    translation_offset = _reanchor_obj_trans(result, obj_trans_init)

    obj_imu = result.get("obj_imu_real")
    if isinstance(obj_imu, torch.Tensor) and obj_imu.ndim == 2 and obj_imu.shape[1] >= 3:
        result["obj_translation_acceleration_sha256"] = _sha256_tensor(obj_imu[:, :3])

    result["seq_name"] = f"{source.get('seq_name', input_path.stem).split('_f')[0]}_f{start}_{end}"
    result["source_frame_range_zero_based_inclusive"] = torch.tensor([start, end], dtype=torch.int64)
    result["source_cropped_from_pt"] = str(input_path.resolve())
    result["obj_translation_offset"] = translation_offset.clone()
    result["obj_translation_net_displacement_m"] = result["obj_trans"][-1] - result["obj_trans"][0]
    if isinstance(result.get("obj_vel_integrated"), torch.Tensor):
        result["obj_translation_end_velocity_mps"] = result["obj_vel_integrated"][-1].clone()

    if output is None:
        output = input_path
    _atomic_save(result, output)
    print(f"[SAVE] {output.resolve()}")
    print(f"[FRAMES] source=[{start},{end}] output={local_stop-local_start}")
    print(f"[OBJ_TRANS_INIT] {result['obj_trans'][0].tolist()}")
    print(f"[OBJ_TRANS_LAST] {result['obj_trans'][-1].tolist()}")
    return output
