#!/usr/bin/env python3
"""Slice an IMUHOI PT and attach a racket-mesh orientation calibration.

The TB100 orientation stored by the realtime converter describes the racket
sensor frame.  The raw Racket.obj mesh already points from handle to head along
its local -X axis, while the realtime sensor convention points from handle to
head along local -Z.  Consequently the mesh-to-sensor extrinsic is a -90 degree
rotation about Y.  The known initial handle-to-head direction then supplies the
remaining small axis correction.  Right-multiplying the resulting extrinsic
changes only the local object-frame convention; it preserves the measured
world motion and leaves the world-frame linear acceleration unchanged.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

import numpy as np
import torch
from pytorch3d.transforms import matrix_to_rotation_6d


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


def _slice_time_value(value: Any, start: int, stop: int, frame_count: int) -> Any:
    if isinstance(value, torch.Tensor) and value.ndim > 0 and value.shape[0] == frame_count:
        return value[start:stop].clone()
    if isinstance(value, np.ndarray) and value.ndim > 0 and value.shape[0] == frame_count:
        return value[start:stop].copy()
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--start", type=int, required=True, help="Zero-based first frame.")
    parser.add_argument(
        "--end",
        type=int,
        required=True,
        help="Zero-based last frame, inclusive.",
    )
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
    if not args.input.is_file():
        raise FileNotFoundError(f"Input PT not found: {args.input}")

    source = torch.load(args.input, map_location="cpu")
    if not isinstance(source, dict):
        raise ValueError("Input PT must contain a dictionary.")
    if not isinstance(source.get("host_wall_ts_s"), torch.Tensor):
        raise ValueError("Input PT is missing tensor field host_wall_ts_s.")

    frame_count = int(source["host_wall_ts_s"].shape[0])
    if args.start < 0 or args.end < args.start or args.end >= frame_count:
        raise ValueError(
            f"Invalid inclusive frame range [{args.start}, {args.end}] for T={frame_count}."
        )
    stop = args.end + 1
    result = {
        key: _slice_time_value(value, args.start, stop, frame_count)
        for key, value in source.items()
    }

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

    obj_trans = result.get("obj_trans")
    if not isinstance(obj_trans, torch.Tensor) or obj_trans.shape[-1] != 3:
        raise ValueError("obj_trans must have shape [T,3].")
    target_init = torch.tensor(args.obj_trans_init, dtype=obj_trans.dtype)
    translation_offset = target_init - obj_trans[0]
    result["obj_trans"] = obj_trans + translation_offset
    if isinstance(result.get("obj_com_pos"), torch.Tensor):
        result["obj_com_pos"] = result["obj_com_pos"] + translation_offset
    result["obj_trans_init"] = target_init.clone()

    old_name = str(source.get("seq_name", args.input.stem))
    result["seq_name"] = f"{old_name}_f{args.start}_{args.end}"
    result["source_sequence_path"] = str(args.input.resolve())
    result["source_frame_range_zero_based_inclusive"] = torch.tensor(
        [args.start, args.end], dtype=torch.int64
    )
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

    output = args.output
    if output is None:
        output = args.input.with_name(f"{args.input.stem}_f{args.start}_{args.end}.pt")
    output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(result, output)

    first_direction = obj_rot_mesh[0] @ MESH_HANDLE_TO_HEAD.to(obj_rot_mesh)
    correction_cos = ((torch.trace(initial_axis_correction) - 1.0) / 2.0).clamp(-1.0, 1.0)
    correction_deg = torch.rad2deg(torch.acos(correction_cos))
    print(f"[SAVE] {output.resolve()}")
    print(f"[FRAMES] source={frame_count} range=[{args.start},{args.end}] output={stop-args.start}")
    print(f"[OBJ_TRANS_INIT] {result['obj_trans'][0].tolist()}")
    print(f"[FIRST_HANDLE_TO_HEAD] {first_direction.tolist()}")
    print(f"[INITIAL_AXIS_CORRECTION] {float(correction_deg):.6f}deg")


if __name__ == "__main__":
    main()
