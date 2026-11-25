#!/usr/bin/env python3
"""Crop an already prepared IMUHOI PT and re-anchor object translation."""

from __future__ import annotations

import argparse
import hashlib
import os
import tempfile
from pathlib import Path
from typing import Any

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


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--start", type=int, required=True, help="Original zero-based first frame, inclusive.")
    parser.add_argument("--end", type=int, required=True, help="Original zero-based last frame, inclusive.")
    parser.add_argument("--output", type=Path, default=None, help="Defaults to atomic in-place replacement.")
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
        raise ValueError(
            f"Metadata range [{old_start},{old_end}] does not match T={frame_count}."
        )
    if args.start < old_start or args.end > old_end or args.end < args.start:
        raise ValueError(
            f"Requested range [{args.start},{args.end}] is outside [{old_start},{old_end}]."
        )

    local_start = args.start - old_start
    local_stop = args.end - old_start + 1
    result = {
        key: _slice_time_value(value, local_start, local_stop, frame_count)
        for key, value in source.items()
    }

    obj_trans = result.get("obj_trans")
    if not isinstance(obj_trans, torch.Tensor) or obj_trans.shape[-1] != 3:
        raise ValueError("obj_trans must have shape [T,3].")
    target_init = torch.tensor(args.obj_trans_init, dtype=obj_trans.dtype)
    translation_offset = target_init - obj_trans[0]
    result["obj_trans"] = obj_trans + translation_offset
    if isinstance(result.get("obj_com_pos"), torch.Tensor):
        result["obj_com_pos"] = result["obj_com_pos"] + translation_offset
    result["obj_trans_init"] = target_init.clone()

    obj_imu = result.get("obj_imu_real")
    if isinstance(obj_imu, torch.Tensor) and obj_imu.ndim == 2 and obj_imu.shape[1] >= 3:
        result["obj_translation_acceleration_sha256"] = _sha256_tensor(obj_imu[:, :3])

    result["seq_name"] = f"{source.get('seq_name', args.input.stem).split('_f')[0]}_f{args.start}_{args.end}"
    result["source_frame_range_zero_based_inclusive"] = torch.tensor(
        [args.start, args.end], dtype=torch.int64
    )
    result["source_cropped_from_pt"] = str(args.input.resolve())
    result["obj_translation_offset"] = translation_offset.clone()
    result["obj_translation_net_displacement_m"] = result["obj_trans"][-1] - result["obj_trans"][0]
    if isinstance(result.get("obj_vel_integrated"), torch.Tensor):
        result["obj_translation_end_velocity_mps"] = result["obj_vel_integrated"][-1].clone()

    output = args.output if args.output is not None else args.input
    _atomic_save(result, output)
    print(f"[SAVE] {output.resolve()}")
    print(f"[FRAMES] source=[{args.start},{args.end}] output={local_stop-local_start}")
    print(f"[OBJ_TRANS_INIT] {result['obj_trans'][0].tolist()}")
    print(f"[OBJ_TRANS_LAST] {result['obj_trans'][-1].tolist()}")


if __name__ == "__main__":
    main()
