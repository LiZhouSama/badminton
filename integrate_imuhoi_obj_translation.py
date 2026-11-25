#!/usr/bin/env python3
"""Build IMUHOI object translation by double-integrating its TB100 acceleration."""

from __future__ import annotations

import argparse
import hashlib
import os
import tempfile
from pathlib import Path

import torch


def _sha256_tensor(tensor: torch.Tensor) -> str:
    array = tensor.detach().cpu().contiguous().numpy()
    return hashlib.sha256(array.tobytes()).hexdigest()


def integrate_trapezoidal(
    acceleration: torch.Tensor,
    time_s: torch.Tensor,
    initial_position: torch.Tensor,
    initial_velocity: torch.Tensor,
) -> tuple[torch.Tensor, torch.Tensor]:
    """Integrate world-frame acceleration using the measured timestamps."""
    calc_dtype = torch.float64
    acceleration64 = acceleration.to(dtype=calc_dtype)
    time64 = time_s.to(dtype=calc_dtype)
    velocity = torch.zeros_like(acceleration64)
    position = torch.zeros_like(acceleration64)
    velocity[0] = initial_velocity.to(dtype=calc_dtype)
    position[0] = initial_position.to(dtype=calc_dtype)

    dt = time64[1:] - time64[:-1]
    if not bool(torch.isfinite(dt).all()) or not bool((dt > 0.0).all()):
        raise ValueError("host_wall_ts_s must be finite and strictly increasing.")
    for frame in range(1, acceleration64.shape[0]):
        step = dt[frame - 1]
        velocity[frame] = velocity[frame - 1] + 0.5 * (
            acceleration64[frame - 1] + acceleration64[frame]
        ) * step
        position[frame] = position[frame - 1] + 0.5 * (
            velocity[frame - 1] + velocity[frame]
        ) * step
    return position.to(dtype=acceleration.dtype), velocity.to(dtype=acceleration.dtype)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output PT; defaults to atomic in-place replacement of input.",
    )
    parser.add_argument(
        "--obj-trans-init",
        type=float,
        nargs=3,
        default=(0.0, 0.0, 0.3),
        metavar=("X", "Y", "Z"),
    )
    parser.add_argument(
        "--obj-vel-init",
        type=float,
        nargs=3,
        default=(0.0, 0.0, 0.0),
        metavar=("VX", "VY", "VZ"),
    )
    return parser.parse_args()


def _atomic_torch_save(data: dict, output: Path) -> None:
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


def main() -> None:
    args = parse_args()
    if not args.input.is_file():
        raise FileNotFoundError(f"Input PT not found: {args.input}")
    data = torch.load(args.input, map_location="cpu")
    if not isinstance(data, dict):
        raise ValueError("Input PT must contain a dictionary.")

    obj_imu = data.get("obj_imu_real")
    time_s = data.get("host_wall_ts_s")
    if not isinstance(obj_imu, torch.Tensor) or obj_imu.ndim != 2 or obj_imu.shape[1] != 9:
        raise ValueError("obj_imu_real must have shape [T,9].")
    if not isinstance(time_s, torch.Tensor) or time_s.shape != (obj_imu.shape[0],):
        raise ValueError("host_wall_ts_s must have shape [T].")
    if obj_imu.shape[0] < 2:
        raise ValueError("At least two frames are required for integration.")
    if not bool(torch.isfinite(obj_imu[:, :3]).all()):
        raise ValueError("TB100 acceleration contains non-finite values.")

    acceleration = obj_imu[:, :3]
    acceleration_hash = _sha256_tensor(acceleration)
    initial_position = torch.tensor(args.obj_trans_init, dtype=acceleration.dtype)
    initial_velocity = torch.tensor(args.obj_vel_init, dtype=acceleration.dtype)
    position, velocity = integrate_trapezoidal(
        acceleration, time_s, initial_position, initial_velocity
    )

    # Do not rebuild or filter obj_imu_real: its first three channels remain the
    # measured, gravity-removed TB100 acceleration used by the integration.
    if _sha256_tensor(data["obj_imu_real"][:, :3]) != acceleration_hash:
        raise RuntimeError("obj_imu_real acceleration changed unexpectedly.")
    data["obj_trans"] = position
    data["obj_com_pos"] = position.clone()
    data["obj_trans_init"] = initial_position.clone()
    data["obj_vel_integrated"] = velocity
    data["obj_vel_init"] = initial_velocity.clone()
    data["object_translation_source"] = (
        "direct trapezoidal double integration of obj_imu_real[:, :3] TB100 linear acceleration"
    )
    data["object_translation_is_ground_truth"] = False
    data["obj_translation_integration_method"] = "trapezoidal; no filtering, ZUPT, or drift correction"
    data["obj_translation_acceleration_sha256"] = acceleration_hash
    data["obj_translation_acceleration_unit"] = "m/s^2"
    data["obj_translation_initial_velocity_assumption"] = initial_velocity.clone()
    data["obj_translation_net_displacement_m"] = position[-1] - position[0]
    data["obj_translation_end_velocity_mps"] = velocity[-1].clone()

    output = args.output if args.output is not None else args.input
    _atomic_torch_save(data, output)
    print(f"[SAVE] {output.resolve()}")
    print(f"[OBJ_TRANS_INIT] {position[0].tolist()}")
    print(f"[OBJ_VEL_INIT] {velocity[0].tolist()}")
    print(f"[END_VELOCITY_MPS] {velocity[-1].tolist()}")
    print(f"[NET_DISPLACEMENT_M] {(position[-1] - position[0]).tolist()}")
    print(f"[TB100_ACC_SHA256] {acceleration_hash}")


if __name__ == "__main__":
    main()
