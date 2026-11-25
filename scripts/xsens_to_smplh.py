#!/usr/bin/env python3
"""Offline: convert a recorded Xsens MVN CSV folder (mvn_pose_segments.csv) to a SMPL-H .pt sequence."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bmcap.paths import DEFAULT_BODY_MODEL  # noqa: E402
from bmcap.smplh import save_pt  # noqa: E402
from bmcap.utils import select_device  # noqa: E402
from bmcap.xsens.retarget import (  # noqa: E402
    RetargetConfig,
    load_mvn_pose_sequence,
    print_summary,
    retarget_sequence,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mvn-dir", type=Path, required=True, help="Folder containing mvn_pose_segments.csv.")
    parser.add_argument("--output", type=Path, default=None, help="Default: <mvn-dir>_smplh.pt next to the folder.")
    parser.add_argument("--body-model", type=Path, default=DEFAULT_BODY_MODEL)
    parser.add_argument("--device", choices=["auto", "cpu", "cuda"], default="cuda")
    parser.add_argument("--max-frames", type=int, default=None)
    parser.add_argument("--frame-stride", type=int, default=1)
    parser.add_argument("--num-betas", type=int, default=16)
    parser.add_argument(
        "--arm-correction",
        choices=["none", "xsens_ros2_plus90"],
        default="none",
        help="Arm segment post-rotation correction. Default keeps raw Xsens arm/hand segment frames.",
    )
    parser.add_argument(
        "--arm-twist-filter",
        choices=["none", "preserve_hand_global", "keep_measured_wrist"],
        default="none",
        help="Optional arm twist filter. Default exports raw local arm rotations.",
    )
    args = parser.parse_args()
    if args.output is None:
        args.output = args.mvn_dir.with_name(f"{args.mvn_dir.name}_smplh.pt")
    return args


def main() -> None:
    args = parse_args()
    device = select_device(args.device)
    config = RetargetConfig(
        arm_correction=args.arm_correction,
        arm_twist_filter=args.arm_twist_filter,
    )
    sequence = load_mvn_pose_sequence(
        mvn_dir=args.mvn_dir,
        frame_stride=args.frame_stride,
        max_frames=args.max_frames,
    )
    data = retarget_sequence(
        sequence=sequence,
        body_model_path=args.body_model,
        num_betas=args.num_betas,
        device=device,
        config=config,
    )
    save_pt(data, args.output)
    print_summary(data, args.output)


if __name__ == "__main__":
    main()
