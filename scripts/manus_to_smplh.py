#!/usr/bin/env python3
"""Offline: retarget one MANUS hand CSV export to SMPL-H hand pose.

The input is the MANUS wide CSV export with columns such as ``Index_MCP_Rotation_X``
and ``Thumb_CMC_Position_X``.  The body, root translation and the missing hand are
exported as zero pose.

By default this uses MANUS ergonomics joint angles (flex/spread) because the CSV
rotation columns are documented as world-space absolute joint rotations, not SMPL-H
local joint pose.  The older parent/child segment-relative rotation path remains
available with ``--retarget-source segment-rotations``.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

# torch and numpy ship different OpenMP runtimes on Windows conda; same workaround as scripts/capture.py.
os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

from bmcap.manus import (  # noqa: E402
    infer_side,
    load_manus_sequence,
    print_header_summary,
    print_summary,
    retarget_manus_hand,
)
from bmcap.paths import DEFAULT_BODY_MODEL  # noqa: E402
from bmcap.smplh import save_pt  # noqa: E402
from bmcap.utils import select_device  # noqa: E402


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", type=Path, required=True, help="MANUS hand CSV export.")
    parser.add_argument("--output", type=Path, default=None, help="Output SMPL-H .pt file. Default: <csv>_smplh.pt")
    parser.add_argument("--body-model", type=Path, default=DEFAULT_BODY_MODEL)
    parser.add_argument("--device", choices=["auto", "cpu", "cuda"], default="cuda")
    parser.add_argument("--num-betas", type=int, default=16)
    parser.add_argument("--side", choices=["auto", "left", "right"], default="auto")
    parser.add_argument(
        "--retarget-source",
        choices=["ergonomics", "segment-rotations"],
        default="ergonomics",
        help=(
            "Use MANUS anatomical joint angles by default. "
            "segment-rotations keeps the older world-rotation-relative path."
        ),
    )
    parser.add_argument(
        "--euler-order",
        default="xyz",
        help="Euler order for MANUS *_Rotation_X/Y/Z columns in segment-rotations mode. Default: xyz.",
    )
    parser.add_argument(
        "--finger-axis-mode",
        choices=["canonical", "rest-palm"],
        default="rest-palm",
        help="rest-palm bends fingers around axes derived from SMPL-H rest bones and the palm normal.",
    )
    parser.add_argument(
        "--thumb-source",
        choices=["segment-positions", "ergonomics"],
        default="ergonomics",
        help="ergonomics reconstructs MANUS thumb CMC from top/side projected angles.",
    )
    parser.add_argument("--finger-flex-sign", type=float, default=-1.0)
    parser.add_argument("--finger-spread-sign", type=float, default=1.0)
    parser.add_argument("--thumb-flex-sign", type=float, default=-1.0)
    parser.add_argument("--thumb-spread-sign", type=float, default=-1.0)
    parser.add_argument("--thumb-ip-flex-sign", type=float, default=1.0)
    parser.add_argument("--palm-normal-sign", type=float, default=1.0)
    parser.add_argument("--max-frames", type=int, default=None)
    parser.add_argument("--frame-stride", type=int, default=1)
    parser.add_argument(
        "--visualize",
        action="store_true",
        help="Open the generated sequence in aitviewer after saving.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Build SMPL-H meshes for validation but do not open the aitviewer window.",
    )
    parser.add_argument("--batch-size", type=int, default=256)
    parser.add_argument("--show-debug-points", action="store_true")
    args = parser.parse_args()
    if args.output is None:
        args.output = args.csv.with_name(f"{args.csv.stem}_smplh.pt")
    return args


def main() -> None:
    args = parse_args()
    device = select_device(args.device)
    side = infer_side(args.csv, args.side)
    frames, elapsed_time_ms, ergonomic_angles = load_manus_sequence(
        csv_path=args.csv,
        side=side,
        euler_order=args.euler_order,
        frame_stride=args.frame_stride,
        max_frames=args.max_frames,
    )
    data = retarget_manus_hand(
        frames=frames,
        elapsed_time_ms=elapsed_time_ms,
        ergonomic_angles=ergonomic_angles,
        side=side,
        csv_path=args.csv,
        body_model_path=args.body_model,
        num_betas=args.num_betas,
        device=device,
        retarget_source=args.retarget_source,
        euler_order=args.euler_order,
        finger_axis_mode=args.finger_axis_mode,
        thumb_source=args.thumb_source,
        palm_normal_sign=args.palm_normal_sign,
        finger_flex_sign=args.finger_flex_sign,
        finger_spread_sign=args.finger_spread_sign,
        thumb_flex_sign=args.thumb_flex_sign,
        thumb_spread_sign=args.thumb_spread_sign,
        thumb_ip_flex_sign=args.thumb_ip_flex_sign,
    )
    save_pt(data, args.output)
    print_header_summary(args.csv)
    print_summary(data, args.output)

    if not args.visualize and not args.dry_run:
        return
    from bmcap.viz.smplh_playback import forward_vertices, load_body_model, visualize

    body_model = load_body_model(args.body_model, int(data["betas"].shape[-1]), device)
    vertices, joints = forward_vertices(body_model, data, device, args.batch_size)
    faces = body_model.f.detach().cpu().numpy().astype(np.int32)
    print(f"[MESH] vertices={vertices.shape} joints={joints.shape} faces={faces.shape}")
    if args.dry_run:
        return
    visualize(vertices, joints, faces, show_debug_points=args.show_debug_points)


if __name__ == "__main__":
    main()
