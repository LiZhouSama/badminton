#!/usr/bin/env python3
"""Play back a SMPL-H .pt sequence (offline conversion, MANUS, or realtime capture) in aitviewer."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

# torch and numpy ship different OpenMP runtimes on Windows conda; same workaround as scripts/capture.py.
os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

from bmcap.utils import select_device  # noqa: E402
from bmcap.viz.smplh_playback import (  # noqa: E402
    forward_vertices,
    load_body_model,
    load_smplh_pt,
    resolve_body_model_path,
    slice_sequence,
    visualize,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pt", type=Path, help="SMPL-H .pt file, e.g. .../xsens_mvn_udp/xsens_mvn_smplh_realtime.pt")
    parser.add_argument("--body-model", type=Path, default=None, help="Default: path stored in the .pt, else the repo default.")
    parser.add_argument("--device", choices=["auto", "cpu", "cuda"], default="cuda")
    parser.add_argument("--batch-size", type=int, default=256)
    parser.add_argument("--max-frames", type=int, default=None)
    parser.add_argument("--frame-stride", type=int, default=1)
    parser.add_argument("--show-debug-points", action="store_true")
    parser.add_argument("--dry-run", action="store_true", help="Build meshes but do not open the viewer.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    device = select_device(args.device)
    data = load_smplh_pt(args.pt)
    data = slice_sequence(data, frame_stride=args.frame_stride, max_frames=args.max_frames)
    body_model_path = resolve_body_model_path(data, args.body_model)
    body_model = load_body_model(body_model_path, int(data["betas"].shape[-1]), device)
    vertices, joints = forward_vertices(body_model, data, device, args.batch_size)
    faces = body_model.f.detach().cpu().numpy().astype(np.int32)

    print(f"[LOAD] {args.pt}")
    print(
        f"[DATA] frames={data['root_orient'].shape[0]} pose_body={tuple(data['pose_body'].shape)} "
        f"pose_hand={tuple(data['pose_hand'].shape)}"
    )
    print(f"[MESH] vertices={vertices.shape} joints={joints.shape} faces={faces.shape}")
    if args.dry_run:
        return
    visualize(vertices, joints, faces, show_debug_points=args.show_debug_points)


if __name__ == "__main__":
    main()
