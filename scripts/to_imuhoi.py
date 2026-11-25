#!/usr/bin/env python3
"""Turn realtime recordings into IMUHOI training/eval sequences.

    convert  output/realtime_timeline_sync/<stamp>/  ->  output/imuhoi_realtime/<stamp>.pt
    slice    cut a converted sequence to [start, end] and attach the racket-mesh calibration
    crop     re-crop an already sliced sequence (frame numbers of the original recording)
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bmcap.imuhoi.convert import (  # noqa: E402
    DEFAULT_OBJECT_INITIAL_POSITION,
    DEFAULT_SEQUENCES,
    OBJECT_GRAVITY_CALIBRATION_S,
    PRESSURE_THRESHOLD_G,
    PRESSURE_TIMEOUT_S,
    TARGET_FPS,
    convert_sequences,
)
from bmcap.imuhoi.edit import crop_prepared_sequence, slice_and_calibrate_sequence  # noqa: E402
from bmcap.paths import DEFAULT_BODY_MODEL, DEFAULT_IMUHOI_ROOT, DEFAULT_RACKET_OBJ, OUTPUT_ROOT  # noqa: E402


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    conv = sub.add_parser("convert", help="Realtime recording folders -> IMUHOI .pt")
    conv.add_argument(
        "--sequence",
        nargs="+",
        default=list(DEFAULT_SEQUENCES),
        help="Realtime sequence directory names under --input-root.",
    )
    conv.add_argument("--input-root", type=Path, default=OUTPUT_ROOT / "realtime_timeline_sync")
    conv.add_argument("--output-dir", type=Path, default=OUTPUT_ROOT / "imuhoi_realtime")
    conv.add_argument("--body-model", type=Path, default=DEFAULT_BODY_MODEL)
    conv.add_argument("--imuhoi-root", type=Path, default=DEFAULT_IMUHOI_ROOT)
    conv.add_argument("--object-mesh", type=Path, default=DEFAULT_RACKET_OBJ)
    conv.add_argument("--object-points", type=int, default=256)
    conv.add_argument("--device", choices=("cpu", "cuda", "auto"), default="cpu")
    conv.add_argument("--batch-size", type=int, default=512)
    conv.add_argument("--target-fps", type=float, default=TARGET_FPS)
    conv.add_argument("--pressure-threshold-g", type=float, default=PRESSURE_THRESHOLD_G)
    conv.add_argument("--pressure-timeout-s", type=float, default=PRESSURE_TIMEOUT_S)
    conv.add_argument(
        "--object-gravity-calibration-s",
        type=float,
        default=OBJECT_GRAVITY_CALIBRATION_S,
        help="Initial stationary TB100 interval used to estimate gravity/bias.",
    )
    conv.add_argument(
        "--object-position-mode",
        choices=("imu_integrated", "right_palm", "constant", "zero"),
        default="imu_integrated",
        help="Object translation source; imu_integrated uses native-rate TB100 acceleration.",
    )
    conv.add_argument(
        "--object-initial-position",
        type=float,
        nargs=3,
        default=DEFAULT_OBJECT_INITIAL_POSITION.tolist(),
        metavar=("X", "Y", "Z"),
    )

    for name, help_text, start_help, output_help in (
        (
            "slice",
            "Cut a converted sequence and attach the racket-mesh calibration",
            "Zero-based first frame.",
            "Default: <input>_f<start>_<end>.pt",
        ),
        (
            "crop",
            "Re-crop an already sliced sequence",
            "Original zero-based first frame, inclusive.",
            "Default: atomic in-place replacement.",
        ),
    ):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("input", type=Path)
        p.add_argument("--start", type=int, required=True, help=start_help)
        p.add_argument("--end", type=int, required=True, help="Zero-based last frame, inclusive.")
        p.add_argument("--output", type=Path, default=None, help=output_help)
        p.add_argument("--obj-trans-init", type=float, nargs=3, default=(0.0, 0.0, 0.3), metavar=("X", "Y", "Z"))
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.command == "convert":
        convert_sequences(
            sequences=args.sequence,
            input_root=args.input_root,
            output_dir=args.output_dir,
            body_model_path=args.body_model,
            imuhoi_root=args.imuhoi_root,
            object_mesh=args.object_mesh,
            object_points=args.object_points,
            device=args.device,
            batch_size=args.batch_size,
            target_fps=args.target_fps,
            pressure_threshold_g=args.pressure_threshold_g,
            pressure_timeout_s=args.pressure_timeout_s,
            object_gravity_calibration_s=args.object_gravity_calibration_s,
            object_position_mode=args.object_position_mode,
            object_initial_position=args.object_initial_position,
        )
    elif args.command == "slice":
        slice_and_calibrate_sequence(args.input, args.start, args.end, args.output, args.obj_trans_init)
    else:
        crop_prepared_sequence(args.input, args.start, args.end, args.output, args.obj_trans_init)


if __name__ == "__main__":
    main()
