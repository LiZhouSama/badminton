#!/usr/bin/env python3
"""Replay a realtime recording: SMPL-H body, racket IMU and pressure heatmap on one synchronized timeline.

    python scripts/replay.py 20260730_202440
    python scripts/replay.py output/realtime_timeline_sync/20260730_202440 --speed 0.5

The recording folder is the one scripts/capture.py wrote (xsens_mvn_udp/ + dual_sensor/).
By default the body uses every captured MVN sample, retargeted once and cached as
<recording>/xsens_mvn_udp_smplh.pt; --body realtime uses the .pt saved live instead
(fewer frames when the live viewer dropped stale ones).

Keys: Space play/pause, Left/Right seek -/+1 s (Shift: 5 s), Home jump to start.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bmcap.paths import DEFAULT_BODY_MODEL, DEFAULT_RACKET_OBJ, OUTPUT_ROOT  # noqa: E402
from bmcap.replay import load_recording  # noqa: E402


def resolve_recording(arg: str) -> Path:
    path = Path(arg)
    if path.is_dir():
        return path
    candidate = OUTPUT_ROOT / "realtime_timeline_sync" / arg
    if candidate.is_dir():
        return candidate
    raise SystemExit(f"Recording not found: {arg} (also tried {candidate})")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recording", help="Recording folder, or just its timestamp under output/realtime_timeline_sync/.")
    parser.add_argument("--body", choices=["full", "realtime", "none"], default="full")
    parser.add_argument("--body-model", type=Path, default=DEFAULT_BODY_MODEL)
    parser.add_argument("--device", choices=["auto", "cpu", "cuda"], default="cpu", help="Device for SMPL-H mesh generation.")
    parser.add_argument("--batch-size", type=int, default=256)

    play = parser.add_argument_group("playback")
    play.add_argument("--speed", type=float, default=1.0)
    play.add_argument("--start-sec", type=float, default=0.0, help="Start position, seconds from the recording start.")
    play.add_argument("--paused", action="store_true", help="Open paused.")
    play.add_argument("--loop", action="store_true")
    play.add_argument("--fps", type=float, default=60.0, help="Window refresh rate.")
    play.add_argument("--dry-run", action="store_true", help="Load and align everything, print a summary, no window.")
    play.add_argument("--exit-after-sec", type=float, default=0.0, help=argparse.SUPPRESS)

    view = parser.add_argument_group("display (same meaning as scripts/capture.py)")
    view.add_argument("--interp-scale", type=int, default=4)
    view.add_argument("--vmax", type=float, default=1000.0)
    view.add_argument("--interaction-pressure-threshold", type=float, default=100.0)
    view.add_argument("--interaction-release-threshold", type=float, default=80.0)
    view.add_argument("--interaction-pressure-timeout-ms", type=float, default=500.0)
    view.add_argument("--human-racket-initial-position", type=float, nargs=3, metavar=("X", "Y", "Z"), default=(0.0, 0.0, 0.0))
    view.add_argument("--racket-obj", default=str(DEFAULT_RACKET_OBJ))
    view.add_argument("--no-racket-obj", action="store_true")
    view.add_argument("--racket-face-budget", type=int, default=8000)
    view.add_argument("--racket-align-roll", type=float, default=0.0)
    view.add_argument("--racket-align-pitch", type=float, default=0.0)
    view.add_argument("--racket-align-yaw", type=float, default=0.0)
    args = parser.parse_args()
    if args.interaction_release_threshold > args.interaction_pressure_threshold:
        parser.error("--interaction-release-threshold must not exceed --interaction-pressure-threshold")
    if args.speed <= 0:
        parser.error("--speed must be positive")
    return args


def main() -> None:
    args = parse_args()
    root = resolve_recording(args.recording)
    load_start = time.perf_counter()
    rec = load_recording(
        root,
        body_source=args.body,
        body_model_path=args.body_model,
        device=args.device,
        batch_size=args.batch_size,
        interp_scale=args.interp_scale,
        attach_threshold_g=args.interaction_pressure_threshold,
        release_threshold_g=args.interaction_release_threshold,
        pressure_timeout_s=args.interaction_pressure_timeout_ms / 1000.0,
        initial_racket_position=args.human_racket_initial_position,
    )
    print(f"[REPLAY] {root}  ({time.perf_counter() - load_start:.1f}s to load)")
    for name, stream in (("body", rec.body), ("imu", rec.imu), ("pressure", rec.pressure)):
        if stream is None:
            print(f"[REPLAY]   {name:8s} not loaded")
            continue
        ts = stream.host_ts
        rate = (ts.size - 1) / (ts[-1] - ts[0]) if ts.size > 1 and ts[-1] > ts[0] else 0.0
        extra = f" | {stream.source}" if name == "body" else ""
        print(
            f"[REPLAY]   {name:8s} {ts.size:6d} frames  {ts[0] - rec.t_start:7.2f}s .. {ts[-1] - rec.t_start:7.2f}s"
            f"  ~{rate:.1f} Hz{extra}"
        )
    print(f"[REPLAY]   duration {rec.t_end - rec.t_start:.2f}s")
    if args.dry_run:
        return

    from bmcap.viz.replay_viewer import run_replay_viewer

    run_replay_viewer(rec, args)


if __name__ == "__main__":
    main()
