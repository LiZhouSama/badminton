#!/usr/bin/env python3
"""Multi-frame aitviewer figure of IMUHOI-format sequences (human, racket, contact).

Each sequence gets 3-4 frames placed left to right in time order along +x, in the IMUHOI
prediction palette (gold human, orange-red racket) on a white background, saved as a PNG:

    python scripts/vis_imuhoi_frames.py                                  # all output/imuhoi_realtime/*.pt
    python scripts/vis_imuhoi_frames.py 20260730_202440 --frames 300 320 340 360
    python scripts/vis_imuhoi_frames.py 20260730_202440 --interactive    # same scene in a window

Frames default to evenly spaced frames around the fastest racket motion while gripped.
The racket grip follows the right palm while the pressure mat reports contact (the stored
obj_trans is drift-prone double-integrated IMU; use --racket-position data to draw it anyway).
Contact: the racket is orange-red while gripped and grey when released; a blue sphere marks
right-hand contact (--foot-contact adds ankle contact spheres).

Runs in WSL SAGE (headless EGL rendering) and in Windows SAGE.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")  # torch + numpy OpenMP runtimes on Windows conda
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bmcap.paths import DEFAULT_BODY_MODEL, OUTPUT_ROOT  # noqa: E402
from bmcap.viz.imuhoi_figure import (  # noqa: E402
    add_figure_to_scene,
    auto_select_frames,
    build_figure,
    content_points,
    crop_to_content,
    fit_camera,
    load_imuhoi_sequence,
    racket_angular_speed,
    resolve_sequence_paths,
    style_scene,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sequences", nargs="*", help="IMUHOI .pt paths or names under output/imuhoi_realtime/.")
    parser.add_argument("--frames", type=int, nargs="+", default=None, help="Explicit frame indices (one sequence).")
    parser.add_argument("--num-frames", type=int, default=4)
    parser.add_argument("--window-sec", type=float, default=1.2, help="Time span covered by auto-selected frames.")
    parser.add_argument("--spacing", type=float, default=None, help="x offset between frames in m (default: auto).")
    parser.add_argument("--gap", type=float, default=0.25, help="Gap between bodies for the automatic spacing, m.")
    parser.add_argument("--yaw-deg", type=float, default=-20.0, help="Extra rotation about the vertical axis.")
    parser.add_argument("--keep-heading", action="store_true", help="Do not turn the first frame to face the camera.")
    parser.add_argument("--elevation-deg", type=float, default=12.0)
    parser.add_argument("--azimuth-deg", type=float, default=0.0)
    parser.add_argument("--racket-position", choices=["palm", "data"], default="palm")
    parser.add_argument("--no-hand-contact", action="store_true", help="Hide the hand contact spheres.")
    parser.add_argument("--foot-contact", action="store_true", help="Show ankle contact spheres.")
    parser.add_argument("--alpha-gradient", action="store_true", help="IMUHOI overlay opacity ramp 0.30 -> 0.95 over time.")
    parser.add_argument("--shadows", action="store_true")
    parser.add_argument("--size", type=int, nargs=2, default=(2400, 1000), metavar=("W", "H"))
    parser.add_argument("--no-crop", action="store_true", help="Keep the full canvas instead of cropping white margins.")
    parser.add_argument("--out-dir", type=Path, default=OUTPUT_ROOT / "figures")
    parser.add_argument("--interactive", action="store_true", help="Open the scene in an aitviewer window instead.")
    parser.add_argument("--body-model", type=Path, default=DEFAULT_BODY_MODEL)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    if args.frames is not None and len(args.sequences) != 1:
        parser.error("--frames needs exactly one sequence")
    return args


def main() -> None:
    args = parse_args()
    paths = resolve_sequence_paths(args.sequences)
    width, height = args.size
    renderer = None
    if not args.interactive:
        from aitviewer.headless import HeadlessRenderer

        renderer = HeadlessRenderer(size=(width, height))
        style_scene(renderer, shadows=args.shadows)

    for path in paths:
        seq = load_imuhoi_sequence(path)
        frames = args.frames or auto_select_frames(seq, args.num_frames, args.window_sec)
        speed = racket_angular_speed(seq)
        grip = seq.grip()
        print(f"[FIG] {seq.name}: {seq.num_frames} frames @ {seq.fps:g} Hz, racket mesh {seq.mesh_path.name}")
        for t in frames:
            state = "gripped" if grip is None or grip[t] else "free"
            print(f"[FIG]   frame {t:5d}  t={t / seq.fps:6.2f}s  racket {state:7s} {speed[t]:5.1f} rad/s")
        content = build_figure(
            seq,
            frames,
            body_model_path=args.body_model,
            device=args.device,
            racket_position=args.racket_position,
            spacing=args.spacing,
            gap=args.gap,
            face_camera=not args.keep_heading,
            yaw_deg=args.yaw_deg,
            hand_contact=not args.no_hand_contact,
            foot_contact=args.foot_contact,
        )
        position, target = fit_camera(
            content_points(content), width, height,
            elevation_deg=args.elevation_deg, azimuth_deg=args.azimuth_deg,
        )

        if args.interactive:
            from aitviewer.viewer import Viewer

            from bmcap.viz.smplh_playback import use_installed_qt_window

            use_installed_qt_window()
            viewer = Viewer(size=(width, height))
            style_scene(viewer, shadows=args.shadows)
            add_figure_to_scene(viewer.scene, content, args.alpha_gradient)
            viewer.scene.camera.position = position
            viewer.scene.camera.target = target
            viewer.run()
            continue

        nodes = add_figure_to_scene(renderer.scene, content, args.alpha_gradient)
        renderer.scene.camera.position = position
        renderer.scene.camera.target = target
        args.out_dir.mkdir(parents=True, exist_ok=True)
        out = args.out_dir / f"{seq.name}_frames_{'_'.join(str(t) for t in frames)}.png"
        renderer.save_frame(str(out))
        if not args.no_crop:
            crop_to_content(out)
        print(f"[FIG]   spacing {content.spacing:.2f} m -> {out}")
        for node in nodes:
            renderer.scene.remove(node)


if __name__ == "__main__":
    main()
