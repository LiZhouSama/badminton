#!/usr/bin/env python3
"""Browse IMUHOI-format sequences in aitviewer (human, racket, contact) and pick frames.

    python scripts/browse_imuhoi.py                         # all output/imuhoi_realtime/*.pt
    python scripts/browse_imuhoi.py 20260730_202329 20260730_202440

Keys: q / e previous / next sequence, m mark / unmark the current frame, n clear marks,
plus aitviewer's Space play/pause, , / . step one frame, G go to frame.
Marked frames are printed as a ready-to-run scripts/vis_imuhoi_frames.py command.
Runs in WSL SAGE (WSLg window) and Windows SAGE.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")  # torch + numpy OpenMP runtimes on Windows conda
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bmcap.paths import DEFAULT_BODY_MODEL  # noqa: E402


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sequences", nargs="*", help="IMUHOI .pt paths or names under output/imuhoi_realtime/.")
    parser.add_argument("--racket-position", choices=["palm", "data"], default="palm",
                        help="palm: grip follows the right palm while gripped (default); data: stored obj_trans.")
    parser.add_argument("--size", type=int, nargs=2, default=(1600, 1000), metavar=("W", "H"))
    parser.add_argument("--body-model", type=Path, default=DEFAULT_BODY_MODEL)
    parser.add_argument("--device", default="cpu")
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    from bmcap.viz.imuhoi_browser import make_browser_class
    from bmcap.viz.imuhoi_figure import resolve_sequence_paths
    from bmcap.viz.smplh_playback import use_installed_qt_window

    paths = resolve_sequence_paths(args.sequences)
    use_installed_qt_window()
    browser = make_browser_class()(
        paths,
        racket_position=args.racket_position,
        body_model_path=args.body_model,
        device=args.device,
        size=tuple(args.size),
    )
    print("[BROWSE] q / e: switch sequence   m: mark frame   n: clear marks   Space: play   , / .: step")
    browser.run()


if __name__ == "__main__":
    main()
