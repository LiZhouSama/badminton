"""Default locations, resolved from the repository root so scripts work from any working directory."""

from __future__ import annotations

from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
OUTPUT_ROOT = PROJECT_ROOT / "output"
DEFAULT_RACKET_OBJ = PROJECT_ROOT / "assets/racket/Racket.obj"
# Sibling checkouts: <PhD>/tasks/badminton (this repo), <PhD>/tasks/IMUHOI, <PhD>/datasets/...
DEFAULT_BODY_MODEL = PROJECT_ROOT.parents[1] / "datasets/smpl_models/smplh/neutral/model.npz"
DEFAULT_IMUHOI_ROOT = PROJECT_ROOT.parent / "IMUHOI"
