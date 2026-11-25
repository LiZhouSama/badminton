"""Small shared helpers: device selection, host clock sampling, output folders."""

from __future__ import annotations

import time
from datetime import datetime
from pathlib import Path
from typing import List, Tuple

import numpy as np
import torch


def select_device(device_arg: str) -> torch.device:
    if device_arg == "auto":
        return torch.device("cuda" if torch.cuda.is_available() else "cpu")
    if device_arg == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA was requested but is not available.")
    return torch.device(device_arg)


CLOCK_SYNC_HEADER = [
    "event",
    "host_wall_ts_s",
    "host_wall_iso",
    "host_perf_ts_s",
    "host_perf_to_wall_offset_s",
    "host_clock_sample_span_s",
]


def sample_host_clock() -> Tuple[float, float, float]:
    perf_before = time.perf_counter()
    wall = time.time()
    perf_after = time.perf_counter()
    return wall, (perf_before + perf_after) * 0.5, perf_after - perf_before


def host_clock_row(event: str) -> List[object]:
    wall, perf, span = sample_host_clock()
    return [
        event,
        f"{wall:.6f}",
        datetime.fromtimestamp(wall).isoformat(timespec="milliseconds"),
        f"{perf:.9f}",
        f"{wall - perf:.9f}",
        f"{span:.9f}",
    ]


def unique_dir(path: Path) -> Path:
    if not path.exists():
        return path
    for idx in range(1, 1000):
        candidate = path.with_name(f"{path.name}_{idx:02d}")
        if not candidate.exists():
            return candidate
    raise RuntimeError(f"Could not allocate unique output folder for {path}")


def estimate_fps(time_code_ms: np.ndarray) -> float:
    if len(time_code_ms) < 2:
        return 0.0
    diffs = np.diff(time_code_ms.astype(np.float64)) / 1000.0
    diffs = diffs[(diffs > 0) & (diffs < 1.0)]
    if diffs.size == 0:
        return 0.0
    return float(1.0 / np.median(diffs))
