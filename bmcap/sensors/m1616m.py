"""M1616M 16x16 pressure mat: frame parser, range configuration and display/CSV orientation."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, List, Optional

import numpy as np


@dataclass
class PressureFrame:
    host_ts: float
    host_wall_ts_s: float
    values: np.ndarray
    checksum_ok: bool
    csv_values: Optional[np.ndarray] = None


def pressure_range_to_setf(pressure_range: str) -> Optional[str]:
    mapping = {
        "1kg": "SETF=5",
        "3kg": "SETF=1",
        "5kg": "SETF=6",
        "10kg": "SETF=7",
        "20kg": "SETF=2",
        "30kg": "SETF=4",
        "50kg": "SETF=3",
    }
    if pressure_range == "skip":
        return None
    return mapping[pressure_range]


def configure_pressure_sensor_range(ser: Any, pressure_range: str, suffix: bytes) -> None:
    cmd_setf = pressure_range_to_setf(pressure_range)
    if cmd_setf is None:
        print("[PRESSURE] Skip range config")
        return
    for cmd in [cmd_setf.encode("ascii") + suffix, b"SET=OK" + suffix]:
        ser.write(cmd)
        ser.flush()
        time.sleep(0.12)
    print(f"[PRESSURE] Range set request sent: {pressure_range} ({cmd_setf}) + SET=OK")


class M1616MParser:
    HEADER = b"\xAA\xAB\xAC"
    FRAME_LEN = 516

    def __init__(self) -> None:
        self.buf = bytearray()

    def feed(self, data: bytes, host_ts: float, host_wall_ts_s: float) -> List[PressureFrame]:
        self.buf.extend(data)
        out: List[PressureFrame] = []

        while True:
            idx = self.buf.find(self.HEADER)
            if idx < 0:
                if len(self.buf) > 2:
                    self.buf = self.buf[-2:]
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < self.FRAME_LEN:
                break

            frame = bytes(self.buf[: self.FRAME_LEN])
            ok = (sum(frame[:515]) & 0xFF) == frame[515]
            vals = np.frombuffer(frame[3:515], dtype=">u2").astype(np.float32).reshape(16, 16)
            out.append(
                PressureFrame(
                    host_ts=host_ts,
                    host_wall_ts_s=host_wall_ts_s,
                    values=vals,
                    checksum_ok=ok,
                )
            )
            del self.buf[: self.FRAME_LEN]

        return out


def orient_pressure(mat: np.ndarray, transpose: bool, flipud: bool, fliplr: bool) -> np.ndarray:
    out = mat
    if transpose:
        out = out.T
    if flipud:
        out = np.flipud(out)
    if fliplr:
        out = np.fliplr(out)
    return out


def build_bilinear_plan(h: int, w: int, scale: int):
    if scale <= 1:
        return None
    out_h, out_w = h * scale, w * scale
    y = np.linspace(0, h - 1, out_h)
    x = np.linspace(0, w - 1, out_w)
    y0 = np.floor(y).astype(np.int32)
    x0 = np.floor(x).astype(np.int32)
    y1 = np.clip(y0 + 1, 0, h - 1)
    x1 = np.clip(x0 + 1, 0, w - 1)
    wy = (y - y0).astype(np.float32)
    wx = (x - x0).astype(np.float32)
    return y0, y1, wy, x0, x1, wx


def bilinear_resize_with_plan(mat: np.ndarray, plan) -> np.ndarray:
    if plan is None:
        return mat
    y0, y1, wy, x0, x1, wx = plan
    top = mat[y0[:, None], x0[None, :]] * (1.0 - wx)[None, :] + mat[y0[:, None], x1[None, :]] * wx[None, :]
    bottom = mat[y1[:, None], x0[None, :]] * (1.0 - wx)[None, :] + mat[y1[:, None], x1[None, :]] * wx[None, :]
    out = top * (1.0 - wy)[:, None] + bottom * wy[:, None]
    return out.astype(np.float32, copy=False)


def pressure_for_display(
    mat: np.ndarray,
    transpose: bool,
    flipud: bool,
    fliplr: bool,
    rotate_ccw90: bool,
    interp_plan,
) -> np.ndarray:
    out = orient_pressure(mat, transpose, flipud, fliplr)
    if rotate_ccw90:
        out = np.rot90(out, k=1)
    out = bilinear_resize_with_plan(out, interp_plan)
    return out


def pressure_for_csv(
    mat: np.ndarray,
    transpose: bool,
    flipud: bool,
    fliplr: bool,
    rotate_ccw90: bool,
) -> np.ndarray:
    out = orient_pressure(mat, transpose, flipud, fliplr)
    if rotate_ccw90:
        out = np.rot90(out, k=1)
    return out
