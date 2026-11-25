"""TB100 racket IMU: frame parser (quaternion + acceleration) and sensor-to-world rotation."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

from bmcap.rotations import quat_wxyz_to_rotmat


@dataclass
class ImuFrame:
    host_ts: float
    host_wall_ts_s: float
    device_ts_us: int
    qos: int
    quat_wxyz: Tuple[float, float, float, float]
    acc_g: Tuple[float, float, float]
    crc_ok: bool
    simple_sum_ok: bool


@dataclass
class CorrectedImuFrame:
    host_ts: float
    host_wall_ts_s: float
    device_ts_us: int
    qos: int
    quat_human_wxyz: Tuple[float, float, float, float]
    acc_human_g: Tuple[float, float, float]
    rot_human: np.ndarray
    crc_ok: bool
    simple_sum_ok: bool
    zero_seq: int


def modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


class TB100Parser:
    HEADER = b"\xAA\x55"

    def __init__(self) -> None:
        self.buf = bytearray()

    def _parse_payload64(
        self,
        payload: bytes,
        host_ts: float,
        host_wall_ts_s: float,
        crc_ok: bool,
    ) -> ImuFrame:
        fmt = "<I H h h H 4i 3i 3i 3h b B H H"
        (
            ts_us,
            status,
            _roll_i,
            _pitch_i,
            _yaw_i,
            qw_i,
            qx_i,
            qy_i,
            qz_i,
            _gx_i,
            _gy_i,
            _gz_i,
            ax_i,
            ay_i,
            az_i,
            _mx_i,
            _my_i,
            _mz_i,
            _temp_i,
            _out_rate_i,
            _reserved_i,
            simple_sum_i,
        ) = struct.unpack(fmt, payload)

        simple_ok = (sum(payload[:62]) & 0xFFFF) == simple_sum_i
        return ImuFrame(
            host_ts=host_ts,
            host_wall_ts_s=host_wall_ts_s,
            device_ts_us=ts_us,
            qos=(status & 0x7),
            quat_wxyz=(qw_i * 1e-7, qx_i * 1e-7, qy_i * 1e-7, qz_i * 1e-7),
            acc_g=(ax_i * 1e-5, ay_i * 1e-5, az_i * 1e-5),
            crc_ok=crc_ok,
            simple_sum_ok=simple_ok,
        )

    def feed(self, data: bytes, host_ts: float, host_wall_ts_s: float) -> List[ImuFrame]:
        self.buf.extend(data)
        out: List[ImuFrame] = []

        while True:
            idx = self.buf.find(self.HEADER)
            if idx < 0:
                if len(self.buf) > 1:
                    self.buf = self.buf[-1:]
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < 5:
                break

            payload_len = self.buf[2]
            frame_len = 2 + 1 + payload_len + 2
            if len(self.buf) < frame_len:
                break

            frame = bytes(self.buf[:frame_len])
            crc_ok = int.from_bytes(frame[-2:], "little") == modbus_crc16(frame[2:-2])
            if payload_len >= 68:
                content = frame[3 : 3 + payload_len]
                payload64 = content[4:68]
                if len(payload64) == 64:
                    try:
                        out.append(self._parse_payload64(payload64, host_ts, host_wall_ts_s, crc_ok))
                    except struct.error:
                        pass

            del self.buf[:frame_len]

        return out


def imu_rot_sensor_to_world(quat_wxyz: Tuple[float, float, float, float], quat_world_to_sensor: bool) -> np.ndarray:
    rot = quat_wxyz_to_rotmat(quat_wxyz)
    return rot.T if quat_world_to_sensor else rot
