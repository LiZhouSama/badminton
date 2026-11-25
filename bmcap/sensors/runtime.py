"""Pressure mat + racket IMU acquisition runtime: zero calibration, CSV recording, timeline buffers."""

from __future__ import annotations

import argparse
import csv
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional

import numpy as np

from bmcap.racket_mesh import build_racket_init_to_human_rot
from bmcap.rotations import rotmat_to_quat_wxyz
from bmcap.sensors.m1616m import (
    M1616MParser,
    PressureFrame,
    build_bilinear_plan,
    configure_pressure_sensor_range,
    pressure_for_csv,
    pressure_for_display,
)
from bmcap.sensors.serial_io import ParserThread, SerialIngestThread
from bmcap.sensors.tb100 import CorrectedImuFrame, ImuFrame, TB100Parser, imu_rot_sensor_to_world
from bmcap.timeline import TimelineBuffer, TimelineItem
from bmcap.utils import CLOCK_SYNC_HEADER, host_clock_row, unique_dir


UI_TEXT = {
    "title": "Dual Sensor SAGE",
    "waiting": "Waiting data...",
    "zero_btn_start": "Start Zero Calibration",
    "zero_btn_clear": "Clear Zero Calibration",
    "imu_btn_reset": "Reset IMU Zero",
    "imu3d_unavailable_prefix": "IMU 3D unavailable:",
    "zero_not_calibrated": "Zero calibration: not calibrated",
    "zero_running": "Zero calibration: running",
    "zero_enabled": "enabled",
    "zero_disabled": "disabled",
    "zero_cleared": "Zero calibration: cleared",
}


@dataclass
class PressureVisualData:
    display_values: np.ndarray
    record: PressureFrame
    interaction_active: bool
    interaction_pressure_g: float


def pressure_interaction_state(
    was_active: bool,
    peak_pressure_g: float,
    attach_threshold_g: float,
    release_threshold_g: float,
) -> bool:
    if was_active:
        return peak_pressure_g > release_threshold_g
    return peak_pressure_g >= attach_threshold_g


class DualSensorRealtimeRuntime:
    def __init__(self, args: argparse.Namespace, stop_event: threading.Event) -> None:
        self.args = args
        self.stop_event = stop_event
        self.lock = threading.Lock()
        self.stats: Dict[str, int] = {
            "pressure_drop_chunks": 0,
            "imu_drop_chunks": 0,
            "pressure_parsed_frames": 0,
            "imu_parsed_frames": 0,
            "pressure_frames": 0,
            "pressure_bad_checksum": 0,
            "imu_frames": 0,
            "imu_bad_crc": 0,
            "imu_bad_simple": 0,
            "synced": 0,
            "unsynced": 0,
        }
        self.pressure_buffer = TimelineBuffer(maxlen=args.timeline_buffer_frames)
        self.imu_buffer = TimelineBuffer(maxlen=args.timeline_buffer_frames)
        self.pressure_valid_buffer: Deque[PressureFrame] = deque(maxlen=20000)
        self.sync_pending_imu: Deque[CorrectedImuFrame] = deque()

        self.interp_scale = max(1, args.interp_scale)
        self.display_hw = 16 * self.interp_scale
        self.pressure_interp_plan = build_bilinear_plan(16, 16, self.interp_scale)

        self.zero_offset = np.zeros((16, 16), dtype=np.float32)
        self.zero_enabled = False
        self.zero_calibrating = not args.disable_pressure
        self.zero_start_ts = time.perf_counter()
        self.zero_duration_sec = 3.0
        self.zero_samples: List[np.ndarray] = []
        self.zero_status_msg = (
            f"{UI_TEXT['zero_running']} (startup 3.0s)"
            if self.zero_calibrating
            else "Zero calibration: pressure disabled"
        )
        self.pressure_recording_enabled = args.disable_pressure
        self.startup_zero_pending = not args.disable_pressure
        self.interaction_active = False
        self.interaction_pressure_g = 0.0

        self.imu_init_rot_world: Optional[np.ndarray] = None
        self.imu_zero_status_msg = "IMU zero: waiting first frame"
        self.imu_zero_seq = 0
        self.racket_init_to_human = build_racket_init_to_human_rot()

        self.csv_dir: Optional[Path] = None
        self.csv_files: List[Any] = []
        self.pressure_csv_writer = None
        self.imu_csv_writer = None
        self.sync_csv_writer = None
        self.clock_sync_writer = None
        self.last_clock_sync_ts = time.perf_counter()
        if not args.no_dual_csv:
            self._open_csv_files(args.dual_csv_dir or (args.output_root / "dual_sensor"))

        self.q_pressure: queue.Queue = queue.Queue(maxsize=args.queue_size)
        self.q_imu: queue.Queue = queue.Queue(maxsize=args.queue_size)
        self.threads: List[threading.Thread] = []
        self._build_threads()

    def _open_csv_files(self, csv_dir: Path) -> None:
        self.csv_dir = unique_dir(csv_dir)
        self.csv_dir.mkdir(parents=True, exist_ok=False)
        pressure_fp = (self.csv_dir / "pressure.csv").open("w", newline="", encoding="utf-8")
        imu_fp = (self.csv_dir / "imu.csv").open("w", newline="", encoding="utf-8")
        sync_fp = (self.csv_dir / "sync.csv").open("w", newline="", encoding="utf-8")
        clock_fp = (self.csv_dir / "clock_sync.csv").open("w", newline="", encoding="utf-8")
        self.csv_files.extend([pressure_fp, imu_fp, sync_fp, clock_fp])
        self.pressure_csv_writer = csv.writer(pressure_fp)
        self.imu_csv_writer = csv.writer(imu_fp)
        self.sync_csv_writer = csv.writer(sync_fp)
        self.clock_sync_writer = csv.writer(clock_fp)

        pressure_header = ["pressure_host_ts", "pressure_host_wall_ts_s", "pressure_checksum_ok"] + [
            f"p_{i}" for i in range(256)
        ]
        imu_header = [
            "imu_host_ts",
            "imu_host_wall_ts_s",
            "imu_device_ts_us",
            "imu_qos",
            "imu_crc_ok",
            "imu_simple_ok",
            "imu_zero_seq",
            "imu_ax_g",
            "imu_ay_g",
            "imu_az_g",
            "imu_qw",
            "imu_qx",
            "imu_qy",
            "imu_qz",
        ]
        sync_header = (
            imu_header
            + [
                "pressure_matched",
                "pressure_host_ts",
                "pressure_host_wall_ts_s",
                "sync_lag_ms",
                "sync_lag_wall_ms",
                "pressure_checksum_ok",
            ]
            + [f"p_{i}" for i in range(256)]
        )
        self.pressure_csv_writer.writerow(pressure_header)
        self.imu_csv_writer.writerow(imu_header)
        self.sync_csv_writer.writerow(sync_header)
        self.clock_sync_writer.writerow(CLOCK_SYNC_HEADER)
        self.clock_sync_writer.writerow(host_clock_row("capture_start"))
        print(f"[DUAL] CSV output: {self.csv_dir}")

    def _build_threads(self) -> None:
        suffix_map = {"none": b"", "cr": b"\r", "lf": b"\n", "crlf": b"\r\n"}

        def on_pressure_open(ser: Any) -> None:
            configure_pressure_sensor_range(
                ser,
                self.args.pressure_range,
                suffix_map[self.args.pressure_cmd_suffix],
            )

        if not self.args.disable_pressure:
            self.threads.extend(
                [
                    SerialIngestThread(
                        name="PRESSURE",
                        port=self.args.pressure_port,
                        baud=self.args.pressure_baud,
                        out_q=self.q_pressure,
                        stop_event=self.stop_event,
                        on_open=on_pressure_open,
                        read_chunk=self.args.read_chunk,
                        stats=self.stats,
                    ),
                    ParserThread(
                        name="PRESSURE",
                        in_q=self.q_pressure,
                        parser=M1616MParser(),
                        on_frame=self.on_pressure,
                        stop_event=self.stop_event,
                        stats=self.stats,
                    ),
                ]
            )

        if not self.args.disable_imu:
            self.threads.extend(
                [
                    SerialIngestThread(
                        name="IMU",
                        port=self.args.imu_port,
                        baud=self.args.imu_baud,
                        out_q=self.q_imu,
                        stop_event=self.stop_event,
                        read_chunk=self.args.read_chunk,
                        stats=self.stats,
                    ),
                    ParserThread(
                        name="IMU",
                        in_q=self.q_imu,
                        parser=TB100Parser(),
                        on_frame=self.on_imu,
                        stop_event=self.stop_event,
                        stats=self.stats,
                    ),
                ]
            )

    def start(self) -> None:
        for thread in self.threads:
            thread.start()
        imu_desc = "DISABLED" if self.args.disable_imu else f"{self.args.imu_port} @ {self.args.imu_baud}"
        p_desc = "DISABLED" if self.args.disable_pressure else f"{self.args.pressure_port} @ {self.args.pressure_baud}"
        print(f"[DUAL] Running | Pressure {p_desc} range={self.args.pressure_range} | IMU {imu_desc}")

    def stop(self) -> None:
        self.stop_event.set()
        for thread in self.threads:
            if thread.ident is not None:
                thread.join(timeout=2.0)
        with self.lock:
            self.flush_sync_rows(float("inf"), force=True)
        if self.clock_sync_writer is not None:
            self.clock_sync_writer.writerow(host_clock_row("capture_stop"))
        for fp in self.csv_files:
            fp.close()
        print("[DUAL] Stopped")

    def build_imu_row(self, frame: CorrectedImuFrame) -> List[object]:
        qw, qx, qy, qz = frame.quat_human_wxyz
        ax, ay, az = frame.acc_human_g
        return [
            frame.host_ts,
            frame.host_wall_ts_s,
            frame.device_ts_us,
            frame.qos,
            int(frame.crc_ok),
            int(frame.simple_sum_ok),
            frame.zero_seq,
            ax,
            ay,
            az,
            qw,
            qx,
            qy,
            qz,
        ]

    @staticmethod
    def build_pressure_cells(frame: Optional[PressureFrame]) -> List[object]:
        if frame is None or frame.csv_values is None:
            return [""] * 256
        return frame.csv_values.reshape(-1).tolist()

    def flush_sync_rows(self, current_host_ts: float, force: bool = False) -> None:
        cutoff_ts = float("inf") if force else (current_host_ts - self.args.sync_max_dt_ms / 1000.0)
        while self.sync_pending_imu and (force or self.sync_pending_imu[0].host_ts <= cutoff_ts):
            imu_frame = self.sync_pending_imu.popleft()
            pressure_frame = self._nearest_pressure(imu_frame.host_ts, self.args.sync_max_dt_ms / 1000.0)
            if pressure_frame is None:
                self.stats["unsynced"] += 1
            else:
                self.stats["synced"] += 1
            if self.sync_csv_writer is not None:
                lag_ms = (pressure_frame.host_ts - imu_frame.host_ts) * 1000.0 if pressure_frame is not None else float("nan")
                lag_wall_ms = (
                    (pressure_frame.host_wall_ts_s - imu_frame.host_wall_ts_s) * 1000.0
                    if pressure_frame is not None
                    else float("nan")
                )
                row = self.build_imu_row(imu_frame)
                row += [
                    int(pressure_frame is not None),
                    pressure_frame.host_ts if pressure_frame is not None else "",
                    pressure_frame.host_wall_ts_s if pressure_frame is not None else "",
                    lag_ms,
                    lag_wall_ms,
                    int(pressure_frame.checksum_ok) if pressure_frame is not None else "",
                ]
                row += self.build_pressure_cells(pressure_frame)
                self.sync_csv_writer.writerow(row)

        if force:
            min_keep_ts = float("inf")
        elif self.sync_pending_imu:
            min_keep_ts = self.sync_pending_imu[0].host_ts - self.args.sync_max_dt_ms / 1000.0
        else:
            min_keep_ts = current_host_ts - self.args.sync_max_dt_ms / 1000.0
        while self.pressure_valid_buffer and self.pressure_valid_buffer[0].host_ts < min_keep_ts:
            self.pressure_valid_buffer.popleft()

    def _nearest_pressure(self, ts: float, max_dt_sec: float) -> Optional[PressureFrame]:
        if not self.pressure_valid_buffer:
            return None
        best = min(self.pressure_valid_buffer, key=lambda frame: abs(frame.host_ts - ts))
        return best if abs(best.host_ts - ts) <= max_dt_sec else None

    def on_pressure(self, frame: PressureFrame) -> None:
        with self.lock:
            raw_vals = frame.values
            if self.zero_calibrating:
                self.zero_samples.append(raw_vals.copy())
                elapsed = time.perf_counter() - self.zero_start_ts
                if elapsed >= self.zero_duration_sec:
                    if len(self.zero_samples) >= 3:
                        stack = np.stack(self.zero_samples, axis=0).astype(np.float32)
                        p10 = np.percentile(stack, 10, axis=0)
                        p90 = np.percentile(stack, 90, axis=0)
                        valid = (stack >= p10[None, ...]) & (stack <= p90[None, ...])
                        clipped = np.where(valid, stack, np.nan)
                        zero_map = np.nanmean(clipped, axis=0)
                        fallback = np.mean(stack, axis=0)
                        zero_map = np.where(np.isnan(zero_map), fallback, zero_map).astype(np.float32)
                        self.zero_offset = zero_map
                        self.zero_enabled = True
                        self.zero_status_msg = f"Zero calibration: calibrated ({len(self.zero_samples)} samples)"
                    else:
                        self.zero_status_msg = "Zero calibration failed (not enough samples)"
                        self.zero_offset = np.zeros((16, 16), dtype=np.float32)
                        self.zero_enabled = False
                    self.zero_calibrating = False
                    self.zero_samples.clear()
                    if self.startup_zero_pending:
                        self.pressure_valid_buffer.clear()
                        self.sync_pending_imu.clear()
                        self.pressure_recording_enabled = True
                        self.startup_zero_pending = False
                        print("[PRESSURE] Startup zero calibration completed; pressure recording enabled")

            corrected = np.maximum(raw_vals - self.zero_offset, 0.0) if self.zero_enabled else raw_vals
            self.interaction_pressure_g = float(np.max(corrected))
            if self.pressure_recording_enabled and frame.checksum_ok and not self.zero_calibrating:
                self.interaction_active = pressure_interaction_state(
                    self.interaction_active,
                    self.interaction_pressure_g,
                    self.args.interaction_pressure_threshold,
                    self.args.interaction_release_threshold,
                )
            elif self.zero_calibrating:
                self.interaction_active = False
            csv_vals = pressure_for_csv(
                corrected,
                self.args.transpose,
                self.args.flipud,
                self.args.fliplr,
                rotate_ccw90=(not self.args.no_rotate_ccw90),
            )
            display_vals = pressure_for_display(
                corrected,
                self.args.transpose,
                self.args.flipud,
                self.args.fliplr,
                rotate_ccw90=(not self.args.no_rotate_ccw90),
                interp_plan=self.pressure_interp_plan,
            )
            pressure_record = PressureFrame(
                host_ts=frame.host_ts,
                host_wall_ts_s=frame.host_wall_ts_s,
                values=corrected,
                checksum_ok=frame.checksum_ok,
                csv_values=csv_vals,
            )
            self.pressure_buffer.append(
                TimelineItem(
                    host_ts=frame.host_ts,
                    host_wall_ts_s=frame.host_wall_ts_s,
                    data=PressureVisualData(
                        display_values=display_vals,
                        record=pressure_record,
                        interaction_active=self.interaction_active,
                        interaction_pressure_g=self.interaction_pressure_g,
                    ),
                )
            )

            self.stats["pressure_frames"] += 1
            if not frame.checksum_ok:
                self.stats["pressure_bad_checksum"] += 1
            if self.pressure_recording_enabled and frame.checksum_ok:
                self.pressure_valid_buffer.append(pressure_record)
            if self.pressure_recording_enabled and self.pressure_csv_writer is not None:
                row = [frame.host_ts, frame.host_wall_ts_s, int(frame.checksum_ok)] + csv_vals.reshape(-1).tolist()
                self.pressure_csv_writer.writerow(row)
            if self.pressure_recording_enabled:
                self.flush_sync_rows(frame.host_ts)

    def on_imu(self, frame: ImuFrame) -> None:
        with self.lock:
            rot_sw = imu_rot_sensor_to_world(frame.quat_wxyz, self.args.imu_quat_world_to_sensor)
            if self.imu_init_rot_world is None:
                self.imu_init_rot_world = rot_sw
                self.imu_zero_seq += 1
                self.imu_zero_status_msg = "IMU zero: locked"
            rot_rel = self.imu_init_rot_world.T @ rot_sw
            rot_human = self.racket_init_to_human @ rot_rel
            quat_human = rotmat_to_quat_wxyz(rot_human)
            acc_human_np = (rot_human @ np.asarray(frame.acc_g, dtype=np.float32)).astype(np.float32)
            corrected_frame = CorrectedImuFrame(
                host_ts=frame.host_ts,
                host_wall_ts_s=frame.host_wall_ts_s,
                device_ts_us=frame.device_ts_us,
                qos=frame.qos,
                quat_human_wxyz=quat_human,
                acc_human_g=(float(acc_human_np[0]), float(acc_human_np[1]), float(acc_human_np[2])),
                rot_human=rot_human,
                crc_ok=frame.crc_ok,
                simple_sum_ok=frame.simple_sum_ok,
                zero_seq=self.imu_zero_seq,
            )
            self.imu_buffer.append(TimelineItem(frame.host_ts, frame.host_wall_ts_s, corrected_frame))
            self.stats["imu_frames"] += 1
            if not frame.crc_ok:
                self.stats["imu_bad_crc"] += 1
            if not frame.simple_sum_ok:
                self.stats["imu_bad_simple"] += 1
            if self.imu_csv_writer is not None:
                self.imu_csv_writer.writerow(self.build_imu_row(corrected_frame))
            if self.pressure_recording_enabled:
                self.sync_pending_imu.append(corrected_frame)
                self.flush_sync_rows(frame.host_ts)

    def start_zero_calibration(self, duration_sec: float = 5.0) -> None:
        with self.lock:
            self.zero_duration_sec = duration_sec
            self.zero_enabled = False
            self.zero_calibrating = True
            self.zero_start_ts = time.perf_counter()
            self.zero_samples = []
            self.zero_status_msg = f"{UI_TEXT['zero_running']} ({duration_sec:.1f}s)"
            self.interaction_active = False
        print(f"[PRESSURE] Zero calibration started ({duration_sec:.1f}s)")

    def clear_zero_calibration(self) -> None:
        with self.lock:
            self.zero_enabled = False
            self.zero_calibrating = False
            self.zero_samples.clear()
            self.zero_offset = np.zeros((16, 16), dtype=np.float32)
            self.zero_status_msg = UI_TEXT["zero_cleared"]
            self.interaction_active = False
        print("[PRESSURE] Zero calibration cleared")

    def reset_imu_zero_pose(self) -> None:
        with self.lock:
            self.imu_init_rot_world = None
            self.imu_zero_status_msg = "IMU zero: waiting next frame"
        print("[IMU] Zero pose reset")

    def sample_for_timeline(self, target_ts: float) -> Dict[str, Any]:
        with self.lock:
            pressure_item = self.pressure_buffer.sample_at_or_before(target_ts)
            imu_item = self.imu_buffer.sample_at_or_before(target_ts)
            return {
                "pressure": pressure_item,
                "imu": imu_item,
                "stats": dict(self.stats),
                "zero_enabled": self.zero_enabled,
                "zero_calibrating": self.zero_calibrating,
                "zero_status": self.zero_status_msg,
                "zero_remaining": max(0.0, self.zero_duration_sec - (time.perf_counter() - self.zero_start_ts))
                if self.zero_calibrating
                else 0.0,
                "zero_samples": len(self.zero_samples),
                "imu_zero_status": self.imu_zero_status_msg,
                "interaction_active": self.interaction_active,
                "interaction_pressure_g": self.interaction_pressure_g,
            }

    def maybe_write_clock_sync_sample(self) -> None:
        if self.clock_sync_writer is None or self.args.clock_sync_interval_sec <= 0:
            return
        now = time.perf_counter()
        if now - self.last_clock_sync_ts >= self.args.clock_sync_interval_sec:
            self.clock_sync_writer.writerow(host_clock_row("periodic"))
            self.last_clock_sync_ts = now
