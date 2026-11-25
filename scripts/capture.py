#!/usr/bin/env python3
"""Realtime capture: Xsens MVN -> SMPL-H, M1616M pressure mat and TB100 racket IMU in one Qt window.

All sources share one software timeline based on host time.perf_counter().
Each source can connect late or drop out independently; rendering samples the
nearest already-arrived frame for each source at now - sync_latency.

Capture only some sources with --disable-xsens / --disable-dual-sensor /
--disable-pressure / --disable-imu.  Output layout (one folder per run):

    output/realtime_timeline_sync/<stamp>/xsens_mvn_udp/   raw MVN CSV + xsens_mvn_smplh_realtime.pt
    output/realtime_timeline_sync/<stamp>/dual_sensor/     pressure.csv, imu.csv, sync.csv, clock_sync.csv
"""

from __future__ import annotations

import argparse
import os
import platform
import signal
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

# Windows conda stacks can load both LLVM OpenMP and Intel OpenMP when torch,
# numpy/scipy, and Qt/OpenGL are used in one process. This combined viewer is
# intentionally single-process, so set the compatibility escape hatch before
# importing numpy/torch-backed project modules.
os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bmcap.paths import DEFAULT_BODY_MODEL, DEFAULT_RACKET_OBJ, OUTPUT_ROOT  # noqa: E402
from bmcap.sensors.runtime import DualSensorRealtimeRuntime  # noqa: E402
from bmcap.timeline import TimelineBuffer, source_lag_text  # noqa: E402
from bmcap.viz.qt_gl import (  # noqa: E402
    configure_qt_opengl_env,
    effective_qt_opengl_mode,
    normalize_requested_opengl_mode,
)
from bmcap.viz.realtime_viewer import run_combined_viewer  # noqa: E402
from bmcap.xsens import mvn_udp  # noqa: E402
from bmcap.xsens.realtime import (  # noqa: E402
    RealtimeSmplhRuntime,
    create_realtime_runtime,
    poll_xsens_mesh,
    start_realtime_runtime,
    stop_realtime_runtime,
)


def build_xsens_args(args: argparse.Namespace, viewer_enabled: bool) -> argparse.Namespace:
    xsens_output_dir = args.xsens_output_dir or (args.output_root / "xsens_mvn_udp")
    return argparse.Namespace(
        bind_ip=args.xsens_bind_ip,
        port=args.xsens_port,
        output_dir=xsens_output_dir,
        pt_output=args.xsens_pt_output,
        accept_from=args.xsens_accept_from,
        duration_s=args.duration_sec if args.duration_sec > 0 else None,
        max_packets=args.xsens_max_packets,
        max_samples=args.xsens_max_samples,
        socket_buffer_bytes=args.xsens_socket_buffer_bytes,
        recv_bytes=args.xsens_recv_bytes,
        pending_timeout_s=args.xsens_pending_timeout_s,
        flush_every=args.xsens_flush_every,
        print_every=args.xsens_print_every,
        clock_sync_interval_s=args.clock_sync_interval_sec,
        segment_id_base=args.xsens_segment_id_base,
        body_model=args.xsens_body_model,
        device=args.xsens_device,
        num_betas=args.xsens_num_betas,
        arm_correction=args.xsens_arm_correction,
        arm_twist_filter=args.xsens_arm_twist_filter,
        viewer="pyqtgraph" if viewer_enabled else "none",
        display_fps=args.fps,
        pt_checkpoint_every_s=args.xsens_pt_checkpoint_every_s,
        pt_checkpoint_every_frames=args.xsens_pt_checkpoint_every_frames,
        retarget_queue_size=args.xsens_retarget_queue_size,
        keep_stale_retarget_frames=args.xsens_keep_stale_retarget_frames,
        status_every_s=args.status_interval,
    )


def run_headless_status(
    args: argparse.Namespace,
    xsens_runtime: Optional[RealtimeSmplhRuntime],
    dual_runtime: Optional[DualSensorRealtimeRuntime],
    global_stop_event: threading.Event,
    startup_errors: List[str],
) -> None:
    start_ts = time.perf_counter()
    last_print = 0.0
    xsens_mesh_buffer = TimelineBuffer(maxlen=args.timeline_buffer_frames)
    xsens_last_seen: Dict[str, Optional[int]] = {"sample_counter": None}
    while not global_stop_event.is_set():
        now = time.perf_counter()
        if args.duration_sec > 0 and now - start_ts >= args.duration_sec:
            break
        if now - last_print >= args.status_interval:
            target_ts = now - args.sync_latency_ms / 1000.0
            poll_xsens_mesh(xsens_runtime, xsens_mesh_buffer, xsens_last_seen)
            xsens_item = xsens_mesh_buffer.sample_at_or_before(target_ts)
            dual_snapshot = dual_runtime.sample_for_timeline(target_ts) if dual_runtime is not None else None
            pressure_item = dual_snapshot["pressure"] if dual_snapshot is not None else None
            imu_item = dual_snapshot["imu"] if dual_snapshot is not None else None
            pieces = [
                "target={:.6f} lag P={} IMU={} Xsens={}".format(
                    target_ts,
                    source_lag_text(pressure_item, target_ts),
                    source_lag_text(imu_item, target_ts),
                    source_lag_text(xsens_item, target_ts),
                )
            ]
            pieces.extend(startup_errors)
            if xsens_runtime is not None:
                with xsens_runtime.state.lock:
                    counters = dict(xsens_runtime.state.counters)
                pieces.append(f"Xsens retargeted={counters.get('retargeted_frames', 0)} mesh={counters.get('mesh_frames', 0)}")
            if dual_snapshot is not None:
                st = dual_snapshot["stats"]
                pieces.append(f"SAGE P={st.get('pressure_frames', 0)} IMU={st.get('imu_frames', 0)} sync={st.get('synced', 0)}/{st.get('unsynced', 0)}")
                dual_runtime.maybe_write_clock_sync_sample()
            print("[SYNC] " + " | ".join(pieces), flush=True)
            last_print = now
        time.sleep(0.01)


def parse_args() -> argparse.Namespace:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    default_output_root = OUTPUT_ROOT / "realtime_timeline_sync" / stamp
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, default=default_output_root)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--duration-sec", type=float, default=0.0)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--sync-latency-ms", type=float, default=120.0)
    parser.add_argument("--timeline-buffer-frames", type=int, default=20000)
    parser.add_argument("--status-interval", type=float, default=1.0)
    parser.add_argument("--clock-sync-interval-sec", type=float, default=5.0)
    parser.add_argument("--opengl-mode", choices=["auto", "desktop", "software", "none"], default="auto")
    parser.add_argument("--no-opengl", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--disable-xsens", action="store_true")
    parser.add_argument("--disable-dual-sensor", action="store_true")
    parser.add_argument("--self-test", action="store_true", help="Run the synthetic MVN UDP parser test and exit.")

    dual = parser.add_argument_group("SAGE dual sensor")
    dual.add_argument("--pressure-port", default="COM10")
    dual.add_argument("--pressure-baud", type=int, default=115200)
    dual.add_argument("--pressure-range", default="1kg", choices=["1kg", "3kg", "5kg", "10kg", "20kg", "30kg", "50kg", "skip"])
    dual.add_argument("--pressure-cmd-suffix", default="cr", choices=["none", "cr", "lf", "crlf"])
    dual.add_argument("--disable-pressure", action="store_true")
    dual.add_argument("--imu-port", default="COM4")
    dual.add_argument("--imu-baud", type=int, default=115200)
    dual.add_argument("--disable-imu", action="store_true")
    dual.add_argument("--imu-quat-world-to-sensor", action="store_true")
    dual.add_argument("--sync-max-dt-ms", type=float, default=200.0)
    dual.add_argument("--no-dual-csv", action="store_true")
    dual.add_argument("--dual-csv-dir", type=Path, default=None)
    dual.add_argument("--transpose", action="store_true")
    dual.add_argument("--flipud", action="store_true")
    dual.add_argument("--fliplr", action="store_true")
    dual.add_argument("--no-rotate-ccw90", dest="no_rotate_ccw90", action="store_true")
    dual.add_argument("--no-rotate-cw90", dest="no_rotate_ccw90", action="store_true", help=argparse.SUPPRESS)
    dual.add_argument("--interp-scale", type=int, default=4)
    dual.add_argument("--vmax", type=float, default=1000.0)
    dual.add_argument("--queue-size", type=int, default=4096)
    dual.add_argument("--read-chunk", type=int, default=4096)
    dual.add_argument("--racket-obj", default=str(DEFAULT_RACKET_OBJ))
    dual.add_argument("--no-racket-obj", action="store_true")
    dual.add_argument("--racket-face-budget", type=int, default=8000)
    dual.add_argument("--racket-align-roll", type=float, default=0.0)
    dual.add_argument("--racket-align-pitch", type=float, default=0.0)
    dual.add_argument("--racket-align-yaw", type=float, default=0.0)
    dual.add_argument(
        "--interaction-pressure-threshold",
        type=float,
        default=100.0,
        help="Attach the human-view racket when the peak zero-corrected pressure reaches this value in grams.",
    )
    dual.add_argument(
        "--interaction-release-threshold",
        type=float,
        default=80.0,
        help="Release the human-view racket when peak pressure falls to this value in grams.",
    )
    dual.add_argument(
        "--interaction-pressure-timeout-ms",
        type=float,
        default=500.0,
        help="Release attachment when no fresh pressure frame has arrived within this interval.",
    )
    dual.add_argument(
        "--human-racket-initial-position",
        type=float,
        nargs=3,
        metavar=("X", "Y", "Z"),
        default=(0.0, 0.0, 0.0),
        help="Initial grip-center position in the SMPL-H world frame, in meters.",
    )

    xsens = parser.add_argument_group("Xsens MVN SMPL-H")
    xsens.add_argument("--xsens-bind-ip", default="0.0.0.0")
    xsens.add_argument("--xsens-port", type=int, default=mvn_udp.DEFAULT_PORT)
    xsens.add_argument("--xsens-output-dir", type=Path, default=None)
    xsens.add_argument("--xsens-pt-output", type=Path, default=None)
    xsens.add_argument("--xsens-accept-from", default=None)
    xsens.add_argument("--xsens-max-packets", type=int, default=None)
    xsens.add_argument("--xsens-max-samples", type=int, default=None)
    xsens.add_argument("--xsens-socket-buffer-bytes", type=int, default=4 * 1024 * 1024)
    xsens.add_argument("--xsens-recv-bytes", type=int, default=65535)
    xsens.add_argument("--xsens-pending-timeout-s", type=float, default=1.0)
    xsens.add_argument("--xsens-flush-every", type=int, default=100)
    xsens.add_argument("--xsens-print-every", type=int, default=100)
    xsens.add_argument("--xsens-segment-id-base", choices=["auto", "zero", "one"], default="auto")
    xsens.add_argument("--xsens-body-model", type=Path, default=DEFAULT_BODY_MODEL)
    xsens.add_argument("--xsens-device", choices=["auto", "cpu", "cuda"], default="cpu")
    xsens.add_argument("--xsens-num-betas", type=int, default=16)
    xsens.add_argument("--xsens-arm-correction", choices=["none", "xsens_ros2_plus90"], default="none")
    xsens.add_argument(
        "--xsens-arm-twist-filter",
        choices=["none", "preserve_hand_global", "keep_measured_wrist"],
        default="none",
    )
    xsens.add_argument("--xsens-pt-checkpoint-every-s", type=float, default=5.0)
    xsens.add_argument("--xsens-pt-checkpoint-every-frames", type=int, default=0)
    xsens.add_argument("--xsens-retarget-queue-size", type=int, default=1024)
    xsens.add_argument("--xsens-keep-stale-retarget-frames", action="store_true")
    args = parser.parse_args()
    if args.interaction_pressure_threshold < 0.0:
        parser.error("--interaction-pressure-threshold must be non-negative")
    if args.interaction_release_threshold < 0.0:
        parser.error("--interaction-release-threshold must be non-negative")
    if args.interaction_release_threshold > args.interaction_pressure_threshold:
        parser.error("--interaction-release-threshold must not exceed --interaction-pressure-threshold")
    if args.interaction_pressure_timeout_ms <= 0.0:
        parser.error("--interaction-pressure-timeout-ms must be positive")
    return args


def install_signal_handlers(
    global_stop_event: threading.Event,
    xsens_runtime: Optional[RealtimeSmplhRuntime],
    dual_runtime: Optional[DualSensorRealtimeRuntime],
) -> None:
    def request_stop(_signum: int, _frame: object) -> None:
        global_stop_event.set()
        if xsens_runtime is not None:
            xsens_runtime.stop_event.set()
        if dual_runtime is not None:
            dual_runtime.stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)


def main() -> None:
    args = parse_args()
    if args.self_test:
        mvn_udp.run_self_test()
        return

    args.output_root.mkdir(parents=True, exist_ok=True)
    requested_opengl_mode = normalize_requested_opengl_mode(args.opengl_mode, args.no_opengl)
    qt_opengl_mode = effective_qt_opengl_mode(requested_opengl_mode)
    if qt_opengl_mode in ("desktop", "software"):
        configure_qt_opengl_env(qt_opengl_mode)

    global_stop_event = threading.Event()
    xsens_runtime: Optional[RealtimeSmplhRuntime] = None
    dual_runtime: Optional[DualSensorRealtimeRuntime] = None
    startup_errors: List[str] = []

    try:
        if not args.disable_dual_sensor:
            try:
                dual_stop_event = threading.Event()
                dual_runtime = DualSensorRealtimeRuntime(args, stop_event=dual_stop_event)
            except Exception as exc:
                msg = f"SAGE startup failed: {exc}"
                startup_errors.append(msg)
                print(f"[DUAL] {msg}", flush=True)

        install_signal_handlers(global_stop_event, xsens_runtime, dual_runtime)

        if dual_runtime is not None:
            try:
                dual_runtime.start()
            except Exception as exc:
                msg = f"SAGE start failed: {exc}"
                startup_errors.append(msg)
                print(f"[DUAL] {msg}", flush=True)
                dual_runtime.stop()
                dual_runtime = None

        if not args.disable_xsens:
            try:
                xsens_stop_event = threading.Event()
                xsens_args = build_xsens_args(args, viewer_enabled=(not args.headless and qt_opengl_mode != "none"))
                xsens_runtime = create_realtime_runtime(xsens_args, stop_event=xsens_stop_event)
                start_realtime_runtime(xsens_runtime, print_banner=True)
            except Exception as exc:
                msg = f"Xsens startup failed: {exc}"
                startup_errors.append(msg)
                print(f"[REALTIME] {msg}", flush=True)
                if xsens_runtime is not None:
                    stop_realtime_runtime(xsens_runtime, print_final=False)
                xsens_runtime = None
        if platform.system() == "Windows":
            print("[SYNC] Windows online mode active")
        print(f"[SYNC] Output root: {args.output_root}")
        print(f"[SYNC] Timeline latency: {args.sync_latency_ms:.0f} ms")

        if args.headless:
            run_headless_status(args, xsens_runtime, dual_runtime, global_stop_event, startup_errors)
        else:
            run_combined_viewer(
                args,
                xsens_runtime,
                dual_runtime,
                global_stop_event,
                requested_opengl_mode,
                qt_opengl_mode,
                startup_errors,
            )
    finally:
        global_stop_event.set()
        if dual_runtime is not None:
            dual_runtime.stop()
        if xsens_runtime is not None:
            stop_realtime_runtime(xsens_runtime, print_final=True)


if __name__ == "__main__":
    main()
