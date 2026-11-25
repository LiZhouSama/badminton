"""Realtime Xsens pipeline: UDP capture thread -> SMPL-H retarget thread -> periodic .pt checkpoints.

Raw MVN CSV files are written by bmcap.xsens.mvn_udp; the retarget thread consumes decoded
pose rows directly from memory.
"""

from __future__ import annotations

import argparse
import os
import platform
import queue
import threading
import time
from collections import Counter
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import torch

from bmcap.rotations import matrix_to_axis_angle
from bmcap.smplh import (
    SMPL24_NAMES,
    SMPLH_52_NAMES,
    body_model_output_tensor,
    body_model_rest_joints,
    call_body_model,
    check_rotation_orthogonality,
    create_body_model,
    global_to_local_rotmats,
    local_to_global_rotmats,
    read_smplh_parents,
)
from bmcap.timeline import TimelineBuffer, TimelineItem
from bmcap.utils import estimate_fps, select_device
from bmcap.xsens.retarget import (
    FINGER_DISTAL_AXIS_SEGMENTS,
    FINGER_SWING_POSITION_PAIRS,
    FramePose,
    HAND_JOINT_MVN_PAIRS,
    HAND_MVN_TO_SMPLH,
    MVN_BODY_TO_SMPL24,
    RetargetConfig,
    SegmentPose,
    THUMB_SWING_POSITION_PAIRS,
    WRIST_TWIST_LIMIT_DEG,
    build_hand_retarget_cache,
    build_smpl24_global_rotmats,
    build_smplh_global_rotmats,
    compute_trans_from_pelvis,
    position_m_from_row,
    quat_wxyz_row_to_rotmat,
    remove_arm_twist_keep_measured_wrists,
    remove_arm_twist_preserve_measured_hand_global,
    validate_mvn_frames,
)
from bmcap.xsens import mvn_udp


@dataclass
class RealtimeSmplhFrame:
    sample_counter: int
    time_code_ms: int
    pose: np.ndarray
    root_orient: np.ndarray
    pose_body: np.ndarray
    pose_hand: np.ndarray
    trans: np.ndarray
    betas: np.ndarray
    vertices: Optional[np.ndarray] = None
    right_palm_position: Optional[np.ndarray] = None
    host_wall_ts_s: float = float("nan")
    host_perf_ts_s: float = float("nan")


class SharedRealtimeState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.counters: Counter = Counter()
        self.latest_vertices: Optional[np.ndarray] = None
        self.latest_vertices_sample_counter: Optional[int] = None
        self.latest_vertices_host_wall_ts_s: Optional[float] = None
        self.latest_vertices_host_perf_ts_s: Optional[float] = None
        self.latest_right_palm_position: Optional[np.ndarray] = None
        self.latest_sample_counter: Optional[int] = None
        self.latest_time_code_ms: Optional[int] = None
        self.latest_host_wall_ts_s: Optional[float] = None
        self.latest_host_perf_ts_s: Optional[float] = None
        self.latest_error: str = ""
        self.capture_stats: Optional[Dict[str, int]] = None
        self.final_pt_path: Optional[Path] = None
        self.checkpoint_pt_path: Optional[Path] = None


class RealtimeSmplhRetargeter:
    def __init__(
        self,
        body_model_path: Path,
        num_betas: int,
        device_arg: str,
        config: RetargetConfig,
    ) -> None:
        self.body_model_path = body_model_path
        self.num_betas = num_betas
        self.device = select_device(device_arg)
        self.config = config
        self.body_model = create_body_model(body_model_path, num_betas, self.device)
        self.rest_joints = body_model_rest_joints(self.body_model, num_betas, self.device)
        self.rest_root = self.rest_joints[0]
        self.smplh_parents = read_smplh_parents(body_model_path)
        self.hand_retarget_cache = build_hand_retarget_cache(self.smplh_parents, self.rest_joints)
        self.faces = self.body_model.f.detach().cpu().numpy().astype(np.int32)

    def retarget_frame(self, frame: FramePose, include_vertices: bool) -> RealtimeSmplhFrame:
        frames = [frame]
        smpl24_global = build_smpl24_global_rotmats(
            frames,
            arm_correction=self.config.arm_correction,
        )
        smplh_global = build_smplh_global_rotmats(
            frames=frames,
            smpl24_global=smpl24_global,
            smplh_parents=self.smplh_parents,
            rest_joints=self.rest_joints,
            hand_cache=self.hand_retarget_cache,
        )
        smplh_local_raw = global_to_local_rotmats(smplh_global, self.smplh_parents)
        if self.config.arm_twist_filter == "none":
            smplh_local = smplh_local_raw.copy()
        elif self.config.arm_twist_filter == "preserve_hand_global":
            smplh_local = remove_arm_twist_preserve_measured_hand_global(
                global_rotmats=smplh_global,
                local_rotmats=smplh_local_raw,
                parents=self.smplh_parents,
                rest_joints=self.rest_joints,
            )
        elif self.config.arm_twist_filter == "keep_measured_wrist":
            smplh_local = remove_arm_twist_keep_measured_wrists(
                global_rotmats=smplh_global,
                local_rotmats=smplh_local_raw,
                parents=self.smplh_parents,
                rest_joints=self.rest_joints,
            )
        else:
            raise ValueError(f"Unsupported arm twist filter mode: {self.config.arm_twist_filter!r}")

        smplh_global_reconstructed = local_to_global_rotmats(smplh_local, self.smplh_parents)
        check_rotation_orthogonality("smpl24_global", smpl24_global)
        check_rotation_orthogonality("smplh_global", smplh_global)
        check_rotation_orthogonality("smplh_local", smplh_local)
        check_rotation_orthogonality("smplh_global_reconstructed", smplh_global_reconstructed)

        root_orient = matrix_to_axis_angle(smplh_global_reconstructed[:, 0])
        local_axis = matrix_to_axis_angle(smplh_local)
        pose_body = local_axis[:, 1:22].reshape(1, 63).astype(np.float32)
        pose_hand = local_axis[:, 22:52].reshape(1, 90).astype(np.float32)
        trans = compute_trans_from_pelvis(frames, root_orient, self.rest_root)
        pose = np.concatenate([root_orient, pose_body, pose_hand], axis=1).astype(np.float32)
        betas = np.zeros((1, self.num_betas), dtype=np.float32)

        vertices = None
        right_palm_position = None
        if include_vertices:
            vertices, joints = self._forward_vertices_and_joints(
                root_orient,
                pose_body,
                pose_hand,
                trans,
                betas,
            )
            # SMPL-H has no explicit palm-center joint. Averaging the wrist and
            # four metacarpophalangeal joints gives a stable point inside the
            # palm and avoids coupling the racket anchor to finger flexion.
            if joints.shape[0] > 46:
                right_palm_position = np.mean(
                    joints[[21, 37, 40, 43, 46]],
                    axis=0,
                    dtype=np.float32,
                ).astype(np.float32)
            elif joints.shape[0] > 21:
                right_palm_position = joints[21].copy()
        return RealtimeSmplhFrame(
            sample_counter=frame.sample_counter,
            time_code_ms=frame.time_code_ms,
            pose=pose[0],
            root_orient=root_orient[0].astype(np.float32),
            pose_body=pose_body[0],
            pose_hand=pose_hand[0],
            trans=trans[0],
            betas=betas[0],
            vertices=vertices,
            right_palm_position=right_palm_position,
        )

    def _forward_vertices_and_joints(
        self,
        root_orient: np.ndarray,
        pose_body: np.ndarray,
        pose_hand: np.ndarray,
        trans: np.ndarray,
        betas: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray]:
        with torch.no_grad():
            out = call_body_model(
                self.body_model,
                pose_body=torch.from_numpy(pose_body).to(self.device),
                pose_hand=torch.from_numpy(pose_hand).to(self.device),
                betas=torch.from_numpy(betas).to(self.device),
                root_orient=torch.from_numpy(root_orient.astype(np.float32)).to(self.device),
                trans=torch.from_numpy(trans).to(self.device),
            )
        vertices = body_model_output_tensor(out, "v", "vertices")[0].detach().cpu().numpy().astype(np.float32)
        joints = body_model_output_tensor(out, "Jtr", "joints")[0].detach().cpu().numpy().astype(np.float32)
        return vertices, joints

    def metadata(self, source_pose_csv: Path) -> Dict[str, object]:
        return {
            "source_mvn_dir": str(source_pose_csv.parent),
            "source_pose_csv": str(source_pose_csv),
            "retarget_mode": "xsens_global_segment_to_smplh_v5",
            "coord_mode": "xsens_zup_to_smpl",
            "body_mapping_profile": "mvnx_to_smpl",
            "hand_mode": "xsens_shifted_position_swing_fingers_and_thumb_stable_distal_axis",
            "thumb_retarget_mode": "xsens_thumb_position_swing_stable_distal_axis",
            "arm_correction": self.config.arm_correction,
            "arm_twist_filter": self.config.arm_twist_filter,
            "wrist_twist_limit_deg": float(WRIST_TWIST_LIMIT_DEG),
            "body_model_path": str(self.body_model_path),
            "smpl24_names": SMPL24_NAMES,
            "smplh_52_names": SMPLH_52_NAMES,
            "smplh_parents": torch.from_numpy(self.smplh_parents.astype(np.int64)),
            "body_mapping": dict(MVN_BODY_TO_SMPL24),
            "hand_mapping": dict(HAND_MVN_TO_SMPLH),
            "hand_joint_mvn_pairs": dict(HAND_JOINT_MVN_PAIRS),
            "finger_position_swing_pairs": dict(FINGER_SWING_POSITION_PAIRS),
            "finger_distal_axis_segments": dict(FINGER_DISTAL_AXIS_SEGMENTS),
            "finger_distal_axis_mode": "first_frame_locked_segment_local_axis",
            "thumb_swing_position_pairs": dict(THUMB_SWING_POSITION_PAIRS),
            "thumb_distal_axis_mode": "first_frame_locked_segment_local_axis",
            "notes": (
                "Realtime Xsens UDP retargeting. CSV rows are written by bmcap.xsens.mvn_udp; "
                "SMPL-H pose/trans are accumulated in memory and checkpointed periodically. "
                "Hand retargeting uses shifted MVN position-chain swing directions for proximal "
                "and middle finger joints, first-frame locked distal segment local axes for finger tips, and distal "
                "thumb first-frame locked distal segment local axes."
            ),
        }


class SmplhPtAccumulator:
    def __init__(self, metadata: Dict[str, object], num_betas: int) -> None:
        self.metadata = metadata
        self.num_betas = num_betas
        self.pose: List[np.ndarray] = []
        self.root_orient: List[np.ndarray] = []
        self.pose_body: List[np.ndarray] = []
        self.pose_hand: List[np.ndarray] = []
        self.trans: List[np.ndarray] = []
        self.betas: List[np.ndarray] = []
        self.sample_counter: List[int] = []
        self.time_code_ms: List[int] = []
        self.host_wall_ts_s: List[float] = []
        self.host_perf_ts_s: List[float] = []

    @property
    def frame_count(self) -> int:
        return len(self.pose)

    def add(self, frame: RealtimeSmplhFrame) -> None:
        self.pose.append(frame.pose.astype(np.float32, copy=True))
        self.root_orient.append(frame.root_orient.astype(np.float32, copy=True))
        self.pose_body.append(frame.pose_body.astype(np.float32, copy=True))
        self.pose_hand.append(frame.pose_hand.astype(np.float32, copy=True))
        self.trans.append(frame.trans.astype(np.float32, copy=True))
        self.betas.append(frame.betas.astype(np.float32, copy=True))
        self.sample_counter.append(int(frame.sample_counter))
        self.time_code_ms.append(int(frame.time_code_ms))
        self.host_wall_ts_s.append(float(frame.host_wall_ts_s))
        self.host_perf_ts_s.append(float(frame.host_perf_ts_s))

    def to_pt_dict(self) -> Dict[str, object]:
        time_code = np.asarray(self.time_code_ms, dtype=np.int64)
        data: Dict[str, object] = dict(self.metadata)
        data.update(
            {
                "pose": self._stack_float(self.pose, 156),
                "trans": self._stack_float(self.trans, 3),
                "root_orient": self._stack_float(self.root_orient, 3),
                "pose_body": self._stack_float(self.pose_body, 63),
                "pose_hand": self._stack_float(self.pose_hand, 90),
                "betas": self._stack_float(self.betas, self.num_betas),
                "sample_counter": torch.from_numpy(np.asarray(self.sample_counter, dtype=np.int64)),
                "time_code_ms": torch.from_numpy(time_code),
                "host_wall_ts_s": torch.from_numpy(np.asarray(self.host_wall_ts_s, dtype=np.float64)),
                "host_perf_ts_s": torch.from_numpy(np.asarray(self.host_perf_ts_s, dtype=np.float64)),
                "fps": estimate_fps(time_code),
                "created_at": datetime.now().isoformat(timespec="seconds"),
                "save_mode": "realtime_periodic_checkpoint",
            }
        )
        return data

    @staticmethod
    def _stack_float(items: Sequence[np.ndarray], width: int) -> torch.Tensor:
        if not items:
            return torch.zeros((0, width), dtype=torch.float32)
        return torch.from_numpy(np.stack(items, axis=0).astype(np.float32, copy=False))

    def save_atomic(self, output: Path) -> None:
        output.parent.mkdir(parents=True, exist_ok=True)
        tmp_output = output.with_name(output.name + ".tmp")
        torch.save(self.to_pt_dict(), tmp_output)
        os.replace(str(tmp_output), str(output))


def frame_from_pose_rows(rows: Sequence[Dict[str, object]]) -> FramePose:
    if not rows:
        raise ValueError("empty pose rows")
    first = rows[0]
    if str(first.get("rotation_format", "")) != "quaternion_wxyz":
        raise ValueError(f"only quaternion pose packets are retargeted, got {first.get('rotation_format')!r}")
    if any(int(row.get("sample_complete", 1)) != 1 for row in rows):
        raise ValueError(f"sample {first.get('sample_counter')} is incomplete")

    sample_counter = int(float(first["sample_counter"]))
    time_code_ms = int(float(first["time_code_ms"]))
    frame = FramePose(sample_counter=sample_counter, time_code_ms=time_code_ms)

    for row in rows:
        if int(float(row["sample_counter"])) != sample_counter:
            raise ValueError("pose rows contain multiple sample counters")
        item_kind = str(row.get("item_kind", ""))
        item_name = str(row.get("item_name", ""))
        pose = SegmentPose(
            rotmat=quat_wxyz_row_to_rotmat(row),
            pos_m=position_m_from_row(row),
            coordinate_system=str(row.get("coordinate_system", "")),
        )
        if item_kind == "body":
            frame.body[item_name] = pose
        elif item_kind == "left_finger":
            frame.left_finger[item_name] = pose
        elif item_kind == "right_finger":
            frame.right_finger[item_name] = pose

    validate_mvn_frames([frame])
    return frame


def host_timestamps_from_pose_rows(rows: Sequence[Dict[str, object]]) -> Tuple[float, float]:
    first = rows[0] if rows else {}
    wall_raw = first.get("host_wall_ts_s", first.get("recv_time_s", "nan"))
    perf_raw = first.get("host_perf_ts_s", "nan")
    return float(wall_raw), float(perf_raw)


def windows_udp_destination_hint() -> str:
    return (
        "Windows UDP hint: in Xsens Network Streamer, set Host to 127.0.0.1 when MVN and this "
        "script run on this Windows PC, or to the physical Windows adapter IPv4 from ipconfig when "
        "streaming from another machine. Uncheck Send Paused. 0.0.0.0 is only a bind/listen address, "
        "not a useful destination host; do not use the WSL 172.x address for Windows Python."
    )


def build_capture_args(args: argparse.Namespace) -> argparse.Namespace:
    return argparse.Namespace(
        bind_ip=args.bind_ip,
        port=args.port,
        output_dir=args.output_dir,
        accept_from=args.accept_from,
        duration_s=args.duration_s,
        max_packets=args.max_packets,
        max_samples=args.max_samples,
        socket_buffer_bytes=args.socket_buffer_bytes,
        recv_bytes=args.recv_bytes,
        pending_timeout_s=args.pending_timeout_s,
        flush_every=args.flush_every,
        print_every=args.print_every,
        clock_sync_interval_s=args.clock_sync_interval_s,
        segment_id_base=args.segment_id_base,
    )


def make_status_lines(
    state: SharedRealtimeState,
    pose_queue: "queue.Queue[List[Dict[str, object]]]",
    start_s: float,
) -> List[str]:
    with state.lock:
        counters = Counter(state.counters)
        sample_counter = state.latest_sample_counter
        time_code_ms = state.latest_time_code_ms
        host_wall_ts_s = state.latest_host_wall_ts_s
        latest_error = state.latest_error
        capture_stats = dict(state.capture_stats) if state.capture_stats is not None else None
        final_pt_path = state.final_pt_path
        checkpoint_pt_path = state.checkpoint_pt_path

    elapsed = max(1e-6, time.monotonic() - start_s)
    lines = [
        "decoded_pose={decoded} retargeted={retargeted} saved={saved} "
        "mesh={mesh} dropped={dropped} skipped={skipped} errors={errors}".format(
            decoded=counters["decoded_pose_samples"],
            retargeted=counters["retargeted_frames"],
            saved=counters["saved_frames"],
            mesh=counters["mesh_frames"],
            dropped=counters["dropped_stale_pose_samples"],
            skipped=counters["skipped_pose_samples"],
            errors=counters["retarget_errors"],
        ),
        "rates: decoded={:.1f}/s retargeted={:.1f}/s queue={}".format(
            counters["decoded_pose_samples"] / elapsed,
            counters["retargeted_frames"] / elapsed,
            pose_queue.qsize(),
        ),
    ]
    if sample_counter is not None:
        lines.append(f"latest sample={sample_counter} time_code_ms={time_code_ms}")
    if host_wall_ts_s is not None:
        lines.append(f"latest host_wall_ts_s={host_wall_ts_s:.6f}")
    if checkpoint_pt_path is not None:
        lines.append(f"checkpoint={checkpoint_pt_path}")
    if final_pt_path is not None:
        lines.append(f"final={final_pt_path}")
    if capture_stats is not None:
        lines.append(
            "capture packets={packets} samples={samples} pose_rows={pose_rows}".format(
                packets=capture_stats.get("packets", 0),
                samples=capture_stats.get("samples_decoded", 0),
                pose_rows=capture_stats.get("pose_rows", 0),
            )
        )
    if latest_error:
        lines.append(f"last error: {latest_error}")
    return lines


def retarget_worker(
    args: argparse.Namespace,
    retargeter: RealtimeSmplhRetargeter,
    pose_queue: "queue.Queue[List[Dict[str, object]]]",
    stop_event: threading.Event,
    state: SharedRealtimeState,
) -> None:
    use_viewer = args.viewer != "none"
    drop_stale = use_viewer and not args.keep_stale_retarget_frames
    mesh_interval_s = 1.0 / max(1.0, float(args.display_fps))
    last_mesh_s = 0.0
    pt_output = args.pt_output or (args.output_dir / "xsens_mvn_smplh_realtime.pt")
    checkpoint_output = pt_output.with_name(pt_output.stem + "_checkpoint.pt")
    metadata = retargeter.metadata(args.output_dir / "mvn_pose_segments.csv")
    metadata.update(
        {
            "viewer_low_latency_drop_stale_frames": bool(drop_stale),
            "keep_stale_retarget_frames": bool(args.keep_stale_retarget_frames),
            "mesh_forward_fps_limit": float(args.display_fps) if use_viewer else 0.0,
        }
    )
    accumulator = SmplhPtAccumulator(
        metadata=metadata,
        num_betas=args.num_betas,
    )
    last_checkpoint_s = time.monotonic()
    last_checkpoint_frames = 0

    try:
        while not stop_event.is_set() or not pose_queue.empty():
            try:
                rows = pose_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                if drop_stale:
                    dropped = 0
                    while True:
                        try:
                            newer_rows = pose_queue.get_nowait()
                        except queue.Empty:
                            break
                        pose_queue.task_done()
                        rows = newer_rows
                        dropped += 1
                    if dropped:
                        with state.lock:
                            state.counters["dropped_stale_pose_samples"] += dropped

                frame = frame_from_pose_rows(rows)
                now_s = time.monotonic()
                include_vertices = use_viewer and (last_mesh_s <= 0.0 or now_s - last_mesh_s >= mesh_interval_s)
                smplh_frame = retargeter.retarget_frame(frame, include_vertices=include_vertices)
                smplh_frame.host_wall_ts_s, smplh_frame.host_perf_ts_s = host_timestamps_from_pose_rows(rows)
                accumulator.add(smplh_frame)
                with state.lock:
                    state.counters["retargeted_frames"] += 1
                    state.counters["saved_frames"] = accumulator.frame_count
                    state.latest_sample_counter = smplh_frame.sample_counter
                    state.latest_time_code_ms = smplh_frame.time_code_ms
                    state.latest_host_wall_ts_s = smplh_frame.host_wall_ts_s
                    state.latest_host_perf_ts_s = smplh_frame.host_perf_ts_s
                    if smplh_frame.vertices is not None:
                        state.latest_vertices = smplh_frame.vertices
                        state.latest_vertices_sample_counter = smplh_frame.sample_counter
                        state.latest_vertices_host_wall_ts_s = smplh_frame.host_wall_ts_s
                        state.latest_vertices_host_perf_ts_s = smplh_frame.host_perf_ts_s
                        state.latest_right_palm_position = smplh_frame.right_palm_position
                        state.counters["mesh_frames"] += 1
                        last_mesh_s = now_s

                now_s = time.monotonic()
                time_due = args.pt_checkpoint_every_s > 0 and now_s - last_checkpoint_s >= args.pt_checkpoint_every_s
                frame_due = (
                    args.pt_checkpoint_every_frames > 0
                    and accumulator.frame_count - last_checkpoint_frames >= args.pt_checkpoint_every_frames
                )
                if accumulator.frame_count > 0 and (time_due or frame_due):
                    accumulator.save_atomic(checkpoint_output)
                    last_checkpoint_s = now_s
                    last_checkpoint_frames = accumulator.frame_count
                    with state.lock:
                        state.checkpoint_pt_path = checkpoint_output
            except Exception as exc:
                with state.lock:
                    state.counters["retarget_errors"] += 1
                    state.latest_error = str(exc)
                    if rows:
                        state.counters["skipped_pose_samples"] += 1
            finally:
                pose_queue.task_done()
    finally:
        accumulator.save_atomic(pt_output)
        with state.lock:
            state.final_pt_path = pt_output


def capture_worker(
    args: argparse.Namespace,
    pose_queue: "queue.Queue[List[Dict[str, object]]]",
    stop_event: threading.Event,
    state: SharedRealtimeState,
) -> None:
    drop_stale = args.viewer != "none" and not args.keep_stale_retarget_frames

    def enqueue_pose_rows(rows: List[Dict[str, object]]) -> None:
        with state.lock:
            state.counters["decoded_pose_samples"] += 1
        while not stop_event.is_set():
            try:
                if drop_stale:
                    pose_queue.put_nowait(rows)
                else:
                    pose_queue.put(rows, timeout=0.1)
                return
            except queue.Full:
                with state.lock:
                    state.counters["queue_full_waits"] += 1
                if drop_stale:
                    try:
                        pose_queue.get_nowait()
                        pose_queue.task_done()
                    except queue.Empty:
                        continue
                    with state.lock:
                        state.counters["dropped_stale_pose_samples"] += 1

    try:
        stats = mvn_udp.capture(
            build_capture_args(args),
            pose_callback=enqueue_pose_rows,
            stop_event=stop_event,
            install_signal_handlers=False,
        )
        with state.lock:
            state.capture_stats = dict(stats)
    except Exception as exc:
        with state.lock:
            state.latest_error = str(exc)
            state.counters["capture_errors"] += 1
    finally:
        stop_event.set()


@dataclass
class RealtimeSmplhRuntime:
    args: argparse.Namespace
    stop_event: threading.Event
    state: SharedRealtimeState
    pose_queue: "queue.Queue[List[Dict[str, object]]]"
    start_s: float
    retargeter: RealtimeSmplhRetargeter
    capture_thread: threading.Thread
    retarget_thread: threading.Thread


def create_realtime_runtime(
    args: argparse.Namespace,
    stop_event: Optional[threading.Event] = None,
) -> RealtimeSmplhRuntime:
    args.output_dir.mkdir(parents=True, exist_ok=True)
    runtime_stop_event = stop_event or threading.Event()
    state = SharedRealtimeState()
    pose_queue: "queue.Queue[List[Dict[str, object]]]" = queue.Queue(maxsize=max(1, args.retarget_queue_size))
    start_s = time.monotonic()

    retargeter = RealtimeSmplhRetargeter(
        body_model_path=args.body_model,
        num_betas=args.num_betas,
        device_arg=args.device,
        config=RetargetConfig(
            arm_correction=args.arm_correction,
            arm_twist_filter=args.arm_twist_filter,
        ),
    )

    capture_thread = threading.Thread(
        target=capture_worker,
        args=(args, pose_queue, runtime_stop_event, state),
        name="xsens-udp-capture",
        daemon=True,
    )
    retarget_thread = threading.Thread(
        target=retarget_worker,
        args=(args, retargeter, pose_queue, runtime_stop_event, state),
        name="xsens-smplh-retarget",
        daemon=True,
    )
    return RealtimeSmplhRuntime(
        args=args,
        stop_event=runtime_stop_event,
        state=state,
        pose_queue=pose_queue,
        start_s=start_s,
        retargeter=retargeter,
        capture_thread=capture_thread,
        retarget_thread=retarget_thread,
    )


def start_realtime_runtime(runtime: RealtimeSmplhRuntime, print_banner: bool = True) -> None:
    args = runtime.args
    if print_banner:
        print(f"[REALTIME] Listening on {args.bind_ip}:{args.port}", flush=True)
        print(f"[REALTIME] CSV output: {args.output_dir}", flush=True)
        print(f"[REALTIME] PT output: {args.pt_output or (args.output_dir / 'xsens_mvn_smplh_realtime.pt')}", flush=True)
        if platform.system() == "Windows":
            print(f"[REALTIME] {windows_udp_destination_hint()}", flush=True)
    runtime.capture_thread.start()
    runtime.retarget_thread.start()


def stop_realtime_runtime(
    runtime: RealtimeSmplhRuntime,
    print_final: bool = True,
    capture_join_timeout: float = 2.0,
    retarget_join_timeout: float = 10.0,
) -> None:
    runtime.stop_event.set()
    if runtime.capture_thread.ident is not None:
        runtime.capture_thread.join(timeout=capture_join_timeout)
    if runtime.retarget_thread.ident is not None:
        runtime.retarget_thread.join(timeout=retarget_join_timeout)
    if not print_final:
        return
    print(
        "[REALTIME] "
        + " | ".join(make_status_lines(runtime.state, runtime.pose_queue, runtime.start_s)),
        flush=True,
    )
    with runtime.state.lock:
        capture_stats = dict(runtime.state.capture_stats) if runtime.state.capture_stats is not None else None
    if platform.system() == "Windows" and capture_stats is not None and capture_stats.get("packets", 0) == 0:
        print(f"[REALTIME] No UDP packets received. {windows_udp_destination_hint()}", flush=True)


@dataclass
class XsensVisualData:
    sample_counter: int
    vertices: np.ndarray
    right_palm_position: Optional[np.ndarray]


def poll_xsens_mesh(
    runtime: Optional[RealtimeSmplhRuntime],
    mesh_buffer: TimelineBuffer,
    last_seen: Dict[str, Optional[int]],
) -> None:
    if runtime is None:
        return
    with runtime.state.lock:
        sample_counter = runtime.state.latest_vertices_sample_counter
        host_ts = runtime.state.latest_vertices_host_perf_ts_s
        host_wall_ts_s = runtime.state.latest_vertices_host_wall_ts_s
        vertices = None if runtime.state.latest_vertices is None else runtime.state.latest_vertices.copy()
        right_palm_position = (
            None
            if runtime.state.latest_right_palm_position is None
            else runtime.state.latest_right_palm_position.copy()
        )
    if sample_counter is None or host_ts is None or vertices is None:
        return
    if last_seen.get("sample_counter") == sample_counter:
        return
    mesh_buffer.append(
        TimelineItem(
            host_ts=host_ts,
            host_wall_ts_s=float("nan") if host_wall_ts_s is None else host_wall_ts_s,
            data=XsensVisualData(
                sample_counter=sample_counter,
                vertices=vertices,
                right_palm_position=right_palm_position,
            ),
        )
    )
    last_seen["sample_counter"] = sample_counter
