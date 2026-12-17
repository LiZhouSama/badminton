"""Load a realtime recording (``output/realtime_timeline_sync/<stamp>/``) for synchronized playback.

Every stream is put on the host ``time.perf_counter()`` timeline that the capture
wrote next to each sample:

* Xsens SMPL-H body  -> ``host_perf_ts_s`` of the raw MVN pose rows
* racket IMU         -> ``imu_host_ts`` in ``dual_sensor/imu.csv``
* pressure mat       -> ``pressure_host_ts`` in ``dual_sensor/pressure.csv``

The values are reconstructed exactly as the live viewer showed them: pressure is
already zero-corrected and oriented in the CSV, IMU quaternions are already in the
human frame, and the grip/attach state reuses the live hysteresis rule.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np
import torch

from bmcap.paths import DEFAULT_BODY_MODEL
from bmcap.rotations import quat_wxyz_to_rotmat
from bmcap.sensors.m1616m import PressureFrame, bilinear_resize_with_plan, build_bilinear_plan
from bmcap.sensors.runtime import PressureVisualData, pressure_interaction_state
from bmcap.sensors.tb100 import CorrectedImuFrame
from bmcap.smplh import body_model_output_tensor, call_body_model, save_pt
from bmcap.timeline import TimelineItem

XSENS_DIR = "xsens_mvn_udp"
DUAL_DIR = "dual_sensor"
REALTIME_PT = "xsens_mvn_smplh_realtime.pt"
# Wrist + four metacarpophalangeal joints: same palm anchor as RealtimeSmplhRetargeter.
PALM_JOINTS = [21, 37, 40, 43, 46]


@dataclass
class Track:
    """A time-sorted stream: ``items[i]`` is the payload valid from ``host_ts[i]`` on."""

    name: str
    host_ts: np.ndarray
    host_wall_ts: np.ndarray
    items: Sequence[object]

    def __len__(self) -> int:
        return len(self.items)

    def index_at(self, t: float) -> Optional[int]:
        """Index of the last sample at or before ``t``; None before the stream starts."""
        idx = int(np.searchsorted(self.host_ts, t, side="right")) - 1
        return idx if idx >= 0 else None

    def item_at(self, t: float) -> Optional[TimelineItem]:
        idx = self.index_at(t)
        if idx is None:
            return None
        return TimelineItem(float(self.host_ts[idx]), float(self.host_wall_ts[idx]), self.items[idx])


@dataclass
class BodyTrack:
    host_ts: np.ndarray
    sample_counter: np.ndarray
    vertices: np.ndarray  # [T, V, 3] float16 to keep long takes in memory
    right_palm: np.ndarray  # [T, 3] float32
    faces: np.ndarray
    source: str

    def index_at(self, t: float) -> Optional[int]:
        idx = int(np.searchsorted(self.host_ts, t, side="right")) - 1
        return idx if idx >= 0 else None


@dataclass
class Recording:
    root: Path
    body: Optional[BodyTrack]
    imu: Optional[Track]
    pressure: Optional[Track]
    racket_position: Optional[np.ndarray]  # [T_body, 3] grip-center position in SMPL-H world, per body frame

    @property
    def t_start(self) -> float:
        return min(float(ts[0]) for ts in self._timelines())

    @property
    def t_end(self) -> float:
        return max(float(ts[-1]) for ts in self._timelines())

    def _timelines(self) -> List[np.ndarray]:
        out = [s.host_ts for s in (self.body, self.imu, self.pressure) if s is not None and len(s.host_ts)]
        if not out:
            raise ValueError(f"No playable streams in {self.root}")
        return out


# ---------------------------------------------------------------- CSV helpers
def _read_numeric_csv(path: Path, columns: Sequence[str]) -> Dict[str, np.ndarray]:
    with path.open(newline="", encoding="utf-8") as fp:
        reader = csv.reader(fp)
        header = next(reader)
        missing = [c for c in columns if c not in header]
        if missing:
            raise ValueError(f"{path} is missing columns {missing}")
        idx = [header.index(c) for c in columns]
        rows = [[row[i] for i in idx] for row in reader if row]
    values = np.array(rows, dtype=np.float64).reshape(-1, len(columns)) if rows else np.zeros((0, len(columns)))
    return {c: values[:, k] for k, c in enumerate(columns)}


def _sort_by_time(host_ts: np.ndarray) -> np.ndarray:
    order = np.argsort(host_ts, kind="stable")
    return order[np.isfinite(host_ts[order])]


# ---------------------------------------------------------------- racket IMU
def load_imu_track(dual_dir: Path) -> Optional[Track]:
    path = dual_dir / "imu.csv"
    if not path.exists():
        return None
    cols = _read_numeric_csv(
        path,
        [
            "imu_host_ts", "imu_host_wall_ts_s", "imu_device_ts_us", "imu_qos", "imu_crc_ok", "imu_simple_ok",
            "imu_zero_seq", "imu_ax_g", "imu_ay_g", "imu_az_g", "imu_qw", "imu_qx", "imu_qy", "imu_qz",
        ],
    )
    order = _sort_by_time(cols["imu_host_ts"])
    frames = []
    for i in order:
        quat = (float(cols["imu_qw"][i]), float(cols["imu_qx"][i]), float(cols["imu_qy"][i]), float(cols["imu_qz"][i]))
        frames.append(
            CorrectedImuFrame(
                host_ts=float(cols["imu_host_ts"][i]),
                host_wall_ts_s=float(cols["imu_host_wall_ts_s"][i]),
                device_ts_us=int(cols["imu_device_ts_us"][i]),
                qos=int(cols["imu_qos"][i]),
                quat_human_wxyz=quat,
                acc_human_g=(float(cols["imu_ax_g"][i]), float(cols["imu_ay_g"][i]), float(cols["imu_az_g"][i])),
                rot_human=quat_wxyz_to_rotmat(quat),
                crc_ok=bool(cols["imu_crc_ok"][i]),
                simple_sum_ok=bool(cols["imu_simple_ok"][i]),
                zero_seq=int(cols["imu_zero_seq"][i]),
            )
        )
    if not frames:
        return None
    return Track("imu", cols["imu_host_ts"][order], cols["imu_host_wall_ts_s"][order], frames)


# ---------------------------------------------------------------- pressure mat
def load_pressure_track(
    dual_dir: Path,
    interp_scale: int,
    attach_threshold_g: float,
    release_threshold_g: float,
) -> Optional[Track]:
    path = dual_dir / "pressure.csv"
    if not path.exists():
        return None
    p_cols = [f"p_{i}" for i in range(256)]
    cols = _read_numeric_csv(path, ["pressure_host_ts", "pressure_host_wall_ts_s", "pressure_checksum_ok", *p_cols])
    order = _sort_by_time(cols["pressure_host_ts"])
    if order.size == 0:
        return None
    values = np.stack([cols[c] for c in p_cols], axis=1).astype(np.float32).reshape(-1, 16, 16)
    plan = build_bilinear_plan(16, 16, max(1, interp_scale))
    items = []
    active = False
    for i in order:
        # The CSV holds zero-corrected values already in display orientation, so the
        # live display image is just the bilinear upsample of the CSV grid.
        csv_vals = values[i]
        checksum_ok = bool(cols["pressure_checksum_ok"][i])
        peak = float(np.max(csv_vals))
        if checksum_ok:
            active = pressure_interaction_state(active, peak, attach_threshold_g, release_threshold_g)
        record = PressureFrame(
            host_ts=float(cols["pressure_host_ts"][i]),
            host_wall_ts_s=float(cols["pressure_host_wall_ts_s"][i]),
            values=csv_vals,
            checksum_ok=checksum_ok,
            csv_values=csv_vals,
        )
        items.append(
            PressureVisualData(
                display_values=bilinear_resize_with_plan(csv_vals, plan),
                record=record,
                interaction_active=active,
                interaction_pressure_g=peak,
            )
        )
    return Track("pressure", cols["pressure_host_ts"][order], cols["pressure_host_wall_ts_s"][order], items)


# ---------------------------------------------------------------- Xsens body
def _sample_host_times(pose_csv: Path) -> Dict[int, float]:
    """First host_perf_ts_s seen for every MVN sample_counter."""
    out: Dict[int, float] = {}
    with pose_csv.open(newline="", encoding="utf-8") as fp:
        reader = csv.reader(fp)
        header = next(reader)
        i_sample = header.index("sample_counter")
        i_perf = header.index("host_perf_ts_s")
        for row in reader:
            if not row:
                continue
            sample = int(float(row[i_sample]))
            if sample not in out:
                out[sample] = float(row[i_perf])
    return out


def load_smplh_sequence(xsens_dir: Path, source: str, body_model_path: Path, device: torch.device) -> tuple:
    """Return (smplh dict, host_perf_ts per frame, description)."""
    if source == "realtime":
        path = xsens_dir / REALTIME_PT
        if not path.exists():
            path = xsens_dir / REALTIME_PT.replace(".pt", "_checkpoint.pt")
        data = torch.load(path, map_location="cpu")
        host_ts = np.asarray(data["host_perf_ts_s"], dtype=np.float64)
        return data, host_ts, f"realtime {path.name} ({host_ts.size} frames, stale frames dropped live)"

    # "full": every captured MVN sample, retargeted offline once and cached next to the folder
    # (same file scripts/xsens_to_smplh.py writes by default).
    from bmcap.xsens.retarget import RetargetConfig, load_mvn_pose_sequence, retarget_sequence

    cache = xsens_dir.with_name(f"{xsens_dir.name}_smplh.pt")
    if cache.exists():
        data = torch.load(cache, map_location="cpu")
        desc = f"full {cache.name} (cached)"
    else:
        print(f"[REPLAY] Retargeting all MVN samples once -> {cache}")
        sequence = load_mvn_pose_sequence(mvn_dir=xsens_dir, frame_stride=1, max_frames=None)
        data = retarget_sequence(
            sequence=sequence,
            body_model_path=body_model_path,
            num_betas=16,
            device=device,
            config=RetargetConfig(arm_correction="none", arm_twist_filter="none"),
        )
        save_pt(data, cache)
        desc = f"full {cache.name}"
    sample_times = _sample_host_times(xsens_dir / "mvn_pose_segments.csv")
    samples = np.asarray(data["sample_counter"]).astype(np.int64)
    host_ts = np.array([sample_times.get(int(s), np.nan) for s in samples], dtype=np.float64)
    return data, host_ts, f"{desc} ({host_ts.size} frames)"


def forward_body(
    data: Dict[str, object],
    body_model_path: Path,
    device: torch.device,
    batch_size: int,
) -> tuple:
    """Run SMPL-H for every frame; return float16 vertices, float32 palm positions and faces."""
    from bmcap.viz.smplh_playback import load_body_model

    betas_all = torch.as_tensor(data["betas"], dtype=torch.float32)
    frames = int(torch.as_tensor(data["pose_body"]).shape[0])
    if betas_all.ndim == 1:
        betas_all = betas_all[None].expand(frames, -1)
    model = load_body_model(body_model_path, int(betas_all.shape[-1]), device)
    fields = {k: torch.as_tensor(data[k], dtype=torch.float32) for k in ("pose_body", "pose_hand", "root_orient", "trans")}
    vertices, palm = [], []
    with torch.no_grad():
        for start in range(0, frames, batch_size):
            end = min(start + batch_size, frames)
            out = call_body_model(
                model,
                pose_body=fields["pose_body"][start:end].to(device),
                pose_hand=fields["pose_hand"][start:end].to(device),
                betas=betas_all[start:end].to(device),
                root_orient=fields["root_orient"][start:end].to(device),
                trans=fields["trans"][start:end].to(device),
            )
            verts = body_model_output_tensor(out, "v", "vertices").detach().cpu().numpy()
            joints = body_model_output_tensor(out, "Jtr", "joints").detach().cpu().numpy()
            vertices.append(verts.astype(np.float16))
            palm.append(joints[:, PALM_JOINTS].mean(axis=1).astype(np.float32))
    faces = model.f.detach().cpu().numpy().astype(np.int32)
    return np.concatenate(vertices), np.concatenate(palm), faces


def load_body_track(
    xsens_dir: Path,
    source: str,
    body_model_path: Path,
    device: torch.device,
    batch_size: int,
) -> Optional[BodyTrack]:
    if source == "none" or not (xsens_dir / "mvn_pose_segments.csv").exists():
        return None
    data, host_ts, desc = load_smplh_sequence(xsens_dir, source, body_model_path, device)
    vertices, palm, faces = forward_body(data, body_model_path, device, batch_size)
    samples = np.asarray(data["sample_counter"]).astype(np.int64)
    order = _sort_by_time(host_ts)
    return BodyTrack(
        host_ts=host_ts[order],
        sample_counter=samples[order],
        vertices=vertices[order],
        right_palm=palm[order],
        faces=faces,
        source=desc,
    )


# ---------------------------------------------------------------- racket placement
def held_racket_positions(
    body: BodyTrack,
    pressure: Optional[Track],
    initial_position: Sequence[float],
    pressure_timeout_s: float,
) -> np.ndarray:
    """Per body frame: the racket grip follows the right palm while gripped and stays where it was released.

    Same rule as the live viewer, but precomputed so seeking gives the same result as playing through.
    """
    position = np.asarray(initial_position, dtype=np.float32)
    out = np.empty((body.host_ts.size, 3), dtype=np.float32)
    for i, t in enumerate(body.host_ts):
        if pressure is not None:
            item = pressure.item_at(float(t))
            gripped = bool(
                item is not None and t - item.host_ts <= pressure_timeout_s and item.data.interaction_active
            )
            if gripped:
                position = body.right_palm[i]
        out[i] = position
    return out


def load_recording(
    root: Path,
    body_source: str = "full",
    body_model_path: Path = DEFAULT_BODY_MODEL,
    device: str = "cpu",
    batch_size: int = 256,
    interp_scale: int = 4,
    attach_threshold_g: float = 100.0,
    release_threshold_g: float = 80.0,
    pressure_timeout_s: float = 0.5,
    initial_racket_position: Sequence[float] = (0.0, 0.0, 0.0),
) -> Recording:
    root = Path(root)
    if not root.is_dir():
        raise FileNotFoundError(f"Recording folder not found: {root}")
    from bmcap.utils import select_device

    torch_device = select_device(device)
    body = load_body_track(root / XSENS_DIR, body_source, body_model_path, torch_device, batch_size)
    imu = load_imu_track(root / DUAL_DIR)
    pressure = load_pressure_track(root / DUAL_DIR, interp_scale, attach_threshold_g, release_threshold_g)
    racket_position = None
    if body is not None:
        racket_position = held_racket_positions(body, pressure, initial_racket_position, pressure_timeout_s)
    return Recording(root=root, body=body, imu=imu, pressure=pressure, racket_position=racket_position)
