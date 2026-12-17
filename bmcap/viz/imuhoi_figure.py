"""Multi-frame aitviewer figures of IMUHOI-format sequences: human, racket and contact.

A few frames of one sequence are laid out left to right in time order along +x, in the
IMUHOI prediction palette (gold human, orange-red object, from vis_IMUHOI.py) on a white
background with no floor.

Racket placement: the converted sequences store a double-integrated IMU position without
drift correction, which wanders away from the hand.  By default the racket grip is
therefore anchored to the right palm while the pressure mat reports contact, and stays
where it was released otherwise (the same rule as the live capture viewer).  The racket
orientation is always the measured TB100 orientation.  ``racket_position="data"`` draws
``obj_trans`` as stored, with IMUHOI's object convention ``scale * R @ (v - centroid) + t``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import torch

from bmcap.imuhoi.edit import NOMINAL_MESH_TO_SENSOR
from bmcap.paths import DEFAULT_BODY_MODEL, DEFAULT_RACKET_OBJ, OUTPUT_ROOT
from bmcap.racket_mesh import load_obj_mesh, load_prepare_racket_mesh
from bmcap.smplh import body_model_output_tensor, call_body_model, create_body_model

IMUHOI_DIR = OUTPUT_ROOT / "imuhoi_realtime"

# RGB of IMUHOI vis_IMUHOI.py prediction lane "orange" (PRED_HUMAN_COLOR / PRED_OBJECT_COLOR / pred_r
# hand).  Opacity and the default aitviewer lights were matched to the reference figure's rendered
# colours (median human ~(202,154,85), object ~(207,117,74) on white).
HUMAN_COLOR = (246 / 255, 153 / 255, 19 / 255, 0.75)
RACKET_COLOR = (255 / 255, 82 / 255, 0 / 255, 0.90)
RACKET_FREE_COLOR = (0.62, 0.62, 0.62, 0.90)  # racket not gripped in that frame
RHAND_CONTACT_COLOR = (0.0, 0.6, 1.0, 1.0)
LHAND_CONTACT_COLOR = (1.0, 0.5, 0.0, 1.0)
# EgoIMU vis_compare3.py foot-contact spheres (ankles).
LFOOT_CONTACT_COLOR = (0.5, 0.0, 0.5, 0.8)
RFOOT_CONTACT_COLOR = (1.0, 0.5, 0.0, 0.8)
HAND_CONTACT_RADIUS = 0.03
FOOT_CONTACT_RADIUS = 0.04

# Wrist + four metacarpophalangeal joints: the palm anchor used by the live viewer.
RIGHT_PALM_JOINTS = [21, 37, 40, 43, 46]
LEFT_PALM_JOINTS = [20, 22, 25, 28, 31]
LEFT_ANKLE, RIGHT_ANKLE = 7, 8


def resolve_sequence_paths(names: Sequence[str], folder: Path = IMUHOI_DIR) -> List[Path]:
    """CLI names -> .pt paths: a path, or a name under output/imuhoi_realtime/; nothing = every .pt there."""
    if not names:
        paths = sorted(Path(folder).glob("*.pt"))
        if not paths:
            raise SystemExit(f"No .pt files in {folder}")
        return paths
    out = []
    for name in names:
        path = Path(name)
        if not path.is_file():
            path = Path(folder) / (name if name.endswith(".pt") else f"{name}.pt")
        if not path.is_file():
            raise SystemExit(f"Sequence not found: {name}")
        out.append(path)
    return out


@dataclass
class ImuhoiSequence:
    path: Path
    name: str
    fps: float
    pose: torch.Tensor  # [T, 66] root + 21 body joints, axis-angle, SMPL Y-up world
    trans: torch.Tensor  # [T, 3]
    betas: torch.Tensor  # [T, B]
    obj_rot_sensor: np.ndarray  # [T, 3, 3] TB100 sensor frame -> world
    obj_rot_mesh: np.ndarray  # [T, 3, 3] raw Racket.obj frame -> world (IMUHOI convention)
    obj_trans: np.ndarray  # [T, 3]
    obj_scale: np.ndarray  # [T]
    mesh_path: Path
    contact: Dict[str, np.ndarray] = field(default_factory=dict)  # bool [T] per label

    @property
    def num_frames(self) -> int:
        return int(self.pose.shape[0])

    def grip(self) -> Optional[np.ndarray]:
        for key in ("rhand_contact", "obj_contact"):
            if key in self.contact:
                return self.contact[key]
        return None


def load_imuhoi_sequence(path: Path) -> ImuhoiSequence:
    data = torch.load(str(path), map_location="cpu")
    pose = torch.as_tensor(data["pose"], dtype=torch.float32)
    frames = int(pose.shape[0])
    betas = torch.as_tensor(data.get("betas", torch.zeros(frames, 16)), dtype=torch.float32)
    if betas.ndim == 1:
        betas = betas[None].expand(frames, -1)
    obj_rot = np.asarray(data["obj_rot"], dtype=np.float32)
    if "obj_mesh_to_sensor_rotation" in data:
        # Sliced sequences already store the calibrated mesh orientation R_mesh = R_sensor @ M.
        mesh_to_sensor = np.asarray(data["obj_mesh_to_sensor_rotation"], dtype=np.float32)
        rot_mesh = obj_rot
        rot_sensor = obj_rot @ mesh_to_sensor.T
    else:
        rot_sensor = obj_rot
        rot_mesh = obj_rot @ NOMINAL_MESH_TO_SENSOR.numpy()
    mesh_path = Path(str(data.get("obj_mesh_path") or data.get("obj_name") or ""))
    if not mesh_path.is_file():
        mesh_path = DEFAULT_RACKET_OBJ  # older conversions point at the pre-refactor obj/ folder
    contact = {}
    for key in ("rhand_contact", "lhand_contact", "obj_contact", "lfoot_contact", "rfoot_contact"):
        if key in data:
            contact[key] = np.asarray(data[key], dtype=np.float32).reshape(-1)[:frames] > 0.5
    obj_scale = np.asarray(data.get("obj_scale", np.full(frames, 0.01)), dtype=np.float32).reshape(-1)
    return ImuhoiSequence(
        path=Path(path),
        name=str(data.get("seq_name") or Path(path).stem),
        fps=float(data.get("frame_rate", 30.0)),
        pose=pose,
        trans=torch.as_tensor(data["trans"], dtype=torch.float32),
        betas=betas,
        obj_rot_sensor=rot_sensor,
        obj_rot_mesh=rot_mesh,
        obj_trans=np.asarray(data["obj_trans"], dtype=np.float32),
        obj_scale=np.broadcast_to(obj_scale, (frames,)).copy(),
        mesh_path=mesh_path,
        contact=contact,
    )


# ---------------------------------------------------------------- body model
def forward_smplh(
    seq: ImuhoiSequence,
    body_model_path: Path = DEFAULT_BODY_MODEL,
    device: str = "cpu",
    keep_vertices: Sequence[int] = (),
    batch_size: int = 256,
) -> Tuple[Dict[int, np.ndarray], np.ndarray, np.ndarray]:
    """SMPL-H (flat hands) for every frame: vertices of ``keep_vertices`` frames, all joints, faces."""
    torch_device = torch.device(device)
    model = create_body_model(Path(body_model_path), int(seq.betas.shape[-1]), torch_device)
    keep = set(int(t) for t in keep_vertices)
    joints, vertices = [], {}
    with torch.no_grad():
        for start in range(0, seq.num_frames, batch_size):
            end = min(seq.num_frames, start + batch_size)
            out = call_body_model(
                model,
                pose_body=seq.pose[start:end, 3:66].to(torch_device),
                pose_hand=torch.zeros(end - start, 90, device=torch_device),
                betas=seq.betas[start:end].to(torch_device),
                root_orient=seq.pose[start:end, :3].to(torch_device),
                trans=seq.trans[start:end].to(torch_device),
            )
            joints.append(body_model_output_tensor(out, "Jtr", "joints").cpu().numpy())
            wanted = [t for t in range(start, end) if t in keep]
            if wanted:
                verts = body_model_output_tensor(out, "v", "vertices").cpu().numpy()
                for t in wanted:
                    vertices[t] = verts[t - start].astype(np.float32)
    faces = model.f.detach().cpu().numpy().astype(np.int64)
    return vertices, np.concatenate(joints).astype(np.float32), faces


# ---------------------------------------------------------------- frame selection
def racket_angular_speed(seq: ImuhoiSequence) -> np.ndarray:
    """Racket angular speed in rad/s from consecutive measured orientations."""
    rot = seq.obj_rot_sensor
    rel = np.einsum("tji,tjk->tik", rot[:-1], rot[1:])
    cos = np.clip((np.trace(rel, axis1=1, axis2=2) - 1.0) / 2.0, -1.0, 1.0)
    speed = np.arccos(cos) * seq.fps
    return np.concatenate([speed, speed[-1:]]) if speed.size else np.zeros(seq.num_frames)


def auto_select_frames(seq: ImuhoiSequence, num_frames: int = 4, window_sec: float = 1.2) -> List[int]:
    """Evenly spaced frames around the fastest racket motion while gripped (one swing)."""
    speed = racket_angular_speed(seq)
    kernel = np.ones(5) / 5.0
    smooth = np.convolve(speed, kernel, mode="same")
    grip = seq.grip()
    candidates = grip if grip is not None and grip.any() else np.ones(seq.num_frames, dtype=bool)
    peak = int(np.argmax(np.where(candidates, smooth, -np.inf)))
    span = max(num_frames - 1, int(round(window_sec * seq.fps)))
    start = int(np.clip(peak - span // 2, 0, max(0, seq.num_frames - 1 - span)))
    end = min(seq.num_frames - 1, start + span)
    return sorted(set(int(round(t)) for t in np.linspace(start, end, num_frames)))


# ---------------------------------------------------------------- geometry
@dataclass
class Marker:
    position: np.ndarray
    color: Tuple[float, float, float, float]
    radius: float
    name: str


@dataclass
class FrameGeometry:
    frame: int
    human: np.ndarray  # [V, 3]
    racket: np.ndarray  # [N, 3]
    gripped: bool
    markers: List[Marker]


@dataclass
class FigureContent:
    sequence: str
    frames: List[FrameGeometry]
    human_faces: np.ndarray
    racket_faces: np.ndarray
    spacing: float


def held_grip_positions(palm: np.ndarray, grip: Optional[np.ndarray]) -> np.ndarray:
    """Grip follows the palm while in contact and stays where it was released (palm before any contact)."""
    if grip is None:
        return palm.copy()
    out = np.empty_like(palm)
    last = None
    for t in range(palm.shape[0]):
        if grip[t] or last is None:
            last = palm[t]
        out[t] = last
    return out


def _yaw_matrix(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float32)


def heading_yaw(root_axis_angle: np.ndarray) -> float:
    """Yaw of the pelvis forward axis (SMPL body +Z) in the world XZ plane."""
    from scipy.spatial.transform import Rotation

    forward = Rotation.from_rotvec(root_axis_angle).as_matrix() @ np.array([0.0, 0.0, 1.0])
    return math.atan2(float(forward[0]), float(forward[2]))


def build_figure(
    seq: ImuhoiSequence,
    frames: Sequence[int],
    body_model_path: Path = DEFAULT_BODY_MODEL,
    device: str = "cpu",
    racket_position: str = "palm",
    spacing: Optional[float] = None,
    gap: float = 0.25,
    face_camera: bool = True,
    yaw_deg: float = 0.0,
    hand_contact: bool = True,
    foot_contact: bool = False,
) -> FigureContent:
    frames = [int(t) for t in frames]
    bad = [t for t in frames if t < 0 or t >= seq.num_frames]
    if bad:
        raise ValueError(f"Frames {bad} outside [0, {seq.num_frames - 1}] of {seq.name}")
    vertices, joints, human_faces = forward_smplh(seq, body_model_path, device, keep_vertices=frames)
    right_palm = joints[:, RIGHT_PALM_JOINTS].mean(axis=1)
    left_palm = joints[:, LEFT_PALM_JOINTS].mean(axis=1)
    grip = seq.grip()

    if racket_position == "palm":
        mesh = load_prepare_racket_mesh(seq.mesh_path, face_budget=8000, align_roll=0.0, align_pitch=0.0, align_yaw=0.0)
        racket_local, racket_faces = mesh.vertices.astype(np.float32), mesh.faces.astype(np.int64)
        grip_pos = held_grip_positions(right_palm, grip)

        def racket_at(t: int) -> np.ndarray:
            return racket_local @ seq.obj_rot_sensor[t].T + grip_pos[t]

    elif racket_position == "data":
        mesh = load_obj_mesh(seq.mesh_path)
        racket_local = (mesh.vertices - mesh.vertices.mean(axis=0)).astype(np.float32)
        racket_faces = mesh.faces.astype(np.int64)

        def racket_at(t: int) -> np.ndarray:
            return seq.obj_scale[t] * (racket_local @ seq.obj_rot_mesh[t].T) + seq.obj_trans[t]

    else:
        raise ValueError(f"Unknown racket_position {racket_position!r}")

    yaw = math.radians(yaw_deg)
    if face_camera:
        yaw -= heading_yaw(seq.pose[frames[0], :3].numpy())
    rot = _yaw_matrix(yaw)

    placed = []
    for t in frames:
        pelvis = joints[t, 0]
        shift = np.array([pelvis[0], 0.0, pelvis[2]], dtype=np.float32)

        def place(points: np.ndarray) -> np.ndarray:
            return (np.asarray(points, dtype=np.float32) - shift) @ rot.T

        def active(label: str) -> bool:
            return label in seq.contact and bool(seq.contact[label][t])

        markers = []
        if hand_contact and active("rhand_contact"):
            markers.append(Marker(place(right_palm[t]), RHAND_CONTACT_COLOR, HAND_CONTACT_RADIUS, "RHandContact"))
        if hand_contact and active("lhand_contact"):
            markers.append(Marker(place(left_palm[t]), LHAND_CONTACT_COLOR, HAND_CONTACT_RADIUS, "LHandContact"))
        if foot_contact and active("lfoot_contact"):
            markers.append(Marker(place(joints[t, LEFT_ANKLE]), LFOOT_CONTACT_COLOR, FOOT_CONTACT_RADIUS, "LFootContact"))
        if foot_contact and active("rfoot_contact"):
            markers.append(Marker(place(joints[t, RIGHT_ANKLE]), RFOOT_CONTACT_COLOR, FOOT_CONTACT_RADIUS, "RFootContact"))
        placed.append(
            FrameGeometry(
                frame=t,
                human=place(vertices[t]),
                racket=place(racket_at(t)),
                gripped=bool(grip[t]) if grip is not None else True,
                markers=markers,
            )
        )

    if spacing is None:
        spacing = max(float(f.human[:, 0].max() - f.human[:, 0].min()) for f in placed) + gap
    for k, f in enumerate(placed):
        offset = np.array([k * spacing, 0.0, 0.0], dtype=np.float32)
        f.human = f.human + offset
        f.racket = f.racket + offset
        for m in f.markers:
            m.position = m.position + offset
    return FigureContent(seq.name, placed, human_faces, racket_faces, float(spacing))


# ---------------------------------------------------------------- camera + rendering
def fit_camera(
    points: np.ndarray,
    width: int,
    height: int,
    fov_deg: float = 45.0,
    elevation_deg: float = 12.0,
    azimuth_deg: float = 0.0,
    margin: float = 0.04,
) -> Tuple[np.ndarray, np.ndarray]:
    """Camera position/target that frames ``points`` for a perspective camera (azimuth 0 = from +Z)."""
    lo, hi = points.min(axis=0), points.max(axis=0)
    center = 0.5 * (lo + hi)
    el, az = math.radians(elevation_deg), math.radians(azimuth_deg)
    back = np.array([math.sin(az) * math.cos(el), math.sin(el), math.cos(az) * math.cos(el)])
    right = np.cross(np.array([0.0, 1.0, 0.0]), back)
    right /= np.linalg.norm(right)
    up = np.cross(back, right)
    rel = points - center
    x, y, z = rel @ right, rel @ up, rel @ back
    tan_y = math.tan(math.radians(fov_deg) / 2.0) * (1.0 - margin)
    tan_x = tan_y * width / height
    distance = float(np.max(np.maximum(z + np.abs(x) / tan_x, z + np.abs(y) / tan_y)))
    return center + back * distance, center


def crop_to_content(path: Path, pad: int = 24, threshold: int = 250) -> None:
    from PIL import Image

    img = Image.open(path).convert("RGB")
    arr = np.asarray(img)
    mask = (arr < threshold).any(axis=2)
    if not mask.any():
        return
    rows, cols = np.where(mask.any(axis=1))[0], np.where(mask.any(axis=0))[0]
    box = (
        max(0, int(cols[0]) - pad),
        max(0, int(rows[0]) - pad),
        min(arr.shape[1], int(cols[-1]) + pad + 1),
        min(arr.shape[0], int(rows[-1]) + pad + 1),
    )
    img.crop(box).save(path)


def _alpha_values(count: int, gradient: bool) -> List[Optional[float]]:
    if not gradient:
        return [None] * count
    if count == 1:
        return [0.95]
    return np.linspace(0.30, 0.95, count).tolist()  # IMUHOI _build_alpha_gradient


def add_figure_to_scene(scene, content: FigureContent, alpha_gradient: bool = False) -> list:
    from aitviewer.renderables.meshes import Meshes
    from aitviewer.renderables.spheres import Spheres

    nodes = []
    for f, alpha in zip(content.frames, _alpha_values(len(content.frames), alpha_gradient)):
        human_color = HUMAN_COLOR if alpha is None else HUMAN_COLOR[:3] + (alpha,)
        base_racket = RACKET_COLOR if f.gripped else RACKET_FREE_COLOR
        racket_color = base_racket if alpha is None else base_racket[:3] + (alpha,)
        human = Meshes(f.human[None], content.human_faces, name=f"Human-F{f.frame}", color=human_color,
                       gui_affine=False, is_selectable=False)
        human.material.ambient = 0.26
        human.material.diffuse = 0.41
        racket = Meshes(f.racket[None], content.racket_faces, name=f"Racket-F{f.frame}", color=racket_color,
                        gui_affine=False, is_selectable=False)
        racket.material.ambient = 0.24
        nodes += [human, racket]
        for m in f.markers:
            nodes.append(Spheres(m.position[None, None], radius=m.radius, color=m.color,
                                 name=f"{m.name}-F{f.frame}", gui_affine=False, is_selectable=False))
    for node in nodes:
        scene.add(node)
    return nodes


def style_scene(viewer, shadows: bool = False) -> None:
    """White background, no floor/origin, default aitviewer lights, our own camera."""
    viewer.scene.background_color = (1.0, 1.0, 1.0, 1.0)
    viewer.scene.floor.enabled = False
    viewer.scene.origin.enabled = False
    viewer.auto_set_floor = False
    viewer.auto_set_camera_target = False
    viewer.shadows_enabled = shadows
    for light in viewer.scene.lights:
        light.shadow_enabled = shadows


def content_points(content: FigureContent) -> np.ndarray:
    pts = [f.human for f in content.frames] + [f.racket for f in content.frames]
    return np.concatenate(pts, axis=0)
