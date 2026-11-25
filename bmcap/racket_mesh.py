"""Badminton racket OBJ loading, automatic grip alignment and wireframe fallback geometry."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from bmcap.rotations import euler_deg_to_rotmat, rotate_points, safe_normalize


@dataclass
class ObjMesh:
    vertices: np.ndarray  # (N,3) float32
    faces: np.ndarray  # (M,3) int32
    texcoords: Optional[np.ndarray] = None  # (N,2) float32
    texture_path: Optional[Path] = None
    vertex_colors: Optional[np.ndarray] = None  # (N,4) float32


def parse_obj_index(index_text: str, n_items: int) -> int:
    idx = int(index_text)
    if idx > 0:
        idx -= 1
    elif idx < 0:
        idx = n_items + idx
    else:
        raise ValueError("OBJ indices are 1-based.")
    return idx


def parse_obj_face_token(token: str, n_vertices: int, n_texcoords: int) -> Tuple[int, int]:
    parts = token.split("/")
    if len(parts) == 0 or parts[0] == "":
        raise ValueError("invalid face token")

    v_idx = parse_obj_index(parts[0], n_vertices)
    vt_idx = -1
    if len(parts) >= 2 and parts[1] != "":
        vt_idx = parse_obj_index(parts[1], n_texcoords)
    return v_idx, vt_idx


def parse_obj_mtllib_entries(line_rest: str) -> List[str]:
    rest = line_rest.strip()
    if not rest:
        return []
    entries = [rest]
    for token in rest.split():
        if token not in entries:
            entries.append(token)
    return entries


def resolve_mtl_texture(obj_path: Path, mtllib_entries: List[str]) -> Optional[Path]:
    obj_dir = obj_path.parent
    for entry in mtllib_entries:
        mtl_path = (obj_dir / entry).resolve()
        if not mtl_path.exists():
            continue
        try:
            with mtl_path.open("r", encoding="utf-8", errors="ignore") as fp:
                for raw in fp:
                    line = raw.strip()
                    if not line or line.startswith("#"):
                        continue
                    if not line.lower().startswith("map_kd "):
                        continue
                    tex_rel = line.split(None, 1)[1].strip().strip('"').strip("'")
                    cand = (mtl_path.parent / tex_rel).resolve()
                    if cand.exists():
                        return cand
                    # Fallback for option-style lines where path is the tail token.
                    tail = tex_rel.split()[-1]
                    cand_tail = (mtl_path.parent / tail).resolve()
                    if cand_tail.exists():
                        return cand_tail
        except Exception:
            continue

    # Heuristic fallback for exports that include texture files but no map_Kd bindings.
    tex_dir = obj_dir / "Textures"
    if tex_dir.exists():
        images: List[Path] = []
        for pattern in ("*.png", "*.jpg", "*.jpeg", "*.PNG", "*.JPG", "*.JPEG"):
            images.extend(sorted(tex_dir.glob(pattern)))
        if images:
            def texture_rank(p: Path) -> Tuple[int, int, str]:
                name = p.name.lower()
                uv_score = 0
                if "uv" in name:
                    uv_score += 3
                if "texture" in name:
                    uv_score += 2
                if "handle" in name:
                    uv_score -= 1
                return (-uv_score, len(name), name)

            images.sort(key=texture_rank)
            return images[0].resolve()
    return None


def sample_vertex_colors_from_texture(texcoords: np.ndarray, texture_path: Path, QtGui) -> Optional[np.ndarray]:
    if texcoords is None or texcoords.size == 0:
        return None
    img = QtGui.QImage(str(texture_path))
    if img.isNull():
        return None
    img = img.convertToFormat(QtGui.QImage.Format_RGBA8888)
    w = img.width()
    h = img.height()
    if w <= 1 or h <= 1:
        return None

    colors = np.empty((texcoords.shape[0], 4), dtype=np.float32)
    for i in range(texcoords.shape[0]):
        u = float(texcoords[i, 0]) % 1.0
        v = float(texcoords[i, 1]) % 1.0
        x = int(round(u * (w - 1)))
        y = int(round((1.0 - v) * (h - 1)))
        c = img.pixelColor(x, y)
        colors[i, 0] = c.redF()
        colors[i, 1] = c.greenF()
        colors[i, 2] = c.blueF()
        colors[i, 3] = 1.0
    return colors


def load_obj_mesh(path: Path) -> ObjMesh:
    raw_vertices: List[Tuple[float, float, float]] = []
    raw_texcoords: List[Tuple[float, float]] = []
    out_vertices: List[Tuple[float, float, float]] = []
    out_texcoords: List[Tuple[float, float]] = []
    faces: List[Tuple[int, int, int]] = []
    vt_used_any = False
    remap: dict = {}
    mtllib_entries: List[str] = []

    with path.open("r", encoding="utf-8", errors="ignore") as fp:
        for raw in fp:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("mtllib "):
                mtllib_entries.extend(parse_obj_mtllib_entries(line.split(None, 1)[1]))
                continue
            if line.startswith("v "):
                parts = line.split()
                if len(parts) >= 4:
                    raw_vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
                continue
            if line.startswith("vt "):
                parts = line.split()
                if len(parts) >= 3:
                    raw_texcoords.append((float(parts[1]), float(parts[2])))
                continue
            if not line.startswith("f "):
                continue

            parts = line.split()[1:]
            if len(parts) < 3:
                continue
            corner_indices: List[int] = []
            for token in parts:
                try:
                    v_idx, vt_idx = parse_obj_face_token(token, len(raw_vertices), len(raw_texcoords))
                except Exception:
                    continue
                if not (0 <= v_idx < len(raw_vertices)):
                    continue
                if not (0 <= vt_idx < len(raw_texcoords)):
                    vt_idx = -1
                if vt_idx >= 0:
                    vt_used_any = True

                key = (v_idx, vt_idx)
                idx = remap.get(key)
                if idx is None:
                    idx = len(out_vertices)
                    remap[key] = idx
                    out_vertices.append(raw_vertices[v_idx])
                    if vt_idx >= 0:
                        out_texcoords.append(raw_texcoords[vt_idx])
                    else:
                        out_texcoords.append((0.0, 0.0))
                corner_indices.append(idx)
            if len(corner_indices) < 3:
                continue
            root = corner_indices[0]
            for i in range(1, len(corner_indices) - 1):
                faces.append((root, corner_indices[i], corner_indices[i + 1]))

    if not out_vertices or not faces:
        raise RuntimeError(f"Invalid OBJ mesh: {path}")

    texture_path = resolve_mtl_texture(path, mtllib_entries)
    texcoords = np.asarray(out_texcoords, dtype=np.float32) if vt_used_any else None
    return ObjMesh(
        vertices=np.asarray(out_vertices, dtype=np.float32),
        faces=np.asarray(faces, dtype=np.int32),
        texcoords=texcoords,
        texture_path=texture_path,
    )


def decimate_faces_stride(faces: np.ndarray, budget: int) -> np.ndarray:
    if budget <= 0 or faces.shape[0] <= budget:
        return faces
    stride = int(math.ceil(faces.shape[0] / budget))
    return faces[::stride].astype(np.int32, copy=False)


def compact_mesh(
    vertices: np.ndarray,
    faces: np.ndarray,
    texcoords: Optional[np.ndarray] = None,
    texture_path: Optional[Path] = None,
    vertex_colors: Optional[np.ndarray] = None,
) -> ObjMesh:
    used = np.unique(faces.reshape(-1))
    remap = np.full(vertices.shape[0], -1, dtype=np.int32)
    remap[used] = np.arange(used.size, dtype=np.int32)
    new_faces = remap[faces]
    new_vertices = vertices[used]
    new_texcoords = texcoords[used].astype(np.float32, copy=False) if texcoords is not None else None
    new_vertex_colors = vertex_colors[used].astype(np.float32, copy=False) if vertex_colors is not None else None
    return ObjMesh(
        vertices=new_vertices.astype(np.float32, copy=False),
        faces=new_faces.astype(np.int32, copy=False),
        texcoords=new_texcoords,
        texture_path=texture_path,
        vertex_colors=new_vertex_colors,
    )


def cross_section_spread(points: np.ndarray, axis_idx: int) -> float:
    if points.shape[0] < 8:
        return float("inf")
    ctr = points.mean(axis=0)
    centered = points - ctr[None, :]
    centered[:, axis_idx] = 0.0
    rad = np.linalg.norm(centered, axis=1)
    return float(np.mean(rad))


def auto_align_racket_vertices(vertices: np.ndarray) -> np.ndarray:
    bbox_min = np.min(vertices, axis=0)
    bbox_max = np.max(vertices, axis=0)
    ext = bbox_max - bbox_min
    axis_idx = int(np.argmax(ext))

    axis_vals = vertices[:, axis_idx]
    axis_min = float(np.min(axis_vals))
    axis_max = float(np.max(axis_vals))
    axis_span = max(1e-6, axis_max - axis_min)
    edge_ratio = 0.08
    low_thr = axis_min + edge_ratio * axis_span
    high_thr = axis_max - edge_ratio * axis_span
    low_pts = vertices[axis_vals <= low_thr]
    high_pts = vertices[axis_vals >= high_thr]
    if (low_pts.shape[0] < 32) or (high_pts.shape[0] < 32):
        edge_ratio = 0.12
        low_thr = axis_min + edge_ratio * axis_span
        high_thr = axis_max - edge_ratio * axis_span
        low_pts = vertices[axis_vals <= low_thr]
        high_pts = vertices[axis_vals >= high_thr]
    if (low_pts.shape[0] < 8) or (high_pts.shape[0] < 8):
        # Fallback for very sparse meshes.
        low_thr = float(np.percentile(axis_vals, 5))
        high_thr = float(np.percentile(axis_vals, 95))
        low_pts = vertices[axis_vals <= low_thr]
        high_pts = vertices[axis_vals >= high_thr]

    low_spread = cross_section_spread(low_pts, axis_idx)
    high_spread = cross_section_spread(high_pts, axis_idx)
    butt_pts = low_pts if low_spread <= high_spread else high_pts
    head_pts = high_pts if low_spread <= high_spread else low_pts

    butt_center = butt_pts.mean(axis=0)
    head_center = head_pts.mean(axis=0)
    centered = vertices - butt_center[None, :]

    z_model = safe_normalize(head_center - butt_center, fallback=np.array([1.0, 0.0, 0.0], dtype=np.float32))

    cov = np.cov(centered.T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    y_model = eigvecs[:, int(np.argmin(eigvals))].astype(np.float32)
    y_model = y_model - float(np.dot(y_model, z_model)) * z_model
    y_model = safe_normalize(y_model, fallback=np.array([0.0, 1.0, 0.0], dtype=np.float32))
    x_model = safe_normalize(np.cross(y_model, z_model), fallback=np.array([0.0, 0.0, 1.0], dtype=np.float32))
    y_model = safe_normalize(np.cross(z_model, x_model), fallback=np.array([0.0, 1.0, 0.0], dtype=np.float32))

    model_basis = np.column_stack([x_model, y_model, z_model]).astype(np.float32)
    desired_x = np.array([-1.0, 0.0, 0.0], dtype=np.float32)
    desired_y = np.array([0.0, 1.0, 0.0], dtype=np.float32)
    desired_z = np.array([0.0, 0.0, -1.0], dtype=np.float32)
    desired_basis = np.column_stack([desired_x, desired_y, desired_z]).astype(np.float32)

    rot = desired_basis @ model_basis.T
    return (rot @ centered.T).T.astype(np.float32)


def estimate_handle_center(vertices: np.ndarray) -> np.ndarray:
    z = vertices[:, 2]
    z_min = float(np.min(z))
    z_max = float(np.max(z))
    z_span = max(1e-6, z_max - z_min)

    # Use butt-side slice to stabilize x/y center for the grip area.
    butt_slice = z >= (z_max - 0.10 * z_span)
    if int(np.count_nonzero(butt_slice)) < 100:
        butt_slice = z >= (z_max - 0.18 * z_span)
    if int(np.count_nonzero(butt_slice)) < 20:
        butt_slice = np.ones(vertices.shape[0], dtype=bool)
    butt_pts = vertices[butt_slice]
    center_xy = np.mean(butt_pts[:, :2], axis=0).astype(np.float32)

    # Place origin inside the handle instead of the butt end.
    # 9 cm is a typical badminton grip-center depth; for short models
    # clamp by ratio to avoid overshooting.
    handle_depth = min(0.09, 0.18 * z_span)
    handle_center_z = z_max - handle_depth
    return np.array([center_xy[0], center_xy[1], handle_center_z], dtype=np.float32)


def load_prepare_racket_mesh(
    obj_path: Path,
    face_budget: int,
    align_roll: float,
    align_pitch: float,
    align_yaw: float,
) -> ObjMesh:
    mesh = load_obj_mesh(obj_path)
    vertices_m = mesh.vertices * 0.01
    aligned = auto_align_racket_vertices(vertices_m)
    handle_center = estimate_handle_center(aligned)
    aligned = aligned - handle_center[None, :]
    manual_rot = euler_deg_to_rotmat(align_roll, align_pitch, align_yaw)
    aligned = rotate_points(aligned, manual_rot)
    # Stride decimation breaks surface continuity for textured meshes.
    # Keep full topology when UVs are present so texture can render correctly.
    if mesh.texcoords is not None:
        faces = mesh.faces
    else:
        faces = decimate_faces_stride(mesh.faces, face_budget)
    compact = compact_mesh(aligned, faces, texcoords=mesh.texcoords, texture_path=mesh.texture_path)
    return compact


def build_wireframe_racket_sensor_frame() -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    shaft_len = 0.53
    head_center_z = -0.58
    head_rx = 0.10
    head_rz = 0.14
    face_normal_len = 0.12

    shaft = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, -shaft_len]], dtype=np.float32)
    theta = np.linspace(0.0, 2.0 * np.pi, 73, dtype=np.float32)
    head = np.column_stack(
        [
            head_rx * np.cos(theta),
            np.zeros_like(theta, dtype=np.float32),
            head_center_z + head_rz * np.sin(theta),
        ]
    ).astype(np.float32)
    face_normal = np.array([[0.0, 0.0, head_center_z], [0.0, face_normal_len, head_center_z]], dtype=np.float32)
    # Sensor frame convention for the racket:
    # +Z points from head to butt, and the XOZ plane is parallel to the string bed.
    # Keep handle center at origin for consistent IMU anchoring.
    handle_center_from_butt = 0.17 * shaft_len
    shift = np.array([0.0, 0.0, -handle_center_from_butt], dtype=np.float32)
    shaft = shaft - shift[None, :]
    head = head - shift[None, :]
    face_normal = face_normal - shift[None, :]
    return shaft, head, face_normal


def build_racket_init_to_human_rot() -> np.ndarray:
    # At initialization the racket local frame is rotated +90 deg about the human Y axis.
    return euler_deg_to_rotmat(0.0, 90.0, 0.0)
