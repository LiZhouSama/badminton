"""SMPL-H body model loading, kinematic-tree helpers and joint name tables."""

from __future__ import annotations

import functools
import inspect
from pathlib import Path
from typing import Dict, List

import numpy as np
import torch

from bmcap.rotations import det3, matmul3


SMPL24_NAMES = [
    "pelvis",
    "left_hip",
    "right_hip",
    "spine1",
    "left_knee",
    "right_knee",
    "spine2",
    "left_ankle",
    "right_ankle",
    "spine3",
    "left_foot",
    "right_foot",
    "neck",
    "left_collar",
    "right_collar",
    "head",
    "left_shoulder",
    "right_shoulder",
    "left_elbow",
    "right_elbow",
    "left_wrist",
    "right_wrist",
    "left_hand",
    "right_hand",
]


SMPL24_PARENTS = np.array(
    [
        -1,
        0,
        0,
        0,
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        9,
        9,
        9,
        12,
        13,
        14,
        16,
        17,
        18,
        19,
        20,
        21,
    ],
    dtype=np.int64,
)

SMPLH_52_NAMES = [
    "pelvis",
    "left_hip",
    "right_hip",
    "spine1",
    "left_knee",
    "right_knee",
    "spine2",
    "left_ankle",
    "right_ankle",
    "spine3",
    "left_foot",
    "right_foot",
    "neck",
    "left_collar",
    "right_collar",
    "head",
    "left_shoulder",
    "right_shoulder",
    "left_elbow",
    "right_elbow",
    "left_wrist",
    "right_wrist",
    "left_index1",
    "left_index2",
    "left_index3",
    "left_middle1",
    "left_middle2",
    "left_middle3",
    "left_pinky1",
    "left_pinky2",
    "left_pinky3",
    "left_ring1",
    "left_ring2",
    "left_ring3",
    "left_thumb1",
    "left_thumb2",
    "left_thumb3",
    "right_index1",
    "right_index2",
    "right_index3",
    "right_middle1",
    "right_middle2",
    "right_middle3",
    "right_pinky1",
    "right_pinky2",
    "right_pinky3",
    "right_ring1",
    "right_ring2",
    "right_ring3",
    "right_thumb1",
    "right_thumb2",
    "right_thumb3",
]


def read_smplh_parents(body_model_path: Path) -> np.ndarray:
    data = np.load(body_model_path, allow_pickle=True)
    if "kintree_table" not in data.files:
        raise ValueError(f"{body_model_path} does not contain kintree_table")
    kintree = np.asarray(data["kintree_table"], dtype=np.int64)
    if kintree.ndim != 2 or kintree.shape[0] != 2:
        raise ValueError(f"Expected kintree_table [2,J], got {kintree.shape}")
    parent_ids = kintree[0]
    child_ids = kintree[1]
    id_to_index = {int(joint_id): idx for idx, joint_id in enumerate(child_ids)}
    parents = np.full(child_ids.shape[0], -1, dtype=np.int64)
    for idx, parent_id in enumerate(parent_ids):
        if idx == 0:
            continue
        parent_idx = id_to_index.get(int(parent_id))
        if parent_idx is None and 0 <= int(parent_id) < child_ids.shape[0]:
            parent_idx = int(parent_id)
        if parent_idx is None:
            raise ValueError(f"Could not resolve SMPL-H parent id {int(parent_id)} for joint index {idx}")
        parents[idx] = parent_idx
    if parents.shape[0] < 52:
        raise ValueError(f"Expected SMPL-H kintree with at least 52 joints, got {parents.shape[0]}")
    return parents[:52]


def smplh_children(parents: np.ndarray) -> Dict[int, List[int]]:
    children: Dict[int, List[int]] = {}
    for idx, parent_idx in enumerate(parents):
        if int(parent_idx) >= 0:
            children.setdefault(int(parent_idx), []).append(idx)
    return children


def global_to_local_rotmats(global_rotmats: np.ndarray, parents: np.ndarray) -> np.ndarray:
    if global_rotmats.ndim != 4 or global_rotmats.shape[-2:] != (3, 3):
        raise ValueError(f"Expected [T,J,3,3], got {global_rotmats.shape}")
    local = np.zeros_like(global_rotmats, dtype=np.float32)
    local[:, 0] = global_rotmats[:, 0]
    for joint_idx in range(1, global_rotmats.shape[1]):
        parent_idx = int(parents[joint_idx])
        if parent_idx < 0:
            local[:, joint_idx] = global_rotmats[:, joint_idx]
        else:
            local[:, joint_idx] = matmul3(
                np.swapaxes(global_rotmats[:, parent_idx], -1, -2),
                global_rotmats[:, joint_idx],
            )
    return local


def local_to_global_rotmats(local_rotmats: np.ndarray, parents: np.ndarray) -> np.ndarray:
    if local_rotmats.ndim != 4 or local_rotmats.shape[-2:] != (3, 3):
        raise ValueError(f"Expected [T,J,3,3], got {local_rotmats.shape}")
    global_rotmats = np.zeros_like(local_rotmats, dtype=np.float32)
    global_rotmats[:, 0] = local_rotmats[:, 0]
    for joint_idx in range(1, local_rotmats.shape[1]):
        parent_idx = int(parents[joint_idx])
        if parent_idx < 0:
            global_rotmats[:, joint_idx] = local_rotmats[:, joint_idx]
        else:
            global_rotmats[:, joint_idx] = matmul3(
                global_rotmats[:, parent_idx],
                local_rotmats[:, joint_idx],
            )
    return global_rotmats


def check_rotation_orthogonality(name: str, rotmats: np.ndarray, atol: float = 1e-3) -> None:
    eye = np.eye(3, dtype=np.float32)
    err = np.max(np.abs(matmul3(np.swapaxes(rotmats, -1, -2), rotmats) - eye))
    det_values = det3(rotmats.reshape(-1, 3, 3))
    det_min = float(np.min(det_values))
    det_max = float(np.max(det_values))
    if err > atol or det_min < 1.0 - atol or det_max > 1.0 + atol:
        raise ValueError(
            f"{name} rotation check failed: orthogonality max error={err:.6g}, "
            f"det range=({det_min:.6g}, {det_max:.6g})"
        )


def instantiate_body_model(BodyModel, body_model_path: Path, num_betas: int):
    patch_human_body_prior_lbs_dtype_compat()
    model_path = str(body_model_path)
    model_type = "smplh"
    attempts = [
        lambda: BodyModel(bm_fname=model_path, num_betas=num_betas),
        lambda: BodyModel(model_path=model_path, num_betas=num_betas),
        lambda: BodyModel(model_fname=model_path, num_betas=num_betas),
        lambda: BodyModel(model_path, num_betas=num_betas),
        lambda: BodyModel(model_path, model_type=model_type, num_betas=num_betas),
        lambda: BodyModel(model_path, model_type, num_betas=num_betas),
        lambda: BodyModel(bm_fname=model_path),
        lambda: BodyModel(model_path=model_path),
        lambda: BodyModel(model_fname=model_path),
        lambda: BodyModel(model_path, model_type=model_type),
        lambda: BodyModel(model_path, model_type),
        lambda: BodyModel(model_path),
    ]
    errors: List[str] = []
    for build in attempts:
        try:
            return build()
        except TypeError as exc:
            errors.append(str(exc))
    raise TypeError(
        "Could not construct human_body_prior BodyModel with this installation. "
        "Tried bm_fname/model_path/model_fname/positional+model_type variants. Last errors: "
        + " | ".join(errors[-3:])
    )


def patch_human_body_prior_lbs_dtype_compat() -> None:
    """Allow human_body_prior 0.8.x to run with smplx.lbs variants lacking dtype."""
    try:
        import human_body_prior.body_model.body_model as body_model_module
    except ImportError:
        return

    lbs_fn = getattr(body_model_module, "lbs", None)
    if lbs_fn is None:
        return
    try:
        signature = inspect.signature(lbs_fn)
    except (TypeError, ValueError):
        return
    if "dtype" in signature.parameters or getattr(lbs_fn, "_accepts_ignored_dtype", False):
        return

    @functools.wraps(lbs_fn)
    def lbs_accepting_ignored_dtype(*args, dtype=None, **kwargs):
        return lbs_fn(*args, **kwargs)

    lbs_accepting_ignored_dtype._accepts_ignored_dtype = True
    body_model_module.lbs = lbs_accepting_ignored_dtype


def create_body_model(body_model_path: Path, num_betas: int, device: torch.device):
    from human_body_prior.body_model.body_model import BodyModel

    if not body_model_path.exists():
        raise FileNotFoundError(f"SMPL-H body model not found: {body_model_path}")
    model = instantiate_body_model(BodyModel, body_model_path, num_betas)
    model = model.to(device)
    model.eval()
    return model


def call_body_model(
    body_model,
    *,
    pose_body: torch.Tensor,
    pose_hand: torch.Tensor,
    betas: torch.Tensor,
    root_orient: torch.Tensor,
    trans: torch.Tensor,
):
    attempts = [
        lambda: body_model(
            pose_body=pose_body,
            pose_hand=pose_hand,
            betas=betas,
            root_orient=root_orient,
            trans=trans,
        ),
        lambda: body_model(
            body_pose=pose_body,
            left_hand_pose=pose_hand[:, :45],
            right_hand_pose=pose_hand[:, 45:90],
            betas=betas,
            global_orient=root_orient,
            transl=trans,
            return_verts=True,
        ),
    ]
    errors: List[str] = []
    for build in attempts:
        try:
            return build()
        except TypeError as exc:
            errors.append(str(exc))
    raise TypeError(
        "Could not call BodyModel forward with human_body_prior or SMPLX-style arguments. "
        "Last errors: "
        + " | ".join(errors[-2:])
    )


def body_model_output_tensor(output, *names: str) -> torch.Tensor:
    for name in names:
        if hasattr(output, name):
            value = getattr(output, name)
            if value is not None:
                return value
        if isinstance(output, dict) and output.get(name) is not None:
            return output[name]
    raise AttributeError(f"BodyModel output is missing expected tensor field(s): {', '.join(names)}")


def body_model_rest_joints(body_model, num_betas: int, device: torch.device) -> np.ndarray:
    with torch.no_grad():
        out = call_body_model(
            body_model,
            pose_body=torch.zeros(1, 63, dtype=torch.float32, device=device),
            pose_hand=torch.zeros(1, 90, dtype=torch.float32, device=device),
            betas=torch.zeros(1, num_betas, dtype=torch.float32, device=device),
            root_orient=torch.zeros(1, 3, dtype=torch.float32, device=device),
            trans=torch.zeros(1, 3, dtype=torch.float32, device=device),
        )
    return body_model_output_tensor(out, "Jtr", "joints")[0].detach().cpu().numpy().astype(np.float32)


def save_pt(data: Dict[str, object], output: Path) -> None:
    output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(data, output)
