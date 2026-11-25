"""Rotation helpers shared by Xsens, MANUS and racket code (numpy, float64 unless noted)."""

from __future__ import annotations

import math
from typing import Tuple

import numpy as np


def matmul3(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.sum(np.expand_dims(a, axis=-1) * np.expand_dims(b, axis=-3), axis=-2)


def matvec3(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.sum(a * np.expand_dims(b, axis=-2), axis=-1)


def det3(rotmats: np.ndarray) -> np.ndarray:
    mats = np.asarray(rotmats)
    return (
        mats[..., 0, 0] * (mats[..., 1, 1] * mats[..., 2, 2] - mats[..., 1, 2] * mats[..., 2, 1])
        - mats[..., 0, 1] * (mats[..., 1, 0] * mats[..., 2, 2] - mats[..., 1, 2] * mats[..., 2, 0])
        + mats[..., 0, 2] * (mats[..., 1, 0] * mats[..., 2, 1] - mats[..., 1, 1] * mats[..., 2, 0])
    )


def quat_xyzw_to_rotmat(quats: np.ndarray) -> np.ndarray:
    quats = np.asarray(quats, dtype=np.float64)
    if quats.shape[-1] != 4:
        raise ValueError(f"Expected quaternion shape [...,4], got {quats.shape}")
    out_shape = quats.shape[:-1] + (3, 3)
    flat = quats.reshape(-1, 4).copy()
    norms = np.linalg.norm(flat, axis=1, keepdims=True)
    if np.any(~np.isfinite(norms)) or np.any(norms < 1e-8):
        raise ValueError("Invalid zero or non-finite quaternion")
    flat /= norms

    x = flat[:, 0]
    y = flat[:, 1]
    z = flat[:, 2]
    w = flat[:, 3]
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    rotmats = np.empty((flat.shape[0], 3, 3), dtype=np.float64)
    rotmats[:, 0, 0] = 1.0 - 2.0 * (yy + zz)
    rotmats[:, 0, 1] = 2.0 * (xy - wz)
    rotmats[:, 0, 2] = 2.0 * (xz + wy)
    rotmats[:, 1, 0] = 2.0 * (xy + wz)
    rotmats[:, 1, 1] = 1.0 - 2.0 * (xx + zz)
    rotmats[:, 1, 2] = 2.0 * (yz - wx)
    rotmats[:, 2, 0] = 2.0 * (xz - wy)
    rotmats[:, 2, 1] = 2.0 * (yz + wx)
    rotmats[:, 2, 2] = 1.0 - 2.0 * (xx + yy)
    return rotmats.astype(np.float32).reshape(out_shape)


def rotmat_to_quat_xyzw(rotmats: np.ndarray) -> np.ndarray:
    rotmats = np.asarray(rotmats, dtype=np.float64)
    if rotmats.shape[-2:] != (3, 3):
        raise ValueError(f"Expected rotation matrix shape [...,3,3], got {rotmats.shape}")
    out_shape = rotmats.shape[:-2] + (4,)
    mats = rotmats.reshape(-1, 3, 3)
    quats = np.empty((mats.shape[0], 4), dtype=np.float64)

    m00 = mats[:, 0, 0]
    m01 = mats[:, 0, 1]
    m02 = mats[:, 0, 2]
    m10 = mats[:, 1, 0]
    m11 = mats[:, 1, 1]
    m12 = mats[:, 1, 2]
    m20 = mats[:, 2, 0]
    m21 = mats[:, 2, 1]
    m22 = mats[:, 2, 2]
    trace = m00 + m11 + m22

    mask = trace > 0.0
    s = np.sqrt(np.maximum(trace[mask] + 1.0, 0.0)) * 2.0
    quats[mask, 3] = 0.25 * s
    quats[mask, 0] = (m21[mask] - m12[mask]) / s
    quats[mask, 1] = (m02[mask] - m20[mask]) / s
    quats[mask, 2] = (m10[mask] - m01[mask]) / s

    mask_x = ~mask & (m00 > m11) & (m00 > m22)
    s = np.sqrt(np.maximum(1.0 + m00[mask_x] - m11[mask_x] - m22[mask_x], 0.0)) * 2.0
    quats[mask_x, 3] = (m21[mask_x] - m12[mask_x]) / s
    quats[mask_x, 0] = 0.25 * s
    quats[mask_x, 1] = (m01[mask_x] + m10[mask_x]) / s
    quats[mask_x, 2] = (m02[mask_x] + m20[mask_x]) / s

    mask_y = ~mask & ~mask_x & (m11 > m22)
    s = np.sqrt(np.maximum(1.0 + m11[mask_y] - m00[mask_y] - m22[mask_y], 0.0)) * 2.0
    quats[mask_y, 3] = (m02[mask_y] - m20[mask_y]) / s
    quats[mask_y, 0] = (m01[mask_y] + m10[mask_y]) / s
    quats[mask_y, 1] = 0.25 * s
    quats[mask_y, 2] = (m12[mask_y] + m21[mask_y]) / s

    mask_z = ~mask & ~mask_x & ~mask_y
    s = np.sqrt(np.maximum(1.0 + m22[mask_z] - m00[mask_z] - m11[mask_z], 0.0)) * 2.0
    quats[mask_z, 3] = (m10[mask_z] - m01[mask_z]) / s
    quats[mask_z, 0] = (m02[mask_z] + m20[mask_z]) / s
    quats[mask_z, 1] = (m12[mask_z] + m21[mask_z]) / s
    quats[mask_z, 2] = 0.25 * s

    norms = np.linalg.norm(quats, axis=1, keepdims=True)
    if np.any(~np.isfinite(norms)) or np.any(norms < 1e-8):
        raise ValueError("Could not convert rotation matrix to a valid quaternion")
    quats /= norms
    return quats.astype(np.float32).reshape(out_shape)


def rotvec_to_rotmat(rotvecs: np.ndarray) -> np.ndarray:
    rotvecs = np.asarray(rotvecs, dtype=np.float64)
    if rotvecs.shape[-1] != 3:
        raise ValueError(f"Expected rotvec shape [...,3], got {rotvecs.shape}")
    out_shape = rotvecs.shape[:-1] + (3, 3)
    flat = rotvecs.reshape(-1, 3)
    angles = np.linalg.norm(flat, axis=1)
    rotmats = np.tile(np.eye(3, dtype=np.float64), (flat.shape[0], 1, 1))
    valid = angles > 1e-8
    if np.any(valid):
        axes = flat[valid] / angles[valid, None]
        x = axes[:, 0]
        y = axes[:, 1]
        z = axes[:, 2]
        zeros = np.zeros_like(x)
        k = np.stack(
            [
                zeros,
                -z,
                y,
                z,
                zeros,
                -x,
                -y,
                x,
                zeros,
            ],
            axis=1,
        ).reshape(-1, 3, 3)
        sin_angle = np.sin(angles[valid])[:, None, None]
        cos_angle = np.cos(angles[valid])[:, None, None]
        eye = np.eye(3, dtype=np.float64)[None, :, :]
        rotmats[valid] = eye + sin_angle * k + (1.0 - cos_angle) * matmul3(k, k)
    return rotmats.astype(np.float32).reshape(out_shape)


def quat_wxyz_to_rotmat(quat_wxyz: Tuple[float, float, float, float]) -> np.ndarray:
    w, x, y, z = quat_wxyz
    n = float(np.sqrt(w * w + x * x + y * y + z * z))
    if n < 1e-12:
        return np.eye(3, dtype=np.float32)
    w, x, y, z = w / n, x / n, y / n, z / n
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float32,
    )


def rotmat_to_quat_wxyz(rot: np.ndarray) -> Tuple[float, float, float, float]:
    trace = float(rot[0, 0] + rot[1, 1] + rot[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = float(rot[2, 1] - rot[1, 2]) / s
        y = float(rot[0, 2] - rot[2, 0]) / s
        z = float(rot[1, 0] - rot[0, 1]) / s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = math.sqrt(1.0 + float(rot[0, 0]) - float(rot[1, 1]) - float(rot[2, 2])) * 2.0
        w = float(rot[2, 1] - rot[1, 2]) / s
        x = 0.25 * s
        y = float(rot[0, 1] + rot[1, 0]) / s
        z = float(rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = math.sqrt(1.0 + float(rot[1, 1]) - float(rot[0, 0]) - float(rot[2, 2])) * 2.0
        w = float(rot[0, 2] - rot[2, 0]) / s
        x = float(rot[0, 1] + rot[1, 0]) / s
        y = 0.25 * s
        z = float(rot[1, 2] + rot[2, 1]) / s
    else:
        s = math.sqrt(1.0 + float(rot[2, 2]) - float(rot[0, 0]) - float(rot[1, 1])) * 2.0
        w = float(rot[1, 0] - rot[0, 1]) / s
        x = float(rot[0, 2] + rot[2, 0]) / s
        y = float(rot[1, 2] + rot[2, 1]) / s
        z = 0.25 * s
    quat = np.array([w, x, y, z], dtype=np.float32)
    quat /= max(1e-12, float(np.linalg.norm(quat)))
    return float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])


def matrix_to_axis_angle(rotmats: np.ndarray) -> np.ndarray:
    if rotmats.shape[-2:] != (3, 3):
        raise ValueError(f"Expected rotation matrix shape [...,3,3], got {rotmats.shape}")
    quats = rotmat_to_quat_xyzw(rotmats).reshape(-1, 4).astype(np.float64)
    flip = quats[:, 3] < 0.0
    quats[flip] *= -1.0
    quat_vec = quats[:, :3]
    quat_w = np.clip(quats[:, 3], -1.0, 1.0)
    sin_half = np.linalg.norm(quat_vec, axis=1)
    angles = 2.0 * np.arctan2(sin_half, quat_w)
    rotvecs = np.zeros_like(quat_vec)
    valid = sin_half > 1e-8
    rotvecs[valid] = quat_vec[valid] * (angles[valid] / sin_half[valid])[:, None]
    rotvecs[~valid] = 2.0 * quat_vec[~valid]
    return rotvecs.astype(np.float32).reshape(rotmats.shape[:-2] + (3,))


def axis_angle_rotmat_rad(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    axis = normalize_vector(axis, "axis-angle axis")
    x, y, z = axis.astype(np.float64)
    k = np.array(
        [
            [0.0, -z, y],
            [z, 0.0, -x],
            [-y, x, 0.0],
        ],
        dtype=np.float64,
    )
    sin_angle = np.sin(angle_rad)
    cos_angle = np.cos(angle_rad)
    return (np.eye(3, dtype=np.float64) + sin_angle * k + (1.0 - cos_angle) * matmul3(k, k)).astype(np.float32)


def euler_deg_to_rotmat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    rx = math.radians(roll_deg)
    ry = math.radians(pitch_deg)
    rz = math.radians(yaw_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)

    rot_x = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]], dtype=np.float32)
    rot_y = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float32)
    rot_z = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
    return (rot_z @ rot_y @ rot_x).astype(np.float32)


def rotation_angles_deg(rotmats: np.ndarray) -> np.ndarray:
    trace = np.trace(rotmats.reshape(-1, 3, 3), axis1=1, axis2=2)
    cos_angle = np.clip((trace - 1.0) * 0.5, -1.0, 1.0)
    return np.rad2deg(np.arccos(cos_angle)).reshape(rotmats.shape[:-2]).astype(np.float32)


def relative_rotation_error_deg(reference: np.ndarray, estimate: np.ndarray) -> np.ndarray:
    relative = matmul3(np.swapaxes(reference, -1, -2), estimate)
    return rotation_angles_deg(relative)


def normalize_vector(vector: np.ndarray, name: str) -> np.ndarray:
    vector = vector.astype(np.float32, copy=False)
    norm = float(np.linalg.norm(vector))
    if norm < 1e-8:
        raise ValueError(f"Cannot normalize zero-length vector for {name}")
    return (vector / norm).astype(np.float32)


def safe_normalize(v: np.ndarray, fallback: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-8:
        return fallback.astype(np.float32)
    return (v / n).astype(np.float32)


def rotation_between_vectors(source: np.ndarray, target: np.ndarray) -> np.ndarray:
    source = normalize_vector(source, "rotation source")
    target = normalize_vector(target, "rotation target")
    cross = np.cross(source, target).astype(np.float64)
    cross_norm = float(np.linalg.norm(cross))
    dot = float(np.clip(np.sum(source * target), -1.0, 1.0))
    if cross_norm < 1e-8:
        if dot > 0.0:
            return np.eye(3, dtype=np.float32)
        fallback = np.array([1.0, 0.0, 0.0], dtype=np.float32)
        if abs(float(np.sum(source * fallback))) > 0.9:
            fallback = np.array([0.0, 1.0, 0.0], dtype=np.float32)
        axis = normalize_vector(np.cross(source, fallback), "antiparallel rotation axis")
        return axis_angle_rotmat_rad(axis, np.pi)
    x, y, z = cross
    k = np.array(
        [
            [0.0, -z, y],
            [z, 0.0, -x],
            [-y, x, 0.0],
        ],
        dtype=np.float64,
    )
    return (
        np.eye(3, dtype=np.float64)
        + k
        + matmul3(k, k) * ((1.0 - dot) / (cross_norm * cross_norm))
    ).astype(np.float32)


def rotate_points(points: np.ndarray, rot: np.ndarray) -> np.ndarray:
    return (rot @ points.T).T.astype(np.float32, copy=False)


def remove_twist_around_axis(rotmats: np.ndarray, axis: np.ndarray) -> np.ndarray:
    axis = axis.astype(np.float32, copy=False)
    axis_norm = float(np.linalg.norm(axis))
    if axis_norm < 1e-8:
        raise ValueError("Cannot remove twist around a zero-length axis")
    axis = axis / axis_norm

    flat_shape = rotmats.shape[:-2]
    flat_rotmats = rotmats.reshape(-1, 3, 3)
    quats = rotmat_to_quat_xyzw(flat_rotmats).reshape(-1, 4).astype(np.float64)
    quat_vec = quats[:, :3]
    quat_w = quats[:, 3:4]
    twist_vec = np.sum(quat_vec * axis[None, :], axis=1, keepdims=True) * axis[None, :]
    twist_quats = np.concatenate([twist_vec, quat_w], axis=1)
    twist_norms = np.linalg.norm(twist_quats, axis=1, keepdims=True)
    valid = twist_norms[:, 0] > 1e-8
    twist_quats[valid] /= twist_norms[valid]
    twist_quats[~valid] = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)

    twist_rotmats = quat_xyzw_to_rotmat(twist_quats).reshape(-1, 3, 3)
    swing = matmul3(flat_rotmats, np.swapaxes(twist_rotmats, -1, -2))
    return swing.astype(np.float32).reshape(flat_shape + (3, 3))


def clamp_twist_around_axis(rotmats: np.ndarray, axis: np.ndarray, max_angle_deg: float) -> np.ndarray:
    axis = axis.astype(np.float32, copy=False)
    axis_norm = float(np.linalg.norm(axis))
    if axis_norm < 1e-8:
        raise ValueError("Cannot clamp twist around a zero-length axis")
    axis = axis / axis_norm

    flat_shape = rotmats.shape[:-2]
    flat_rotmats = rotmats.reshape(-1, 3, 3)
    quats = rotmat_to_quat_xyzw(flat_rotmats).reshape(-1, 4).astype(np.float64)
    flip = quats[:, 3] < 0.0
    quats[flip] *= -1.0
    quat_vec = quats[:, :3]
    quat_w = quats[:, 3:4]
    signed_axis_part = np.sum(quat_vec * axis[None, :], axis=1)
    twist_vec = signed_axis_part[:, None] * axis[None, :]
    twist_quats = np.concatenate([twist_vec, quat_w], axis=1)
    twist_norms = np.linalg.norm(twist_quats, axis=1, keepdims=True)
    valid = twist_norms[:, 0] > 1e-8
    twist_quats[valid] /= twist_norms[valid]
    twist_quats[~valid] = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)

    signed_angles = 2.0 * np.arctan2(
        np.sum(twist_quats[:, :3] * axis[None, :], axis=1),
        twist_quats[:, 3],
    )
    signed_angles = (signed_angles + np.pi) % (2.0 * np.pi) - np.pi
    limit = np.deg2rad(max_angle_deg)
    clipped_angles = np.clip(signed_angles, -limit, limit)
    twist_rotmats = quat_xyzw_to_rotmat(twist_quats).reshape(-1, 3, 3)
    swing = matmul3(flat_rotmats, np.swapaxes(twist_rotmats, -1, -2))
    clipped_twist = rotvec_to_rotmat(clipped_angles[:, None] * axis[None, :]).reshape(-1, 3, 3)
    return matmul3(swing, clipped_twist).astype(np.float32).reshape(flat_shape + (3, 3))
