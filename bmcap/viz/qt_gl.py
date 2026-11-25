"""pyqtgraph / Qt OpenGL helpers shared by the realtime viewers."""

from __future__ import annotations

import os
from typing import List, Tuple

import numpy as np


OPENGL_INSTALL_HINT = "pip install PyOpenGL PyOpenGL_accelerate"


def normalize_requested_opengl_mode(mode: str, no_opengl_flag: bool) -> str:
    if no_opengl_flag:
        return "none"
    return mode


def effective_qt_opengl_mode(requested_mode: str) -> str:
    if requested_mode == "auto":
        return "desktop"
    return requested_mode


def configure_qt_opengl_env(qt_opengl_mode: str) -> None:
    if qt_opengl_mode == "desktop":
        os.environ["QT_OPENGL"] = "desktop"
    elif qt_opengl_mode == "software":
        os.environ["QT_OPENGL"] = "software"


def format_opengl_error(err: Exception) -> str:
    msg = str(err).strip()
    low = msg.lower()
    if "no module named 'opengl'" in low:
        return f"{msg}. Install dependency: {OPENGL_INSTALL_HINT}"
    return msg


def qmatrix_from_rot3(rot: np.ndarray, QtGui):
    m = QtGui.QMatrix4x4()
    m.setRow(0, QtGui.QVector4D(float(rot[0, 0]), float(rot[0, 1]), float(rot[0, 2]), 0.0))
    m.setRow(1, QtGui.QVector4D(float(rot[1, 0]), float(rot[1, 1]), float(rot[1, 2]), 0.0))
    m.setRow(2, QtGui.QVector4D(float(rot[2, 0]), float(rot[2, 1]), float(rot[2, 2]), 0.0))
    m.setRow(3, QtGui.QVector4D(0.0, 0.0, 0.0, 1.0))
    return m


def qmatrix_from_pose(rot: np.ndarray, translation: np.ndarray, QtGui):
    transform = qmatrix_from_rot3(rot, QtGui)
    transform.setColumn(
        3,
        QtGui.QVector4D(
            float(translation[0]),
            float(translation[1]),
            float(translation[2]),
            1.0,
        ),
    )
    return transform


def make_stable_gl_view_class(gl):
    class StableGLViewWidget(gl.GLViewWidget):
        @staticmethod
        def _event_pos(event):
            return event.position() if hasattr(event, "position") else event.localPos()

        def mousePressEvent(self, event):
            self.mousePos = self._event_pos(event)
            event.accept()

        def mouseReleaseEvent(self, event):
            if hasattr(self, "mousePos"):
                del self.mousePos
            event.accept()

    return StableGLViewWidget


def smplh_vertices_to_pyqtgraph(vertices: np.ndarray) -> np.ndarray:
    display_vertices = np.empty_like(vertices)
    display_vertices[..., 0] = vertices[..., 0]
    display_vertices[..., 1] = -vertices[..., 2]
    display_vertices[..., 2] = vertices[..., 1]
    return display_vertices


def make_balanced_body_shader():
    """Return a camera-relative shader with enough fill light for dark poses."""
    from pyqtgraph.opengl.shaders import FragmentShader, ShaderProgram, VertexShader

    return ShaderProgram(
        "balanced_body",
        [
            VertexShader(
                """
                uniform mat4 u_mvp;
                uniform mat3 u_normal;
                attribute vec4 a_position;
                attribute vec3 a_normal;
                attribute vec4 a_color;
                varying vec4 v_color;
                varying vec3 v_normal;
                void main() {
                    v_normal = normalize(u_normal * a_normal);
                    v_color = a_color;
                    gl_Position = u_mvp * a_position;
                }
                """
            ),
            FragmentShader(
                """
                #ifdef GL_ES
                precision mediump float;
                #endif
                varying vec4 v_color;
                varying vec3 v_normal;
                void main() {
                    vec3 n = normalize(v_normal);
                    float key = abs(dot(n, normalize(vec3(-0.4, -0.6, 0.7))));
                    float fill = abs(dot(n, normalize(vec3(0.7, 0.2, 0.4))));
                    float brightness = 0.48 + 0.38 * key + 0.14 * fill;
                    gl_FragColor = vec4(v_color.rgb * brightness, v_color.a);
                }
                """
            ),
        ],
    )


def make_checkerboard_floor(
    gl,
    *,
    size: float = 4.0,
    tile_size: float = 0.5,
    z: float = -0.005,
):
    """Build an opaque, unlit checkerboard centered on the world origin."""
    tile_count = max(2, int(round(size / tile_size)))
    actual_size = tile_count * tile_size
    start = -0.5 * actual_size
    vertices: List[List[float]] = []
    faces: List[List[int]] = []
    face_colors: List[Tuple[float, float, float, float]] = []
    colors = (
        (0.20, 0.23, 0.27, 1.0),
        (0.46, 0.50, 0.54, 1.0),
    )

    for row in range(tile_count):
        for col in range(tile_count):
            x0 = start + col * tile_size
            x1 = x0 + tile_size
            y0 = start + row * tile_size
            y1 = y0 + tile_size
            base = len(vertices)
            vertices.extend(
                [
                    [x0, y0, z],
                    [x1, y0, z],
                    [x1, y1, z],
                    [x0, y1, z],
                ]
            )
            faces.extend([[base, base + 1, base + 2], [base, base + 2, base + 3]])
            color = colors[(row + col) % 2]
            face_colors.extend([color, color])

    floor = gl.GLMeshItem(
        vertexes=np.asarray(vertices, dtype=np.float32),
        faces=np.asarray(faces, dtype=np.uint32),
        faceColors=np.asarray(face_colors, dtype=np.float32),
        smooth=False,
        computeNormals=False,
        drawEdges=False,
        drawFaces=True,
        shader=None,
    )
    floor.setGLOptions("opaque")
    return floor
