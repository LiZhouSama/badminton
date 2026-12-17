"""Combined realtime Qt window: pressure heatmap, racket IMU view and Xsens SMPL-H view.

Every panel samples its source on one host-time timeline (``now - sync_latency``),
so sources that connect late or drop out never block the others.
"""

from __future__ import annotations

import argparse
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

from bmcap.racket_mesh import (
    build_wireframe_racket_sensor_frame,
    load_prepare_racket_mesh,
    sample_vertex_colors_from_texture,
)
from bmcap.rotations import rotate_points
from bmcap.sensors.m1616m import PressureFrame
from bmcap.sensors.runtime import UI_TEXT, DualSensorRealtimeRuntime
from bmcap.sensors.tb100 import CorrectedImuFrame
from bmcap.timeline import TimelineBuffer, TimelineItem, source_lag_text
from bmcap.viz.qt_gl import (
    OPENGL_INSTALL_HINT,
    format_opengl_error,
    make_balanced_body_shader,
    make_checkerboard_floor,
    make_stable_gl_view_class,
    qmatrix_from_pose,
    qmatrix_from_rot3,
    smplh_vertices_to_pyqtgraph,
)
from bmcap.xsens.realtime import RealtimeSmplhRuntime, XsensVisualData, poll_xsens_mesh


HUMAN0_TO_VIEW = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float32,
)

# This is the exact coordinate conversion used by smplh_vertices_to_pyqtgraph().
# Use it for every object rendered in the SMPL-H view so racket positions and
# rotations share the body's frame.
SMPL_TO_VIEW = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
        [0.0, 1.0, 0.0],
    ],
    dtype=np.float32,
)

# (color, line width) for the shaft, head and string-normal wireframe polylines.
WIRE_STYLE = (
    ((1.0, 0.9, 0.2, 1.0), 4.0),
    ((0.1, 0.8, 1.0, 1.0), 2.0),
    ((1.0, 0.3, 0.3, 1.0), 2.0),
)


# ---------------------------------------------------------------- racket rendering
@dataclass
class RacketGeometry:
    """Racket geometry in the sensor frame: textured OBJ mesh if available, wireframe otherwise."""

    mesh_kwargs: Optional[Dict[str, Any]]
    wire_points: Sequence[np.ndarray]
    source: str
    error: str = ""


def load_racket_geometry(args: argparse.Namespace, QtGui) -> RacketGeometry:
    wire_points = build_wireframe_racket_sensor_frame()
    if args.no_racket_obj:
        return RacketGeometry(mesh_kwargs=None, wire_points=wire_points, source="wireframe")
    obj_path = Path(args.racket_obj)
    try:
        mesh = load_prepare_racket_mesh(
            obj_path=obj_path,
            face_budget=max(100, args.racket_face_budget),
            align_roll=args.racket_align_roll,
            align_pitch=args.racket_align_pitch,
            align_yaw=args.racket_align_yaw,
        )
        if mesh.texture_path is not None and mesh.texcoords is not None:
            vcolors = sample_vertex_colors_from_texture(mesh.texcoords, mesh.texture_path, QtGui)
            if vcolors is not None:
                mesh.vertex_colors = vcolors
    except Exception as mesh_err:
        return RacketGeometry(
            mesh_kwargs=None,
            wire_points=wire_points,
            source="wireframe",
            error=f"OBJ fallback: {mesh_err}",
        )
    mesh_kwargs: Dict[str, Any] = {
        "vertexes": mesh.vertices,
        "faces": mesh.faces,
        "smooth": False,
        "drawEdges": False,
        "drawFaces": True,
        "shader": "shaded",
    }
    if mesh.vertex_colors is not None:
        mesh_kwargs["vertexColors"] = mesh.vertex_colors
        mesh_kwargs["smooth"] = True
        mesh_kwargs["shader"] = None
    else:
        mesh_kwargs["color"] = (0.87, 0.87, 0.92, 1.0)
    return RacketGeometry(
        mesh_kwargs=mesh_kwargs,
        wire_points=wire_points,
        source=f"obj:{obj_path.name} faces={mesh.faces.shape[0]}",
    )


class RacketItems:
    """One rendered racket instance inside a GL view."""

    def __init__(
        self,
        gl,
        QtGui,
        geometry: RacketGeometry,
        rot_view: np.ndarray,
        pos_view: Optional[np.ndarray] = None,
    ) -> None:
        self.QtGui = QtGui
        self.geometry = geometry
        self.mesh_item = None
        self.wire_items: List[Any] = []
        if geometry.mesh_kwargs is not None:
            self.mesh_item = gl.GLMeshItem(**geometry.mesh_kwargs)
        else:
            for points, (color, width) in zip(geometry.wire_points, WIRE_STYLE):
                self.wire_items.append(
                    gl.GLLinePlotItem(
                        pos=self._place(points, rot_view, pos_view),
                        color=color,
                        width=width,
                        antialias=True,
                        mode="line_strip",
                    )
                )
        self.set_pose(rot_view, pos_view)

    @property
    def items(self) -> List[Any]:
        return [self.mesh_item] if self.mesh_item is not None else list(self.wire_items)

    @staticmethod
    def _place(points: np.ndarray, rot_view: np.ndarray, pos_view: Optional[np.ndarray]) -> np.ndarray:
        placed = rotate_points(points, rot_view)
        return placed if pos_view is None else placed + pos_view

    def set_pose(self, rot_view: np.ndarray, pos_view: Optional[np.ndarray] = None) -> None:
        if self.mesh_item is not None:
            if pos_view is None:
                self.mesh_item.setTransform(qmatrix_from_rot3(rot_view, self.QtGui))
            else:
                self.mesh_item.setTransform(qmatrix_from_pose(rot_view, pos_view, self.QtGui))
            return
        for item, points in zip(self.wire_items, self.geometry.wire_points):
            item.setData(pos=self._place(points, rot_view, pos_view))


# ---------------------------------------------------------------- panels
def _placeholder(QtCore, QtWidgets, text: str):
    label = QtWidgets.QLabel(text)
    label.setWordWrap(True)
    label.setAlignment(QtCore.Qt.AlignCenter)
    return label


class PressurePanel:
    def __init__(self, pg, QtCore, QtWidgets, display_hw: int, vmax: float) -> None:
        self.widget = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(self.widget)
        title = QtWidgets.QLabel("Pressure")
        title.setStyleSheet("font-weight: 600;")
        layout.addWidget(title)
        graphics = pg.GraphicsLayoutWidget()
        layout.addWidget(graphics, stretch=1)
        view_box = graphics.addViewBox(lockAspect=True)
        view_box.setMouseEnabled(x=False, y=False)
        self.image = pg.ImageItem()
        view_box.addItem(self.image)
        view_box.setRange(QtCore.QRectF(0, 0, display_hw, display_hw), padding=0)
        cmap = pg.colormap.get("viridis")
        self.image.setLookupTable(cmap.getLookupTable(0.0, 1.0, 256))
        self.image.setLevels((0, vmax))
        self.image.setImage(np.zeros((display_hw, display_hw), dtype=np.float32), autoLevels=False)
        self.last_ts: Optional[float] = None

    def update(self, pressure_item: Optional[TimelineItem]) -> None:
        if pressure_item is None or pressure_item.host_ts == self.last_ts:
            return
        self.image.setImage(pressure_item.data.display_values, autoLevels=False)
        self.last_ts = pressure_item.host_ts


class ImuRacketView:
    """Racket orientation from the TB100 IMU, shown alone with the human-frame axes."""

    def __init__(self, gl, QtGui, view_cls, geometry: RacketGeometry, racket_init_to_human: np.ndarray) -> None:
        self.widget = view_cls()
        try:
            self.widget.setBackgroundColor((255, 255, 255, 255))
        except Exception:
            pass
        self.widget.opts["distance"] = 2.0
        self.widget.opts["elevation"] = 18.0
        self.widget.opts["azimuth"] = -40.0

        axis_len = 0.25
        for axis_pts_human, axis_color in [
            (np.array([[0.0, 0.0, 0.0], [axis_len, 0.0, 0.0]], dtype=np.float32), (1.0, 0.0, 0.0, 1.0)),
            (np.array([[0.0, 0.0, 0.0], [0.0, axis_len, 0.0]], dtype=np.float32), (0.0, 1.0, 0.0, 1.0)),
            (np.array([[0.0, 0.0, 0.0], [0.0, 0.0, axis_len]], dtype=np.float32), (0.0, 0.0, 1.0, 1.0)),
        ]:
            self.widget.addItem(
                gl.GLLinePlotItem(
                    pos=rotate_points(axis_pts_human, HUMAN0_TO_VIEW),
                    color=axis_color,
                    width=3.0,
                    antialias=True,
                    mode="line_strip",
                )
            )
        self.racket = RacketItems(gl, QtGui, geometry, HUMAN0_TO_VIEW @ racket_init_to_human)
        for item in self.racket.items:
            self.widget.addItem(item)
        self.source = geometry.source
        self.last_ts: Optional[float] = None

    def update(self, imu_item: Optional[TimelineItem]) -> None:
        if imu_item is None or imu_item.host_ts == self.last_ts:
            return
        imu_frame: CorrectedImuFrame = imu_item.data
        self.racket.set_pose(HUMAN0_TO_VIEW @ imu_frame.rot_human)
        self.last_ts = imu_item.host_ts


class XsensBodyView:
    """SMPL-H body mesh, plus a second racket instance that follows the right palm while gripped."""

    def __init__(
        self,
        gl,
        QtGui,
        view_cls,
        faces: np.ndarray,
        racket_geometry: Optional[RacketGeometry],
        racket_init_to_human: Optional[np.ndarray],
        initial_racket_position: Sequence[float],
    ) -> None:
        self.gl = gl
        self.faces = faces
        self.widget = view_cls()
        self.widget.setBackgroundColor("#20262d")
        self.widget.opts["distance"] = 3.0
        self.widget.opts["elevation"] = 15.0
        self.widget.opts["azimuth"] = -65.0
        self.widget.addItem(make_checkerboard_floor(gl))
        self.body_shader = make_balanced_body_shader()
        self.mesh_item = None
        self.last_sample: Optional[int] = None

        self.racket_position_smpl = np.asarray(initial_racket_position, dtype=np.float32)
        self.racket: Optional[RacketItems] = None
        if racket_geometry is not None and racket_init_to_human is not None:
            self.racket = RacketItems(
                gl,
                QtGui,
                racket_geometry,
                SMPL_TO_VIEW @ racket_init_to_human,
                SMPL_TO_VIEW @ self.racket_position_smpl,
            )
            for item in self.racket.items:
                self.widget.addItem(item)

    def update_body(self, xsens_item: Optional[TimelineItem]) -> None:
        if xsens_item is None:
            return
        xsens_data: XsensVisualData = xsens_item.data
        if self.last_sample == xsens_data.sample_counter:
            return
        display_vertices = smplh_vertices_to_pyqtgraph(xsens_data.vertices)
        if self.mesh_item is None:
            self.mesh_item = self.gl.GLMeshItem(
                vertexes=display_vertices,
                faces=self.faces,
                color=(0.26, 0.68, 0.96, 1.0),
                smooth=True,
                drawEdges=False,
                drawFaces=True,
                shader=self.body_shader,
            )
            self.widget.addItem(self.mesh_item)
        else:
            self.mesh_item.setMeshData(vertexes=display_vertices, faces=self.faces)
        self.last_sample = xsens_data.sample_counter

    def update_racket(
        self,
        imu_item: Optional[TimelineItem],
        xsens_item: Optional[TimelineItem],
        interaction_active: bool,
    ) -> None:
        if self.racket is None or imu_item is None:
            return
        right_palm_position = None if xsens_item is None else xsens_item.data.right_palm_position
        if interaction_active and right_palm_position is not None:
            # The prepared racket's origin is the grip center, so assigning the
            # palm center here teleports the handle to the hand and keeps the
            # positions attached until contact ends.
            self.racket_position_smpl = right_palm_position.copy()
        imu_frame: CorrectedImuFrame = imu_item.data
        self.place_racket(imu_frame.rot_human, self.racket_position_smpl)

    def place_racket(self, rot_human: np.ndarray, position_smpl: np.ndarray) -> None:
        """Set the racket pose directly (SMPL-H world frame); used by replay, where positions are precomputed."""
        if self.racket is None:
            return
        self.racket_position_smpl = np.asarray(position_smpl, dtype=np.float32)
        self.racket.set_pose(SMPL_TO_VIEW @ rot_human, SMPL_TO_VIEW @ self.racket_position_smpl)


# ---------------------------------------------------------------- status text
@dataclass
class ImuPanelStatus:
    enabled: bool
    source: str
    error: str


def build_status_lines(
    args: argparse.Namespace,
    target_ts: float,
    elapsed: float,
    pressure_item: Optional[TimelineItem],
    imu_item: Optional[TimelineItem],
    xsens_item: Optional[TimelineItem],
    xsens_runtime: Optional[RealtimeSmplhRuntime],
    dual_snapshot: Optional[Dict[str, Any]],
    imu_status: ImuPanelStatus,
    interaction_active: bool,
    startup_errors: List[str],
) -> List[str]:
    lines = [
        "timeline target={:.6f} latency={:.0f}ms | lag P={} IMU={} Xsens={}".format(
            target_ts,
            args.sync_latency_ms,
            source_lag_text(pressure_item, target_ts),
            source_lag_text(imu_item, target_ts),
            source_lag_text(xsens_item, target_ts),
        )
    ]
    lines.extend(startup_errors)

    if xsens_runtime is not None:
        with xsens_runtime.state.lock:
            xsens_counters = dict(xsens_runtime.state.counters)
            xsens_sample = xsens_runtime.state.latest_sample_counter
            xsens_error = xsens_runtime.state.latest_error
        lines.append(
            "Xsens retargeted={} mesh={} queue={} sample={}".format(
                xsens_counters.get("retargeted_frames", 0),
                xsens_counters.get("mesh_frames", 0),
                xsens_runtime.pose_queue.qsize(),
                "none" if xsens_sample is None else xsens_sample,
            )
        )
        if xsens_error:
            lines.append(f"Xsens last error: {xsens_error}")
    else:
        lines.append("Xsens disabled")

    if dual_snapshot is None:
        lines.append("SAGE dual sensor disabled")
        return lines

    st = dual_snapshot["stats"]
    lines.append(
        "SAGE P={} ({:.1f}/s) drop={} | IMU={} ({:.1f}/s) drop={} | sync={}/{}".format(
            st.get("pressure_frames", 0),
            st.get("pressure_frames", 0) / elapsed,
            st.get("pressure_drop_chunks", 0),
            st.get("imu_frames", 0),
            st.get("imu_frames", 0) / elapsed,
            st.get("imu_drop_chunks", 0),
            st.get("synced", 0),
            st.get("unsynced", 0),
        )
    )
    if dual_snapshot["zero_calibrating"]:
        lines.append(
            "{} | remain {:.1f}s | samples {}".format(
                dual_snapshot["zero_status"],
                dual_snapshot["zero_remaining"],
                dual_snapshot["zero_samples"],
            )
        )
    else:
        lines.append(
            "{} | {}".format(
                dual_snapshot["zero_status"],
                UI_TEXT["zero_enabled"] if dual_snapshot["zero_enabled"] else UI_TEXT["zero_disabled"],
            )
        )
    if imu_status.enabled:
        lines.append(f"IMU 3D: on | {dual_snapshot['imu_zero_status']} | source={imu_status.source}")
    elif args.disable_imu:
        lines.append("IMU 3D: disabled")
    elif imu_status.error:
        lines.append(f"IMU 3D: unavailable ({str(imu_status.error).splitlines()[0]})")
    if pressure_item is not None:
        p_record: PressureFrame = pressure_item.data.record
        lines.append(f"P mean/max = {float(np.mean(p_record.values)):.1f}/{float(np.max(p_record.values)):.1f} g")
        interaction_text = "ATTACHED" if interaction_active else "free"
        if interaction_active and (xsens_item is None or xsens_item.data.right_palm_position is None):
            interaction_text = "waiting for right palm"
        lines.append(
            "Human-view racket: {} | peak={:.1f}g | attach/release={:.1f}/{:.1f}g | rotation=IMU".format(
                interaction_text,
                pressure_item.data.interaction_pressure_g,
                args.interaction_pressure_threshold,
                args.interaction_release_threshold,
            )
        )
    if imu_item is not None:
        imu_frame: CorrectedImuFrame = imu_item.data
        ax, ay, az = imu_frame.acc_human_g
        qw, qx, qy, qz = imu_frame.quat_human_wxyz
        lines.append(f"acc[g]=({ax:+.5f}, {ay:+.5f}, {az:+.5f}) quat=({qw:+.5f}, {qx:+.5f}, {qy:+.5f}, {qz:+.5f})")
    return lines


# ---------------------------------------------------------------- window
def run_combined_viewer(
    args: argparse.Namespace,
    xsens_runtime: Optional[RealtimeSmplhRuntime],
    dual_runtime: Optional[DualSensorRealtimeRuntime],
    global_stop_event: threading.Event,
    requested_opengl_mode: str,
    qt_opengl_mode: str,
    startup_errors: List[str],
) -> None:
    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore, QtWidgets

    pg.setConfigOptions(
        antialias=False,
        useOpenGL=(qt_opengl_mode != "none"),
        imageAxisOrder="row-major",
    )

    gl = None
    QtGui = None
    gl_error = ""
    if qt_opengl_mode != "none":
        try:
            import pyqtgraph.opengl as _gl
            from pyqtgraph.Qt import QtGui as _QtGui

            gl = _gl
            QtGui = _QtGui
        except Exception as exc:
            gl_error = format_opengl_error(exc)
    gl_unavailable_msg = gl_error or f"OpenGL backend unavailable. Install dependency: {OPENGL_INSTALL_HINT}"
    view_cls = make_stable_gl_view_class(gl) if gl is not None else None
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def request_stop() -> None:
        global_stop_event.set()
        if xsens_runtime is not None:
            xsens_runtime.stop_event.set()
        if dual_runtime is not None:
            dual_runtime.stop_event.set()

    app.aboutToQuit.connect(request_stop)

    win = QtWidgets.QWidget()
    win.setWindowTitle("SAGE + Xsens Realtime Timeline Sync")
    layout = QtWidgets.QVBoxLayout(win)
    splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
    layout.addWidget(splitter, stretch=1)

    pressure_panel = PressurePanel(
        pg,
        QtCore,
        QtWidgets,
        display_hw=dual_runtime.display_hw if dual_runtime is not None else 64,
        vmax=args.vmax,
    )
    splitter.addWidget(pressure_panel.widget)

    imu_view: Optional[ImuRacketView] = None
    racket_geometry: Optional[RacketGeometry] = None
    imu_status = ImuPanelStatus(enabled=False, source="none", error=gl_error)
    if dual_runtime is None or args.disable_imu:
        splitter.addWidget(_placeholder(QtCore, QtWidgets, "IMU 3D disabled"))
    elif gl is None:
        splitter.addWidget(_placeholder(QtCore, QtWidgets, f"{UI_TEXT['imu3d_unavailable_prefix']}\n{gl_unavailable_msg}"))
        imu_status.error = gl_unavailable_msg
    else:
        racket_geometry = load_racket_geometry(args, QtGui)
        imu_view = ImuRacketView(gl, QtGui, view_cls, racket_geometry, dual_runtime.racket_init_to_human)
        splitter.addWidget(imu_view.widget)
        imu_status = ImuPanelStatus(enabled=True, source=racket_geometry.source, error=racket_geometry.error)

    body_view: Optional[XsensBodyView] = None
    if xsens_runtime is None:
        splitter.addWidget(_placeholder(QtCore, QtWidgets, "Xsens disabled"))
    elif gl is None:
        splitter.addWidget(_placeholder(QtCore, QtWidgets, f"Xsens SMPL-H unavailable:\n{gl_unavailable_msg}"))
    else:
        body_view = XsensBodyView(
            gl,
            QtGui,
            view_cls,
            faces=xsens_runtime.retargeter.faces,
            racket_geometry=racket_geometry,
            racket_init_to_human=dual_runtime.racket_init_to_human if imu_view is not None else None,
            initial_racket_position=args.human_racket_initial_position,
        )
        splitter.addWidget(body_view.widget)

    status_label = QtWidgets.QLabel("Waiting data...")
    status_label.setStyleSheet("font-family: Consolas, monospace; font-size: 12px;")
    layout.addWidget(status_label)

    btn_row = QtWidgets.QHBoxLayout()
    btn_zero_calib = QtWidgets.QPushButton(UI_TEXT["zero_btn_start"])
    btn_zero_clear = QtWidgets.QPushButton(UI_TEXT["zero_btn_clear"])
    btn_imu_reset = QtWidgets.QPushButton(UI_TEXT["imu_btn_reset"])
    for button in (btn_zero_calib, btn_zero_clear, btn_imu_reset):
        btn_row.addWidget(button)
    btn_row.addStretch(1)
    layout.addLayout(btn_row)
    if dual_runtime is not None:
        btn_zero_calib.clicked.connect(lambda: dual_runtime.start_zero_calibration(5.0))
        btn_zero_clear.clicked.connect(dual_runtime.clear_zero_calibration)
        btn_imu_reset.clicked.connect(dual_runtime.reset_imu_zero_pose)
    else:
        for button in (btn_zero_calib, btn_zero_clear, btn_imu_reset):
            button.setEnabled(False)

    xsens_mesh_buffer = TimelineBuffer(maxlen=args.timeline_buffer_frames)
    xsens_last_seen: Dict[str, Optional[int]] = {"sample_counter": None}
    start_ts = time.perf_counter()
    timer = QtCore.QTimer()
    timer.setInterval(max(1, int(1000.0 / max(1.0, args.fps))))
    try:
        timer.setTimerType(QtCore.Qt.PreciseTimer)
    except Exception:
        pass

    def tick() -> None:
        if args.duration_sec > 0 and (time.perf_counter() - start_ts) >= args.duration_sec:
            app.quit()
            return

        now = time.perf_counter()
        target_ts = now - args.sync_latency_ms / 1000.0
        poll_xsens_mesh(xsens_runtime, xsens_mesh_buffer, xsens_last_seen)
        xsens_item = xsens_mesh_buffer.sample_at_or_before(target_ts)
        dual_snapshot = dual_runtime.sample_for_timeline(target_ts) if dual_runtime is not None else None
        pressure_item = dual_snapshot["pressure"] if dual_snapshot is not None else None
        imu_item = dual_snapshot["imu"] if dual_snapshot is not None else None

        pressure_panel.update(pressure_item)
        if imu_view is not None:
            imu_view.update(imu_item)

        pressure_is_fresh = bool(
            pressure_item is not None
            and target_ts - pressure_item.host_ts <= args.interaction_pressure_timeout_ms / 1000.0
        )
        interaction_active = bool(pressure_is_fresh and pressure_item.data.interaction_active)
        if body_view is not None:
            body_view.update_body(xsens_item)
            body_view.update_racket(imu_item, xsens_item, interaction_active)

        lines = build_status_lines(
            args,
            target_ts=target_ts,
            elapsed=max(1e-6, now - start_ts),
            pressure_item=pressure_item,
            imu_item=imu_item,
            xsens_item=xsens_item,
            xsens_runtime=xsens_runtime,
            dual_snapshot=dual_snapshot,
            imu_status=imu_status,
            interaction_active=interaction_active,
            startup_errors=startup_errors,
        )
        if dual_snapshot is not None:
            dual_runtime.maybe_write_clock_sync_sample()
            btn_zero_calib.setEnabled((not args.disable_pressure) and (not dual_snapshot["zero_calibrating"]))
            btn_zero_clear.setEnabled(
                (not args.disable_pressure) and (dual_snapshot["zero_calibrating"] or dual_snapshot["zero_enabled"])
            )
            btn_imu_reset.setEnabled((not args.disable_imu) and imu_status.enabled)
        if requested_opengl_mode != qt_opengl_mode:
            lines.append(f"OpenGL request={requested_opengl_mode} qt={qt_opengl_mode}")
        status_label.setText("\n".join(lines))

    timer.timeout.connect(tick)
    timer.start()
    win.resize(1720, 900)
    win.show()
    app.exec()
