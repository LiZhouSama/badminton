"""Replay window for a recorded session: same panels as the live viewer plus play / pause / seek controls.

Keys: Space play/pause, Left/Right seek -/+1 s (Shift: 5 s), Home jump to start.
"""

from __future__ import annotations

import argparse
import time
from typing import List, Optional

import numpy as np

from bmcap.racket_mesh import build_racket_init_to_human_rot
from bmcap.replay import Recording
from bmcap.sensors.tb100 import CorrectedImuFrame
from bmcap.timeline import TimelineItem, source_lag_text
from bmcap.viz.qt_gl import format_opengl_error, make_stable_gl_view_class
from bmcap.viz.realtime_viewer import (
    ImuRacketView,
    PressurePanel,
    XsensBodyView,
    _placeholder,
    load_racket_geometry,
)
from bmcap.xsens.realtime import XsensVisualData

SPEEDS = (0.1, 0.25, 0.5, 1.0, 2.0, 4.0)


def _fmt_time(seconds: float) -> str:
    minutes, sec = divmod(max(0.0, seconds), 60.0)
    return f"{int(minutes):02d}:{sec:06.3f}"


class ReplayClock:
    """Playback position on the recording's host perf_counter timeline."""

    def __init__(self, t_start: float, t_end: float, speed: float, loop: bool) -> None:
        self.t_start = t_start
        self.t_end = t_end
        self.t = t_start
        self.speed = speed
        self.loop = loop
        self.playing = True
        self._last_wall: Optional[float] = None

    @property
    def duration(self) -> float:
        return max(0.0, self.t_end - self.t_start)

    def seek(self, t: float) -> None:
        self.t = float(np.clip(t, self.t_start, self.t_end))

    def advance(self) -> None:
        now = time.perf_counter()
        if self.playing and self._last_wall is not None:
            self.t += (now - self._last_wall) * self.speed
            if self.t > self.t_end:
                if self.loop:
                    self.t = self.t_start
                else:
                    self.t = self.t_end
                    self.playing = False
        self._last_wall = now


def build_replay_status(rec: Recording, t: float, clock: ReplayClock, args: argparse.Namespace) -> List[str]:
    pressure_item = rec.pressure.item_at(t) if rec.pressure is not None else None
    imu_item = rec.imu.item_at(t) if rec.imu is not None else None
    body_idx = rec.body.index_at(t) if rec.body is not None else None
    body_ts = float(rec.body.host_ts[body_idx]) if body_idx is not None else None
    body_item = TimelineItem(body_ts, float("nan"), None) if body_ts is not None else None

    lines = [
        "{}  t={} / {}  speed={}x  {} | lag P={} IMU={} Xsens={}".format(
            rec.root.name,
            _fmt_time(t - clock.t_start),
            _fmt_time(clock.duration),
            clock.speed,
            "PLAY" if clock.playing else "PAUSE",
            source_lag_text(pressure_item, t),
            source_lag_text(imu_item, t),
            source_lag_text(body_item, t),
        )
    ]
    if rec.body is not None:
        frame = "none" if body_idx is None else f"{body_idx + 1}/{rec.body.host_ts.size} sample={rec.body.sample_counter[body_idx]}"
        lines.append(f"Xsens SMPL-H: {rec.body.source} | frame {frame}")
    else:
        lines.append("Xsens SMPL-H: not loaded")
    if rec.pressure is not None:
        idx = rec.pressure.index_at(t)
        if pressure_item is not None:
            data = pressure_item.data
            gripped = bool(
                t - pressure_item.host_ts <= args.interaction_pressure_timeout_ms / 1000.0 and data.interaction_active
            )
            lines.append(
                "Pressure frame {}/{} | mean/max = {:.1f}/{:.1f} g | racket {} (attach/release {:.0f}/{:.0f} g)".format(
                    idx + 1,
                    len(rec.pressure),
                    float(np.mean(data.record.values)),
                    float(np.max(data.record.values)),
                    "ATTACHED" if gripped else "free",
                    args.interaction_pressure_threshold,
                    args.interaction_release_threshold,
                )
            )
        else:
            lines.append(f"Pressure: before first frame ({len(rec.pressure)} frames)")
    else:
        lines.append("Pressure: not recorded")
    if imu_item is not None:
        imu: CorrectedImuFrame = imu_item.data
        ax, ay, az = imu.acc_human_g
        qw, qx, qy, qz = imu.quat_human_wxyz
        lines.append(
            f"IMU frame {rec.imu.index_at(t) + 1}/{len(rec.imu)} | acc[g]=({ax:+.4f}, {ay:+.4f}, {az:+.4f}) "
            f"quat=({qw:+.4f}, {qx:+.4f}, {qy:+.4f}, {qz:+.4f})"
        )
    elif rec.imu is None:
        lines.append("IMU: not recorded")
    return lines


def run_replay_viewer(rec: Recording, args: argparse.Namespace) -> None:
    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

    pg.setConfigOptions(antialias=False, useOpenGL=True, imageAxisOrder="row-major")
    gl = None
    gl_error = ""
    try:
        import pyqtgraph.opengl as _gl

        gl = _gl
    except Exception as exc:
        gl_error = format_opengl_error(exc)
    view_cls = make_stable_gl_view_class(gl) if gl is not None else None
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    clock = ReplayClock(rec.t_start, rec.t_end, args.speed, args.loop)
    if args.start_sec > 0:
        clock.seek(rec.t_start + args.start_sec)
    clock.playing = not args.paused

    win = QtWidgets.QWidget()
    win.setWindowTitle(f"Replay - {rec.root}")
    layout = QtWidgets.QVBoxLayout(win)
    splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
    layout.addWidget(splitter, stretch=1)

    pressure_panel = PressurePanel(pg, QtCore, QtWidgets, display_hw=16 * max(1, args.interp_scale), vmax=args.vmax)
    splitter.addWidget(pressure_panel.widget)

    racket_init_to_human = build_racket_init_to_human_rot()
    imu_view: Optional[ImuRacketView] = None
    racket_geometry = None
    if rec.imu is None:
        splitter.addWidget(_placeholder(QtCore, QtWidgets, "IMU: not recorded"))
    elif gl is None:
        splitter.addWidget(_placeholder(QtCore, QtWidgets, f"IMU 3D unavailable:\n{gl_error}"))
    else:
        racket_geometry = load_racket_geometry(args, QtGui)
        imu_view = ImuRacketView(gl, QtGui, view_cls, racket_geometry, racket_init_to_human)
        splitter.addWidget(imu_view.widget)

    body_view: Optional[XsensBodyView] = None
    if rec.body is None:
        splitter.addWidget(_placeholder(QtCore, QtWidgets, "Xsens SMPL-H: not loaded"))
    elif gl is None:
        splitter.addWidget(_placeholder(QtCore, QtWidgets, f"Xsens SMPL-H unavailable:\n{gl_error}"))
    else:
        body_view = XsensBodyView(
            gl,
            QtGui,
            view_cls,
            faces=rec.body.faces,
            racket_geometry=racket_geometry,
            racket_init_to_human=racket_init_to_human if imu_view is not None else None,
            initial_racket_position=args.human_racket_initial_position,
        )
        splitter.addWidget(body_view.widget)

    status_label = QtWidgets.QLabel("Loading...")
    status_label.setStyleSheet("font-family: Consolas, monospace; font-size: 12px;")
    layout.addWidget(status_label)

    controls = QtWidgets.QHBoxLayout()
    btn_play = QtWidgets.QPushButton()
    btn_play.setFixedWidth(80)
    slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
    slider_scale = 1000.0  # slider units per second
    slider.setRange(0, max(1, int(round(clock.duration * slider_scale))))
    time_label = QtWidgets.QLabel()
    time_label.setStyleSheet("font-family: Consolas, monospace;")
    speed_box = QtWidgets.QComboBox()
    for s in SPEEDS:
        speed_box.addItem(f"{s:g}x", s)
    speed_box.setCurrentIndex(min(range(len(SPEEDS)), key=lambda k: abs(SPEEDS[k] - clock.speed)))
    loop_box = QtWidgets.QCheckBox("Loop")
    loop_box.setChecked(clock.loop)
    controls.addWidget(btn_play)
    controls.addWidget(slider, stretch=1)
    controls.addWidget(time_label)
    controls.addWidget(speed_box)
    controls.addWidget(loop_box)
    layout.addLayout(controls)

    def sync_controls() -> None:
        btn_play.setText("Pause" if clock.playing else "Play")
        slider.blockSignals(True)
        slider.setValue(int(round((clock.t - clock.t_start) * slider_scale)))
        slider.blockSignals(False)
        time_label.setText(f"{_fmt_time(clock.t - clock.t_start)} / {_fmt_time(clock.duration)}")

    def toggle_play() -> None:
        if not clock.playing and clock.t >= clock.t_end:
            clock.seek(clock.t_start)
        clock.playing = not clock.playing
        render()

    def seek_relative(delta: float) -> None:
        clock.seek(clock.t + delta)
        render()

    btn_play.clicked.connect(toggle_play)
    slider.valueChanged.connect(lambda v: (clock.seek(clock.t_start + v / slider_scale), render()))
    speed_box.currentIndexChanged.connect(lambda k: setattr(clock, "speed", float(speed_box.itemData(k))))
    loop_box.toggled.connect(lambda on: setattr(clock, "loop", bool(on)))
    shortcut_cls = getattr(QtGui, "QShortcut", None) or QtWidgets.QShortcut  # Qt6 moved it to QtGui
    shortcuts = []
    for key, handler in (
        ("Space", toggle_play),
        ("Left", lambda: seek_relative(-1.0)),
        ("Right", lambda: seek_relative(1.0)),
        ("Shift+Left", lambda: seek_relative(-5.0)),
        ("Shift+Right", lambda: seek_relative(5.0)),
        ("Home", lambda: seek_relative(-clock.duration)),
    ):
        shortcut = shortcut_cls(QtGui.QKeySequence(key), win)
        shortcut.activated.connect(handler)
        shortcuts.append(shortcut)

    def render() -> None:
        t = clock.t
        pressure_panel.update(rec.pressure.item_at(t) if rec.pressure is not None else None)
        imu_item = rec.imu.item_at(t) if rec.imu is not None else None
        if imu_view is not None:
            imu_view.update(imu_item)
        if body_view is not None:
            idx = rec.body.index_at(t)
            if idx is not None:
                body_view.update_body(
                    TimelineItem(
                        float(rec.body.host_ts[idx]),
                        float("nan"),
                        XsensVisualData(
                            sample_counter=int(rec.body.sample_counter[idx]),
                            vertices=rec.body.vertices[idx].astype(np.float32),
                            right_palm_position=rec.body.right_palm[idx],
                        ),
                    )
                )
            if imu_item is not None:
                position = (
                    rec.racket_position[idx]
                    if idx is not None and rec.racket_position is not None
                    else np.asarray(args.human_racket_initial_position, dtype=np.float32)
                )
                body_view.place_racket(imu_item.data.rot_human, position)
        status_label.setText("\n".join(build_replay_status(rec, t, clock, args)))
        sync_controls()

    start_wall = time.perf_counter()

    def tick() -> None:
        if args.exit_after_sec > 0 and time.perf_counter() - start_wall >= args.exit_after_sec:
            app.quit()
            return
        was_playing = clock.playing
        clock.advance()
        if was_playing:
            render()

    timer = QtCore.QTimer()
    timer.setInterval(max(1, int(1000.0 / max(1.0, args.fps))))
    try:
        timer.setTimerType(QtCore.Qt.PreciseTimer)
    except Exception:
        pass
    timer.timeout.connect(tick)
    render()
    timer.start()
    win.resize(1720, 940)
    win.show()
    app.exec()
