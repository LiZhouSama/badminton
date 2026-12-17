"""Browse IMUHOI-format sequences in aitviewer and pick frames for the multi-frame figure.

Keys (on top of aitviewer's own: Space play/pause, , / . step one frame, G go to frame):
    q / e   previous / next sequence (Ctrl: 10, Alt: 50)
    m       mark / unmark the current frame
    n       clear the marks of this sequence

Marked frames are printed as a ready-to-run ``scripts/vis_imuhoi_frames.py`` command, and
shown in the "Frame picker" window together with the current frame, time and grip state.
Frame numbers are 0-based indices into the .pt file, the same ones ``--frames`` expects.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np

from bmcap.paths import DEFAULT_BODY_MODEL
from bmcap.racket_mesh import load_obj_mesh, load_prepare_racket_mesh
from bmcap.viz.imuhoi_figure import (
    HAND_CONTACT_RADIUS,
    HUMAN_COLOR,
    RACKET_COLOR,
    RACKET_FREE_COLOR,
    RHAND_CONTACT_COLOR,
    RIGHT_PALM_JOINTS,
    heading_yaw,
    forward_smplh,
    held_grip_positions,
    load_imuhoi_sequence,
)

FIGURE_SCRIPT = "scripts/vis_imuhoi_frames.py"


@dataclass
class SequenceAssets:
    stem: str  # file stem: what vis_imuhoi_frames.py accepts as a sequence name
    name: str
    fps: float
    human_vertices: np.ndarray  # [T, V, 3]
    human_faces: np.ndarray
    racket_vertices: np.ndarray  # [1, N, 3] racket in its own frame
    racket_faces: np.ndarray
    racket_rotation: np.ndarray  # [T, 3, 3]
    racket_position: np.ndarray  # [T, 3]
    gripped: np.ndarray  # [T] bool
    right_palm: np.ndarray  # [T, 3]
    rhand_contact: np.ndarray  # [T] bool
    pelvis0: np.ndarray
    heading0: float

    @property
    def num_frames(self) -> int:
        return int(self.human_vertices.shape[0])


def prepare_sequence(path: Path, racket_position: str, body_model_path: Path, device: str) -> SequenceAssets:
    seq = load_imuhoi_sequence(path)
    frames = range(seq.num_frames)
    vertices, joints, faces = forward_smplh(seq, body_model_path, device, keep_vertices=frames)
    human = np.stack([vertices[t] for t in frames])
    del vertices
    right_palm = joints[:, RIGHT_PALM_JOINTS].mean(axis=1)
    grip = seq.grip()
    gripped = grip if grip is not None else np.ones(seq.num_frames, dtype=bool)
    if racket_position == "palm":
        mesh = load_prepare_racket_mesh(seq.mesh_path, face_budget=8000, align_roll=0.0, align_pitch=0.0, align_yaw=0.0)
        local = mesh.vertices.astype(np.float32)
        rotation, position = seq.obj_rot_sensor, held_grip_positions(right_palm, grip)
    elif racket_position == "data":
        mesh = load_obj_mesh(seq.mesh_path)
        local = ((mesh.vertices - mesh.vertices.mean(axis=0)) * float(seq.obj_scale[0])).astype(np.float32)
        rotation, position = seq.obj_rot_mesh, seq.obj_trans
    else:
        raise ValueError(f"Unknown racket_position {racket_position!r}")
    contact = seq.contact.get("rhand_contact", np.zeros(seq.num_frames, dtype=bool))
    return SequenceAssets(
        stem=Path(path).stem,
        name=seq.name,
        fps=seq.fps,
        human_vertices=human,
        human_faces=faces,
        racket_vertices=local[None],
        racket_faces=mesh.faces.astype(np.int64),
        racket_rotation=np.asarray(rotation, dtype=np.float32),
        racket_position=np.asarray(position, dtype=np.float32),
        gripped=np.asarray(gripped, dtype=bool),
        right_palm=right_palm.astype(np.float32),
        rhand_contact=np.asarray(contact, dtype=bool),
        pelvis0=joints[0, 0].astype(np.float32),
        heading0=heading_yaw(seq.pose[0, :3].numpy()),
    )


def build_nodes(assets: SequenceAssets) -> list:
    """Human every frame; racket as a static mesh moved per frame (separate nodes for gripped / free)."""
    from aitviewer.renderables.meshes import Meshes
    from aitviewer.renderables.spheres import Spheres

    common = dict(gui_affine=False, is_selectable=False)
    # Opaque body: a translucent mesh blends with itself into stripes while it moves.
    human = Meshes(assets.human_vertices, assets.human_faces, name="Human", color=HUMAN_COLOR[:3] + (1.0,), **common)
    human.material.ambient = 0.26
    human.material.diffuse = 0.41
    nodes = [human]
    for mask, color, label in (
        (assets.gripped, RACKET_COLOR, "Racket (gripped)"),
        (~assets.gripped, RACKET_FREE_COLOR, "Racket (free)"),
    ):
        if not mask.any():
            continue
        racket = Meshes(
            assets.racket_vertices,
            assets.racket_faces,
            name=label,
            color=color,
            position=assets.racket_position[mask],
            rotation=assets.racket_rotation[mask],
            enabled_frames=mask,
            **common,
        )
        racket.material.ambient = 0.24
        nodes.append(racket)
    if assets.rhand_contact.any():
        nodes.append(
            Spheres(
                assets.right_palm[assets.rhand_contact][:, None],
                radius=HAND_CONTACT_RADIUS,
                color=RHAND_CONTACT_COLOR,
                name="Right hand contact",
                enabled_frames=assets.rhand_contact,
                **common,
            )
        )
    return nodes


def make_browser_class():
    """Build the Viewer subclass lazily, so importing this module does not need aitviewer."""
    import imgui
    from aitviewer.viewer import Viewer

    class ImuhoiBrowser(Viewer):
        title = "IMUHOI sequence browser"

        def __init__(
            self,
            paths: Sequence[Path],
            racket_position: str = "palm",
            body_model_path: Path = DEFAULT_BODY_MODEL,
            device: str = "cpu",
            **kwargs,
        ) -> None:
            super().__init__(**kwargs)
            self.paths = [Path(p) for p in paths]
            self.racket_position = racket_position
            self.body_model_path = Path(body_model_path)
            self.device = device
            self.index = 0
            self.cache: Dict[int, SequenceAssets] = {}
            self.marks: Dict[str, List[int]] = {}
            self.nodes: list = []
            self.auto_set_camera_target = False
            self.shadows_enabled = False  # self-shadowing stripes the translucent body; S toggles it
            self.show_sequence(0)

        # ------------------------------------------------------------ sequences
        @property
        def assets(self) -> SequenceAssets:
            return self.cache[self.index]

        def show_sequence(self, index: int) -> None:
            index = max(0, min(len(self.paths) - 1, index))
            if index not in self.cache:
                print(f"[BROWSE] Loading {self.paths[index].name} ...", flush=True)
                self.cache[index] = prepare_sequence(
                    self.paths[index], self.racket_position, self.body_model_path, self.device
                )
            for node in self.nodes:
                self.scene.remove(node)
            self.index = index
            assets = self.assets
            self.nodes = build_nodes(assets)
            for node in self.nodes:
                self.scene.add(node)
            self.scene.current_frame_id = 0
            self.playback_fps = assets.fps
            self._aim_camera(assets)
            self.title = f"IMUHOI browser - {assets.stem} ({index + 1}/{len(self.paths)})"
            print(
                f"[BROWSE] {index + 1}/{len(self.paths)} {assets.stem}: {assets.num_frames} frames @ {assets.fps:g} Hz",
                flush=True,
            )

        def _aim_camera(self, assets: SequenceAssets) -> None:
            # Look at the subject from the front, slightly above.
            target = assets.pelvis0 + np.array([0.0, -0.1, 0.0], dtype=np.float32)
            forward = np.array([math.sin(assets.heading0), 0.0, math.cos(assets.heading0)], dtype=np.float32)
            self.scene.camera.target = target
            self.scene.camera.position = target + 3.2 * forward + np.array([0.0, 0.6, 0.0], dtype=np.float32)

        # ------------------------------------------------------------ frame marks
        def current_frame(self) -> int:
            return int(min(self.scene.current_frame_id, self.assets.num_frames - 1))

        def command(self) -> Optional[str]:
            frames = self.marks.get(self.assets.stem, [])
            if not frames:
                return None
            return f"python {FIGURE_SCRIPT} {self.assets.stem} --frames {' '.join(str(t) for t in frames)}"

        def toggle_mark(self) -> None:
            frames = self.marks.setdefault(self.assets.stem, [])
            t = self.current_frame()
            if t in frames:
                frames.remove(t)
            else:
                frames.append(t)
                frames.sort()
            print(f"[BROWSE] {self.assets.stem} marked frames: {frames}", flush=True)
            if self.command():
                print(f"[BROWSE]   {self.command()}", flush=True)

        def clear_marks(self) -> None:
            self.marks.pop(self.assets.stem, None)
            print(f"[BROWSE] {self.assets.stem} marks cleared", flush=True)

        # ------------------------------------------------------------ input + GUI
        def key_event(self, key, action, modifiers):
            super().key_event(key, action, modifiers)
            io = imgui.get_io()
            if self.render_gui and (io.want_capture_keyboard or io.want_text_input):
                return
            if action != self.wnd.keys.ACTION_PRESS:
                return
            keys = self.wnd.keys
            if key in (keys.Q, keys.E):
                step = 50 if modifiers.alt else (10 if modifiers.ctrl else 1)
                new_index = max(0, min(len(self.paths) - 1, self.index + (step if key == keys.E else -step)))
                if new_index != self.index:
                    self.show_sequence(new_index)
            elif key == keys.M:
                self.toggle_mark()
            elif key == keys.N:
                self.clear_marks()

        def gui_scene(self):
            super().gui_scene()
            assets = self.assets
            t = self.current_frame()
            imgui.set_next_window_position(self.window_size[0] - 520, 30, imgui.FIRST_USE_EVER)
            imgui.set_next_window_size(500, 260, imgui.FIRST_USE_EVER)
            imgui.begin("Frame picker", False)
            imgui.text(f"Sequence {self.index + 1}/{len(self.paths)}: {assets.stem}")
            imgui.text(f"Frame {t} / {assets.num_frames - 1}    t = {t / assets.fps:.2f} s")
            imgui.text(f"Racket: {'gripped' if assets.gripped[t] else 'free'}"
                       f"    right-hand contact: {'yes' if assets.rhand_contact[t] else 'no'}")
            imgui.separator()
            frames = self.marks.get(assets.stem, [])
            imgui.text(f"Marked: {frames if frames else '-'}")
            if imgui.button("Mark / unmark (m)"):
                self.toggle_mark()
            imgui.same_line()
            if imgui.button("Clear (n)"):
                self.clear_marks()
            command = self.command()
            if command:
                imgui.text_wrapped(command)
            imgui.separator()
            imgui.text_wrapped("q / e: previous / next sequence    Space: play / pause    , / .: step    G: go to frame")
            imgui.end()

    return ImuhoiBrowser
