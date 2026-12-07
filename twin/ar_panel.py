"""A panel that floats in the headset: a status text and buttons you press by touching them with a
fingertip (either hand) or a controller's tip.

Everything is ordinary scene geometry, so it renders in the headset like the robot: coloured blocks
for the buttons, and text as pictures (drawn with PIL) on flat quads in front of them. Kit's XR UI
widgets (omni.kit.xr.scene_view.utils) build but do not reach the CloudXR stream. The block shows
around its label as a coloured rim: blue, lighter under a fingertip, green when pressed.

The panel appears once, low and to the left of where you look, and then stays put. Pinch it anywhere
(or hold a controller's grip button on it) to carry it somewhere else; it levels itself when let go.
`recall()` brings it back in front of you. `set_buttons()` swaps the buttons (pages): the slots stay,
their labels and actions change.
"""

from __future__ import annotations

import glob
import os
import time
from dataclasses import dataclass, field
from typing import Callable

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdShade

TEXTURES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), ".cache", "xr_panel")
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

ROOT = "/World/xr_panel"
W, H = 0.305, 0.279                # m, panel size
COLS, ROWS = 4, 4
BW, BH, GAP, MARGIN = 0.064, 0.036, 0.008, 0.012
TEXT_H = H - 2 * MARGIN - ROWS * BH - (ROWS - 1) * GAP - GAP
PX = 4000.0                        # label picture pixels per metre
RIM = 0.003                        # m of the button's block left visible around its label
DIST, DROP, SIDE = 0.45, 0.32, 0.22  # m in front of / below / left of the eyes where the panel appears
HANDLE = (0.12, 0.010, 0.006)        # m, the grey bar above the panel (a hint that it can be carried)
GRAB_Z = 0.04                        # m in front of / behind the panel within which a pinch catches it
PRESS_Z, RELEASE_Z, BEHIND_Z = 0.008, 0.025, -0.05  # m from the panel face (+ = towards you)
EDGE = 0.006                       # m of slack around a button
COLORS = {"idle": (0.20, 0.33, 0.55), "hover": (0.55, 0.80, 1.00), "pressed": (0.15, 0.85, 0.30),
          "off": (0.16, 0.16, 0.18), "plate": (0.07, 0.07, 0.08)}
LABEL_BG, LABEL_OFF_BG, TEXT_BG = (24, 40, 66), (30, 30, 34), (18, 18, 20)


@dataclass
class Button:
    key: str
    label: str
    action: Callable[[], None]
    enabled: Callable[[], bool] = field(default=lambda: True)


def _frame(center, normal) -> np.ndarray:
    """Panel pose: x right, y up (as level as possible), z = normal towards the viewer."""
    n = normal / np.linalg.norm(normal)
    x = np.cross([0.0, 0.0, 1.0], n)
    x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.array([1.0, 0.0, 0.0])
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(n, x), n, center
    return T


def _rect(i: int) -> tuple[float, float, float, float]:
    """Button i's centre and half sizes in panel coordinates (x right, y up, origin at the centre)."""
    r, c = divmod(i, COLS)
    x0 = -W / 2 + MARGIN + c * (BW + GAP)
    y1 = -H / 2 + MARGIN + (ROWS - r) * BH + (ROWS - 1 - r) * GAP
    return x0 + BW / 2, y1 - BH / 2, BW / 2, BH / 2


class HeadsetPanel:
    def __init__(self, stage, buttons: list[Button]):
        self.stage, self.buttons = stage, buttons[: COLS * ROWS]
        self.T = None                     # world pose, None until the headset is seen
        self._drag = None                 # (side, panel pose in the hand's frame) while carried
        self._was_grabbing = {}
        self._state = {}                  # side -> (button key under the tip or None, pressed)
        self._flash = {}                  # key -> until (pressed colour)
        self._colors = {}
        self._visible = None
        self.status = ""
        self._text_error = None
        self._pictures = {}               # name -> (texture file inputs, text shown, enabled)
        self._serial = 0
        os.makedirs(TEXTURES, exist_ok=True)
        for f in glob.glob(os.path.join(TEXTURES, "*.png")):
            os.remove(f)

        xf = UsdGeom.Xform.Define(stage, ROOT)
        self._op = xf.AddTransformOp()
        self._op.Set(Gf.Matrix4d(1.0))
        self._slab("plate", (0.0, 0.0, -0.004), (W, H, 0.004), COLORS["plate"])
        self._slab("handle", (0.0, H / 2 + 0.012, -0.004), HANDLE, (0.45, 0.45, 0.48))
        self._slabs = [self._slab(f"btn_{i}", (*_rect(i)[:2], 0.004), (BW, BH, 0.006), COLORS["idle"])
                       for i in range(len(self.buttons))]
        self._build_text()
        self.show(False)

    # ------------------------------------------------------------------ build
    def _slab(self, name, pos, size, color):
        cube = UsdGeom.Cube.Define(self.stage, f"{ROOT}/{name}")
        cube.CreateSizeAttr(1.0)
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        cube.AddTranslateOp().Set(Gf.Vec3d(*pos))
        cube.AddScaleOp().Set(Gf.Vec3f(*size))
        return cube

    def _build_text(self) -> None:
        """A picture quad for the status text and one in front of each button."""
        try:
            from PIL import Image, ImageDraw, ImageFont  # noqa: F401  (checked here, used in _render)
        except Exception as e:  # noqa: BLE001
            self._text_error = str(e)
            print(f"[twin] AR panel: no text labels ({e}); the buttons still work", flush=True)
            return
        tw, th = W - 2 * MARGIN, TEXT_H
        self._quad("status", (0.0, H / 2 - MARGIN - th / 2, 0.0005), tw, th)
        for i, b in enumerate(self.buttons):
            cx, cy, hw, hh = _rect(i)
            self._quad(f"label_{i}", (cx, cy, 0.0075), 2 * hw - 2 * RIM, 2 * hh - 2 * RIM)
        self._set_picture("status", "")
        for i, b in enumerate(self.buttons):
            self._set_picture(f"label_{i}", b.label)

    def _quad(self, name, pos, w, h) -> None:
        """A w x h rectangle facing +z; _set_picture gives it a material showing a picture."""
        path = f"{ROOT}/{name}"
        mesh = UsdGeom.Mesh.Define(self.stage, path)
        x, y, z = pos
        mesh.CreatePointsAttr([Gf.Vec3f(x - w / 2, y - h / 2, z), Gf.Vec3f(x + w / 2, y - h / 2, z),
                               Gf.Vec3f(x + w / 2, y + h / 2, z), Gf.Vec3f(x - w / 2, y + h / 2, z)])
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateNormalsAttr([Gf.Vec3f(0, 0, 1)] * 4)
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        mesh.CreateDoubleSidedAttr(True)
        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
        st.Set([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)])
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim())
        self._pictures[name] = (None, None, None, (w, h))

    def _material(self, path: str, png: str) -> UsdShade.Material:
        """Unlit-looking material showing `png` (mostly emissive, so it reads in any light)."""
        mat = UsdShade.Material.Define(self.stage, path)
        surf = UsdShade.Shader.Define(self.stage, f"{path}/surface")
        surf.CreateIdAttr("UsdPreviewSurface")
        reader = UsdShade.Shader.Define(self.stage, f"{path}/uv")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        for kind, scale in (("diffuse", 0.25), ("emissive", 0.9)):
            tex = UsdShade.Shader.Define(self.stage, f"{path}/{kind}")
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(png))
            tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
            tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(scale, scale, scale, 1.0))
            tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
            tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            surf.CreateInput(f"{kind}Color", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
        mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
        return mat

    def _set_picture(self, name: str, text: str, enabled: bool = True) -> None:
        """Show `text` on quad `name`. The renderer does not reload a material whose picture changes,
        so each change gets a new material (and picture file), and the old ones are removed."""
        old_mat, shown, was_enabled, size = self._pictures.get(name, (None, None, None, None))
        if size is None or (text == shown and enabled == was_enabled):
            return
        self._serial += 1
        png = os.path.join(TEXTURES, f"{name}_{self._serial}.png")
        self._render(text, size, png, status=name == "status", enabled=enabled)
        mat_path = f"{ROOT}/looks/{name}_{self._serial}"
        mat = self._material(mat_path, png)
        UsdShade.MaterialBindingAPI(self.stage.GetPrimAtPath(f"{ROOT}/{name}")).Bind(mat)
        if old_mat is not None:
            self.stage.RemovePrim(old_mat)
        for old in glob.glob(os.path.join(TEXTURES, f"{name}_*.png")):
            if old != png and int(old.rsplit("_", 1)[1][:-4]) < self._serial - 20:
                os.remove(old)
        self._pictures[name] = (mat_path, text, enabled, size)

    @staticmethod
    def _render(text: str, size, png: str, status: bool, enabled: bool) -> None:
        from PIL import Image, ImageDraw, ImageFont

        w, h = int(size[0] * PX), int(size[1] * PX)
        img = Image.new("RGB", (w, h), TEXT_BG if status else (LABEL_BG if enabled else LABEL_OFF_BG))
        draw = ImageDraw.Draw(img)
        color = (235, 235, 235) if enabled else (120, 120, 120)
        if status:
            font = ImageFont.truetype(FONT, int(0.0085 * PX))
            lines, line = [], ""
            for word in text.split():
                if line and font.getlength(f"{line} {word}") > w - int(0.006 * PX):
                    lines.append(line)
                    line = word
                else:
                    line = f"{line} {word}".strip()
            lines = (lines + [line])[:5]
            for i, line in enumerate(lines):
                draw.text((int(0.003 * PX), int(0.002 * PX) + i * int(0.0105 * PX)), line, fill=color, font=font)
        else:
            px = int(0.0105 * PX)
            font = ImageFont.truetype(FONT, px)
            while font.getlength(text) > w * 0.9 and px > 10:
                px -= 2
                font = ImageFont.truetype(FONT, px)
            draw.text((w / 2, h / 2), text, fill=color, font=font, anchor="mm")
        img.save(png)

    # ------------------------------------------------------------------ state
    def show(self, visible: bool) -> None:
        if visible == self._visible:
            return
        self._visible = visible
        img = UsdGeom.Imageable(self.stage.GetPrimAtPath(ROOT))
        img.MakeVisible() if visible else img.MakeInvisible()

    def place(self, head: np.ndarray) -> None:
        """Below eye level and to the left of where you look, facing you."""
        eye = head[:3, 3]
        f = head[:3, :3] @ np.array([0.0, 0.0, -1.0])
        f = np.array([f[0], f[1], 0.0])
        f = f / np.linalg.norm(f) if np.linalg.norm(f) > 1e-6 else np.array([1.0, 0.0, 0.0])
        left = np.array([-f[1], f[0], 0.0])
        c = eye + DIST * f + SIDE * left - np.array([0.0, 0.0, DROP])
        self._set_pose(_frame(c, eye - c))

    def recall(self) -> None:
        """Put the panel back in front of you on the next frame."""
        self.T, self._drag = None, None

    def _set_pose(self, T: np.ndarray) -> None:
        self.T = T
        self._op.Set(Gf.Matrix4d(T.T.tolist()))

    def contains(self, p, margin: float = 0.05) -> bool:
        """Is point p (world) at the panel: over its face, within `margin` in front of / behind it?"""
        if self.T is None or p is None:
            return False
        q = np.linalg.inv(self.T) @ np.append(np.asarray(p, float), 1.0)
        return abs(q[0]) <= W / 2 + margin and abs(q[1]) <= H / 2 + margin and abs(q[2]) <= margin

    def set_buttons(self, buttons: list[Button]) -> None:
        """Show another set of buttons (a page) in the same slots."""
        blank = [Button(f"blank_{i}", "", lambda: None, lambda: False) for i in range(len(self._slabs))]
        self.buttons = (list(buttons) + blank)[: len(self._slabs)]
        self._state = {}

    def set_label(self, key: str, text: str) -> None:
        for b in self.buttons:
            if b.key == key:
                b.label = text

    # ------------------------------------------------------------------ per frame
    def update(self, head: np.ndarray | None, hands: dict) -> set:
        """`hands`: side -> twin.ar_input.Hand or None. Returns the sides busy carrying the panel."""
        now = time.monotonic()
        if head is not None and self.T is None:
            self.place(head)
        started = {}
        for side, h in hands.items():
            grabbing = h is not None and h.grabbing
            started[side] = grabbing and not self._was_grabbing.get(side, False)
            self._was_grabbing[side] = grabbing
        # a grab (pinch, grip button, trigger) with the tip on a button presses it; elsewhere it carries
        clicked = set()
        if self._drag is None:
            for side, h in hands.items():
                b = self._button_at(h.tip) if started[side] else None
                if b is not None:
                    clicked.add(side)
                    started[side] = False
                    if b.enabled():
                        self._flash[b.key] = now + 0.3
                        b.action()
        busy = self._carry(hands, started) | clicked
        tips = {side: (h.tip if h is not None and side not in busy else None) for side, h in hands.items()}
        self._set_picture("status", self.status)
        for i, b in enumerate(self.buttons):
            self._set_picture(f"label_{i}", b.label, b.enabled())
        hover = set()
        if self.T is not None:
            inv = np.linalg.inv(self.T)
            for side, tip in tips.items():
                key, pressed = self._state.get(side, (None, False))
                hit = None
                if tip is not None:
                    p = inv[:3, :3] @ tip + inv[:3, 3]
                    for i, b in enumerate(self.buttons):
                        cx, cy, hw, hh = _rect(i)
                        if abs(p[0] - cx) <= hw + EDGE and abs(p[1] - cy) <= hh + EDGE and BEHIND_Z < p[2] < 0.06:
                            hit = (b, p[2])
                            break
                if hit is None:
                    self._state[side] = (None, False)
                    continue
                b, z = hit
                if b.key != key:
                    pressed = False
                if not pressed and z < PRESS_Z:
                    pressed = True
                    if b.enabled():
                        self._flash[b.key] = now + 0.3
                        b.action()
                elif pressed and z > RELEASE_Z:
                    pressed = False
                self._state[side] = (b.key, pressed)
                hover.add(b.key)
        for i, b in enumerate(self.buttons):
            state = ("pressed" if self._flash.get(b.key, 0) > now else "hover" if b.key in hover else "idle") \
                if b.enabled() else "off"
            if self._colors.get(i) != state:
                self._colors[i] = state
                self._slabs[i].GetDisplayColorAttr().Set([Gf.Vec3f(*COLORS[state])])
        return busy

    def _button_at(self, tip):
        """The button a tip hovers over (in front of the panel, up to 6 cm), or None."""
        if self.T is None or tip is None:
            return None
        inv = np.linalg.inv(self.T)
        p = inv[:3, :3] @ tip + inv[:3, 3]
        for i, b in enumerate(self.buttons):
            cx, cy, hw, hh = _rect(i)
            if abs(p[0] - cx) <= hw + EDGE and abs(p[1] - cy) <= hh + EDGE and BEHIND_Z < p[2] < 0.06:
                return b
        return None

    def _carry(self, hands: dict, started: dict) -> set:
        """Pinch (or grip) on the panel to pick it up; it follows that hand until released."""
        if self._drag is not None:
            side, rel = self._drag
            h = hands.get(side)
            if h is None or not h.grabbing:  # let go: keep the place, level it
                self._drag = None
                self._set_pose(_frame(self.T[:3, 3], self.T[:3, 2]))
                return set()
            Hh = np.eye(4)
            Hh[:3, :3], Hh[:3, 3] = h.rot, h.grip
            self._set_pose(Hh @ rel)
            return {side}
        if self.T is None:
            return set()
        inv = np.linalg.inv(self.T)
        for side, h in hands.items():
            if not started[side]:
                continue
            p = inv[:3, :3] @ h.grip + inv[:3, 3]
            if abs(p[0]) <= W / 2 + 0.01 and -H / 2 - 0.01 <= p[1] <= H / 2 + 0.03 and abs(p[2]) <= GRAB_Z:
                Hh = np.eye(4)
                Hh[:3, :3], Hh[:3, 3] = h.rot, h.grip
                self._drag = (side, np.linalg.inv(Hh) @ self.T)
                return {side}
        return set()
