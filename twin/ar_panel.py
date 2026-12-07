"""A panel that floats in the headset: a status text and buttons you press with a fingertip or a
controller's tip, laid out in titled sections, on pages (tabs).

Everything is ordinary scene geometry, so it renders in the headset like the robot: coloured blocks
for the buttons and section cards, and text as pictures (drawn with PIL) on flat quads in front of
them. Kit's XR UI widgets (omni.kit.xr.scene_view.utils) build but do not reach the CloudXR stream.
A button shows around its label as a coloured rim: blue, lighter under a fingertip, green when
pressed; an active one (the current tab or mode) is green, a disabled one grey.

Press a button by pushing it, or by pinching / pulling the trigger or grip with the tip on it. Pinch
(or grip) anywhere else on the panel to carry it; it levels itself when let go. The panel appears
once, low and to the left of where you look, and then stays put; `recall()` brings it back.

A page is a list of section rows; a row holds sections side by side; a section has a title, a width
in columns (the panel has COLS) and rows of items. An item is a Button spanning `span` columns; one
with `bar` is a display (a value bar, not pressable).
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
COLS = 4
BW, BH = 0.062, 0.026              # m, one button
HGAP, VGAP = 0.010, 0.005          # m between buttons
MARGIN = 0.012                     # m around the panel's content
PAD = 0.004                        # m of section card around its buttons
HDR = 0.013                        # m, a section's title strip
SGAP = 0.010                       # m between section rows
STATUS_H = 0.050                   # m, the status text
W = 2 * MARGIN + COLS * BW + (COLS - 1) * HGAP
PX = 4000.0                        # picture pixels per metre
RIM = 0.003                        # m of the button's block left visible around its label
DIST, DROP, SIDE = 0.45, 0.30, 0.22  # m in front of / below / left of the eyes where the panel appears
HANDLE = (0.12, 0.010, 0.006)        # m, the grey bar above the panel (a hint that it can be carried)
GRAB_Z = 0.04                        # m in front of / behind the panel within which a pinch catches it
PRESS_Z, RELEASE_Z, BEHIND_Z = 0.008, 0.025, -0.05  # m from the panel face (+ = towards you)
HOVER_Z = 0.06                     # m in front of a button within which a tip counts as on it
EDGE = 0.005                       # m of slack around a button
COLORS = {"idle": (0.20, 0.33, 0.55), "hover": (0.55, 0.80, 1.00), "pressed": (0.15, 0.85, 0.30),
          "off": (0.16, 0.16, 0.18), "active": (0.20, 0.65, 0.35), "danger": (0.80, 0.12, 0.10),
          "display": (0.10, 0.10, 0.12), "plate": (0.05, 0.05, 0.06), "card": (0.12, 0.13, 0.16)}
LABEL_BG = {"idle": (24, 40, 66), "off": (30, 30, 34), "active": (26, 92, 48), "danger": (140, 22, 18),
            "display": (16, 16, 20)}
TEXT_BG, HEADER_BG, BAR = (18, 18, 20), (36, 40, 50), (60, 140, 220)


@dataclass
class Button:
    key: str
    label: str
    action: Callable[[], None] | None = None
    enabled: Callable[[], bool] = field(default=lambda: True)
    span: int = 1                                 # columns
    active: Callable[[], bool] | None = None      # shown green (the current tab, mode, ...)
    tone: str = ""                                # "danger": red (STOP)
    bar: Callable[[], float] | None = None        # a display: value bar 0..1, not pressable


@dataclass
class Section:
    title: str | None              # None: no title strip (e.g. the tabs)
    cols: int
    rows: list[list[Button]]
    key: str = ""                  # set_label(key, ...) changes the title


def _frame(center, normal) -> np.ndarray:
    """Panel pose: x right, y up (as level as possible), z = normal towards the viewer."""
    n = normal / np.linalg.norm(normal)
    x = np.cross([0.0, 0.0, 1.0], n)
    x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.array([1.0, 0.0, 0.0])
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(n, x), n, center
    return T


def layout(page: list[list[Section]]):
    """Panel coordinates (x right, y up, origin at the centre) of a page's parts.

    Returns (height, items [(Button, cx, cy, hw, hh)], headers [(Section, cx, cy, w, h)],
    cards [(cx, cy, w, h)], status (cx, cy, w, h)).
    """
    def col_x(c):
        return MARGIN + c * (BW + HGAP)  # from the left edge

    items, headers, cards = [], [], []
    y = MARGIN + STATUS_H + SGAP  # from the top edge
    for row in page:
        c0, row_h = 0, 0.0
        for sec in row:
            top = y + (HDR if sec.title else 0.0)
            left, right = col_x(c0), col_x(c0 + sec.cols) - HGAP
            if sec.title:
                headers.append((sec, (left + right) / 2, y + HDR / 2, right - left + 2 * PAD, HDR))
            for r, line in enumerate(sec.rows):
                c = c0
                for b in line:
                    x0, x1 = col_x(c), col_x(c + b.span) - HGAP
                    yy = top + r * (BH + VGAP)
                    items.append((b, (x0 + x1) / 2, yy + BH / 2, (x1 - x0) / 2, BH / 2))
                    c += b.span
            h = (HDR if sec.title else 0.0) + len(sec.rows) * BH + (len(sec.rows) - 1) * VGAP
            cards.append(((left + right) / 2, y + h / 2, right - left + 2 * PAD, h + 2 * PAD))
            row_h = max(row_h, h)
            c0 += sec.cols
        y += row_h + SGAP
    H = y - SGAP + MARGIN
    to_panel = lambda x, yy: (x - W / 2, H / 2 - yy)  # noqa: E731
    items = [(b, *to_panel(cx, cy), hw, hh) for b, cx, cy, hw, hh in items]
    headers = [(s, *to_panel(cx, cy), w, h) for s, cx, cy, w, h in headers]
    cards = [(*to_panel(cx, cy), w, h) for cx, cy, w, h in cards]
    status = (0.0, H / 2 - MARGIN - STATUS_H / 2, W - 2 * MARGIN, STATUS_H)
    return H, items, headers, cards, status


class HeadsetPanel:
    def __init__(self, stage, pages: dict[str, list[list[Section]]], page: str | None = None):
        self.stage = stage
        self.T = None                     # world pose, None until the headset is seen
        self._drag = None                 # (side, panel pose in the hand's frame) while carried
        self._was_grabbing = {}
        self._state = {}                  # side -> (button key under the tip or None, pressed)
        self._flash = {}                  # key -> until (pressed colour)
        self._colors = {}
        self._visible = None
        self.status = ""
        self._text_error = None
        self._pictures = {}               # quad path -> (material path, picture key, size)
        self._serial = 0
        os.makedirs(TEXTURES, exist_ok=True)
        for f in glob.glob(os.path.join(TEXTURES, "*.png")):
            os.remove(f)
        try:
            from PIL import Image, ImageDraw, ImageFont  # noqa: F401  (checked here, used in _render)
        except Exception as e:  # noqa: BLE001
            self._text_error = str(e)
            print(f"[twin] AR panel: no text labels ({e}); the buttons still work", flush=True)

        xf = UsdGeom.Xform.Define(stage, ROOT)
        self._op = xf.AddTransformOp()
        self._op.Set(Gf.Matrix4d(1.0))
        UsdGeom.Scope.Define(stage, f"{ROOT}/looks")
        self.pages = {}
        for name, sections in pages.items():
            self.pages[name] = self._build_page(name, sections)
        self.page = None
        self.set_page(page or next(iter(pages)))
        self.show(False)

    # ------------------------------------------------------------------ build
    def _build_page(self, name, sections) -> dict:
        root = f"{ROOT}/{name}"
        UsdGeom.Xform.Define(self.stage, root)
        H, items, headers, cards, status = layout(sections)
        self._slab(f"{root}/plate", (0.0, 0.0, -0.004), (W, H, 0.004), COLORS["plate"])
        self._slab(f"{root}/handle", (0.0, H / 2 + 0.012, -0.004), HANDLE, (0.45, 0.45, 0.48))
        for i, (cx, cy, w, h) in enumerate(cards):
            self._slab(f"{root}/card_{i}", (cx, cy, -0.0015), (w, h, 0.002), COLORS["card"])
        slabs = []
        for i, (b, cx, cy, hw, hh) in enumerate(items):
            depth = 0.002 if b.bar is not None else 0.006
            slabs.append(self._slab(f"{root}/btn_{i}", (cx, cy, depth / 2), (2 * hw, 2 * hh, depth),
                                    COLORS["display" if b.bar is not None else "idle"]))
        if self._text_error is None:
            self._quad(f"{root}/status", status[:2] + (0.0005,), *status[2:])
            for i, (sec, cx, cy, w, h) in enumerate(headers):
                self._quad(f"{root}/hdr_{i}", (cx, cy, 0.0006), w - 0.002, h - 0.002)
            for i, (b, cx, cy, hw, hh) in enumerate(items):
                z = 0.0025 if b.bar is not None else 0.0075
                self._quad(f"{root}/label_{i}", (cx, cy, z), 2 * hw - 2 * RIM, 2 * hh - 2 * RIM)
        return {"root": root, "H": H, "items": items, "headers": headers, "slabs": slabs}

    def _slab(self, path, pos, size, color):
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.CreateSizeAttr(1.0)
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        cube.AddTranslateOp().Set(Gf.Vec3d(*pos))
        cube.AddScaleOp().Set(Gf.Vec3f(*size))
        return cube

    def _quad(self, path, pos, w, h) -> None:
        """A w x h rectangle facing +z; _set_picture gives it a material showing a picture."""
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
        self._pictures[path] = (None, None, (w, h))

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

    def _set_picture(self, path: str, kind: str, text: str, look: str = "idle", bar: float | None = None) -> None:
        """Show `text` on quad `path` (kind: status / header / label). The renderer does not reload a
        material whose picture changes, so each change gets a new material and picture file."""
        if path not in self._pictures:
            return
        old_mat, shown, size = self._pictures[path]
        key = (text, look, None if bar is None else round(bar, 3))
        if key == shown:
            return
        self._serial += 1
        name = path[len(ROOT) + 1:].replace("/", "_")
        png = os.path.join(TEXTURES, f"{name}_{self._serial}.png")
        self._render(kind, text, size, png, look, bar)
        mat_path = f"{ROOT}/looks/{name}_{self._serial}"
        mat = self._material(mat_path, png)
        UsdShade.MaterialBindingAPI(self.stage.GetPrimAtPath(path)).Bind(mat)
        if old_mat is not None:
            self.stage.RemovePrim(old_mat)
        for old in glob.glob(os.path.join(TEXTURES, f"{name}_*.png")):
            if old != png and int(old.rsplit("_", 1)[1][:-4]) < self._serial - 40:
                os.remove(old)
        self._pictures[path] = (mat_path, key, size)

    @staticmethod
    def _render(kind: str, text: str, size, png: str, look: str, bar: float | None) -> None:
        from PIL import Image, ImageDraw, ImageFont

        w, h = int(size[0] * PX), int(size[1] * PX)
        bg = {"status": TEXT_BG, "header": HEADER_BG}.get(kind, LABEL_BG.get(look, LABEL_BG["idle"]))
        img = Image.new("RGB", (w, h), bg)
        draw = ImageDraw.Draw(img)
        color = (120, 120, 120) if look == "off" else (235, 235, 235)
        if kind == "status":
            font = ImageFont.truetype(FONT, int(0.0075 * PX))
            lines, line = [], ""
            for word in text.split():
                if line and font.getlength(f"{line} {word}") > w - int(0.006 * PX):
                    lines.append(line)
                    line = word
                else:
                    line = f"{line} {word}".strip()
            lines = (lines + [line])[:5]
            for i, line in enumerate(lines):
                draw.text((int(0.003 * PX), int(0.0015 * PX) + i * int(0.0094 * PX)), line, fill=color, font=font)
        elif kind == "header":
            font = ImageFont.truetype(FONT, int(0.0072 * PX))
            draw.text((int(0.003 * PX), h / 2), text.upper(), fill=(150, 170, 200), font=font, anchor="lm")
        else:
            if bar is not None:  # a value bar under the text
                m = int(0.002 * PX)
                draw.rectangle([m, h - 3 * m, w - m, h - m], fill=(45, 45, 52))
                draw.rectangle([m, h - 3 * m, m + int((w - 2 * m) * max(0.0, min(1.0, bar))), h - m], fill=BAR)
            px = int(0.0092 * PX)
            font = ImageFont.truetype(FONT, px)
            while font.getlength(text) > w * 0.9 and px > 10:
                px -= 2
                font = ImageFont.truetype(FONT, px)
            draw.text((w / 2, h / 2 - (int(0.0015 * PX) if bar is not None else 0)), text, fill=color, font=font,
                      anchor="mm")
        img.save(png)

    # ------------------------------------------------------------------ state
    @property
    def H(self) -> float:
        return self.pages[self.page]["H"]

    def set_page(self, name: str) -> None:
        if name == self.page or name not in self.pages:
            return
        self.page = name
        for n, p in self.pages.items():
            img = UsdGeom.Imageable(self.stage.GetPrimAtPath(p["root"]))
            img.MakeVisible() if n == name else img.MakeInvisible()
        self._state = {}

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
        return abs(q[0]) <= W / 2 + margin and abs(q[1]) <= self.H / 2 + margin and abs(q[2]) <= margin

    def set_label(self, key: str, text: str) -> None:
        """Change the label of every button (or the title of every section) with this key."""
        for p in self.pages.values():
            for b, *_ in p["items"]:
                if b.key == key:
                    b.label = text
            for sec, *_ in p["headers"]:
                if sec.key == key:
                    sec.title = text

    # ------------------------------------------------------------------ per frame
    def update(self, head: np.ndarray | None, hands: dict) -> set:
        """`hands`: side -> twin.ar_input.Hand or None. Returns the sides busy with the panel."""
        now = time.monotonic()
        if head is not None and self.T is None:
            self.place(head)
        page = self.pages[self.page]
        started = {}
        for side, h in hands.items():
            grabbing = h is not None and h.grabbing
            started[side] = grabbing and not self._was_grabbing.get(side, False)
            self._was_grabbing[side] = grabbing
        # a grab (pinch, grip button, trigger) with the tip on a button presses it; elsewhere it carries
        clicked = set()
        if self._drag is None:
            for side, h in hands.items():
                hit = self._button_at(h.tip) if started[side] else None
                if hit is not None:
                    clicked.add(side)
                    started[side] = False
                    self._press(hit[0], now)
        busy = self._carry(hands, started) | clicked
        hover = set()
        if self.T is not None:
            for side, h in hands.items():
                hit = self._button_at(h.tip) if h is not None and side not in busy else None
                key, pressed = self._state.get(side, (None, False))
                if hit is None:
                    self._state[side] = (None, False)
                    continue
                b, z = hit
                if b.key != key:
                    pressed = False
                if not pressed and z < PRESS_Z:
                    pressed = True
                    self._press(b, now)
                elif pressed and z > RELEASE_Z:
                    pressed = False
                self._state[side] = (b.key, pressed)
                hover.add(b.key)
        self._draw(self.pages[self.page], hover, now)  # the page may have changed (a tab was pressed)
        return busy

    def _press(self, b: Button, now: float) -> None:
        if b.action is not None and b.bar is None and b.enabled():
            self._flash[b.key] = now + 0.3
            b.action()

    def _draw(self, page: dict, hover: set, now: float) -> None:
        root = page["root"]
        self._set_picture(f"{root}/status", "status", self.status)
        for i, (sec, *_) in enumerate(page["headers"]):
            self._set_picture(f"{root}/hdr_{i}", "header", sec.title or "")
        for i, (b, *_) in enumerate(page["items"]):
            enabled = b.enabled()
            if b.bar is not None:
                look = state = "display"
            elif not enabled:
                look = state = "off"
            else:
                look = "danger" if b.tone == "danger" else "active" if b.active is not None and b.active() else "idle"
                state = "pressed" if self._flash.get(b.key, 0) > now else "hover" if b.key in hover else look
            self._set_picture(f"{root}/label_{i}", "label", b.label, look, b.bar() if b.bar is not None else None)
            path = f"{root}/btn_{i}"
            if self._colors.get(path) != state:
                self._colors[path] = state
                page["slabs"][i].GetDisplayColorAttr().Set([Gf.Vec3f(*COLORS[state])])

    def _button_at(self, tip):
        """(button, height above its face) a tip is on (in front of the panel, up to HOVER_Z), or None."""
        if self.T is None or tip is None:
            return None
        inv = np.linalg.inv(self.T)
        p = inv[:3, :3] @ tip + inv[:3, 3]
        for b, cx, cy, hw, hh in self.pages[self.page]["items"]:
            if b.bar is None and abs(p[0] - cx) <= hw + EDGE and abs(p[1] - cy) <= hh + EDGE and BEHIND_Z < p[2] < HOVER_Z:
                return b, p[2]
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
            if abs(p[0]) <= W / 2 + 0.01 and -self.H / 2 - 0.01 <= p[1] <= self.H / 2 + 0.03 and abs(p[2]) <= GRAB_Z:
                Hh = np.eye(4)
                Hh[:3, :3], Hh[:3, 3] = h.rot, h.grip
                self._drag = (side, np.linalg.inv(Hh) @ self.T)
                return {side}
        return set()
