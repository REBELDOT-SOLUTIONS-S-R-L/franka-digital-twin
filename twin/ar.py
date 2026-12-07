"""AR view of the twin through CloudXR (Quest 3 passthrough).

The headset shows the twin's robot, tables and objects over the real room: in Kit's AR profile the
background renders with zero alpha, so only geometry is drawn; the ground plane is hidden while the
headset is connected. The XR anchor (/World/xr_anchor) maps the headset's tracking space into the
world. Three ways to find it (twin.ar_calib has the maths):
  * table, hand: touch known points (default: the robot table's top corners) with the right index
    fingertip, holding still on each;
  * table, controller: the same with the right controller's tip (the magenta sign);
  * robot: touch the real robot's fingertips with the controller at several robot poses; the robot
    moves between them on "Next pose" (twin.ar_robot_cal). This also measures the controller's tip.

In the headset a floating panel (twin.ar_panel) starts calibration, nudges the scene and the
fingertip dot, and saves; its Robot page (twin.ar_robot_page) has the desktop panel's robot controls; objects are grabbed with a pinch (twin.ar_grab). The dot offset corrects a
fixed shift between where Kit draws the world and where it reports the hands; it is kept in
config/xr_device.yaml with the controller's measured tip. Tracking space changes with every headset session, so the anchor is not saved.
"""

from __future__ import annotations

import collections
import json
import math
import os
import time

import carb
import numpy as np
import omni.ui as ui
import yaml
from pxr import Gf, UsdGeom, Vt

from twin.ar_calib import fit_yaw, nudge, rot_z, table_corners, transform
from twin.ar_grab import Grabber
from twin.ar_input import Hands
from twin.ar_panel import Button, HeadsetPanel, Section
from twin.ar_robot_cal import RobotCalibration

PROJECT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEVICE_FILE = os.path.join(PROJECT, "config", "xr_device.yaml")

ANCHOR = "/World/xr_anchor"
MARKERS = "/World/xr_markers"
DWELL = 1.5                          # s the fingertip rests on a point before it is recorded
DWELL_STILL = 0.012                  # m: during the dwell it stays this close to its mean (Quest jitter ~5-7 mm)
REARM = 0.10                         # m the fingertip must move away from a recorded point before the next one
PINCH_WINDOW = (0.45, 0.1)           # s before a desktop "Record point": fingertip samples averaged into one point
SHAPE_TOL = 0.05                     # m: a new point's distance to each recorded one must match the real one
STEP_MOVE, STEP_YAW = 0.005, math.radians(0.5)


def enable_xr(app) -> None:
    """Kit's OpenXR system + AR profile, with the settings of Isaac Sim's own XR app
    (isaacsim.exp.base.xr.openxr.kit). /app/xr/enabled and GL interop are set at startup."""
    from isaacsim.core.utils.extensions import enable_extension

    s = carb.settings.get_settings()
    s.set_bool("/xr/ui/enabled", False)
    s.set_string("/xr/depth/aov", "GBufferDepth")
    s.set_bool("/xr/skipInputDeviceUSDWrites", True)
    for comp in ("omni.kit.xr.openxr.ext.hand_tracking", "isaacsim.xr.openxr.hand_tracking"):
        s.set_bool(f"/xr/openxr/components/{comp}/enabled", True)
    for ext in ("omni.kit.xr.system.openxr", "omni.kit.xr.profile.ar", "isaacsim.xr.openxr"):
        enable_extension(ext)
    app.update()


def _np(m: Gf.Matrix4d) -> np.ndarray:
    return np.array(m).T  # Gf is row-vector (translation in the last row)


def _gf(T: np.ndarray) -> Gf.Matrix4d:
    return Gf.Matrix4d(T.T.tolist())


class ArView:
    def __init__(self, stage, cfg: dict, pivot, objects=None, commander=None):
        from omni.kit.xr.core import XRCore, XRCoreEventType

        x = cfg.get("xr") or {}
        self.stage = stage
        self.pivot = np.asarray(pivot, float)  # yaw nudges turn the scene about the robot base
        self.hide = list(x.get("hide", ["/World/ground"]))
        self.tables = list(x.get("tables", ["/World/table"]))  # the virtual tables: shown or hidden in the headset
        self.show_tables = bool(x.get("show_tables", True))
        self._hidden = {}
        pts = x.get("calibration_points") or []
        self.points = [(p["name"], np.array(p["xyz"], float)) for p in pts] or table_corners(cfg["table"])
        self.core = XRCore.get_singleton()
        self.objects = objects    # twin.scene_objects.SceneObjects, for Save (None without the commander)
        self.hands = Hands(self.core)
        self.grabber = Grabber(stage)
        self.mode = "scene"       # what the panel's arrows move: the scene, or the fingertip dot
        self.hand_offset = np.zeros(3)  # tracking frame: added to every hand / controller position
        if os.path.exists(DEVICE_FILE):
            with open(DEVICE_FILE) as f:
                device = yaml.safe_load(f) or {}
            self.hand_offset = np.array(device.get("hand_offset", [0, 0, 0]), float)
            if device.get("controller_tip") is not None:
                self.hands.controller_tip = np.array(device["controller_tip"], float)
        self.robot_cal = RobotCalibration(self, commander, cfg) if commander is not None else None

        UsdGeom.Xform.Define(stage, ANCHOR)
        self._layer = stage.GetPrimAtPath(ANCHOR).GetPrimStack()[0].layer.identifier
        # tracking space -> world, until calibrated: [x, y, z, yaw deg] of the headset's floor origin in the world
        x0, y0, z0, yaw0 = x.get("initial_anchor") or (0.0, 0.0, 0.0, 0.0)
        self.anchor = np.eye(4)
        self.anchor[:3, :3], self.anchor[:3, 3] = rot_z(math.radians(yaw0)), (x0, y0, z0)
        s = carb.settings.get_settings()
        s.set_string("/persistent/xr/profile/ar/anchorMode", "custom anchor")
        s.set_string("/xrstage/profile/ar/customAnchor", ANCHOR)
        s.set_float("/persistent/xr/profile/ar/render/nearPlane", float(x.get("near_plane", 0.05)))
        s.set_float("/persistent/xr/profile/ar/render/resolutionMultiplier", float(x.get("resolution", 0.7)))
        bus = self.core.get_message_bus()
        self._subs = [
            bus.create_subscription_to_pop_by_type(XRCoreEventType.pre_sync_update, lambda _: self._push_anchor(),
                                                   name="twin_ar_anchor"),
            # the CloudXR client's control panel (Start / Stop / Reset): Reset recalibrates
            bus.create_subscription_to_pop_by_type(carb.events.type_from_string("teleop_command"), self._on_command),
        ]
        self.core.request_enable_profile("ar")

        self._markers()
        self.display = False
        self.calibrated = False
        self.step = None          # index of the point to touch next, None when not calibrating
        self.table_source = "hand"  # what touches the table points: "hand" (fingertip, or any tip) or "controller"
        self.measured = []        # recorded points, in tracking space
        self.tip_samples = collections.deque()
        self.status = "Not calibrated."
        self.residual = None
        self._anchor_error = None
        self._display_frames = 0
        self._status_time = 0.0
        self._logged_status = None
        self.armed_from = None
        self._log_dir = os.path.join(PROJECT, "logs")
        self._capture = os.environ.get("TWIN_XR_CAPTURE")  # save one headset frame there after 3 s (tests)
        scene = lambda: self.mode == "scene"  # noqa: E731
        robot = lambda: self.robot_cal is not None  # noqa: E731
        self.page = "ar"
        self.tabs = Section(None, 4, [[
            Button("tab_ar", "AR view", self.show_ar_page, active=lambda: self.page == "ar"),
            Button("tab_robot", "Robot", self.show_robot_page, robot, active=lambda: self.page == "robot"),
            Button("stop", "STOP", self.stop_robot, robot, span=2, tone="danger"),
        ]])
        ar_page = [
            [self.tabs],
            [Section("Calibration", 4, [
                [Button("calibrate", "Table cal", self.toggle_table_calibration),
                 Button("robot", "Robot cal", self.toggle_robot_calibration, robot, active=lambda: self.robot_active),
                 Button("next", "Next pose", self.next_pose, lambda: self.robot_active),
                 Button("undo", "Undo", self.undo, lambda: self.step is not None or self.robot_active)],
                [Button("mode", "Dot adjust: off", self.toggle_mode, span=2, active=lambda: self.mode == "dot"),
                 Button("save_dot", "Save dot", self.save_dot, span=2)],
            ])],
            [Section("Scene", 4, [
                [Button("left", "Left", lambda: self.adjust(right=-1)),
                 Button("right", "Right", lambda: self.adjust(right=1)),
                 Button("near", "Nearer", lambda: self.adjust(forward=-1)),
                 Button("far", "Farther", lambda: self.adjust(forward=1))],
                [Button("up", "Up", lambda: self.adjust(up=1)),
                 Button("down", "Down", lambda: self.adjust(up=-1)),
                 Button("turn_l", "Turn L", lambda: self.move_scene(yaw=STEP_YAW), scene),
                 Button("turn_r", "Turn R", lambda: self.move_scene(yaw=-STEP_YAW), scene)],
                [Button("tables", "Tables: on", self.toggle_tables, span=2, active=lambda: self.show_tables),
                 Button("save_layout", "Save layout", self.save_layout, lambda: self.objects is not None, span=2)],
            ], key="sec_scene")],
        ]
        pages = {"ar": ar_page}
        self.robot_page = None
        if commander is not None:
            from twin.ar_robot_page import RobotPage  # needs the commander's ROS modules
            self.robot_page = RobotPage(self, commander)
            pages["robot"] = self.robot_page.sections
        self.commander = commander
        self.panel = HeadsetPanel(stage, pages, "ar")
        self._build_window()
        print("[twin] AR: profile requested; open the CloudXR client on the headset and pick AR", flush=True)

    # ------------------------------------------------------------------ anchor
    def _push_anchor(self) -> None:
        try:
            self.core.set_world_transform_matrix(ANCHOR, _gf(self.anchor), self._layer)
        except Exception as e:  # keep the XR frame going; report once
            if str(e) != self._anchor_error:
                self._anchor_error = str(e)
                carb.log_error(f"[twin] AR: could not move the XR anchor: {e}")

    def _set_anchor(self, T: np.ndarray) -> None:
        self.anchor = T
        self._push_anchor()

    def move_scene(self, dx=0.0, dy=0.0, dz=0.0, yaw=0.0) -> None:
        if self.step is None:
            self._set_anchor(nudge(self.anchor, (dx, dy, dz), yaw, self.pivot))

    @property
    def robot_active(self) -> bool:
        return self.robot_cal is not None and self.robot_cal.active

    # ------------------------------------------------------------------ panel actions
    def toggle_calibration(self, source: str = "hand") -> None:
        if self.step is None:
            self.start_calibration(source)
        elif self.table_source == source:
            self.cancel_calibration()
        else:
            self.start_calibration(source)

    def toggle_table_calibration(self) -> None:
        """Table cal: with the right controller if one is held, else with the right index fingertip."""
        if self.step is not None:
            self.cancel_calibration()
            return
        right = self.hands.hands["right"]
        self.start_calibration("controller" if right is not None and right.kind == "controller" else "hand")

    def show_robot_page(self) -> None:
        if self.robot_page is not None:
            self.page = "robot"
            self.panel.set_page("robot")

    def show_ar_page(self) -> None:
        self.page = "ar"
        self.panel.set_page("ar")

    def stop_robot(self) -> None:
        if self.robot_active:
            self.robot_cal.stop_motion(quiet=True)
        if self.commander is not None:
            self.commander.stop()

    def toggle_robot_calibration(self) -> None:
        if self.robot_cal is None:
            self.status = "Robot calibration needs the commander (commander.enabled in config/twin.yaml)."
        elif self.robot_cal.active:
            self.robot_cal.finish()
        else:
            self.cancel_calibration()
            self.grabber.release_all()
            self.robot_cal.start()

    def next_pose(self) -> None:
        if self.robot_active:
            self.robot_cal.next_pose()

    def undo(self) -> None:
        """Forget the last recorded point / touch."""
        if self.robot_active:
            self.robot_cal.undo()
        elif self.step is not None and self.measured:
            self.measured.pop()
            self.step -= 1
            self.armed_from = None
            self._prompt()

    def toggle_tables(self) -> None:
        self.show_tables = not self.show_tables
        self.panel.set_label("tables", f"Tables: {'on' if self.show_tables else 'off'}")

    def toggle_mode(self) -> None:
        self.mode = "dot" if self.mode == "scene" else "scene"
        self.panel.set_label("mode", f"Dot adjust: {'on' if self.mode == 'dot' else 'off'}")
        self.panel.set_label("sec_scene", "Scene (arrows move the dot)" if self.mode == "dot" else "Scene")
        if self.mode == "dot":
            self.status = ("Hold your right index finger up in front of you and move the cyan dot onto its tip "
                           "with the Scene arrows. Then Save dot and calibrate again.")
        else:
            self.status = "Calibrated." if self.calibrated else "Not calibrated."

    def adjust(self, right: int = 0, forward: int = 0, up: int = 0) -> None:
        """Arrows, relative to where you look: move the scene, or the fingertip dot, by one step."""
        axes = self.hands.head_yaw_axes()
        if axes is None:
            return
        f, r = axes
        d = STEP_MOVE * (right * r + forward * f + up * np.array([0.0, 0.0, 1.0]))
        if self.mode == "scene":
            self.move_scene(*d)
        else:
            self.hand_offset = self.hand_offset + self.anchor[:3, :3].T @ d
            self.status = (f"Dot offset {np.round(self.hand_offset * 1000).astype(int).tolist()} mm (headset frame). "
                           "Save, then calibrate again.")

    def save_device(self) -> None:
        os.makedirs(os.path.dirname(DEVICE_FILE), exist_ok=True)
        data = {"hand_offset": [round(float(v), 4) for v in self.hand_offset]}
        if self.hands.controller_tip is not None:
            data["controller_tip"] = [round(float(v), 4) for v in self.hands.controller_tip]
        with open(DEVICE_FILE, "w") as f:
            f.write("# This headset: the fixed offset between drawn and tracked hands (m, headset tracking frame),\n"
                    "# and the controller's tip in its grip frame (m), measured by the robot calibration.\n")
            yaml.safe_dump(data, f)

    def save_dot(self) -> None:
        self.save_device()
        self.status = "Saved the dot offset (config/xr_device.yaml)."
        print(f"[twin] AR: {self.status}", flush=True)

    def save_layout(self) -> None:
        if self.objects is not None:
            self.status = f"Saved {self.objects.save()} objects (config/objects.yaml)."
            print(f"[twin] AR: {self.status}", flush=True)

    # ------------------------------------------------------------------ calibration
    def start_calibration(self, source: str = "hand") -> None:
        if self.robot_active:
            self.robot_cal.finish()
        self.table_source = source
        self.step, self.measured = 0, []
        self.armed_from = None  # set after a record: the fingertip must leave this point first
        self.grabber.release_all()
        self.tip_samples.clear()
        self._prompt()

    def cancel_calibration(self) -> None:
        self.step = None
        self.status = "Calibrated." if self.calibrated else "Not calibrated."

    def _prompt(self) -> None:
        name = self.points[self.step][0]
        what = ("the magenta sign on your right controller" if self.table_source == "controller"
                else "your right index fingertip")
        self.status = (f"Point {self.step + 1}/{len(self.points)}: touch the real table's {name} (orange dot) "
                       f"with {what} and hold still for {DWELL:.1f} s. Then lift it.")

    def _window(self, t0: float, t1: float) -> np.ndarray:
        now = time.monotonic()
        return np.array([p for t, p in self.tip_samples if now - t0 <= t <= now - t1]).reshape(-1, 3)

    def record(self, pts: np.ndarray | None = None) -> None:
        """Record the right fingertip: `pts` (a dwell), else the samples just before now (button, pinch)."""
        if self.step is None:
            return
        if pts is None:
            pts = self._window(*PINCH_WINDOW)
        if len(pts) < 5:
            self.status = ("Right controller not tracked: hold it in view and try again." if self.table_source == "controller"
                           else "Right fingertip not tracked: keep the right hand in view and try again.")
            return
        spread = float(np.max(np.linalg.norm(pts - pts.mean(0), axis=1)))
        if spread > DWELL_STILL:
            self.status = f"Fingertip moved {spread * 1000:.0f} mm while recording: hold it still and try again."
            return
        self.armed_from = pts.mean(0)
        # tracking space, so the result does not depend on the anchor at the time of recording
        m = transform(np.linalg.inv(self.anchor), pts.mean(0)[None])[0]
        name, w = self.points[self.step]
        for (prev_name, prev_w), prev_m in zip(self.points, self.measured):
            err = abs(np.linalg.norm(m - prev_m) - np.linalg.norm(w - prev_w))
            if err > SHAPE_TOL:
                self.status = (f"That point is {err * 100:.0f} cm off its distance to the {prev_name}: "
                               f"touch the {name} (orange dot) and hold still again.")
                print(f"[twin] AR: rejected a point for the {name}: {err * 100:.0f} cm off vs the {prev_name}", flush=True)
                return
        self.measured.append(m)
        print(f"[twin] AR: point {self.step + 1} ({self.points[self.step][0]}) recorded at "
              f"{np.round(pts.mean(0), 3).tolist()} (world, current anchor), spread {spread * 1000:.1f} mm", flush=True)
        self.step += 1
        if self.step < len(self.points):
            self._prompt()
            return
        A, res = fit_yaw(self.measured, [p for _, p in self.points])
        self.step = None
        self._set_anchor(A)
        self.calibrated = True
        self.residual = res
        self.status = (f"Calibrated: points fit within {res.max() * 1000:.0f} mm (rms "
                       f"{math.sqrt(np.mean(res ** 2)) * 1000:.0f} mm). Fine-tune with the arrows if needed.")
        print(f"[twin] AR: calibrated, residuals {np.round(res * 1000, 1).tolist()} mm; measured (tracking space) "
              f"{np.round(np.array(self.measured), 3).tolist()}", flush=True)

    def save_view(self, path: str = "logs/xr_view") -> None:
        """Save what the headset is shown (both eyes) to <path>.png."""
        path = os.path.abspath(path)
        self.core.schedule_capture_display_frame(path)
        print(f"[twin] AR: headset view -> {path}", flush=True)

    def _on_command(self, event) -> None:
        """The CloudXR client's control panel: Reset recalibrates, Start brings the panel in front of you."""
        message = str(event.payload.get("message", "")).lower()
        if "reset" in message:
            self.start_calibration(self.table_source)
        elif "start" in message:
            self.panel.recall()

    # ------------------------------------------------------------------ hands
    def _poll_calibration(self) -> None:
        """Dwell recording: the right fingertip (or controller tip) resting still on a point records it."""
        now = time.monotonic()
        right = self.hands.hands["right"]
        tip = None if right is None or (self.table_source == "controller" and right.kind != "controller") else right.tip
        if tip is None:
            self.tip_samples.clear()  # a dwell must be continuous tracking
        else:
            self.tip_samples.append((now, tip))
        while self.tip_samples and now - self.tip_samples[0][0] > DWELL + 0.2:
            self.tip_samples.popleft()
        if tip is not None and self.armed_from is not None and np.linalg.norm(tip - self.armed_from) > REARM:
            self.armed_from = None
        still = False
        if tip is not None and self.armed_from is None:
            pts = self._window(DWELL, 0.0)
            covered = self.tip_samples and now - self.tip_samples[0][0] >= DWELL
            spread = float(np.max(np.linalg.norm(pts - pts.mean(0), axis=1))) if len(pts) else 1.0
            still = spread < DWELL_STILL
            if covered and still and len(pts) >= 20:
                self.record(pts)
        self._tint_tip(still)

    # ------------------------------------------------------------------ per frame
    def update(self) -> None:
        enabled = self.core.is_xr_enabled()
        display = enabled and self.core.is_xr_display_enabled()
        if display and not self.display:
            print("[twin] AR: XR session running", flush=True)
            if not self.calibrated and self.step is None:
                self.start_calibration()
        self.display = display
        if self.status != self._logged_status:
            self._logged_status = self.status
            print(f"[twin] AR status: {self.status}", flush=True)
        self._display_frames = self._display_frames + 1 if display else 0
        if self._capture and self._display_frames == 180:
            self.save_view(self._capture)
            self._capture = None
        # the room is the background: no floor while the headset looks; the tables as chosen on the panel
        for path in self.hide + self.tables:
            hide = display and (path in self.hide or not self.show_tables)
            if self._hidden.get(path) != hide:
                prim = self.stage.GetPrimAtPath(path)
                if prim.IsValid():
                    self._hidden[path] = hide
                    img = UsdGeom.Imageable(prim)
                    img.MakeInvisible() if hide else img.MakeVisible()
        if enabled:
            self.hands.poll(self.anchor[:3, :3] @ self.hand_offset)
        right = self.hands.hands["right"] if enabled else None
        robot = self.robot_active
        if self.step is not None and enabled:
            self._poll_calibration()
        elif robot and enabled:
            self.robot_cal.update()
            self._tint_tip(self.robot_cal.still)
        else:
            self._tint_tip(False)
        show_tip = self.step is not None or self.mode == "dot" or robot or (
            display and right is not None and right.kind == "controller")
        self._place(self._tip_marker, right.tip if right is not None and show_tip else None)
        self._signs(right, robot)
        self.panel.show(display)
        if display:
            self.panel.set_label("calibrate", "Cancel" if self.step is not None else "Table cal")
            self.panel.set_label("robot", "Finish" if robot else "Robot cal")
            self.panel.set_label("next", "Stop move" if robot and self.robot_cal.motion is not None else "Next pose")
            self.panel.set_label("tables", f"Tables: {'on' if self.show_tables else 'off'}")
            if self.robot_page is not None:
                for key, text in self.robot_page.labels().items():
                    self.panel.set_label(key, text)
            self.panel.status = self.robot_page.status() if self.page == "robot" else self.status
            busy = self.panel.update(self.hands.head, self.hands.hands)
            if self.robot_page is not None and self.step is None and not robot:  # the target gripper first
                free = {s: (None if s in busy else h) for s, h in self.hands.hands.items()}
                busy = busy | self.robot_page.drag(free)
            if self.step is None and not robot:  # a hand carrying the panel or the target grabs nothing else
                self.grabber.update({s: (None if s in busy else h) for s, h in self.hands.hands.items()})
        self._place(self._next_marker, self.points[self.step][1] if self.step is not None else None)
        done = [transform(self.anchor, p[None])[0] for p in self.measured] if self.step is not None else []
        self._done_markers.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*p) for p in done]))
        self._refresh(enabled, display)
        if enabled and time.monotonic() - self._status_time > 0.5:
            self._status_time = time.monotonic()
            self._write_status(display)

    def _write_status(self, display: bool) -> None:
        """logs/xr_status.json: what Kit reports for the head, hands and controllers (debugging aid)."""
        def r(v):
            return None if v is None else np.round(np.asarray(v, float), 4).tolist()

        devices = {}
        for path in ("/user/head", "/user/hand/left", "/user/hand/right"):
            dev = self.core.get_input_device(path)
            if dev is None:
                continue
            entry = {}
            for kind, poses in (("virtual", dev.get_all_virtual_world_poses()), ("physical", dev.get_all_poses())):
                for name in ("", "aim", "grip", "poke", "pinch", "wrist", "index_tip", "thumb_tip", "palm"):
                    d = poses.get(name)
                    if d is not None:
                        m = d.pose_matrix
                        entry[f"{kind}:{name or 'pose'}"] = {"p": r(m.ExtractTranslation()),
                                                            "flags": int(d.validity_flags)}
                entry[f"{kind}:names"] = sorted(poses.keys())[:40]
            inputs = {}
            try:
                for name in list(dev.get_input_names())[:20]:
                    inputs[str(name)] = {str(g): round(float(dev.get_input_gesture_value(name, g)), 3)
                                         for g in list(dev.get_input_gesture_names(name))[:8]}
                entry["source"] = str(dev.get_hand_tracking_data_source())
            except Exception as e:  # noqa: BLE001
                inputs["error"] = str(e)
            entry["inputs"] = inputs
            devices[path] = entry
        right = self.hands.hands["right"]
        tip = None if right is None else right.tip
        state = {
            "time": time.time(), "display": display, "calibrating": self.step, "mode": self.mode,
            "anchor": r(self.anchor), "hand_offset": r(self.hand_offset), "right_tip": r(tip),
            "hands": {s: None if h is None else {"kind": h.kind, "tip": r(h.tip), "grip": r(h.grip), "grabbing": h.grabbing}
                      for s, h in self.hands.hands.items()},
            "held": {s: p for s, (p, _) in self.grabber.held.items()},
            "panel": None if self.panel.T is None else r(self.panel.T[:3, 3]),
            "panel_text_error": self.panel._text_error,
            "nearest_point": None if tip is None else min(
                ((n, round(float(np.linalg.norm(tip - p)) * 1000)) for n, p in self.points), key=lambda x: x[1]),
            "measured": r(self.measured), "table_source": self.table_source,
            "controller_tip": r(self.hands.controller_tip), "default_tip": r(self.hands.default_tip),
            "robot_calibration": None if self.robot_cal is None else self.robot_cal.state(),
            "devices": devices,
        }
        os.makedirs(self._log_dir, exist_ok=True)
        path = os.path.join(self._log_dir, "xr_status.json")
        with open(path + ".tmp", "w") as f:
            json.dump(state, f, indent=1)
        os.replace(path + ".tmp", path)

    # ------------------------------------------------------------------ markers
    def _markers(self) -> None:
        UsdGeom.Scope.Define(self.stage, MARKERS)

        def sphere(name, color, radius):
            s = UsdGeom.Sphere.Define(self.stage, f"{MARKERS}/{name}")
            s.CreateRadiusAttr(radius)
            s.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            s.AddTranslateOp()
            s.MakeInvisible()
            return s

        self._next_marker = sphere("next_point", (1.0, 0.45, 0.0), 0.012)
        self._tip_marker = sphere("fingertip", (0.0, 0.8, 1.0), 0.006)
        self._tip_still = False
        self._done_markers = UsdGeom.Points.Define(self.stage, f"{MARKERS}/recorded")
        self._done_markers.CreateWidthsAttr(Vt.FloatArray([0.016]))
        self._done_markers.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.8, 0.2)])
        self._shown = {}
        # the signs to line up in robot calibration: on the controller's tip (magenta) and on the
        # robot's fingertips (yellow, larger), each a three-axis cross that turns with its frame
        self._controller_sign = self._cross("controller_sign", (1.0, 0.1, 0.9), 0.04, 0.003)
        self._robot_sign = self._cross("robot_sign", (1.0, 0.85, 0.0), 0.07, 0.0025)

    def _cross(self, name, color, length, width):
        xf = UsdGeom.Xform.Define(self.stage, f"{MARKERS}/{name}")
        xf.AddTransformOp().Set(Gf.Matrix4d(1.0))
        for axis in range(3):
            size = [width] * 3
            size[axis] = length
            bar = UsdGeom.Cube.Define(self.stage, f"{MARKERS}/{name}/bar{axis}")
            bar.CreateSizeAttr(1.0)
            bar.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            bar.AddScaleOp().Set(Gf.Vec3f(*size))
        xf.MakeInvisible()
        return xf

    def _place_pose(self, xf, T) -> None:
        key = str(xf.GetPath())
        if T is None:
            if self._shown.get(key, False):
                xf.MakeInvisible()
                self._shown[key] = False
            return
        xf.GetOrderedXformOps()[0].Set(_gf(T))
        if not self._shown.get(key, False):
            xf.MakeVisible()
            self._shown[key] = True

    def _signs(self, right, robot: bool) -> None:
        """The controller's sign while it calibrates (or the dot is adjusted); the robot's in robot calibration."""
        T = None
        if right is not None and right.kind == "controller" and right.pose is not None and (
                robot or self.mode == "dot" or (self.step is not None and self.table_source == "controller")):
            T = right.pose.copy()
            T[:3, 3] = right.tip
        self._place_pose(self._controller_sign, T)
        q = self.robot_cal.q_now() if robot else None
        self._place_pose(self._robot_sign, self.robot_cal.target_pose(q) if q is not None else None)

    def _tint_tip(self, still: bool) -> None:
        """Fingertip dot: cyan while moving, yellow while resting on a point (recording soon)."""
        if still != self._tip_still:
            self._tip_still = still
            self._tip_marker.GetDisplayColorAttr().Set([Gf.Vec3f(1.0, 0.9, 0.0) if still else Gf.Vec3f(0.0, 0.8, 1.0)])

    def _place(self, sphere, p) -> None:
        key = str(sphere.GetPath())
        if p is None:
            if self._shown.get(key, False):
                sphere.MakeInvisible()
                self._shown[key] = False
            return
        sphere.GetOrderedXformOps()[0].Set(Gf.Vec3d(*map(float, p)))
        if not self._shown.get(key, False):
            sphere.MakeVisible()
            self._shown[key] = True

    # ------------------------------------------------------------------ window
    def _build_window(self) -> None:
        self.window = ui.Window("AR", width=460, height=330)
        with self.window.frame:
            with ui.VStack(spacing=6, height=0):
                self.lbl_xr = ui.Label("")
                self.lbl_status = ui.Label("", word_wrap=True)
                with ui.HStack(height=28, spacing=4):
                    ui.Button("Table: hand", clicked_fn=lambda: self.start_calibration("hand"))
                    ui.Button("Table: ctrl", clicked_fn=lambda: self.start_calibration("controller"))
                    ui.Button("Record point", clicked_fn=self.record)
                    ui.Button("Cancel", clicked_fn=self.cancel_calibration)
                with ui.HStack(height=28, spacing=4):
                    ui.Button("Robot cal / Finish", clicked_fn=self.toggle_robot_calibration)
                    ui.Button("Next pose / STOP", clicked_fn=self.next_pose)
                    ui.Button("Undo", clicked_fn=self.undo)
                    ui.Button("Tables", clicked_fn=self.toggle_tables)
                    ui.Button("Save view", clicked_fn=self.save_view)
                ui.Label("Move the virtual scene (5 mm, 0.5 deg about the robot base):", style={"color": 0xFF7A7A7A})
                with ui.HStack(height=26, spacing=3):
                    for text, d in (("x-", (-1, 0, 0)), ("x+", (1, 0, 0)), ("y-", (0, -1, 0)), ("y+", (0, 1, 0)),
                                    ("z-", (0, 0, -1)), ("z+", (0, 0, 1))):
                        ui.Button(text, clicked_fn=lambda d=d: self.move_scene(*(STEP_MOVE * v for v in d)))
                    ui.Button("turn L", clicked_fn=lambda: self.move_scene(yaw=STEP_YAW))
                    ui.Button("turn R", clicked_fn=lambda: self.move_scene(yaw=-STEP_YAW))
                ui.Label("x = robot forward, y = robot left, z = up", style={"color": 0xFF7A7A7A})

    def _refresh(self, enabled: bool, display: bool) -> None:
        xr = "session running" if display else ("on, waiting for the session" if enabled else "starting")
        if self.lbl_xr.text != f"XR: {xr}":
            self.lbl_xr.text = f"XR: {xr}"
        if self.lbl_status.text != self.status:
            self.lbl_status.text = self.status

    def close(self) -> None:
        if self.robot_active:
            self.robot_cal.stop_motion(quiet=True)
        self.grabber.release_all()
        self._subs = []
