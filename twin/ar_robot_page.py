"""The headset panel's Robot page: the desktop "FR3 Twin" panel's controls in sections (modes, plan,
haptic stiffness, forces, scene objects), and moving the orange target gripper by grabbing it.

Kit's own UI windows do not reach the CloudXR stream, so the page is made of the panel's buttons
(twin.ar_panel). Everything goes through twin.commander_ui.TwinCommander, as from the desktop:
Execute still needs two presses within 3 s, and the robot PC still decides whether anything moves.
Settings shared with the desktop panel (stiffness, forces, "fixed" for new objects) are changed
through its widgets, so both show the same.
"""

from __future__ import annotations

import time

import numpy as np

from twin.ar_panel import Button, Section
from twin.forces import KINDS as FORCE_KINDS
from twin.haptic import K_BASE

GRAB_TARGET = 0.08   # m from the target gripper's grasp point within which a grab takes it
STIFF_STEP, STIFF_MAX = 0.25, 4.0  # haptic stiffness scale per press, and its maximum (400 %)
MODES = (("monitor", "Monitor"), ("plan", "Plan"), ("follow", "Follow"), ("freedrive", "Freedrive"),
         ("haptic", "Haptic"))
HELP = {
    "monitor": "The robot holds still; the twin mirrors it.",
    "plan": "Grab the orange gripper (grip or trigger) to move the target, then Plan, Execute twice.",
    "follow": "Start follow, then grab the orange gripper: the robot follows it. Pause brakes.",
    "freedrive": "Push the real robot by hand.",
    "haptic": "The robot pushes back where the twin's arm is blocked.",
}


class RobotPage:
    def __init__(self, view, commander):
        self.view, self.c = view, commander
        self._drag = None     # (side, target pose in the hand's frame)
        self._was = {}
        c = commander
        mode = lambda m: (lambda: c.select_mode(m))  # noqa: E731
        is_mode = lambda m: (lambda: c.ui_mode == m)  # noqa: E731
        plan = is_mode("plan")
        b = {m: Button(f"mode_{m}", label, mode(m), active=is_mode(m)) for m, label in MODES}
        self.sections = [
            [view.tabs],
            [Section("Mode", 4, [
                [b["monitor"], b["plan"], b["follow"], b["freedrive"]],
                [b["haptic"], Button("follow", "Start follow", self.toggle_follow, is_mode("follow"),
                                     active=lambda: c.link.state() == "following"),
                 Button("grip_open", "Grip open", lambda: c.gripper_cmd(False)),
                 Button("grip_close", "Grip close", lambda: c.gripper_cmd(True))],
            ])],
            [Section("Plan", 4, [[
                Button("plan", "Plan", c.plan, plan),
                Button("preview", "Preview", c.preview, lambda: plan() and c._accepted_plan() is not None),
                Button("execute", "Execute", c.execute, lambda: plan() and c.execute_reason() == ""),
                Button("sync", "Sync target", c.sync_to_robot, lambda: c.ui_mode in ("plan", "follow")),
            ]], key="sec_plan")],
            [Section("Haptic stiffness", 4, [[
                Button("stiff_down", "-", lambda: self.step_stiffness(-1)),
                Button("stiffness", "", bar=lambda: c.haptic.scale / STIFF_MAX, span=2),
                Button("stiff_up", "+", lambda: self.step_stiffness(1)),
            ]])],
            [Section("Forces", 1, [
                [Button("forces", "Show: off", self.toggle_forces, active=lambda: c.forces.enabled)],
                [Button("force_kind", FORCE_KINDS[0], self.next_force_kind)],
                [Button("contacts", "Contacts: on", self.toggle_contacts, active=lambda: c.forces.contacts_enabled)],
            ]),
             Section("Scene objects", 3, [
                [Button("add_box", "+ Box", lambda: self.add("box")),
                 Button("add_cyl", "+ Cylinder", lambda: self.add("cylinder")),
                 Button("add_sphere", "+ Sphere", lambda: self.add("sphere"))],
                [Button("fixed", "Fixed: on", self.toggle_fixed, active=self.fixed),
                 Button("del_last", "Delete last", self.delete_last, lambda: bool(c.objects.paths())),
                 Button("del_all", "Delete all", c.delete_all_objects, lambda: bool(c.objects.paths()))],
                [Button("save_objects", "Save layout", c.save_objects, span=3)],
            ])],
        ]

    # ------------------------------------------------------------------ desktop panel widgets
    def _widget(self, name):
        return getattr(getattr(self.c, "panel", None), name, None)

    def step_stiffness(self, sign: int) -> None:
        scale = float(np.clip(round(self.c.haptic.scale / STIFF_STEP + sign) * STIFF_STEP, 0.0, STIFF_MAX))
        slider = self._widget("stiff_slider")
        if slider is not None:
            slider.model.set_value(scale * 100.0)  # the desktop slider sets the stiffness
        else:
            self.c.set_stiffness(scale)

    def toggle_forces(self) -> None:
        on = not self.c.forces.enabled
        model = self._widget("forces_model")
        model.set_value(on) if model is not None else setattr(self.c.forces, "enabled", on)

    def next_force_kind(self) -> None:
        i = (FORCE_KINDS.index(self.c.forces.kind) + 1) % len(FORCE_KINDS)
        combo = self._widget("forces_combo")
        if combo is not None:
            combo.model.get_item_value_model().set_value(i)
        else:
            self.c.forces.kind = FORCE_KINDS[i]

    def toggle_contacts(self) -> None:
        on = not self.c.forces.contacts_enabled
        model = self._widget("contacts_model")
        model.set_value(on) if model is not None else setattr(self.c.forces, "contacts_enabled", on)

    def fixed(self) -> bool:
        model = self._widget("fixed_model")
        return True if model is None else model.as_bool

    def toggle_fixed(self) -> None:
        model = self._widget("fixed_model")
        if model is not None:
            model.set_value(not model.as_bool)

    def add(self, shape: str) -> None:
        self.c.add_object(shape, self.fixed())

    def delete_last(self) -> None:
        """The object grabbed last, else the newest."""
        paths = self.c.objects.paths()
        last = self.view.grabber.last
        path = last if last in paths else (paths[-1] if paths else None)
        if path is not None:
            self.view.grabber.release_all()
            self.c.objects.delete([path])
            self.c.link.note(f"deleted {path.rsplit('/', 1)[-1]}")

    def toggle_follow(self) -> None:
        self.c.start_following(self.c.link.state() != "following")

    # ------------------------------------------------------------------ per frame
    def labels(self) -> dict:
        c = self.c
        confirming = c.confirm_until is not None and time.monotonic() < c.confirm_until
        return {
            "execute": "Confirm!" if confirming else "Execute",
            "follow": "Pause follow" if c.link.state() == "following" else "Start follow",
            "stiffness": f"{c.haptic.scale * 100:.0f} %  ({K_BASE * c.haptic.scale:.0f} N*m/rad)",
            "forces": f"Show: {'on' if c.forces.enabled else 'off'}",
            "force_kind": c.forces.kind,
            "contacts": f"Contacts: {'on' if c.forces.contacts_enabled else 'off'}",
            "fixed": f"Fixed: {'on' if self.fixed() else 'off'}",
            "sec_plan": "Plan" if c.ui_mode == "plan" else "Plan (in Plan mode)",
        }

    def status(self) -> str:
        c, link = self.c, self.c.link
        st = link.status or {}
        live = "DRY RUN" if st.get("dry_run") else "LIVE"
        grip = "" if link.finger_real is None else f", gripper {link.finger_real * 2000:.0f} mm"
        head = f"{live} | {c.ui_mode} | {link.state()}{grip}."
        if link.state() == "offline":
            head = "Robot stack offline (fr3twin start on the robot PC)."
        last = link.log[-1][1] if link.log else ""
        return f"{head} {HELP.get(c.ui_mode, '')} {last}".strip()

    def drag(self, hands: dict) -> set:
        """Move the target gripper with a grabbing hand. Returns the sides busy doing so."""
        started = {}
        for side, h in hands.items():
            grabbing = h is not None and h.grabbing
            started[side] = grabbing and not self._was.get(side, False)
            self._was[side] = grabbing
        if self.c.ui_mode not in ("plan", "follow"):
            self._drag = None
            return set()
        if self._drag is not None:
            side, rel = self._drag
            h = hands.get(side)
            if h is None or not h.grabbing:
                self._drag = None
                return set()
            self.c.gripper.set_world(self._hand(h) @ rel)
            return {side}
        target = self.c.gripper.world()
        for side, h in hands.items():
            if started[side] and np.linalg.norm(h.grip - target[:3, 3]) < GRAB_TARGET:
                self._drag = (side, np.linalg.inv(self._hand(h)) @ target)
                return {side}
        return set()

    @staticmethod
    def _hand(h) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = h.rot, h.grip
        return T
