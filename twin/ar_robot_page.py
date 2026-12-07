"""The headset panel's Robot page: the desktop "FR3 Twin" panel's controls (modes, Plan / Preview /
Execute, Follow, gripper, STOP), and moving the orange target gripper by grabbing it.

Kit's own UI windows do not reach the CloudXR stream, so the page is made of the panel's buttons
(twin.ar_panel). Everything goes through twin.commander_ui.TwinCommander, as from the desktop:
Execute still needs two presses within 3 s, and the robot PC still decides whether anything moves.
"""

from __future__ import annotations

import time

import numpy as np

from twin.ar_panel import Button

GRAB_TARGET = 0.08   # m from the target gripper's grasp point within which a grab takes it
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
        self.grab_target = True
        self._drag = None     # (side, target pose in the hand's frame)
        self._was = {}
        c = commander
        mode = lambda m: (lambda: c.select_mode(m))  # noqa: E731
        plan = lambda: c.ui_mode == "plan"  # noqa: E731
        self.buttons = [
            Button("page_ar", "< AR page", view.show_ar_page),
            *[Button(f"mode_{m}", label, mode(m)) for m, label in MODES[:3]],
            *[Button(f"mode_{m}", label, mode(m)) for m, label in MODES[3:]],
            Button("sync", "Sync target", c.sync_to_robot, lambda: c.ui_mode in ("plan", "follow")),
            Button("stop", "STOP", self.stop),
            Button("plan", "Plan", c.plan, plan),
            Button("preview", "Preview", c.preview, lambda: plan() and c._accepted_plan() is not None),
            Button("execute", "Execute", c.execute, lambda: plan() and c.execute_reason() == ""),
            Button("follow", "Start follow", self.toggle_follow, lambda: c.ui_mode == "follow"),
            Button("grip_open", "Grip open", lambda: c.gripper_cmd(False)),
            Button("grip_close", "Grip close", lambda: c.gripper_cmd(True)),
            Button("grab", "Grab: on", self.toggle_grab, lambda: c.ui_mode in ("plan", "follow")),
            Button("robot", "Robot cal", view.toggle_robot_calibration),
        ]

    # ------------------------------------------------------------------ actions
    def stop(self) -> None:
        self._drag = None
        if self.view.robot_active:
            self.view.robot_cal.stop_motion(quiet=True)
        self.c.stop()

    def toggle_follow(self) -> None:
        self.c.start_following(self.c.link.state() != "following")

    def toggle_grab(self) -> None:
        self.grab_target = not self.grab_target
        self._drag = None

    # ------------------------------------------------------------------ per frame
    def labels(self) -> dict:
        c = self.c
        out = {f"mode_{m}": ("> " if c.ui_mode == m else "") + label for m, label in MODES}
        confirming = c.confirm_until is not None and time.monotonic() < c.confirm_until
        out["execute"] = "Confirm!" if confirming else "Execute"
        out["follow"] = "Pause follow" if c.link.state() == "following" else "Start follow"
        out["grab"] = f"Grab: {'on' if self.grab_target else 'off'}"
        out["robot"] = "Finish cal" if self.view.robot_active else "Robot cal"
        return out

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
        if not self.grab_target or self.c.ui_mode not in ("plan", "follow"):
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
