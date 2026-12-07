"""Robot calibration for the AR view: register the twin by touching the real gripper with a controller.

The real robot is the reference: at each pose you touch the right controller's tip (the magenta
sign) to the end of the robot's closed fingertips (the yellow sign on the virtual robot shows the
point) and hold still. Each touch pairs the controller's pose (headset tracking space) with the
fingertip point (world, from the robot's measured joints). From two touches on the scene is placed
(yaw + translation); from three on the controller's tip is measured as well, so touch with the
controller held at a different angle each time. Its tip is saved with the headset's settings and
then used everywhere (poking, table calibration with the controller).

"Robot cal" itself does not move the robot: the first touch can be at the pose it is in, if its gripper
is closed (touches are not recorded while it reads open). "Next pose" moves the real robot to the next
configured pose through the commander (plan, then execute: the button press is the confirmation),
then closes the gripper explicitly. It refuses while a hand or controller is near the
gripper. With a robot stack started without --live (dry run) nothing moves: move the robot by hand
(freedrive) instead; any still pose can be recorded.
"""

from __future__ import annotations

import collections
import math
import time

import numpy as np

from twin.ar_calib import fit_yaw_tip, mean_rotation, transform

DWELL = 1.5                  # s the controller rests on the fingertips before the touch is recorded
STILL_POS = 0.006            # m: during the dwell the controller stays this close to its mean
STILL_ROT = math.radians(3)  # and turns less than this
ROBOT_STILL = 0.002          # rad: the robot's joints move less than this during the dwell
REARM = 0.10                 # m the controller moves away before the next touch
MIN_TURN = math.radians(20)  # the touches' controller orientations must differ this much to measure the tip
WARN_RES = 0.015             # m: a touch further than this from the fit is reported
SPREAD = 0.10                # m: the touched robot points must be this far apart to turn the scene
MAX_TIP = 0.12               # m: a controller tip further than this from the grip is not believed
CLOSED = 0.003               # m per finger: the gripper reads closed below this


def _angle(Ra: np.ndarray, Rb: np.ndarray) -> float:
    return math.acos(max(-1.0, min(1.0, (np.trace(Ra.T @ Rb) - 1.0) / 2.0)))


class RobotCalibration:
    def __init__(self, view, commander, cfg: dict):
        c = (cfg.get("xr") or {}).get("robot_calibration") or {}
        self.view, self.commander = view, commander
        self.poses = [np.array(q, float) for q in c.get("poses", [])]
        self.gripper = float(c.get("gripper", 0.0))
        self.target = np.array(c.get("target", [0.0, 0.0, 0.0095]), float)  # TCP frame: the closed fingertips' end
        self.clearance = float(c.get("clearance", 0.25))
        self.active = False
        self.records = []        # (position, rotation) tracking space, world point, q
        self.samples = collections.deque()  # (time, controller pose world, q)
        self.armed_from = None
        self.next_index = 0
        self.motion = None       # {"stage", "q", "since", "index"} while Next pose runs
        self.tip = None          # measured controller tip (grip frame), once the touches tell it
        self.residual = None
        self._before = None      # the anchor when calibration started (restored if it ends with < 2 touches)
        self._tip_before = None  # the controller tip then (restored while the touches do not measure it)
        self.one_point = False   # all touches so far at one robot point: the scene shifts but does not turn
        self._gripper_open = False
        self.still = False

    # ------------------------------------------------------------------ geometry
    def target_pose(self, q) -> np.ndarray:
        """World pose of the robot's sign: the TCP frame moved to the fingertips' end."""
        T = self.commander.world_T_base @ self.commander.model.tcp(np.asarray(q, float))
        T[:3, 3] = T[:3, :3] @ self.target + T[:3, 3]
        return T

    def target_world(self, q) -> np.ndarray:
        return self.target_pose(q)[:3, 3]

    def q_now(self):
        link = self.commander.link
        if link.q_real is None or time.monotonic() - link.q_time > 0.5:
            return None
        return np.asarray(link.q_real, float)

    # ------------------------------------------------------------------ flow
    def start(self) -> None:
        self.active, self.records, self.tip, self.residual = True, [], None, None
        self.samples.clear()
        self.armed_from, self.motion = None, None
        self._before = self.view.anchor.copy()
        self._tip_before = self.view.hands.controller_tip
        self._gripper_open = not self.gripper_closed()
        self.view.status = self._open_hint() if self._gripper_open else self._prompt()

    def gripper_closed(self) -> bool:
        f = self.commander.link.finger_real
        return f is None or f <= CLOSED  # no gripper state (no gripper): nothing to wait for

    def _open_hint(self) -> str:
        return ("The robot's gripper is open: press Next pose (the robot moves to a calibration pose and closes "
                "it), or close it on the Robot page, then touch.")

    def finish(self) -> None:
        """Keep the result (two touches or more), else put the scene back."""
        if not self.active:
            return
        self.stop_motion(quiet=True)
        self.active = False
        n = len(self.records)
        if n < 2:
            self.view._set_anchor(self._before)
            self.view.status = "Robot calibration cancelled: the scene is back where it was."
            return
        self.view.calibrated = True
        saved = ""
        if self.tip is not None:
            self.view.hands.controller_tip = self.tip
            self.view.save_device()
            saved = " Controller tip saved."
        self.view.status = (f"Robot calibration done with {n} touches, rms {self._rms() * 1000:.0f} mm.{saved} "
                            "Fine-tune with the arrows if needed.")
        print(f"[twin] AR: {self.view.status}", flush=True)

    def undo(self) -> None:
        if not self.records:
            return
        self.records.pop()
        self.armed_from = None
        self._solve()
        self.view.status = f"Removed the last touch. {self._prompt()}"

    def next_pose(self) -> None:
        """Move the real robot to the next calibration pose (or stop it while it moves)."""
        if self.motion is not None:
            self.stop_motion()
            return
        if not self.poses:
            self.view.status = "No calibration poses in config/twin.yaml (xr.robot_calibration.poses)."
            return
        q = self.q_now()
        if q is None:
            self.view.status = "No robot joint states: is the robot stack running?"
            return
        tcp = self.target_world(q)
        for side, h in self.view.hands.hands.items():
            if h is not None and self.view.panel.contains(h.tip):
                continue  # the hand pressing Next pose
            if h is not None and np.linalg.norm(h.tip - tcp) < self.clearance:
                self.view.status = (f"Your {side} {h.kind} is {np.linalg.norm(h.tip - tcp) * 100:.0f} cm from the "
                                    f"gripper: move it at least {self.clearance * 100:.0f} cm away, then Next pose.")
                return
        why = self._robot_reason()
        if why:
            self.view.status = f"Cannot move the robot: {why}."
            return
        i = self.next_index % len(self.poses)
        self.next_index += 1
        self.motion = {"stage": "mode", "q": self.poses[i], "since": time.monotonic(), "index": i}
        self.commander.select_mode("plan")
        self.view.status = f"Moving the robot to pose {i + 1}/{len(self.poses)}... (STOP stops it)"

    def stop_motion(self, quiet: bool = False) -> None:
        if self.motion is None:
            return
        self.motion = None
        if self.commander.link.state() in ("executing", "armed"):
            self.commander.stop()
        if not quiet:
            self.view.status = "Stopped the robot."

    def _robot_reason(self) -> str:
        state = self.commander.link.state()
        if state == "offline":
            return "the robot stack is not running"
        if state == "executing":
            return "it is already moving"
        return ""

    def _prompt(self) -> str:
        n = len(self.records)
        fit = f" (rms {self._rms() * 1000:.0f} mm)" if n >= 2 else ""
        angle = ", controller at a new angle" if n else ""
        return (f"Touch {n + 1}{fit}: magenta sign (controller) on the yellow one (closed fingertips){angle}, "
                f"hold {DWELL:.1f} s. Move away, Next pose. Finish after 3-6.")

    # ------------------------------------------------------------------ per frame
    def update(self) -> None:
        if not self.active:
            return
        if self.motion is not None:
            self._update_motion()
            self.samples.clear()
            self.still = False
            return
        self._poll()

    def _update_motion(self) -> None:
        m, c, now = self.motion, self.commander, time.monotonic()
        link = c.link
        if m["stage"] == "mode":
            if c.status_ui_mode() in (None, "plan") and now - m["since"] > 0.3:
                c.set_joints(m["q"])
                c.set_gripper(self.gripper)
                c.plan()
                m["stage"], m["since"] = "plan", now
            elif now - m["since"] > 8.0:
                self._motion_failed("the robot did not switch to plan mode")
        elif m["stage"] == "plan":
            if c._accepted_plan() is not None:
                c.execute()  # the first call asks for confirmation ...
                c.execute()  # ... the second runs it: Next pose was the confirmation
                m["stage"], m["since"], m["seen"] = "moving", now, False
                if (link.status or {}).get("dry_run"):
                    self.motion = None
                    self.view.status = ("DRY RUN: the robot stack was started without --live, so the robot did not "
                                        "move. Move it by hand (freedrive) and touch it there instead.")
                return
            last = (link.status or {}).get("last_plan") or {}
            if last.get("id") == c.goal_id and last.get("ok") is False:
                reason = str(last.get("reason", ""))
                if "already at this goal" in reason:
                    self._close_gripper(m)
                else:
                    self._motion_failed(f"plan rejected: {reason}")
            elif now - m["since"] > 10.0:
                self._motion_failed("no plan from the robot stack")
        elif m["stage"] == "moving":
            state = link.state()
            q = self.q_now()
            there = q is not None and float(np.max(np.abs(q - m["q"]))) < 0.01
            if state == "executing":
                m["seen"] = True
            elif there and now - m["since"] > 0.5:
                self._close_gripper(m)
            elif m["seen"] or now - m["since"] > 5.0:
                if not m["seen"]:
                    self._motion_failed(link.last_reply or "the motion did not start")
                else:
                    self._close_gripper(m)
        elif m["stage"] == "gripper":
            if self.gripper_closed() and now - m["since"] > 1.0:
                self._arrived(m)
            elif now - m["since"] > 6.0:
                self._arrived(m, "The gripper does not read closed: check it (Robot page: Grip close). ")

    def _close_gripper(self, m) -> None:
        """Close the gripper explicitly: a plan skips it when the gripper already reads closed."""
        m["stage"], m["since"] = "gripper", time.monotonic()
        self.commander.gripper_cmd(True)

    def _arrived(self, m, note: str = "") -> None:
        self.motion = None
        self.view.status = f"Pose {m['index'] + 1}/{len(self.poses)}. {note}{self._prompt()}"

    def _motion_failed(self, why: str) -> None:
        self.motion = None
        self.view.status = f"Could not move the robot: {why}. Next pose tries the next one."
        print(f"[twin] AR: robot calibration move failed: {why}", flush=True)

    def _poll(self) -> None:
        now = time.monotonic()
        h = self.view.hands.hands["right"]
        q = self.q_now()
        is_open = not self.gripper_closed()
        if is_open != self._gripper_open:
            self._gripper_open = is_open
            self.view.status = self._open_hint() if is_open else self._prompt()
        if is_open:
            self.samples.clear()
            self.still = False
            return
        if h is None or h.kind != "controller" or h.pose is None or q is None:
            self.samples.clear()
            self.still = False
            return
        self.samples.append((now, h.pose, q))
        while self.samples and now - self.samples[0][0] > DWELL:
            self.samples.popleft()
        if self.armed_from is not None and np.linalg.norm(h.tip - self.armed_from) > REARM:
            self.armed_from = None
        P = np.array([s[1][:3, 3] for s in self.samples])
        Q = np.array([s[2] for s in self.samples])
        R = mean_rotation([s[1][:3, :3] for s in self.samples])
        self.still = bool(
            np.max(np.linalg.norm(P - P.mean(0), axis=1)) < STILL_POS
            and max(_angle(R, s[1][:3, :3]) for s in self.samples) < STILL_ROT
            and np.max(np.abs(Q - Q.mean(0))) < ROBOT_STILL)
        covered = now - self.samples[0][0] >= DWELL - 0.05
        if self.still and covered and len(self.samples) >= 20 and self.armed_from is None:
            self._record(P.mean(0), R, Q.mean(0), h.tip)

    def _record(self, p_world, R_world, q, tip) -> None:
        inv = np.linalg.inv(self.view.anchor)  # tracking space: independent of the anchor at the time
        p, R = transform(inv, p_world[None])[0], inv[:3, :3] @ R_world
        self.records.append((p, R, self.target_world(q), q))
        self.armed_from = tip
        self.samples.clear()
        print(f"[twin] AR: robot calibration touch {len(self.records)} recorded (q "
              f"{np.round(q, 3).tolist()}, fingertips {np.round(self.records[-1][2], 3).tolist()})", flush=True)
        self._solve()
        note = "All touches at one robot pose: press Next pose. " if self.one_point else ""
        if self.residual is not None and self.residual.max() > WARN_RES:
            k = int(np.argmax(self.residual))
            note = f"Touch {k + 1} is {self.residual[k] * 1000:.0f} mm off (Undo drops the last). "
        self.view.status = f"Recorded. {note}{self._prompt()}"

    def _solve(self) -> None:
        n = len(self.records)
        hands = self.view.hands
        if n < 2:
            self.residual, self.tip = None, None
            hands.controller_tip = self._tip_before
            if self._before is not None:
                self.view._set_anchor(self._before)
            return
        tip0 = self._tip_before if self._tip_before is not None else hands.default_tip
        tip0 = np.zeros(3) if tip0 is None else tip0
        Rs = [r[1] for r in self.records]
        W = np.array([r[2] for r in self.records])
        turned = max(_angle(a, b) for a in Rs for b in Rs)
        spread = max(np.linalg.norm(a[:2] - b[:2]) for a in W for b in W)
        # the scene turns only with touches at robot points apart; until then it only shifts
        yaw = None if spread >= SPREAD else math.atan2(self._before[1, 0], self._before[0, 0])
        # the tip is measured only from touches held at different angles; else it stays where it was
        prior = 0.01 if n >= 3 and turned >= MIN_TURN else 1e4
        args = ([r[0] for r in self.records], Rs, W, tip0)
        A, tip, res = fit_yaw_tip(*args, prior, yaw)
        if prior < 1.0 and np.linalg.norm(tip) > MAX_TIP:  # not a point on the controller: keep the old tip
            prior = 1e4
            A, tip, res = fit_yaw_tip(*args, prior, yaw)
        self.one_point = yaw is not None
        self.view._set_anchor(A)
        self.residual = res
        self.tip = tip if prior < 1.0 else None
        hands.controller_tip = tip if prior < 1.0 else self._tip_before  # the magenta sign follows at once
        print(f"[twin] AR: robot calibration with {n} touches{' (one robot point: no turn)' if yaw is not None else ''}: residuals {np.round(res * 1000, 1).tolist()} mm, "
              f"controller tip {np.round(tip * 1000, 1).tolist()} mm (grip frame), angles up to "
              f"{math.degrees(turned):.0f} deg", flush=True)

    def _rms(self) -> float:
        return 0.0 if self.residual is None else float(math.sqrt(np.mean(self.residual ** 2)))

    def state(self) -> dict:
        return {"active": self.active, "touches": len(self.records), "motion": None if self.motion is None else
                {k: v for k, v in self.motion.items() if k != "q"},
                "residual_mm": None if self.residual is None else np.round(self.residual * 1000, 1).tolist(),
                "tip_mm": None if self.tip is None else np.round(self.tip * 1000, 1).tolist(), "still": self.still}
