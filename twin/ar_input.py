"""Hands and controllers as the AR view uses them, read once per frame from Kit's XR input devices.

Kit reports an untracked hand with every joint "valid" at one default spot, and a stale one by
repeating the same pose exactly; both read as no hand here. All positions are in the world (Kit's
virtual world poses) plus `offset`, the measured shift between where Kit draws the world and
where it reports the hands (see ArView's dot adjustment).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

FROZEN = 0.5                        # s a bit-identical pose means the device stopped updating
PINCH_ON, PINCH_OFF = 0.020, 0.040  # m thumb-index tip distance: grab when closed, release when open
SQUEEZE_ON, SQUEEZE_OFF = 0.6, 0.4  # controller grip button or trigger
GRAB_INPUTS = (("squeeze", "value"), ("squeeze", "click"), ("trigger", "value"), ("trigger", "click"),
               ("select", "click"))
CONTROLLER_TIP = 0.03               # m ahead of the controller's aim pose: its "fingertip" until calibrated


@dataclass
class Hand:
    kind: str                # "hand" | "controller"
    tip: np.ndarray          # index fingertip / controller front: touches buttons and calibration points
    grip: np.ndarray         # grab point: between thumb and index / the controller's tip
    rot: np.ndarray          # 3x3 orientation (wrist / controller)
    grabbing: bool           # pinched / grip button held
    pose: np.ndarray | None = None  # 4x4 world: the controller's grip pose (offset included); None for a hand


def T_of(pose_matrix) -> np.ndarray:
    return np.array(pose_matrix).T  # Gf is row-vector (translation in the last row)


class Hands:
    def __init__(self, core):
        from omni.kit.xr.core import XRPoseValidityFlags

        self.core = core
        self._valid = int(XRPoseValidityFlags.POSITION_VALID | XRPoseValidityFlags.ORIENTATION_VALID)
        self._last = {}       # side -> (pose array, monotonic time it last changed)
        self._grab = {}       # side -> hysteresis state
        self.hands: dict[str, Hand | None] = {"left": None, "right": None}
        self.head: np.ndarray | None = None  # 4x4, world
        # the controller's tip in its grip frame (m), as the robot calibration measured it; None: the default
        self.controller_tip: np.ndarray | None = None
        self.default_tip: np.ndarray | None = None  # the default, in the grip frame (seen once a controller is)

    def _pose(self, poses: dict, name: str) -> np.ndarray | None:
        d = poses.get(name)
        if d is None or int(d.validity_flags) & self._valid != self._valid:
            return None
        T = T_of(d.pose_matrix)
        return T if np.isfinite(T).all() else None

    def _fresh(self, side: str, key: np.ndarray) -> bool:
        now = time.monotonic()
        last, since = self._last.get(side, (None, now))
        if last is None or not np.array_equal(last, key):
            since = now
        self._last[side] = (key, since)
        return now - since < FROZEN

    def _read(self, side: str, offset: np.ndarray) -> Hand | None:
        device = self.core.get_input_device(f"/user/hand/{side}")
        if device is None:
            return None
        poses = device.get_all_virtual_world_poses()
        wrist, thumb, index = (self._pose(poses, n) for n in ("wrist", "thumb_tip", "index_tip"))
        if wrist is not None and thumb is not None and index is not None:
            pts = np.array([wrist[:3, 3], thumb[:3, 3], index[:3, 3]])
            if np.max(np.linalg.norm(pts - pts[0], axis=1)) > 1e-4 and self._fresh(side, wrist):
                d = float(np.linalg.norm(thumb[:3, 3] - index[:3, 3]))
                held = self._grab.get(side, False)
                held = d < PINCH_ON if not held else d < PINCH_OFF
                self._grab[side] = held
                return Hand("hand", index[:3, 3] + offset, (thumb[:3, 3] + index[:3, 3]) / 2 + offset, wrist[:3, :3], held)
        # controller: grip / aim poses and the squeeze button
        grip = self._pose(poses, "grip")
        if grip is None:
            grip = self._pose(poses, "")
        aim = self._pose(poses, "aim")
        if grip is None or not np.any(grip[:3, 3]) or not self._fresh(side, grip):
            self._grab[side] = False
            return None
        squeeze = self.squeeze(device)
        held = self._grab.get(side, False)
        held = squeeze > SQUEEZE_ON if not held else squeeze > SQUEEZE_OFF
        self._grab[side] = held
        poke = self._pose(poses, "poke")
        if poke is not None and np.linalg.norm(poke[:3, 3] - grip[:3, 3]) > 0.03:
            tip = poke[:3, 3]  # the runtime's poke point: the front of the controller
        else:
            front = aim if aim is not None else grip
            tip = front[:3, 3] + front[:3, :3] @ np.array([0.0, 0.0, -CONTROLLER_TIP])  # OpenXR: -z is forward
        if self.default_tip is None:
            self.default_tip = grip[:3, :3].T @ (tip - grip[:3, 3])
        if self.controller_tip is not None:
            tip = grip[:3, 3] + grip[:3, :3] @ self.controller_tip
        pose = grip.copy()
        pose[:3, 3] += offset
        return Hand("controller", tip + offset, tip + offset, grip[:3, :3], held, pose)

    @staticmethod
    def squeeze(device) -> float:
        """The strongest of the grip button and the trigger (0..1)."""
        v = 0.0
        for inp, gesture in GRAB_INPUTS:
            try:
                if device.has_input_gesture(inp, gesture):
                    v = max(v, float(device.get_input_gesture_value(inp, gesture)))
            except Exception:  # noqa: BLE001  (a name this runtime does not know)
                pass
        return v

    def poll(self, offset=(0.0, 0.0, 0.0)) -> None:
        offset = np.asarray(offset, float)
        self.hands = {side: self._read(side, offset) for side in ("left", "right")}
        head = self.core.get_input_device("/user/head")
        self.head = self._pose(head.get_all_virtual_world_poses(), "") if head is not None else None

    def head_yaw_axes(self):
        """(forward, right) of the head, horizontal unit vectors in the world, or None."""
        if self.head is None:
            return None
        f = self.head[:3, :3] @ np.array([0.0, 0.0, -1.0])  # OpenXR view looks along -z
        f = np.array([f[0], f[1], 0.0])
        n = np.linalg.norm(f)
        if n < 1e-6:
            return None
        f /= n
        return f, np.array([f[1], -f[0], 0.0])
