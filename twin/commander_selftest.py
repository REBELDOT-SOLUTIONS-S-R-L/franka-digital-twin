"""Scripted run of the commander panel (TWIN_COMMANDER_SELFTEST=1 ./run.sh headless).

Uses the same methods as the panel buttons: target = robot, move the marker 5 cm up, plan,
preview, arm, execute; then a goal below the table must be rejected. Against a commander with
dry_run:=false it also requires the robot to reach the target: use that with mock_robot ONLY.
Then live follow: toggle on, arm, move the target, a refused target turns red, toggle off.
TWIN_UI_SCREENSHOT_FOLLOW=<png> also captures the whole window while following (with ./run.sh sim).
"""

import os
import time

import numpy as np
from pxr import Usd, UsdGeom

from twin.commander_ui import FLIP


class SelfTest:
    def __init__(self, commander, expect_motion: bool | None = None):
        # expect_motion None: follow the commander (dry run -> expect "DRY RUN", else real motion).
        self.c, self.expect_motion = commander, expect_motion
        self.finished, self.ok = False, True
        self._gen = self._run()

    def step(self):
        if not self.finished:
            try:
                next(self._gen)
            except StopIteration:
                self.finished = True
                print(f"[selftest] {'PASS' if self.ok else 'FAIL'}", flush=True)

    def _check(self, cond, text):
        print(f"[selftest] {'PASS' if cond else 'FAIL'} {text}", flush=True)
        self.ok &= bool(cond)

    def _wait(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return True
            yield
        return cond()

    def _run(self):
        c, link = self.c, self.c.link
        ok = yield from self._wait(lambda: link.connected() and link.q_real is not None, 30.0)
        self._check(ok, f"commander connected, real joints received (dry_run={link.status and link.status.get('dry_run')})")
        if not ok:
            return
        if self.expect_motion is None:
            self.expect_motion = not link.status.get("dry_run", True)
        c.sync_to_robot()
        q_start = link.q_real.copy()
        # After a sync both arms hold the same joints: the FK-posed target arm must coincide
        # with the physics-driven mirror, link by link.
        yield from self._wait(lambda: False, 1.0)
        from isaacsim.core.prims import XFormPrim

        worst = 0.0
        for name in ["fr3_link2", "fr3_link4", "fr3_link5", "fr3_link7", "fr3_hand", "fr3_leftfinger", "fr3_hand_tcp"]:
            pos, _ = XFormPrim(f"/World/fr3/{name}").get_world_poses()
            ghost = UsdGeom.Xformable(c.stage.GetPrimAtPath(f"/World/fr3_target/{name}")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            worst = max(worst, float(np.linalg.norm(np.array(ghost.ExtractTranslation()) - pos[0])))
        self._check(worst < 0.005, f"target arm (FK) coincides with the mirrored arm (physics) after sync: max {worst * 1000:.1f} mm")
        c.move_marker_by([0.0, 0.0, 0.05])
        yield
        yield
        ep, er = c.ik_error
        dz = (c.model.tcp(c.q_target)[:3, 3] - c.model.tcp(q_start)[:3, 3])[2]
        self._check(ep < 1e-3 and abs(dz - 0.05) < 1e-3, f"target arm follows the marker by IK (dz {dz * 1000:.1f} mm, err {ep * 1000:.2f} mm)")
        c.set_gripper(0.03)
        yield
        g_left = UsdGeom.Xformable(c.stage.GetPrimAtPath("/World/gripper_target/leftfinger")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        a_left = UsdGeom.Xformable(c.stage.GetPrimAtPath("/World/fr3_target/fr3_leftfinger")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        d = float(np.linalg.norm(np.array(g_left.ExtractTranslation()) - np.array(a_left.ExtractTranslation())))
        self._check(d < 1e-3, f"gripper target fingers match the target arm's (60 mm opening, {d * 1000:.2f} mm apart)")
        c.plan()
        yield
        self._check(c.lbl_activity.text == "Planning", f"activity bar shows planning: '{c.lbl_activity.text}'")
        ok = yield from self._wait(lambda: c._accepted_plan() is not None, 10.0)
        last = (link.status or {}).get("last_plan")
        self._check(ok, f"plan accepted by the commander: {last}")
        if not ok:
            return
        n = len(c.path.GetPointsAttr().Get() or [])
        self._check(n > 2, f"planned TCP path drawn ({n} points)")
        c.loop_model.set_value(True)
        c.preview()
        dur = last["duration"]
        yield from self._wait(lambda: False, dur + 1.5)
        self._check(c.preview_start is not None and "loop" in c.lbl_activity.text,
                    f"preview loops past its {dur:.1f} s duration ('{c.lbl_activity.text}')")
        c.loop_model.set_value(False)
        ok = yield from self._wait(lambda: c.preview_start is None, 30.0)
        self._check(ok and c.arm.hand_visible is False, "preview stops when Loop is cleared; target arm hand hidden again")
        c.execute()
        ok = yield from self._wait(lambda: "execute" in link.last_reply, 5.0)
        self._check(ok and "not armed" in link.last_reply, f"execute before arming refused: {link.last_reply}")
        c.set_armed(True)
        ok = yield from self._wait(lambda: (link.status or {}).get("state") == "armed", 5.0)
        self._check(ok, f"armed: {link.last_reply}")
        link.last_reply = ""
        c.execute()
        ok = yield from self._wait(lambda: link.last_reply.startswith("execute"), 5.0)
        if self.expect_motion:
            self._check(ok and "executing" in link.last_reply, f"execute: {link.last_reply}")
            yield from self._wait(lambda: (link.status or {}).get("state") == "executing", 5.0)
            done = yield from self._wait(lambda: (link.status or {}).get("state") == "armed", 30.0)
            yield from self._wait(lambda: False, 1.0)
            err = float(np.max(np.abs(link.q_real - c.q_target)))
            fin = abs((link.finger_real or 0) - 0.03)
            self._check(done and err < 0.01 and fin < 1e-3,
                        f"robot reached the target (joint error {err:.4f} rad, gripper error {fin * 1000:.1f} mm): "
                        f"{link.status.get('message')}")
        else:
            self._check(ok and "DRY RUN" in link.last_reply, f"execute in dry run: {link.last_reply}")
        # A goal below the table must be rejected by the commander.
        c.sync_to_robot()
        tcp_z = c.model.tcp(link.q_real)[2, 3]
        c.move_marker_by([0.0, 0.0, -0.05 - tcp_z])  # TCP 5 cm below the table top
        yield
        c.plan()
        ok = yield from self._wait(lambda: ((link.status or {}).get("last_plan") or {}).get("id") == c.goal_id, 10.0)
        last = (link.status or {}).get("last_plan") or {}
        self._check(ok and not last.get("ok") and c._accepted_plan() is None, f"goal below the table rejected: {last.get('reason')}")
        c.set_armed(False)
        # Joint sliders drive the target; the gripper target follows by FK.
        c.sync_to_robot()
        yield
        q0 = c.q_target.copy()
        c.sliders[0].model.set_value(np.degrees(q0[0]) + 10.0)
        c.grip_slider.model.set_value(50.0)
        yield
        yield
        tcp = c.base_T_world @ c.gripper.world() @ FLIP
        fk_err = float(np.linalg.norm(tcp[:3, 3] - c.model.tcp(c.q_target)[:3, 3]))
        self._check(abs(c.q_target[0] - q0[0] - np.radians(10)) < 1e-6 and np.allclose(c.q_target[1:], q0[1:])
                    and fk_err < 1e-6 and abs(c.finger_target - 0.025) < 1e-6,
                    f"J1 slider +10 deg and grip slider 50 mm move the target (gripper target off by {fk_err * 1000:.3f} mm)")
        # What surface snap does: pivot on the table top, +Z along the surface normal (up).
        world = np.eye(4)
        world[:3, 3] = (c.world_T_base @ np.array([0.45, 0.0, 0.02, 1.0]))[:3]
        c.gripper.set_world(world)
        yield
        yield
        tcp = c.model.tcp(c.q_target)
        ep, er = c.ik_error
        self._check(ep < 1e-3 and er < 1e-2 and tcp[2, 2] < -0.999,
                    f"snapped onto a surface facing up, the gripper points straight down (TCP z-axis {np.round(tcp[:3, 2], 3)})")
        c.set_snap("Snap to surface")
        st = c.settings
        self._check(st.get("/app/viewport/snapEnabled") and "Surface" in str(st.get("/exts/omni.kit.manipulator.tool.snap/providerNames"))
                    and st.get("/persistent/exts/omni.kit.manipulator.tool.snap/conformToTarget"),
                    "snap to surface enables viewport snapping with surface-normal alignment")
        c.set_snap("Snap off")
        # Live follow: toggle on, arm (re-syncs the target first), move the target.
        c.sync_to_robot()
        yield
        c.follow_model.set_value(True)  # what the toggle does
        ok = yield from self._wait(lambda: (link.status or {}).get("follow") is True, 5.0)
        self._check(ok and c.follow_on and not c.exec_button.enabled, f"live follow on, plan/execute disabled: {link.last_reply}")
        c.move_marker_by([0.0, 0.0, 0.03])  # moved before arming: arming must not move the robot there
        yield
        yield
        c.set_armed(True)
        ok = yield from self._wait(lambda: link.state() == "following", 5.0)
        err = float(np.max(np.abs(c.q_target - link.q_real)))
        self._check(ok and err < 0.02, f"armed live follow with the target re-synced to the robot ({err:.4f} rad): {link.last_reply}")
        sent0 = link.status.get("follow_sent", 0)
        c.move_marker_by([0.0, 0.03, 0.03])
        yield
        yield
        target = c.q_target.copy()
        if os.environ.get("TWIN_UI_SCREENSHOT_FOLLOW"):  # whole window while following (UI drawn only with --livestream)
            yield from self._wait(lambda: False, 0.8)
            import omni.renderer_capture

            omni.renderer_capture.acquire_renderer_capture_interface().capture_next_frame_swapchain(
                os.path.abspath(os.environ["TWIN_UI_SCREENSHOT_FOLLOW"]))
        if self.expect_motion:
            ok = yield from self._wait(lambda: float(np.max(np.abs(link.q_real - target))) < 0.005, 10.0)
            self._check(ok, f"robot followed the target ({float(np.max(np.abs(link.q_real - target))):.4f} rad off), "
                            f"activity '{c.lbl_activity.text}'")
        else:
            ok = yield from self._wait(lambda: (link.status or {}).get("follow_sent", 0) > sent0, 3.0)
            self._check(ok and not link.status.get("follow_blocked"),
                        f"dry run: target accepted ({link.status.get('follow_sent', 0) - sent0} motions computed, none sent)")
        tcp_z = c.model.tcp(c.q_target)[2, 3]
        c.move_marker_by([0.0, 0.0, -0.03 - tcp_z])  # through the table
        ok = yield from self._wait(lambda: bool((link.status or {}).get("follow_blocked")), 3.0)
        yield
        self._check(ok and c._tint[0] > 0.8 and c._tint[1] < 0.2,
                    f"target through the table is refused and turns red: {link.status.get('follow_blocked')}")
        c.sync_to_robot()
        ok = yield from self._wait(lambda: not (link.status or {}).get("follow_blocked"), 3.0)
        yield
        self._check(ok and c._tint == c.color, "target = robot clears the block (orange again)")
        c.set_follow(False)
        ok = yield from self._wait(lambda: (link.status or {}).get("follow") is False and link.state() == "disarmed", 5.0)
        self._check(ok and c.exec_button.enabled, f"live follow off: disarmed, plan/execute enabled again: {link.last_reply}")
        # Modes: freedrive hides the targets and refuses arming; follow brings them back on the robot.
        visibility = lambda: UsdGeom.Imageable(c.stage.GetPrimAtPath(c._target_paths[0])).ComputeVisibility()  # noqa: E731
        c.set_mode("freedrive")
        ok = yield from self._wait(lambda: link.mode() == "freedrive", 8.0)
        yield
        self._check(ok and visibility() == UsdGeom.Tokens.invisible and c._mode_colors.get("freedrive") == 0xFF1E6AB0,
                    f"mode freedrive: target hidden ({visibility()}), button lit: {link.status.get('message')}")
        link.last_reply = ""
        c.set_armed(True)
        ok = yield from self._wait(lambda: link.last_reply.startswith("arm"), 5.0)
        yield from self._wait(lambda: False, 0.3)
        self._check(ok and link.state() == "disarmed" and "freedrive" in link.last_reply,
                    f"arming refused in freedrive: {link.last_reply}")
        c.set_mode("follow")
        ok = yield from self._wait(lambda: link.mode() == "follow", 8.0)
        yield
        err = float(np.max(np.abs(c.q_target - link.q_real)))
        self._check(ok and visibility() == UsdGeom.Tokens.inherited and err < 1e-3,
                    f"mode follow: target shown again on the robot ({err:.4f} rad): {link.status.get('message')}")
        # Picture: an offset, planned target next to the mirrored arm.
        c.sync_to_robot()
        c.move_marker_by([0.05, 0.30, -0.10])
        yield
        c.plan()
        yield from self._wait(lambda: c._accepted_plan() is not None, 10.0)
        for _ in range(10):
            yield
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs", "commander_selftest.png")
        capture_viewport_to_file(get_active_viewport(), path)
        print(f"[selftest] screenshot -> {path}", flush=True)
        yield from self._wait(lambda: False, 1.0)
