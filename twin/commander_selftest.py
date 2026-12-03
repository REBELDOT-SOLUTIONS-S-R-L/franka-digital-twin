"""Scripted run of the "FR3 Twin" panel (TWIN_COMMANDER_SELFTEST=1 ./run.sh headless).

Uses the same methods as the panel buttons. Plan: target = robot, move the marker 5 cm up, plan,
preview, Execute (twice); a goal below the table must be rejected. Against a commander with
dry_run:=false it also requires the robot to reach the target: use that with mock_robot ONLY.
Follow: start, move the target, a refused target turns red, pause. Freedrive: targets hidden;
STOP switches to Monitor; gripper open / close; back to Plan.
TWIN_UI_SCREENSHOT_FOLLOW=<png> also captures the whole window while following (with ./run.sh sim).
"""

import os
import time

import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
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
        self._check(c.panel.lbl_activity.text == "Planning", f"activity bar shows planning: '{c.panel.lbl_activity.text}'")
        ok = yield from self._wait(lambda: c._accepted_plan() is not None, 10.0)
        last = (link.status or {}).get("last_plan")
        self._check(ok, f"plan accepted by the commander: {last}")
        if not ok:
            return
        yield
        n = len(c.path.GetPointsAttr().Get() or [])
        shown = UsdGeom.Imageable(c.path.GetPrim()).ComputeVisibility() != UsdGeom.Tokens.invisible
        self._check(n > 2 and shown, f"planned TCP path drawn and shown ({n} points)")
        c.panel.loop_model.set_value(True)
        c.preview()
        dur = last["duration"]
        yield from self._wait(lambda: False, dur + 1.5)
        self._check(c.preview_start is not None and "loop" in c.panel.lbl_activity.text,
                    f"preview loops past its {dur:.1f} s duration ('{c.panel.lbl_activity.text}')")
        if os.environ.get("TWIN_UI_SCREENSHOT_PLAN"):  # whole window with a plan (UI drawn only with --livestream)
            from omni import renderer_capture

            renderer_capture.acquire_renderer_capture_interface().capture_next_frame_swapchain(
                os.path.abspath(os.environ["TWIN_UI_SCREENSHOT_PLAN"]))
            for _ in range(5):
                yield
        c.panel.loop_model.set_value(False)
        ok = yield from self._wait(lambda: c.preview_start is None, 30.0)
        self._check(ok and c.arm.hand_visible is False, "preview stops when Loop is cleared; target arm hand hidden again")
        # Execute: the first click only asks for confirmation.
        c.execute()
        yield
        yield
        self._check(link.state() == "disarmed" and c.confirm_until is not None and "again" in c.panel.exec_button.text,
                    f"first Execute click asks for confirmation: '{c.panel.exec_button.text}'")
        c.execute()
        if self.expect_motion:
            ok = yield from self._wait(lambda: link.state() == "executing", 5.0)
            self._check(ok, f"second click executes: {(link.status or {}).get('message')}")
            done = yield from self._wait(lambda: link.state() == "disarmed" and not c._run_chain, 30.0)
            yield from self._wait(lambda: False, 1.0)
            err = float(np.max(np.abs(link.q_real - c.q_target)))
            fin = abs((link.finger_real or 0) - 0.03)
            self._check(done and err < 0.01 and fin < 1e-3,
                        f"robot reached the target and the commander is disarmed again (joint error {err:.4f} rad, "
                        f"gripper error {fin * 1000:.1f} mm): {link.status.get('message')}")
        else:
            # the panel disarms right after, so look for the answer in the message log
            dry = lambda: [e[1] for e in link.log if "DRY RUN: would send" in e[1]]  # noqa: E731
            ok = yield from self._wait(lambda: bool(dry()), 5.0)
            yield from self._wait(lambda: not c._run_chain and link.state() == "disarmed", 5.0)
            self._check(ok and link.state() == "disarmed", f"execute in dry run, then disarmed: {(dry() or ['-'])[-1]}")
        self._check(c.execute_reason() != "", f"a plan runs once: Execute now says '{c.execute_reason()}'")
        # A goal below the table must be rejected by the commander.
        c.sync_to_robot()
        tcp_z = c.model.tcp(link.q_real)[2, 3]
        c.move_marker_by([0.0, 0.0, -0.05 - tcp_z])  # TCP 5 cm below the table top
        yield
        c.plan()
        ok = yield from self._wait(lambda: ((link.status or {}).get("last_plan") or {}).get("id") == c.goal_id, 10.0)
        last = (link.status or {}).get("last_plan") or {}
        self._check(ok and not last.get("ok") and c._accepted_plan() is None, f"goal below the table rejected: {last.get('reason')}")
        # Joint sliders drive the target; the gripper target follows by FK.
        c.sync_to_robot()
        yield
        q0 = c.q_target.copy()
        c.panel.sliders[0].model.set_value(np.degrees(q0[0]) + 10.0)
        c.panel.grip_slider.model.set_value(50.0)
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
        # Follow tab: live follow on, the target goes to the robot, Start following arms.
        visible = lambda i: UsdGeom.Imageable(c.stage.GetPrimAtPath(c._target_paths[i])).ComputeVisibility() != UsdGeom.Tokens.invisible  # noqa: E731
        c.select_mode("follow")
        ok = yield from self._wait(lambda: (link.status or {}).get("follow") is True, 5.0)
        yield
        self._check(ok and c.panel.sec_follow.visible and not c.panel.sec_plan.visible and visible(1) and not visible(0),
                    "Follow: live follow on, follow controls shown, gripper target shown, target arm hidden (on the robot)")
        path_shown = UsdGeom.Imageable(c.path.GetPrim()).ComputeVisibility() != UsdGeom.Tokens.invisible
        self._check(not path_shown, "Follow: the planned path from Plan mode is hidden")
        c.move_marker_by([0.0, 0.0, 0.03])  # moved before starting: starting must not move the robot there
        yield
        yield
        self._check(visible(0), "Follow: the target arm appears when the target is away from the robot")
        c.start_following(True)
        ok = yield from self._wait(lambda: link.state() == "following", 5.0)
        err = float(np.max(np.abs(c.q_target - link.q_real)))
        self._check(ok and err < 0.02 and c.panel.follow_button.text == "Pause",
                    f"Start following re-synced the target to the robot ({err:.4f} rad): {link.status.get('message')}")
        sent0 = link.status.get("follow_sent", 0)
        c.move_marker_by([0.0, 0.03, 0.03])
        yield
        yield
        target = c.q_target.copy()
        if os.environ.get("TWIN_UI_SCREENSHOT_FOLLOW"):  # whole window while following (UI drawn only with --livestream)
            yield from self._wait(lambda: False, 0.8)
            from omni import renderer_capture

            renderer_capture.acquire_renderer_capture_interface().capture_next_frame_swapchain(
                os.path.abspath(os.environ["TWIN_UI_SCREENSHOT_FOLLOW"]))
        if self.expect_motion:
            ok = yield from self._wait(lambda: float(np.max(np.abs(link.q_real - target))) < 0.005, 10.0)
            yield
            self._check(ok and not visible(0), f"robot followed the target ({float(np.max(np.abs(link.q_real - target))):.4f} rad off) "
                                               f"and the target arm hid again; activity '{c.panel.lbl_activity.text}'")
        else:
            ok = yield from self._wait(lambda: (link.status or {}).get("follow_sent", 0) > sent0, 3.0)
            self._check(ok and not link.status.get("follow_blocked"),
                        f"dry run: target accepted ({link.status.get('follow_sent', 0) - sent0} motions computed, none sent)")
        tcp_z = c.model.tcp(c.q_target)[2, 3]
        c.move_marker_by([0.0, 0.0, -0.03 - tcp_z])  # through the table
        ok = yield from self._wait(lambda: bool((link.status or {}).get("follow_blocked")), 3.0)
        yield
        self._check(ok and c._tint[0] > 0.8 and c._tint[1] < 0.2 and visible(0),
                    f"target through the table is refused, shown and red: {link.status.get('follow_blocked')}")
        c.sync_to_robot()
        ok = yield from self._wait(lambda: not (link.status or {}).get("follow_blocked"), 3.0)
        yield
        self._check(ok and c._tint == c.color, "target = robot clears the block (orange again)")
        c.start_following(False)
        ok = yield from self._wait(lambda: link.state() == "disarmed", 5.0)
        self._check(ok and c.panel.follow_button.text == "Start following", f"Pause: braked and disarmed: {link.status.get('message')}")
        # Freedrive: targets hidden, gripper buttons; STOP switches to Monitor.
        c.select_mode("freedrive")
        ok = yield from self._wait(lambda: link.mode() == "freedrive" and (link.status or {}).get("follow") is False, 8.0)
        yield
        self._check(ok and not visible(0) and not visible(1) and c.panel.sec_gripper.visible and not c.panel.sec_target.visible,
                    f"Freedrive: live follow off, targets hidden, gripper buttons shown: {link.status.get('message')}")
        link.last_reply = ""
        c.set_snap("Snap off")
        c.stop()
        ok = yield from self._wait(lambda: link.mode() == "idle", 8.0)
        yield from self._wait(lambda: c.ui_mode == "monitor", 2.0)
        self._check(ok and c.ui_mode == "monitor", f"STOP in Freedrive switches to Monitor (robot holds): {link.status.get('message')}")
        if self.expect_motion:
            c.gripper_cmd(True)
            ok = yield from self._wait(lambda: (link.finger_real or 1) < 0.002, 10.0)
            self._check(ok, f"Monitor: gripper Close (grasp) closes it ({(link.finger_real or 0) * 2000:.0f} mm)")
            yield from self._wait(lambda: (link.status or {}).get("message", "").startswith("gripper at"), 3.0)
            c.gripper_cmd(False)
            ok = yield from self._wait(lambda: (link.finger_real or 0) > 0.039, 10.0)
            self._check(ok, f"Monitor: gripper Open opens it ({(link.finger_real or 0) * 2000:.0f} mm)")
        c.select_mode("plan")
        ok = yield from self._wait(lambda: link.mode() == link.twin_mode(), 8.0)
        yield
        yield
        err = float(np.max(np.abs(c.q_target - link.q_real)))
        self._check(ok and visible(0) and visible(1) and err < 1e-3 and c.panel.sec_plan.visible,
                    f"Plan: targets shown again on the robot ({err:.4f} rad): {link.status.get('message')}")
        # Haptic. A fixed box 4 cm under the gripper; the (mock) real arm moves 8 cm down through it
        # in Plan (the commander only knows the table), so the simulated arm gets blocked on the box.
        c.objects.delete_all()
        c.sync_to_robot()
        yield
        tcp_world = c.world_T_base @ c.model.tcp(link.q_real)
        top = tcp_world[2, 3] - 0.04
        c.objects.add("box", True, translate=[tcp_world[0, 3], tcp_world[1, 3], top - 0.03], scale=[0.14, 0.14, 0.06])
        c.move_marker_by([0.0, 0.0, -0.08])
        yield
        c.plan()
        ok = yield from self._wait(lambda: c._accepted_plan() is not None, 10.0)
        self._check(ok, f"plan 8 cm down through the box (the commander does not know scene objects): {link.status.get('message')}")
        c.execute()
        yield
        c.execute()
        free_err, blocked = 0.0, False
        end = time.monotonic() + 20.0
        while time.monotonic() < end:
            e = c.haptic_error()
            sim_tcp_z = (c.world_T_base @ c.model.tcp(c.sim_joints()))[2, 3]
            if e is not None and sim_tcp_z > top + 0.03 and link.state() == "executing":
                free_err = max(free_err, float(np.max(np.abs(e))))
            if link.state() == "disarmed" and not c._run_chain and c.exec_since is None and time.monotonic() > end - 18.0:
                break
            yield
        yield from self._wait(lambda: False, 1.0)
        e = c.haptic_error()
        sim_tcp_z = (c.world_T_base @ c.model.tcp(c.sim_joints()))[2, 3]
        real_tcp_z = (c.world_T_base @ c.model.tcp(link.q_real))[2, 3]
        self._check(free_err < 0.01, f"while the sim arm moves freely, sim - real stays inside the deadband ({free_err:.4f} rad)")
        self._check(real_tcp_z < top - 0.03 and sim_tcp_z > top - 0.005 and float(np.max(np.abs(e))) > 0.02,
                    f"the box blocks the simulated arm: real TCP {(real_tcp_z - top) * 1000:.0f} mm, sim TCP "
                    f"{(sim_tcp_z - top) * 1000:.0f} mm from the box top; sim - real up to {float(np.max(np.abs(e))):.3f} rad")
        c.select_mode("haptic")
        ok = yield from self._wait(lambda: link.mode() == "haptic" and c.haptic.controller_alive(), 8.0)
        yield from self._wait(lambda: False, 0.5)
        st = c.haptic.status or {}
        self._check("/World/gripper_target" not in omni.usd.get_context().get_selection().get_selected_prim_paths(),
                    "the hidden gripper target is deselected (no stray move gizmo)")
        self._check(ok and c.panel.sec_haptic.visible and not visible(0) and not visible(1) and st.get("fresh")
                    and st.get("max_error", 0) > 0.02 and c.panel.lbl_contact.text.startswith("Contact")
                    and c.panel.lbl_activity.text.startswith("Torque") and not c.panel.lbl_help.visible,
                    f"Haptic: robot mode haptic, the controller receives the error ({st.get('max_error', 0):.3f} rad, "
                    f"torque {st.get('max_tau', 0):.1f} N*m), bar '{c.panel.lbl_activity.text}', '{c.panel.lbl_contact.text}'")
        c.panel.forces_model.set_value(True)  # Forces overlay: the simulated contacts in Haptic
        ok = yield from self._wait(lambda: len(c.forces.contacts) > 0 and c.forces.shown["disks"] > 0, 3.0)
        yield
        zones = list(c.forces.zones)
        disk0 = c.stage.GetPrimAtPath("/World/forces_viz/disk0")
        disk_vis = UsdGeom.Imageable(disk0).ComputeVisibility() == UsdGeom.Tokens.inherited
        on_box = bool(zones) and abs(zones[0][0][2] - top) < 0.03
        self._check(ok and disk_vis and on_box and len(zones) <= len(c.forces.contacts)
                    and c.panel.sec_contacts.visible and c.panel.lbl_contacts.text.startswith("Sim contacts:"),
                    f"Forces in Haptic: {len(c.forces.contacts)} contact points merged into {len(zones)} disk(s) on the box top "
                    f"({c.panel.lbl_contacts.text})")
        from twin.forces import DISK_MIN_R, DISK_MAX_R, PUSH_FULL, colormap

        def disk_state():
            r = float(c.forces.disks[0]["ops"][2].Get()[0])
            return r, c.forces.disks[0]["color"], c.forces.push
        e_max = float(np.max(np.abs(c.haptic.error)))
        r1, col1, push1 = disk_state()
        want = 100.0 * (e_max - 0.01)  # spring torque at 100 %: k 100 N*m/rad past the 0.01 rad deadband
        v1 = push1 / PUSH_FULL
        self._check(abs(push1 - want) < 0.5 and abs(r1 - (DISK_MIN_R + (DISK_MAX_R - DISK_MIN_R) * v1)) < 1e-4
                    and max(abs(a - b) for a, b in zip(col1, colormap(v1))) < 0.02 and c.panel.sec_push.visible
                    and abs(c.panel.push_bar.width.value - 100.0 * v1) < 0.5 and f"push-back {push1:.1f}" in c.panel.lbl_contacts.text,
                    f"contact disk and slider follow the robot's push-back: {push1:.1f} N*m -> radius {r1 * 100:.1f} cm, "
                    f"slider {c.panel.push_bar.width.value:.0f} % ('{c.panel.lbl_contacts.text}')")
        if os.environ.get("TWIN_UI_SCREENSHOT_HAPTIC"):  # whole window in contact (UI drawn only with --livestream)
            yield from self._wait(lambda: False, 0.8)
            from omni import renderer_capture

            renderer_capture.acquire_renderer_capture_interface().capture_next_frame_swapchain(
                os.path.abspath(os.environ["TWIN_UI_SCREENSHOT_HAPTIC"]))
            for _ in range(5):  # the capture happens on a later frame
                yield
        c.panel.stiff_slider.model.set_value(200.0)
        ok = yield from self._wait(lambda: abs((c.haptic.status or {}).get("scale", 0) - 2.0) < 1e-6, 3.0)
        yield
        yield
        self._check(ok and c.panel.lbl_stiff.text == "200 N*m/rad", f"stiffness slider 200 % reaches the controller: {c.panel.lbl_stiff.text}")
        r2, col2, push2 = disk_state()
        self._check(push2 > 1.5 * push1 and r2 > r1 and col2[1] < col1[1] + 0.3,
                    f"stiffer spring: more push-back ({push2:.1f} N*m), the disk grows ({r2 * 100:.1f} cm) and reddens")
        c.panel.forces_model.set_value(False)
        yield
        yield
        self._check(not c.panel.sec_push.visible, "Forces off: the push-back slider hides")
        c.panel.stiff_slider.model.set_value(100.0)
        c.objects.delete_all()
        ok = yield from self._wait(lambda: c.haptic.contact() == 0.0, 5.0)
        yield from self._wait(lambda: False, 0.5)
        e = c.haptic_error()
        self._check(ok and float(np.max(np.abs(e))) < 0.005 and c.panel.lbl_contact.text == "Free",
                    f"box removed: the sim arm rejoins the robot ({float(np.max(np.abs(e))):.4f} rad), panel 'Free'")
        # The timeline's Stop destroys the arm's physics handle: the twin must not crash, must say so,
        # and must recover on Play.

        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        yield from self._wait(lambda: False, 1.0)
        self._check(c.haptic.error is None and "stopped" in c.panel.lbl_activity.text.lower(),
                    f"timeline stopped in Haptic: nothing sent, panel '{c.panel.lbl_activity.text}'")
        timeline.play()
        ok = yield from self._wait(lambda: c.haptic.error is not None and c.sim_joints() is not None, 5.0)
        self._check(ok, "Play again: the arm's physics handle is re-initialized and haptic data flows again")
        c.stop()
        ok = yield from self._wait(lambda: link.mode() == "idle" and c.ui_mode == "monitor", 8.0)
        self._check(ok, f"STOP in Haptic switches to Monitor: {link.status.get('message')}")
        c.select_mode("plan")
        yield from self._wait(lambda: link.mode() == link.twin_mode(), 8.0)
        # Scene objects: a fixed box (static collider), a movable sphere that drops onto the table,
        # save / load of the layout (to a temporary file, not config/objects.yaml).
        import tempfile

        from pxr import UsdPhysics

        from twin.scene_objects import ROOT

        objs = c.objects
        objs.delete_all()
        c.add_object("box", True)
        box = objs.paths()[-1]
        prim = c.stage.GetPrimAtPath(box)
        top = c.world_T_base[2, 3]
        z = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()[2]
        self._check(prim.HasAPI(UsdPhysics.CollisionAPI) and not prim.HasAPI(UsdPhysics.RigidBodyAPI) and abs(z - top - 0.03) < 0.003,
                    f"+ Box (fixed): static collider on the table (centre {(z - top) * 1000:.0f} mm above the top), selected: "
                    f"{box in omni.usd.get_context().get_selection().get_selected_prim_paths()}")
        drop = (c.world_T_base @ np.array([0.28, 0.20, 0.15, 1.0]))[:3]
        sphere = objs.add("sphere", False, translate=drop)
        yield from self._wait(lambda: False, 2.0)
        sp = c.stage.GetPrimAtPath(sphere)
        z = UsdGeom.Xformable(sp).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()[2]
        self._check(sp.HasAPI(UsdPhysics.RigidBodyAPI) and abs(z - top - 0.04) < 0.005,
                    f"movable sphere fell 11 cm and rests on the table (centre {(z - top) * 1000:.0f} mm above the top)")
        saved_file = objs.layout_file
        objs.layout_file = os.path.join(tempfile.mkdtemp(), "objects.yaml")
        n_saved = objs.save()
        objs.delete_all()
        n_loaded = objs.load()
        self._check(n_saved == 2 and n_loaded == 2 and len(objs.paths()) == 2,
                    f"layout saved ({n_saved}) and loaded back ({n_loaded}): {[p.rsplit('/', 1)[-1] for p in objs.paths()]}")
        objs.layout_file = saved_file
        omni.usd.get_context().get_selection().set_selected_prim_paths([objs.paths()[0]], True)
        c.delete_selected_objects()
        self._check(len(objs.paths()) == 1, f"Delete selected removes only the selected object: {objs.paths()}")
        objs.delete_all()
        self._check(not objs.paths() and c.stage.GetPrimAtPath(ROOT), "Delete all empties /World/objects")
        # Objects drawn by other programs (/twin/objects): a sphere and a short-lived cylinder.
        from builtin_interfaces.msg import Duration
        from visualization_msgs.msg import Marker, MarkerArray

        from twin.external_objects import TOPIC

        pub_obj = link.node.create_publisher(MarkerArray, TOPIC, 10)

        def marker(i, kind, xyz, size, rgb, life=0.0, action=Marker.ADD):
            m = Marker(ns="selftest", id=i, type=kind, action=action)
            m.header.frame_id = "fr3_link0"
            # floats only: the bundled message code aborts the process on an int field
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, xyz)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = map(float, size)
            m.color.r, m.color.g, m.color.b, m.color.a = (*map(float, rgb), 1.0)
            m.lifetime = Duration(sec=int(life), nanosec=int((life % 1) * 1e9))
            return m

        def world_pos(path):
            return np.array(UsdGeom.Xformable(c.stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())

        ball_base, tube_base = np.array([0.30, -0.08, 0.03]), np.array([0.28, 0.19, 0.05])
        pub_obj.publish(MarkerArray(markers=[marker(0, Marker.SPHERE, ball_base, (0.06,) * 3, (1, 0.85, 0)),
                                             marker(1, Marker.CYLINDER, tube_base, (0.04, 0.04, 0.10), (0.4,) * 3, life=1.0)]))
        ok = yield from self._wait(lambda: len(c.external.paths()) == 2, 3.0)
        paths = c.external.paths()
        if ok:
            err = max(float(np.linalg.norm(world_pos(p) - (c.world_T_base @ np.r_[b, 1.0])[:3]))
                      for p, b in zip(paths, (ball_base, tube_base)))
            scale = UsdGeom.Xformable(c.stage.GetPrimAtPath(paths[1])).GetOrderedXformOps()[2].Get()
            ok = (err < 1e-4 and abs(scale[2] - 0.10) < 1e-6 and not objs.paths()
                  and not any(c.stage.GetPrimAtPath(p).HasAPI(UsdPhysics.CollisionAPI) for p in paths))
        self._check(ok, f"{TOPIC}: sphere + cylinder drawn at their base-frame poses, no colliders, not scene objects: {paths}")
        pub_obj.publish(MarkerArray(markers=[marker(0, Marker.SPHERE, ball_base, (0.06,) * 3, (1, 0.85, 0), action=Marker.DELETE)]))
        ok = yield from self._wait(lambda: len(c.external.paths()) == 1, 3.0)
        ok2 = yield from self._wait(lambda: not c.external.paths(), 3.0)
        self._check(ok and ok2 and not c.stage.GetPrimAtPath(paths[0] if paths else "/x"),
                    f"{TOPIC}: DELETE removes the sphere; the cylinder disappears after its 1 s lifetime")
        link.node.destroy_publisher(pub_obj)
        if not c.settings.get("/app/window/hideUi") and os.environ.get("TWIN_EXPECT_PHYSICS_UI"):
            enabled = omni.kit.app.get_app().get_extension_manager().is_extension_enabled("omni.physx.ui")
            self._check(enabled, "physics authoring UI (omni.physx.ui: Add > Physics menus) is enabled")
        # Forces overlay (every mode): external force -> one joint lit + gripper arrow; joint load; off.
        from geometry_msgs.msg import WrenchStamped
        from pxr import UsdShade
        from sensor_msgs.msg import JointState

        from twin.forces import EXT_FULL, KINDS, colormap

        node = link.node
        pub_ext = node.create_publisher(JointState, "/mock_fr3/external_joint_torques", 1)
        pub_load = node.create_publisher(JointState, "/mock_fr3/measured_efforts", 1)
        pub_wrench = node.create_publisher(WrenchStamped, "/mock_fr3/external_wrench", 1)
        def send(ext=None, load=None, force=None):
            if ext is not None:
                pub_ext.publish(JointState(effort=[float(v) for v in ext]))
            if load is not None:
                pub_load.publish(JointState(effort=[float(v) for v in load]))
            if force is not None:
                w = WrenchStamped()
                w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = map(float, force)
                pub_wrench.publish(w)
        bound = lambda link_name: [str(t) for t in UsdShade.MaterialBindingAPI(c.stage.GetPrimAtPath(f"/World/fr3/{link_name}")).GetDirectBindingRel().GetTargets()]  # noqa: E731
        c.select_mode("monitor")  # any mode; Monitor shows the mirrored arm without the target arm over it
        yield from self._wait(lambda: link.mode() == "idle", 8.0)
        c.panel.forces_combo.model.get_item_value_model().set_value(0)
        c.panel.forces_model.set_value(True)
        for _ in range(40):  # publishers need discovery: repeat until the mock has the values
            send(ext=[0, 0, 0, 8.0, 0, 0, 0], force=[0, 0, -20.0])
            yield
            if "J4 8.0" in c.forces.peak_text:
                break
        yield from self._wait(lambda: c.forces.shown["arrow"], 2.0)
        arrow_vis = UsdGeom.Imageable(c.stage.GetPrimAtPath("/World/forces_viz/arrow")).ComputeVisibility() == UsdGeom.Tokens.inherited
        expected = colormap((8.0 - 0.5) / (EXT_FULL[3] - 0.5))
        col4, col1 = c.forces.colors.get("fr3_link4"), c.forces.colors.get("fr3_link1")
        self._check(c.forces.kind == KINDS[0] and "J4 8.0" in c.forces.peak_text and bound("fr3_link4") == ["/World/Looks/forces/fr3_link4"]
                    and col4 is not None and max(abs(a - b) for a, b in zip(col4, expected)) < 0.02 and col1 == colormap(0.0)
                    and c.forces.shown["arrow"] and arrow_vis,
                    f"External force: link 4 tinted for 8 N*m on J4, others at 0, gripper arrow shown ({c.panel.lbl_peak.text})")
        if os.environ.get("TWIN_UI_SCREENSHOT_FORCES"):
            yield from self._wait(lambda: False, 0.8)
            from omni import renderer_capture

            renderer_capture.acquire_renderer_capture_interface().capture_next_frame_swapchain(
                os.path.abspath(os.environ["TWIN_UI_SCREENSHOT_FORCES"]))
            for _ in range(5):
                yield
        c.panel.forces_combo.model.get_item_value_model().set_value(1)
        for _ in range(40):
            send(load=[0, -30.0, 0, 20.0, 0, 1.0, 0])
            yield
            if "J2 34 %" in c.forces.peak_text:
                break
        yield
        bars = [(b.width.value, hi.text) for b, _, hi in c.panel.load_bars]
        want = [0.0, 34.5, 0.0, 23.0, 0.0, 8.3, 0.0]  # 30 / 87, 20 / 87, 1 / 12
        self._check(c.forces.kind == KINDS[1] and "J2 34 %" in c.forces.peak_text and not c.forces.shown["arrow"]
                    and c.panel.lbl_legend_hi.text == "100 %" and c.panel.sec_load.visible and not c.panel.lbl_peak.visible
                    and all(abs(w - x) < 0.5 for (w, _), x in zip(bars, want)),
                    f"Joint load: one bar per joint ({', '.join(f'J{i + 1} {t}' for i, (_, t) in enumerate(bars))}), no arrow")
        if os.environ.get("TWIN_UI_SCREENSHOT_LOAD"):
            from omni import renderer_capture

            renderer_capture.acquire_renderer_capture_interface().capture_next_frame_swapchain(
                os.path.abspath(os.environ["TWIN_UI_SCREENSHOT_LOAD"]))
            for _ in range(5):
                yield
        c.panel.forces_model.set_value(False)
        yield
        yield
        self._check(bound("fr3_link4") == [] and c.forces.shown == {"arrow": False, "disks": 0} and not c.panel.lbl_peak.visible,
                    "Forces off: tint materials unbound (the arm's own look) and nothing drawn")
        send(ext=[0] * 7, load=[0] * 7, force=[0, 0, 0])
        c.select_mode("plan")
        yield from self._wait(lambda: link.mode() == link.twin_mode(), 8.0)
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
