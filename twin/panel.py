"""The "FR3 Twin" panel: header (connection, live / simulation only, STOP), mode tabs, the
controls of the selected mode, and a message log. Logic lives in twin.commander_ui.TwinCommander.
"""

from __future__ import annotations

import math
import time

import omni.ui as ui

# omni.ui colours are 0xAABBGGRR
BLUE, BLUE_DIM, GREY, DARK = 0xFFB06A1E, 0xFF7E5F3C, 0xFF3A3A3A, 0xFF2A2A2A
GREEN, AMBER, RED, ORANGE = 0xFF2E7D32, 0xFF1E8FC8, 0xFF2020C8, 0xFF2080E0
TEXT, TEXT_DIM, TEXT_WARN, TEXT_OK = 0xFFDDDDDD, 0xFF7A7A7A, 0xFF5A8CFF, 0xFF70D070

TABS = {"monitor": "Monitor", "plan": "Plan", "follow": "Follow", "freedrive": "Freedrive", "haptic": "Haptic"}
HELP = {
    "monitor": "The robot holds its position; the twin mirrors it.",
    "plan": "Drag the orange gripper (W move, E rotate) or use the sliders, then Plan, Preview and Execute.",
    "follow": "Start following, then drag the orange gripper: the robot follows it. The orange arm only "
              "appears while the robot lags behind, and turns red when a target is refused.",
    "freedrive": "Move the arm by hand; the twin mirrors it. STOP makes the arm hold still (Monitor).",
}


from twin.forces import EXT_FULL, KINDS as FORCE_KINDS, PUSH_FULL, colormap  # noqa: E402


class Panel:
    def __init__(self, commander):
        self.c = commander
        self._styles = {}
        self._suppress = False  # set while refresh() moves the sliders
        self._dock_countdown = 30  # dock once the viewport window is laid out
        self._build()

    # ------------------------------------------------------------------ build
    def _build(self) -> None:
        from twin.commander_ui import SNAP_MODES

        c = self.c
        big = {"font_size": 20}
        self.window = ui.Window("FR3 Twin", width=430, height=780)
        with self.window.frame:
            with ui.ScrollingFrame():
                with ui.VStack(spacing=6, height=0):
                    # header: always visible
                    with ui.HStack(height=24):
                        self.lbl_conn = ui.Label("")
                        self.badge = ui.ZStack(width=150)  # labels draw no background: a rectangle behind
                        with self.badge:
                            self.badge_bg = ui.Rectangle(style={"background_color": ORANGE, "border_radius": 3})
                            self.lbl_badge = ui.Label("", alignment=ui.Alignment.CENTER,
                                                      style={"color": 0xFFFFFFFF, "font_size": 16})
                    self.lbl_badge_hint = ui.Label("", word_wrap=True, style={"color": TEXT_DIM, "font_size": 14})
                    self.lbl_robot = ui.Label("", style={"color": TEXT_DIM})
                    ui.Button("STOP", height=44, clicked_fn=c.stop,
                              style={"Button": {"background_color": RED}, "Button.Label": {**big, "color": 0xFFFFFFFF}})

                    # modes
                    with ui.HStack(height=32, spacing=3):
                        self.tabs = {}
                        for mode, label in TABS.items():
                            b = ui.Button(label, clicked_fn=lambda m=mode: c.select_mode(m))
                            self.tabs[mode] = b
                    self.lbl_help = ui.Label("", word_wrap=True)
                    with ui.ZStack(height=20):  # activity bar: progress, or a sweeping block as spinner
                        ui.Rectangle(style={"background_color": DARK})
                        with ui.HStack():
                            self.bar_lead = ui.Spacer(width=ui.Percent(0))
                            self.bar = ui.Rectangle(width=ui.Percent(0), style={"background_color": 0xFF3A9A3A})
                            ui.Spacer()
                        self.lbl_activity = ui.Label("", alignment=ui.Alignment.CENTER)

                    # target (Plan, Follow)
                    self.sec_target = ui.CollapsableFrame("Target", height=0)
                    with self.sec_target:
                        with ui.VStack(spacing=4, height=0):
                            with ui.HStack(height=26, spacing=4):
                                ui.Button("Target = robot", clicked_fn=c.sync_to_robot)
                                self.snap_combo = ui.ComboBox(0, *SNAP_MODES.keys())
                                self.snap_combo.model.add_item_changed_fn(
                                    lambda m, _: c.set_snap(list(SNAP_MODES)[m.get_item_value_model().as_int]))
                            self.lbl_reach = ui.Label("")
                    self.sec_joints = ui.CollapsableFrame("Joints", height=0, collapsed=True)
                    with self.sec_joints:
                        with ui.VStack(spacing=3, height=0):
                            self.sliders = []
                            for i in range(7):
                                with ui.HStack(height=22):
                                    ui.Label(f"J{i + 1}", width=34)
                                    s = ui.FloatSlider(min=math.degrees(c.q_lo[i]), max=math.degrees(c.q_hi[i]),
                                                       format="%.1f deg")
                                    s.model.add_value_changed_fn(lambda m, i=i: self._on_joint_slider(i, m))
                                    self.sliders.append(s)
                            with ui.HStack(height=22):
                                ui.Label("Grip", width=34)
                                self.grip_slider = ui.FloatSlider(min=0.0, max=80.0, format="%.0f mm")
                                self.grip_slider.model.add_value_changed_fn(self._on_grip_slider)

                    # Plan
                    self.sec_plan = ui.VStack(spacing=6, height=0)
                    with self.sec_plan:
                        with ui.HStack(height=28, spacing=6):
                            self.plan_button = ui.Button("Plan", clicked_fn=c.plan)
                            self.preview_button = ui.Button("Preview", clicked_fn=c.preview)
                            self.loop_model = ui.SimpleBoolModel(False)
                            with ui.HStack(width=70):
                                ui.CheckBox(self.loop_model, width=20)
                                ui.Label("Loop")
                        self.lbl_plan = ui.Label("", word_wrap=True)
                        self.exec_button = ui.Button("Execute", height=44, clicked_fn=c.execute)
                        self.lbl_exec = ui.Label("", word_wrap=True, style={"color": TEXT_DIM})

                    # Follow
                    self.sec_follow = ui.VStack(spacing=6, height=0)
                    with self.sec_follow:
                        self.follow_button = ui.Button("Start following", height=44,
                                                       clicked_fn=lambda: c.start_following(c.link.state() != "following"))
                        self.lbl_follow = ui.Label("", word_wrap=True)

                    # Haptic
                    self.sec_haptic = ui.VStack(spacing=6, height=0)
                    with self.sec_haptic:
                        with ui.HStack(height=24, spacing=8):
                            ui.Label("Stiffness", width=70)
                            self.stiff_slider = ui.FloatSlider(min=0.0, max=400.0, width=ui.Fraction(1), format="%.0f %%")
                            self.stiff_slider.model.set_value(100.0)
                            self.stiff_slider.model.add_value_changed_fn(lambda m: c.set_stiffness(m.as_float / 100.0))
                            self.lbl_stiff = ui.Label("", width=110)
                        self.lbl_contact = ui.Label("")
                        self.lbl_spring = ui.Label("", word_wrap=True, style={"color": TEXT_WARN})

                    # gripper (Monitor, Freedrive, Haptic)
                    self.sec_gripper = ui.HStack(height=30, spacing=6)
                    with self.sec_gripper:
                        ui.Label("Gripper", width=60)
                        ui.Button("Open", clicked_fn=lambda: c.gripper_cmd(False))
                        ui.Button("Close (grasp)", clicked_fn=lambda: c.gripper_cmd(True))

                    # scene objects (every mode)
                    with ui.CollapsableFrame("Scene objects", height=0):
                        with ui.VStack(spacing=4, height=0):
                            self.fixed_model = ui.SimpleBoolModel(True)
                            with ui.HStack(height=28, spacing=4):
                                for shape in ("box", "cylinder", "sphere"):
                                    ui.Button(f"+ {shape.capitalize()}",
                                              clicked_fn=lambda s=shape: c.add_object(s, self.fixed_model.as_bool))
                                with ui.HStack(width=110):
                                    ui.CheckBox(self.fixed_model, width=20)
                                    ui.Label("Fixed in place")
                            with ui.HStack(height=26, spacing=4):
                                ui.Button("Delete selected", clicked_fn=c.delete_selected_objects)
                                ui.Button("Delete all", clicked_fn=c.delete_all_objects)
                                ui.Button("Save layout", clicked_fn=c.save_objects)

                    # forces overlay (every mode; simulated contacts in Haptic)
                    with ui.CollapsableFrame("Forces", height=0):
                        with ui.VStack(spacing=4, height=0):
                            with ui.HStack(height=24, spacing=6):
                                self.forces_model = ui.SimpleBoolModel(False)
                                self.forces_model.add_value_changed_fn(lambda m: setattr(c.forces, "enabled", m.as_bool))
                                ui.CheckBox(self.forces_model, width=20)
                                ui.Label("Show", width=40)
                                self.forces_combo = ui.ComboBox(0, *FORCE_KINDS)
                                self.forces_combo.model.add_item_changed_fn(
                                    lambda m, _: setattr(c.forces, "kind", FORCE_KINDS[m.get_item_value_model().as_int]))
                            with ui.HStack(height=14, spacing=0):  # legend: the colour scale
                                self.lbl_legend_lo = ui.Label("0", width=34, style={"color": TEXT_DIM, "font_size": 13})
                                for k in range(16):
                                    r, g, b = colormap(k / 15.0)
                                    ui.Rectangle(style={"background_color": 0xFF000000 | int(b * 255) << 16 | int(g * 255) << 8 | int(r * 255)})
                                self.lbl_legend_hi = ui.Label("", width=70, alignment=ui.Alignment.RIGHT_CENTER,
                                                              style={"color": TEXT_DIM, "font_size": 13})
                            # Haptic + Sim contacts: the robot's push-back on the same colour scale, under the legend
                            self.sec_push = ui.HStack(height=12, spacing=0)
                            with self.sec_push:
                                ui.Spacer(width=34)
                                with ui.ZStack():
                                    ui.Rectangle(style={"background_color": DARK})
                                    with ui.HStack():
                                        self.push_bar = ui.Rectangle(width=ui.Percent(0), style={"background_color": 0xFFF06626})
                                        ui.Spacer()
                                self.lbl_push_hi = ui.Label(f"{PUSH_FULL:.0f} N*m", width=70, alignment=ui.Alignment.RIGHT_CENTER,
                                                            style={"color": TEXT_DIM, "font_size": 13})
                            self.lbl_peak = ui.Label("")
                            self.sec_contacts = ui.HStack(height=24, spacing=6)
                            with self.sec_contacts:
                                self.contacts_model = ui.SimpleBoolModel(True)
                                self.contacts_model.add_value_changed_fn(
                                    lambda m: setattr(c.forces, "contacts_enabled", m.as_bool))
                                ui.CheckBox(self.contacts_model, width=20)
                                self.lbl_contacts = ui.Label("Sim contacts")

                    # message log, newest first
                    with ui.CollapsableFrame("Messages", height=0):
                        with ui.VStack(spacing=2, height=0):
                            self.log_labels = [ui.Label("", word_wrap=True) for _ in range(6)]

    # ------------------------------------------------------------------ helpers
    def _style(self, widget, key, style) -> None:
        """set_style only on change (it relayouts)."""
        if self._styles.get(key) != style:
            self._styles[key] = style
            widget.set_style(style)

    def _bar(self, fraction: float = 0.0, sweep: float | None = None, color: int = 0xFF3A9A3A) -> None:
        if sweep is not None:  # indeterminate: a block moving back and forth
            lead, width = 75.0 * (0.5 + 0.5 * math.sin(sweep * 4.0)), 25.0
        else:
            lead, width = 0.0, 100.0 * max(0.0, min(1.0, fraction))
        self.bar_lead.width = ui.Percent(lead)
        self.bar.width = ui.Percent(width)
        self._style(self.bar, "bar", {"background_color": color})

    def _dock(self) -> None:
        if self._dock_countdown <= 0:
            return
        self._dock_countdown -= 1
        viewport = ui.Workspace.get_window("Viewport")
        if self._dock_countdown == 0 and viewport is not None:
            self.window.dock_in(viewport, ui.DockPosition.RIGHT, 0.3)  # a column right of the viewport

    def _on_joint_slider(self, i: int, model) -> None:
        if self._suppress:
            return
        q = self.c.q_target.copy()
        q[i] = math.radians(model.as_float)
        self.c.set_joints(q)

    def _on_grip_slider(self, model) -> None:
        if not self._suppress:
            self.c.set_gripper(model.as_float / 2000.0)

    # ------------------------------------------------------------------ per frame
    def refresh(self, plan) -> None:
        c, link = self.c, self.c.link
        st, now = link.status or {}, time.monotonic()
        connected, state, mode = link.connected(), link.state(), c.ui_mode
        self._dock()

        # header
        if connected:
            self.lbl_conn.text = "Robot stack connected"
            self._style(self.lbl_conn, "conn", {"color": TEXT_OK})
            dry = bool(st.get("dry_run"))
            self.badge.visible = True
            self.lbl_badge.text = "SIMULATION ONLY" if dry else "LIVE ROBOT"
            self._style(self.badge_bg, "badge", {"background_color": ORANGE if dry else RED, "border_radius": 3})
            self.lbl_badge_hint.text = ("The real robot will not move. To let it: fr3twin start --live (on rebelfranka)."
                                        if dry else "")
        else:
            self.lbl_conn.text = "Robot stack not running"
            self._style(self.lbl_conn, "conn", {"color": TEXT_WARN})
            self.badge.visible = False
            self.lbl_badge_hint.text = "Start it on rebelfranka: fr3twin start"
        sim = c.sim_state()
        if sim != "playing":
            self.lbl_badge_hint.text = (f"The simulation is {sim}: press Play in the toolbar left of the viewport. "
                                        + self.lbl_badge_hint.text).strip()
        self.lbl_badge_hint.visible = bool(self.lbl_badge_hint.text)
        age = now - link.q_time if link.q_real is not None else None
        if age is None:
            self.lbl_robot.text = "no joint states from the robot"
        else:
            tcp = c.model.tcp(link.q_real)[:3, 3]
            grip = "" if link.finger_real is None else f"  |  gripper {link.finger_real * 2000:.0f} mm"
            self.lbl_robot.text = (f"joints {age * 1000:.0f} ms{grip}  |  TCP {tcp[0]:.2f} {tcp[1]:.2f} {tcp[2]:.2f} m")

        # tabs: the selected mode in blue, lighter while the robot is still switching to it
        actual = c.status_ui_mode()
        for m, b in self.tabs.items():
            color = (BLUE if actual in (None, mode) else BLUE_DIM) if m == mode else GREY
            self._style(b, f"tab-{m}", {"Button": {"background_color": color}})
            b.enabled = connected
        self.lbl_help.text = HELP.get(mode, "") + ("" if actual in (None, mode) else "  (switching...)")
        self.lbl_help.visible = bool(self.lbl_help.text)

        # which sections this mode shows
        self.sec_target.visible = self.sec_joints.visible = mode in ("plan", "follow")
        self.sec_plan.visible = mode == "plan"
        self.sec_follow.visible = mode == "follow"
        self.sec_haptic.visible = mode == "haptic"
        self.sec_gripper.visible = mode in ("monitor", "freedrive", "haptic")

        # sliders follow the target (IK / sync) without feeding back
        self._suppress = True
        for s, v in zip(self.sliders, c.q_target):
            if abs(s.model.as_float - math.degrees(v)) > 1e-3:
                s.model.set_value(math.degrees(v))
        if abs(self.grip_slider.model.as_float - c.finger_target * 2000) > 1e-3:
            self.grip_slider.model.set_value(c.finger_target * 2000)
        self._suppress = False
        ep, er = c.ik_error
        self.lbl_reach.text = ("Reachable" if ep < 2e-3 and er < 2e-2
                               else f"Unreachable: {ep * 1000:.0f} mm / {math.degrees(er):.0f} deg off")

        if mode == "plan":
            self._refresh_plan(plan, st, state, now)
        elif mode == "follow":
            self._refresh_follow(st, state)
        elif mode == "haptic":
            self._refresh_haptic()
        else:
            self._bar(0.0)
            self.lbl_activity.text = ""

        self._refresh_forces(mode)

        for label, entry in zip(self.log_labels, list(reversed(link.log)) + [None] * 6):
            label.text = "" if entry is None else f"{entry[0]}  {entry[1]}"
            if entry is not None:
                self._style(label, f"log-{id(label)}", {"color": TEXT_WARN if entry[2] else TEXT})

    def _refresh_plan(self, plan, st, state, now) -> None:
        c = self.c
        last = st.get("last_plan") or {}
        if c.exec_since is not None:
            t = now - c.exec_since
            if c.exec_duration > 0 and t <= c.exec_duration:
                self._bar(t / c.exec_duration)
                self.lbl_activity.text = f"Executing  {t:.1f} / {c.exec_duration:.1f} s"
            else:
                self._bar(sweep=now)
                self.lbl_activity.text = "Executing gripper"
        elif c.planning_since is not None:
            self._bar(sweep=now)
            self.lbl_activity.text = "Planning"
        elif c.preview_start is not None and plan is not None:
            dur = plan.points[-1].time_from_start.sec + plan.points[-1].time_from_start.nanosec * 1e-9
            self._bar(min(1.0, (now - c.preview_start) / max(dur, 1e-3)))
            self.lbl_activity.text = "Preview" + (" (loop)" if self.loop_model.as_bool else "")
        else:
            self._bar(0.0)
            self.lbl_activity.text = ""

        if plan is not None:
            self.lbl_plan.text = f"Plan OK: {last.get('duration', 0):.1f} s, TCP up to {last.get('max_tcp_speed', 0):.2f} m/s"
        elif c.goal_id and last.get("id") == c.goal_id and not last.get("ok"):
            self.lbl_plan.text = f"Plan rejected: {last.get('reason')}"
        else:
            self.lbl_plan.text = "No plan for this target"
        self.preview_button.enabled = plan is not None

        why = c.execute_reason()
        confirming = not why and c.confirm_until is not None
        dur = last.get("duration", 0.0)
        self.exec_button.enabled = not why
        if why:
            self.exec_button.text = "Execute"
            style = {"Button": {"background_color": GREY}, "Button.Label": {"font_size": 20, "color": TEXT_DIM}}
            self.lbl_exec.text = why
        elif confirming:
            self.exec_button.text = f"Click again to run {dur:.1f} s"
            style = {"Button": {"background_color": AMBER}, "Button.Label": {"font_size": 20, "color": 0xFFFFFFFF}}
            self.lbl_exec.text = "The commander checks the plan again before moving."
        else:
            self.exec_button.text = f"Execute ({dur:.1f} s)"
            style = {"Button": {"background_color": GREEN}, "Button.Label": {"font_size": 20, "color": 0xFFFFFFFF}}
            self.lbl_exec.text = ("Simulation only: shows what would be sent." if st.get("dry_run")
                                  else "Click twice to run it on the robot.")
        self._style(self.exec_button, "exec", style)

    def _refresh_follow(self, st, state) -> None:
        c = self.c
        following = state == "following"
        blocked = c.blocked()
        if following:
            lag = c.lag() or (0.0, 0.0)
            self._bar(min(1.0, lag[1] / 0.2), color=0xFF3030C0 if blocked else 0xFF3A9A3A)
            self.lbl_activity.text = ("Blocked" if blocked else "Following") + \
                f"  |  robot {lag[1] * 1000:.0f} mm / {math.degrees(lag[0]):.1f} deg behind"
        else:
            self._bar(0.0)
            self.lbl_activity.text = "Paused"
        self.follow_button.text = "Pause" if following else "Start following"
        self.follow_button.enabled = link_ok = c.link.connected() and c.status_ui_mode() == "follow"
        color = AMBER if following else (GREEN if link_ok else GREY)
        self._style(self.follow_button, "follow", {"Button": {"background_color": color},
                                                   "Button.Label": {"font_size": 20, "color": 0xFFFFFFFF}})
        if blocked:
            self.lbl_follow.text = f"Not followed: {blocked}"
            self._style(self.lbl_follow, "lbl-follow", {"color": TEXT_WARN})
        else:
            self.lbl_follow.text = ("Simulation only: motions are computed, not sent." if st.get("dry_run") and following
                                    else "" if following else "Start following puts the target on the robot first.")
            self._style(self.lbl_follow, "lbl-follow", {"color": TEXT_DIM})

    def _refresh_haptic(self) -> None:
        from twin.haptic import K_BASE, MAX_ERROR, MAX_TORQUE

        c, h = self.c, self.c.haptic
        self.lbl_stiff.text = f"{K_BASE * h.scale:.0f} N*m/rad"
        alive = c.status_ui_mode() == "haptic" and h.controller_alive()
        st = h.status if alive else None
        sim = c.sim_state()

        # the bar is the robot's torque (largest joint), out of the joints 1-4 limit
        if sim != "playing":
            self._bar(0.0)
            self.lbl_activity.text = f"Simulation {sim}: press Play"
        elif st is None:
            self._bar(0.0)
            self.lbl_activity.text = "Torque -"
        else:
            self._bar(min(1.0, st["max_tau"] / MAX_TORQUE), color=0xFF3030C0)
            self.lbl_activity.text = f"Torque {st['max_tau']:.1f} N*m"

        depth = h.contact()
        self.lbl_contact.text = ("" if h.error is None else
                                 f"Contact: {c.contact_mm:.0f} mm / {math.degrees(depth):.1f} deg" if depth > 0.0 else "Free")

        # only when the spring is off for a reason
        if c.status_ui_mode() != "haptic":
            warn = "Robot is switching to haptic mode..."
        elif not h.controller_alive():
            warn = "No status from fr3_haptic_controller on the robot."
        elif st["guard"]:
            warn = f"Spring off: the sim and the robot differ by {st['max_error']:.2f} rad (> {MAX_ERROR}). Move out of the object or remove it."
        elif not st["fresh"]:
            warn = "Spring off: the robot gets no data from the twin."
        else:
            warn = ""
        self.lbl_spring.text = warn
        self.lbl_spring.visible = bool(warn)
        self.lbl_contact.visible = bool(self.lbl_contact.text)

    def _refresh_forces(self, mode: str) -> None:
        f = self.c.forces
        self.lbl_legend_hi.text = f"{EXT_FULL[0]:.0f} N*m" if f.kind == FORCE_KINDS[0] else "100 %"
        self.lbl_peak.text = f.peak_text if f.enabled else "Off"
        self.sec_contacts.visible = mode == "haptic"
        self.lbl_contacts.text = f.contact_text or "Sim contacts"
        self.sec_push.visible = mode == "haptic" and f.enabled and f.contacts_enabled
        if self.sec_push.visible:
            v = f.push_level()
            self.push_bar.width = ui.Percent(100.0 * v)
            r, g, b = colormap(v)
            self._style(self.push_bar, "push", {"background_color": 0xFF000000 | int(b * 255) << 16 | int(g * 255) << 8 | int(r * 255)})

