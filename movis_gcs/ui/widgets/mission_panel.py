"""Compact Autonomous Mission Monitoring & Control panel for CAC 2026 (Phase 4 + Competition Upgrade).

Displays verified mission feedback (never fabricated):
- 14-state competition state badge (IDLE, READY, STARTING, RUNNING, DIGGING, CARRYING, DUMPING,
  PAUSING, PAUSED, RESUMING, ABORTING, COMPLETED, FAILED, SAFETY_STOPPED)
- Current cycle & mission stage + progress bar
- Controller connection status & drive-arbiter source
- Loader actuator live feedback (Lift / Bucket / Gate) & mission elapsed time
- Latest error / readiness / STOP ACK status
- Controls: START, PAUSE, RESUME, ABORT, RESET, CLEAR ERR (all dirty-checked, zero redundant QSS updates!)
"""

from __future__ import annotations

from typing import Dict, List, Optional, Tuple

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QProgressBar,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from movis_gcs.core.telemetry_models import (
    ConnectionState,
    ControlMode,
    SafetyState,
    TelemetrySnapshot,
)
from movis_gcs.ui.components.status_badge import StatusBadge, TelemetryRow
from movis_gcs.ui.design_system import PALETTE


def evaluate_cac2027_start_preconditions(
    snap: TelemetrySnapshot,
    *,
    start_in_flight: bool = False,
) -> Tuple[bool, Tuple[str, ...]]:
    """Authoritative GCS-side START precondition check for CAC 2027 `start_stop` mission mode.

    START is enabled ONLY when ALL of the following hold simultaneously:
    1. Live connected ROS 2 simulation (not mock, not disconnected).
    2. GCS Software STOP is not latched and manual deadman is released.
    3. Mission controller is online/fresh and `/mission/start` service is live on ROS graph.
    4. Mission is in a valid startable IDLE state (`START` with `autonomy_enabled=False`),
       not `STOPPED`, not terminal, not already active, and no START request in-flight.
    5. Localization is initialized with a valid `map -> odom` TF.
    6. Nav2 `bt_navigator` lifecycle state is `ACTIVE`.
    7. Required sensors (Odometry, IMU, LiDAR, Encoders/Joint states, and Camera unless No-Video) are healthy.
    8. Mission controller reports zero server-side start blockers (`startable=True`).
    """
    reasons: List[str] = []
    m = snap.mission
    diag = snap.ros_diagnostics
    raw_state = (m.state or "UNAVAILABLE").strip().upper()

    if snap.is_mock_session:
        reasons.append("Mock session — connect live ROS 2 simulation")
        return False, tuple(reasons)
    if snap.link.connection_state != ConnectionState.CONNECTED:
        reasons.append("ROS 2 simulation disconnected")
        return False, tuple(reasons)
    if snap.safety_state == SafetyState.STOP_LATCHED:
        reasons.append("Software STOP latched — click RE-ARM first")
    if snap.deadman_active:
        reasons.append("Release manual drive deadman before START")

    if not m.status.is_active:
        reasons.append("Mission controller offline or stale")
        return False, tuple(reasons)
    if raw_state == "STOPPED":
        reasons.append("STOPPED (latched) — cannot start after STOP")
        return False, tuple(reasons)
    if raw_state in ("COMPLETE", "FAILED"):
        reasons.append(f"Mission is {raw_state} — restart mission/sim for a new run")
        return False, tuple(reasons)
    if raw_state != "START" or m.autonomy_enabled is not False:
        reasons.append(f"Mission already active ({raw_state})")
        return False, tuple(reasons)
    if start_in_flight:
        reasons.append("START request in-flight — awaiting controller confirmation")
    if not m.start_service_available:
        reasons.append("/mission/start service unavailable on ROS graph")

    if diag.localization_initialized is not True or not diag.map_to_odom_tf_available:
        reasons.append("Localization uninitialized (no valid map->odom fix)")
    bt_state = (diag.bt_navigator_state or "UNAVAILABLE").strip().upper()
    if bt_state != "ACTIVE":
        reasons.append(f"Nav2 bt_navigator is {bt_state} (need ACTIVE)")

    if not snap.odometry.status.is_active:
        reasons.append("Odometry unavailable or stale")
    for sensor_key, label in (
        ("IMU", "IMU"),
        ("LiDAR", "LiDAR"),
        ("Encoders", "Joint states (/joint_states)"),
    ):
        entry = snap.sensors.get(sensor_key)
        if entry is None or not entry.status.is_active:
            reasons.append(f"{label} unavailable or stale")
    if not diag.competition_no_video:
        cam_entry = snap.sensors.get("Camera")
        if cam_entry is None or not cam_entry.status.is_active:
            reasons.append("Camera unavailable or stale")

    # Merge any additional server-side blockers (e.g., global costmap unavailable)
    existing_lower = " ".join(reasons).lower()
    for sb in m.start_blockers:
        sb_s = str(sb).strip()
        if not sb_s:
            continue
        sb_l = sb_s.lower()
        if (
            ("localization" in sb_l and "localization" in existing_lower)
            or ("nav2" in sb_l and "nav2" in existing_lower)
            or ("joint" in sb_l and "joint" in existing_lower)
            or ("odometry" in sb_l and "odometry" in existing_lower)
            or ("stop" in sb_l and "stopped" in existing_lower)
        ):
            continue
        reasons.append(sb_s)
    if not reasons and m.start_service_available and not m.startable:
        reasons.append("Mission controller reports start preconditions not met")

    return len(reasons) == 0, tuple(reasons)


STATE_TONES = {
    # CAC 2026 mission controller states
    "IDLE": "muted",
    "READY": "ok",
    "STARTING": "accent",
    "RUNNING": "ok",
    "DIGGING": "accent",
    "CARRYING": "ok",
    "DUMPING": "warn",
    "PAUSING": "warn",
    "PAUSED": "warn",
    "RESUMING": "accent",
    "ABORTING": "fault",
    "COMPLETED": "ok",
    "FAILED": "fault",
    "SAFETY_STOPPED": "fault",
    "UNAVAILABLE": "muted",
    # CAC 2027 authoritative 19-state mission_state_machine states
    "START": "muted",
    "LOCALIZE": "accent",
    "SURVEY": "accent",
    "TRAVEL_TO_EXCAVATION": "ok",
    "POSITION_ARM": "accent",
    "EXCAVATE": "accent",
    "VERIFY_BUCKET_PAYLOAD": "ok",
    "MOVE_TO_TRANSFER": "ok",
    "RELEASE_TO_CONTAINER": "warn",
    "VERIFY_TRANSFER": "ok",
    "STOW_ARM": "ok",
    "TRAVEL_TO_CONSTRUCTION": "ok",
    "POSITION_FOR_DISCHARGE": "warn",
    "DISCHARGE": "warn",
    "VERIFY_DELIVERY": "ok",
    "RETURN": "ok",
    "COMPLETE": "ok",
    "STOPPED": "fault",
}


class MissionPanel(QFrame):
    """Compact competition mission monitor with START/PAUSE/RESUME/ABORT/RESET/CLEAR ERR controls."""

    start_clicked = Signal()
    pause_clicked = Signal()
    resume_clicked = Signal()
    abort_clicked = Signal()
    reset_clicked = Signal()
    clear_error_clicked = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("SurfacePanel")

        root = QVBoxLayout(self)
        root.setContentsMargins(10, 4, 10, 4)
        root.setSpacing(2)

        # Header row: Title + Cycle + Controller link badge + Mission state badge
        hdr = QHBoxLayout()
        hdr.setSpacing(5)
        self._title_lbl = QLabel("AUTONOMOUS MISSION")
        self._title_lbl.setObjectName("SectionTitle")
        self._cycle_lbl = QLabel("C0/2")
        self._cycle_lbl.setObjectName("SectionMeta")
        self._ctrl_badge = StatusBadge("CTRL: OFF", "muted")
        self._state_badge = StatusBadge("UNAVAILABLE", "muted")
        hdr.addWidget(self._title_lbl)
        hdr.addWidget(self._cycle_lbl)
        hdr.addStretch()
        hdr.addWidget(self._ctrl_badge)
        hdr.addWidget(self._state_badge)
        root.addLayout(hdr)

        # Stage & Progress bar
        prog_row = QHBoxLayout()
        prog_row.setSpacing(6)
        self._stage_lbl = QLabel("Stage: STANDBY")
        self._stage_lbl.setObjectName("MonoValue")
        self._progress = QProgressBar()
        self._progress.setRange(0, 100)
        self._progress.setValue(0)
        self._progress.setFixedHeight(12)
        self._progress.setTextVisible(True)
        self._progress.setFormat("%p%")
        self._progress.setFixedWidth(84)
        prog_row.addWidget(self._stage_lbl, 1)
        prog_row.addWidget(self._progress)
        root.addLayout(prog_row)

        # Arbiter/Goal & Loader/Elapsed compact rows
        self._goal_row = TelemetryRow("Arbiter / Goal", "N/A · None", compact=True)
        self._time_row = TelemetryRow("Loader / Time", "N/A · 0.0 s", compact=True)
        root.addWidget(self._goal_row)
        root.addWidget(self._time_row)

        # Fault / Readiness / STOP ACK note (strictly dirty-checked to avoid QSS reparsing at 20 Hz)
        self._fault_lbl = QLabel("Awaiting /mission/status")
        self._fault_lbl.setObjectName("SectionMeta")
        self._fault_lbl.setWordWrap(True)
        root.addWidget(self._fault_lbl)

        # Control buttons: START, PAUSE, RESUME, ABORT, RESET, CLEAR ERR
        btn_row = QHBoxLayout()
        btn_row.setSpacing(3)

        def _make_btn(text: str, obj_name: str = "", tip: str = "") -> QPushButton:
            b = QPushButton(text)
            if obj_name:
                b.setObjectName(obj_name)
            if tip:
                b.setToolTip(tip)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.setFixedHeight(22)
            return b

        self.btn_start = _make_btn("START", "RearmButton", "Start autonomous mission (requires AUTONOMOUS + READY + arbiter='mission')")
        self.btn_pause = _make_btn("PAUSE", "", "Pause active mission (zeroes drive & holds actuators)")
        self.btn_resume = _make_btn("RESUME", "", "Resume PAUSED mission (requires AUTONOMOUS + arbiter='mission'; blocked after STOP)")
        self.btn_abort = _make_btn("ABORT", "SoftwareStopButton", "Abort active or paused mission and release arbiter")
        self.btn_reset = _make_btn("RESET", "", "Reset terminal mission state (COMPLETED / FAILED / SAFETY_STOPPED) via /mission/reset")
        self.btn_clear_err = _make_btn("CLR ERR", "", "Clear mission error ONLY when underlying safety/watchdog/sensor faults are cleared")

        self.btn_start.clicked.connect(self.start_clicked.emit)
        self.btn_pause.clicked.connect(self.pause_clicked.emit)
        self.btn_resume.clicked.connect(self.resume_clicked.emit)
        self.btn_abort.clicked.connect(self.abort_clicked.emit)
        self.btn_reset.clicked.connect(self.reset_clicked.emit)
        self.btn_clear_err.clicked.connect(self.clear_error_clicked.emit)

        for b in (
            self.btn_start,
            self.btn_pause,
            self.btn_resume,
            self.btn_abort,
            self.btn_reset,
            self.btn_clear_err,
        ):
            b.setEnabled(False)
            btn_row.addWidget(b)
        root.addLayout(btn_row)

        # Dirty-check caches to eliminate redundant Qt repaints & QSS reparsing at 20 Hz
        self._last_cycle_txt: str = ""
        self._last_stage_txt: str = ""
        self._last_progress_val: int = -1
        self._last_fault_txt: str = ""
        self._last_fault_color: str = ""
        self._last_btn_enabled: dict[str, bool] = {}
        self._last_start_tip: str = ""
        self._stop_only_mode: bool = False
        self._mission_control_mode: str = "full"
        self._stop_only_ack_note: str = ""

    def set_mission_control_mode(self, mode: str) -> None:
        """Configure mission panel for 'full', 'start_stop', 'stop_only', or 'none'."""
        m = str(mode or "full").strip().lower()
        self._mission_control_mode = m
        self._stop_only_mode = m == "stop_only"
        if m in ("stop_only", "start_stop"):
            disabled_tip = (
                "Unavailable: navigation team's mission_state_machine does not expose PAUSE / RESUME / RESET."
                if m == "start_stop"
                else "Unavailable: navigation team's mission_state_machine exposes ONLY /mission/stop "
                "(launch rover/sim with autonomy:=true to start)."
            )
            disabled_btns = (
                (self.btn_pause, self.btn_resume, self.btn_reset, self.btn_clear_err)
                if m == "start_stop"
                else (self.btn_start, self.btn_pause, self.btn_resume, self.btn_reset, self.btn_clear_err)
            )
            for b in disabled_btns:
                b.setEnabled(False)
                b.setToolTip(disabled_tip)
            if m == "start_stop":
                self.btn_start.setEnabled(False)
                self.btn_start.setToolTip("START awaiting preconditions (controller, localization, Nav2 ACTIVE, sensors, IDLE)")
            self.btn_abort.setText("STOP MISSION")
            self.btn_abort.setToolTip("Send /mission/stop (Empty + Trigger service) to halt mission_state_machine")
        else:
            self.btn_start.setToolTip("Start autonomous mission (requires AUTONOMOUS + READY + arbiter='mission')")
            self.btn_pause.setToolTip("Pause active mission (zeroes drive & holds actuators)")
            self.btn_resume.setToolTip("Resume PAUSED mission (requires AUTONOMOUS + arbiter='mission'; blocked after STOP)")
            self.btn_abort.setText("ABORT")
            self.btn_abort.setToolTip("Abort active or paused mission and release arbiter")
            self.btn_reset.setToolTip("Reset terminal mission state (COMPLETED / FAILED / SAFETY_STOPPED) via /mission/reset")
            self.btn_clear_err.setToolTip("Clear mission error ONLY when underlying safety/watchdog/sensor faults are cleared")
        self._last_btn_enabled.clear()
        self._last_start_tip = ""

    def set_stop_only_mode(self, enabled: bool) -> None:
        """Configure panel for 2027 stop-only mission stacks (only /mission/stop exposed)."""
        self.set_mission_control_mode("stop_only" if bool(enabled) else "full")

    def set_stop_only_ack_note(self, note: str) -> None:
        self._stop_only_ack_note = str(note)

    def _set_btn_enabled(self, key: str, btn: QPushButton, enabled: bool) -> None:
        if self._last_btn_enabled.get(key) != enabled:
            self._last_btn_enabled[key] = enabled
            btn.setEnabled(enabled)

    def update_from_snapshot(
        self,
        snap: TelemetrySnapshot,
        *,
        autonomous_ready: bool = False,
        arbiter_owns_mission: bool = False,
        stop_acks: Optional[Dict[str, str]] = None,
        start_in_flight: bool = False,
        can_clear_error: bool = False,
    ) -> None:
        m = snap.mission
        raw_state = (m.state or "UNAVAILABLE").upper()
        op_state = (m.operational_state or raw_state).upper()
        if raw_state == "UNAVAILABLE":
            op_state = "UNAVAILABLE"

        effective_mode = (
            self._mission_control_mode
            if self._mission_control_mode in ("stop_only", "start_stop")
            else m.mission_control_mode
        )
        start_stop = effective_mode == "start_stop"
        cac2027_mode = effective_mode in ("stop_only", "start_stop")
        can_start_2027 = False
        start_blockers_2027: Tuple[str, ...] = ()
        if start_stop:
            can_start_2027, start_blockers_2027 = evaluate_cac2027_start_preconditions(
                snap, start_in_flight=start_in_flight
            )

        age_suffix = (
            f" · upd {m.last_update_age_sec:.1f}s ago"
            if (m.last_update_age_sec is not None and m.last_update_age_sec < 60.0)
            else f" · upd {m.last_update_age_sec:.0f}s ago"
            if m.last_update_age_sec is not None
            else ""
        )

        # Controller connection badge (honestly distinguishes LIVE / IDLE / WAIT / STALE / MISSING)
        if cac2027_mode:
            if m.status.is_active:
                if raw_state == "START" and m.autonomy_enabled is False:
                    self._ctrl_badge.set_state("CTRL: IDLE", "accent")
                else:
                    self._ctrl_badge.set_state("CTRL: LIVE", "ok")
            elif m.status.value == "STALE":
                self._ctrl_badge.set_state("CTRL: STALE", "warn")
            elif m.controller_present:
                self._ctrl_badge.set_state("CTRL: WAIT", "accent")
            elif not snap.is_mock_session and snap.link.connection_state.value == "CONNECTED":
                self._ctrl_badge.set_state("CTRL: MISSING", "fault")
            else:
                self._ctrl_badge.set_state("CTRL: OFF", "muted")
        else:
            if m.status.is_active:
                self._ctrl_badge.set_state("CTRL: LIVE", "ok")
            elif m.status.value == "STALE":
                self._ctrl_badge.set_state("CTRL: STALE", "warn")
            else:
                self._ctrl_badge.set_state("CTRL: OFF", "muted")

        badge_state = (
            "START (IDLE)"
            if (cac2027_mode and op_state == "START" and m.autonomy_enabled is False)
            else op_state
        )
        tone = STATE_TONES.get(op_state, "muted")
        self._state_badge.set_state(badge_state, tone)

        cycle_txt = f"C{m.cycle}/{m.total_cycles}"
        if cycle_txt != self._last_cycle_txt:
            self._cycle_lbl.setText(cycle_txt)
            self._last_cycle_txt = cycle_txt

        stage_txt = f"Stage: {m.stage or 'STANDBY'}"
        if stage_txt != self._last_stage_txt:
            self._stage_lbl.setText(stage_txt)
            self._last_stage_txt = stage_txt

        prog_val = int(round(max(0.0, min(100.0, m.progress_pct))))
        if prog_val != self._last_progress_val:
            self._progress.setValue(prog_val)
            self._last_progress_val = prog_val

        # Arbiter/Localization + Goal/Nav2 readout
        if cac2027_mode:
            diag = snap.ros_diagnostics
            loc_txt = (
                f"LOC:FIXED({diag.localization_fixes or 0})"
                if diag.localization_initialized is True
                else "LOC:SEARCH"
                if diag.localization_initialized is False
                else "LOC:N/A"
            )
            nav_txt = diag.bt_navigator_state or "N/A"
            self._goal_row.set_value(
                f"{loc_txt} · {nav_txt}",
                "ok" if diag.localization_initialized is True else ("primary" if m.status.is_active else "muted"),
            )
        else:
            arb_src = (snap.ros_diagnostics.arbiter_active_source or "N/A").upper()
            goal_str = m.nav_goal or "None"
            self._goal_row.set_value(
                f"{arb_src} · {goal_str}",
                "ok" if arb_src == "MISSION" else ("primary" if m.status.is_active else "muted"),
            )

        # Loader / Payload-Container + Elapsed time
        el = m.elapsed_sec if m.elapsed_sec is not None else 0.0
        if cac2027_mode:
            bkt_s = f"{m.bucket_l:.2f}L" if m.bucket_l is not None else "--"
            hop_s = f"{m.container_l:.2f}L" if m.container_l is not None else "--"
            self._time_row.set_value(
                f"Bkt:{bkt_s} Hop:{hop_s} · {el:.0f}/{m.budget_sec:.0f}s",
                "ok" if m.status.is_active else "muted",
            )
        else:
            arm = snap.arm
            lift = arm.measured.get("loader_lift_joint")
            bkt = arm.measured.get("loader_bucket_joint")
            gate = arm.measured.get("hopper_gate_joint")
            if arm.status.is_active and lift is not None and bkt is not None and gate is not None:
                ldr_txt = f"L:{lift:+.2f} B:{bkt:+.2f} G:{gate:+.2f}"
            else:
                ldr_txt = "LDR:N/A"
            hb_suffix = " · 0-HB" if m.stationary_heartbeat_active else ""
            self._time_row.set_value(
                f"{ldr_txt} · {el:.1f}s{hb_suffix}",
                "ok" if raw_state == "RUNNING" else "muted",
            )

        # Fault / readiness / STOP ACK summary (strictly dirty-checked!)
        if cac2027_mode and self._stop_only_ack_note:
            fault_txt = self._stop_only_ack_note
            low_note = fault_txt.lower()
            fault_col = (
                PALETTE["fault"]
                if ("unconfirmed" in low_note or "unavailable" in low_note or "rejected" in low_note)
                else PALETTE["warn"]
            )
        elif stop_acks and raw_state in ("SAFETY_STOPPED", "FAILED", "STOPPED") and any(
            v in ("ACK", "SENT", "UNAVAILABLE") for v in stop_acks.values()
        ):
            ack_str = " ".join(f"{k[0].upper()}:{v}" for k, v in stop_acks.items())
            fault_txt = f"STOP [{ack_str}] — {m.fault_reason or 'Stopped'}"
            fault_col = PALETTE["fault"]
        elif m.fault_reason:
            fault_txt = f"Fault: {m.fault_reason}"
            fault_col = PALETTE["fault"]
        elif m.last_action_status and ("reject" in m.last_action_status.lower() or "timed out" in m.last_action_status.lower()):
            fault_txt = m.last_action_status
            fault_col = PALETTE["warn"]
        elif m.readiness_reasons:
            fault_txt = f"Readiness: {m.readiness_reasons[0]}"
            fault_col = PALETTE["warn"]
        elif raw_state == "PAUSED" and not arbiter_owns_mission:
            fault_txt = "PAUSED (arbiter='none') — Click AUTONOMOUS to re-acquire before RESUME"
            fault_col = PALETTE["warn"]
        elif m.status.is_active:
            if cac2027_mode:
                if raw_state == "STOPPED":
                    fault_txt = (
                        f"STOPPED (latched){age_suffix} — cannot start after STOP (restart mission/sim)"
                    )
                    fault_col = PALETTE["fault"]
                elif raw_state == "START" and m.autonomy_enabled is False:
                    if start_stop:
                        if can_start_2027:
                            fault_txt = (
                                f"READY TO START (/mission/start){age_suffix} — all preconditions verified"
                            )
                            fault_col = PALETTE["ok"]
                        else:
                            summary = "; ".join(start_blockers_2027[:2])
                            extra = f" (+{len(start_blockers_2027) - 2} more)" if len(start_blockers_2027) > 2 else ""
                            fault_txt = f"START unavailable: {summary}{extra}"
                            fault_col = PALETTE["warn"]
                    else:
                        fault_txt = (
                            f"autonomy:=false (idling){age_suffix} — launch sim with autonomy:=true to start"
                        )
                        fault_col = PALETTE["accent"]
                else:
                    note_part = f" · {m.note}" if m.note else ""
                    prefix = "ACTIVE (/mission/stop)" if start_stop else "STOP-ONLY (/mission/stop)"
                    fault_txt = f"{prefix} — {op_state}{age_suffix}{note_part}"
                    fault_col = PALETTE["text_secondary"]
            else:
                fault_txt = f"{m.mission_name or 'CAC 2026 Mission'} — {op_state}"
                fault_col = PALETTE["text_secondary"]
        elif cac2027_mode and m.status.value == "STALE":
            fault_txt = f"Mission status STALE{age_suffix} — START blocked; check mission_state_machine"
            fault_col = PALETTE["warn"]
        elif cac2027_mode and m.controller_present:
            fault_txt = (
                "Controller online (/mission_status) — awaiting state publish (START blocked)"
                if start_stop
                else "Controller online (/mission_status) — awaiting state publish (STOP-only)"
            )
            fault_col = PALETTE["accent"]
        else:
            fault_txt = (
                "Mission controller missing (0 publishers on /mission_status)"
                if (cac2027_mode and not snap.is_mock_session and snap.link.connection_state.value == "CONNECTED")
                else "Awaiting /mission_status (START blocked until connected & ready)"
                if start_stop
                else "Awaiting /mission_status (START/PAUSE/RESUME not exposed; STOP-only)"
                if cac2027_mode
                else "Mission controller offline (/mission/status unavailable)"
            )
            fault_col = PALETTE["fault"] if (cac2027_mode and not snap.is_mock_session and snap.link.connection_state.value == "CONNECTED") else PALETTE["text_muted"]

        if fault_txt != self._last_fault_txt:
            self._fault_lbl.setText(fault_txt)
            self._last_fault_txt = fault_txt
        if fault_col != self._last_fault_color:
            self._fault_lbl.setStyleSheet(
                f"color: {fault_col}; font-size: 10px; background: transparent;"
            )
            self._last_fault_color = fault_col

        if cac2027_mode:
            if start_stop:
                self._set_btn_enabled("start", self.btn_start, can_start_2027)
                tip = (
                    "Start autonomous mission via /mission/start (all preconditions verified)"
                    if can_start_2027
                    else "START unavailable: " + "; ".join(start_blockers_2027)
                )
                if tip != self._last_start_tip:
                    self.btn_start.setToolTip(tip)
                    self._last_start_tip = tip
            else:
                # Honestly keep START disabled on stop_only stacks (e.g. physical cac2027_ops)
                self._set_btn_enabled("start", self.btn_start, False)
            # Keep PAUSE / RESUME / RESET / CLR ERR honestly disabled (no upstream services)
            self._set_btn_enabled("pause", self.btn_pause, False)
            self._set_btn_enabled("resume", self.btn_resume, False)
            self._set_btn_enabled("reset", self.btn_reset, False)
            self._set_btn_enabled("clear_err", self.btn_clear_err, False)
            can_stop = (not snap.is_mock_session) and snap.link.connection_state.value == "CONNECTED"
            self._set_btn_enabled("abort", self.btn_abort, can_stop or m.status.is_active)
            return

        in_auto = snap.control_mode == ControlMode.AUTONOMOUS
        is_running = raw_state in ("STARTING", "RUNNING", "RESUMING")
        is_paused = raw_state == "PAUSED"
        is_terminal = raw_state in ("COMPLETED", "FAILED", "SAFETY_STOPPED")

        self._set_btn_enabled(
            "start",
            self.btn_start,
            in_auto and arbiter_owns_mission and autonomous_ready and raw_state == "READY" and not start_in_flight,
        )
        self._set_btn_enabled("pause", self.btn_pause, is_running)
        self._set_btn_enabled("resume", self.btn_resume, in_auto and arbiter_owns_mission and is_paused)
        self._set_btn_enabled("abort", self.btn_abort, is_running or is_paused or raw_state == "PAUSING")
        self._set_btn_enabled("reset", self.btn_reset, is_terminal and m.status.is_active)
        self._set_btn_enabled("clear_err", self.btn_clear_err, can_clear_error)
