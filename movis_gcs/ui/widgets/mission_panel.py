"""Compact Autonomous Mission Monitoring & Control panel for CAC 2026 (Phase 4)."""

from __future__ import annotations

from typing import Dict, Optional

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

from movis_gcs.core.telemetry_models import ControlMode, TelemetrySnapshot
from movis_gcs.ui.components.status_badge import StatusBadge, TelemetryRow
from movis_gcs.ui.design_system import PALETTE


STATE_TONES = {
    "IDLE": "muted",
    "READY": "ok",
    "STARTING": "accent",
    "RUNNING": "ok",
    "PAUSING": "warn",
    "PAUSED": "warn",
    "RESUMING": "accent",
    "ABORTING": "fault",
    "COMPLETED": "ok",
    "FAILED": "fault",
    "SAFETY_STOPPED": "fault",
    "UNAVAILABLE": "muted",
}


class MissionPanel(QFrame):
    """Compact competition mission monitor with START/PAUSE/RESUME/ABORT/RESET controls."""

    start_clicked = Signal()
    pause_clicked = Signal()
    resume_clicked = Signal()
    abort_clicked = Signal()
    reset_clicked = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("SurfacePanel")

        root = QVBoxLayout(self)
        root.setContentsMargins(10, 6, 10, 6)
        root.setSpacing(4)

        # Header row: Title + mission state badge
        hdr = QHBoxLayout()
        hdr.setSpacing(6)
        self._title_lbl = QLabel("AUTONOMOUS MISSION")
        self._title_lbl.setObjectName("SectionTitle")
        self._cycle_lbl = QLabel("C0/2")
        self._cycle_lbl.setObjectName("SectionMeta")
        self._state_badge = StatusBadge("UNAVAILABLE", "muted")
        hdr.addWidget(self._title_lbl)
        hdr.addWidget(self._cycle_lbl)
        hdr.addStretch()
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
        self._progress.setFixedWidth(92)
        prog_row.addWidget(self._stage_lbl, 1)
        prog_row.addWidget(self._progress)
        root.addLayout(prog_row)

        # Goal, Localization & Elapsed rows (compact)
        self._goal_row = TelemetryRow("Goal / Nav", "None · IDLE", compact=True)
        self._time_row = TelemetryRow("Elapsed / HB", "0.0 s · IDLE", compact=True)
        root.addWidget(self._goal_row)
        root.addWidget(self._time_row)

        # Fault / Readiness / STOP ACK note
        self._fault_lbl = QLabel("Awaiting /mission/status")
        self._fault_lbl.setObjectName("SectionMeta")
        self._fault_lbl.setWordWrap(True)
        root.addWidget(self._fault_lbl)

        # Control buttons: START, PAUSE, RESUME, ABORT, RESET
        btn_row = QHBoxLayout()
        btn_row.setSpacing(4)

        def _make_btn(text: str, obj_name: str = "") -> QPushButton:
            b = QPushButton(text)
            if obj_name:
                b.setObjectName(obj_name)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.setFixedHeight(23)
            return b

        self.btn_start = _make_btn("START", "RearmButton")
        self.btn_pause = _make_btn("PAUSE")
        self.btn_resume = _make_btn("RESUME")
        self.btn_abort = _make_btn("ABORT", "SoftwareStopButton")
        self.btn_reset = _make_btn("RESET")

        self.btn_start.clicked.connect(self.start_clicked.emit)
        self.btn_pause.clicked.connect(self.pause_clicked.emit)
        self.btn_resume.clicked.connect(self.resume_clicked.emit)
        self.btn_abort.clicked.connect(self.abort_clicked.emit)
        self.btn_reset.clicked.connect(self.reset_clicked.emit)

        for b in (self.btn_start, self.btn_pause, self.btn_resume, self.btn_abort, self.btn_reset):
            b.setEnabled(False)
            btn_row.addWidget(b)
        root.addLayout(btn_row)

    def update_from_snapshot(
        self,
        snap: TelemetrySnapshot,
        *,
        autonomous_ready: bool = False,
        arbiter_owns_mission: bool = False,
        stop_acks: Optional[Dict[str, str]] = None,
    ) -> None:
        m = snap.mission
        state = (m.state or "UNAVAILABLE").upper()
        tone = STATE_TONES.get(state, "muted")
        self._state_badge.set_state(state, tone)
        self._cycle_lbl.setText(f"C{m.cycle}/{m.total_cycles}")
        self._stage_lbl.setText(f"Stage: {m.stage or 'STANDBY'}")
        self._progress.setValue(int(round(max(0.0, min(100.0, m.progress_pct)))))

        odom = snap.odometry
        loc_txt = (
            f"({odom.x_m:+.2f},{odom.y_m:+.2f})"
            if (odom.status.is_active and odom.x_m is not None and odom.y_m is not None)
            else "N/A"
        )
        self._goal_row.set_value(f"{m.nav_goal} · {loc_txt}", "primary" if m.status.is_active else "muted")

        el = m.elapsed_sec if m.elapsed_sec is not None else 0.0
        hb_txt = "ZERO-HB" if m.stationary_heartbeat_active else m.nav_state
        self._time_row.set_value(f"{el:.1f} s · {hb_txt}", "ok" if state == "RUNNING" else "muted")

        # Fault / readiness / STOP ACK summary
        if stop_acks and state in ("SAFETY_STOPPED", "FAILED") and any(v in ("ACK", "SENT") for v in stop_acks.values()):
            ack_str = " ".join(f"{k[0].upper()}:{v}" for k, v in stop_acks.items())
            self._fault_lbl.setText(f"STOP ACK [{ack_str}] — {m.fault_reason or 'Stopped'}")
            self._fault_lbl.setStyleSheet(f"color: {PALETTE['fault']}; font-size: 10px; background: transparent;")
        elif m.fault_reason:
            self._fault_lbl.setText(f"Fault: {m.fault_reason}")
            self._fault_lbl.setStyleSheet(f"color: {PALETTE['fault']}; font-size: 10px; background: transparent;")
        elif m.readiness_reasons:
            self._fault_lbl.setText(f"Readiness: {m.readiness_reasons[0]}")
            self._fault_lbl.setStyleSheet(f"color: {PALETTE['warn']}; font-size: 10px; background: transparent;")
        elif m.status.is_active:
            self._fault_lbl.setText(f"{m.mission_name or 'CAC 2026 Mission'} — Ready")
            self._fault_lbl.setStyleSheet(f"color: {PALETTE['text_secondary']}; font-size: 10px; background: transparent;")
        else:
            self._fault_lbl.setText("Mission controller offline (/mission/status unavailable)")
            self._fault_lbl.setStyleSheet(f"color: {PALETTE['text_muted']}; font-size: 10px; background: transparent;")

        in_auto = snap.control_mode == ControlMode.AUTONOMOUS
        is_running = state in ("STARTING", "RUNNING", "RESUMING")
        is_paused = state == "PAUSED"
        is_terminal = state in ("COMPLETED", "FAILED", "SAFETY_STOPPED")

        self.btn_start.setEnabled(in_auto and arbiter_owns_mission and autonomous_ready and state == "READY")
        self.btn_pause.setEnabled(is_running)
        self.btn_resume.setEnabled(in_auto and arbiter_owns_mission and is_paused)
        self.btn_abort.setEnabled(is_running or is_paused or state == "PAUSING")
        self.btn_reset.setEnabled(is_terminal and m.status.is_active)
