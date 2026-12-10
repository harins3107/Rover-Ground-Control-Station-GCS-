"""Lightweight on-demand Settings & Diagnostics dialog (zero idle cost while closed)."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from movis_gcs.core.config_schema import GcsConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import DataStatus, TelemetrySnapshot
from movis_gcs.ui.components.status_badge import SectionHeader, StatusBadge, TelemetryRow
from movis_gcs.ui.design_system import PALETTE


class SettingsDialog(QDialog):
    """On-demand secondary dialog for transport backend, mock fault injection, ROS 2 health, and event log."""

    transport_mode_requested = Signal(str)
    connect_clicked = Signal()
    disconnect_clicked = Signal()
    mock_conn_loss_clicked = Signal()
    mock_rc_override_toggled = Signal(bool)
    mock_power_loss_toggled = Signal(bool)
    mock_encoders_toggled = Signal(bool)
    mock_imu_toggled = Signal(bool)
    mock_freeze_toggled = Signal(bool)

    def __init__(
        self,
        config: GcsConfig,
        logger: EventLogger,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("MOVIS GCS — Settings & Diagnostics")
        self.resize(780, 500)
        self._logger = logger
        self._last_event_count = -1

        root = QVBoxLayout(self)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)

        top_row = QHBoxLayout()
        top_row.setSpacing(10)

        # ---- Left: Transport Backend & Mock Fault Injection ----
        left_panel = QFrame()
        left_panel.setObjectName("SurfacePanel")
        ll = QVBoxLayout(left_panel)
        ll.setContentsMargins(10, 8, 10, 8)
        ll.setSpacing(6)

        ll.addWidget(SectionHeader("Transport Backend", "MOCK / ROS 2 SIM"))
        self._transport_note = QLabel("")
        self._transport_note.setObjectName("MutedLabel")
        self._transport_note.setWordWrap(True)
        ll.addWidget(self._transport_note)

        tr_row = QHBoxLayout()
        self.btn_mode_mock = QPushButton("Offline Mock")
        self.btn_mode_mock.setObjectName("ModeButton")
        self.btn_mode_ros = QPushButton("ROS 2 Sim Live")
        self.btn_mode_ros.setObjectName("ModeButton")
        self.btn_mode_mock.clicked.connect(lambda: self.transport_mode_requested.emit("mock"))
        self.btn_mode_ros.clicked.connect(lambda: self.transport_mode_requested.emit("ros2_sim"))
        tr_row.addWidget(self.btn_mode_mock)
        tr_row.addWidget(self.btn_mode_ros)
        ll.addLayout(tr_row)

        conn_row = QHBoxLayout()
        self.btn_connect = QPushButton("Connect")
        self.btn_disconnect = QPushButton("Disconnect")
        self.btn_conn_loss = QPushButton("Inject Link Loss")
        self.btn_connect.clicked.connect(self.connect_clicked.emit)
        self.btn_disconnect.clicked.connect(self.disconnect_clicked.emit)
        self.btn_conn_loss.clicked.connect(self.mock_conn_loss_clicked.emit)
        conn_row.addWidget(self.btn_connect)
        conn_row.addWidget(self.btn_disconnect)
        conn_row.addWidget(self.btn_conn_loss)
        ll.addLayout(conn_row)

        sep = QFrame()
        sep.setObjectName("HairlineH")
        ll.addWidget(sep)

        ll.addWidget(SectionHeader("Mock Fault Injection", "OFFLINE MOCK ONLY"))
        self.chk_rc = QCheckBox("Simulate FlySky RC Override (CH5 = 1900)")
        self.chk_power = QCheckBox("Simulate 12V Power Rail Loss")
        self.chk_encoders = QCheckBox("Simulate Encoder Telemetry Available")
        self.chk_imu = QCheckBox("Simulate IMU Telemetry Available")
        self.chk_freeze = QCheckBox("Freeze Mock Updates (Test STALE)")
        self.chk_rc.toggled.connect(self.mock_rc_override_toggled.emit)
        self.chk_power.toggled.connect(self.mock_power_loss_toggled.emit)
        self.chk_encoders.toggled.connect(self.mock_encoders_toggled.emit)
        self.chk_imu.toggled.connect(self.mock_imu_toggled.emit)
        self.chk_freeze.toggled.connect(self.mock_freeze_toggled.emit)
        for chk in (self.chk_rc, self.chk_power, self.chk_encoders, self.chk_imu, self.chk_freeze):
            ll.addWidget(chk)

        ll.addStretch()
        top_row.addWidget(left_panel, 1)

        # ---- Right: ROS 2 & System Diagnostics ----
        right_panel = QFrame()
        right_panel.setObjectName("SurfacePanel")
        rl = QVBoxLayout(right_panel)
        rl.setContentsMargins(10, 8, 10, 8)
        rl.setSpacing(4)

        rl.addWidget(SectionHeader("ROS 2 & Profile Diagnostics", "READ-ONLY"))
        self._profile_row = TelemetryRow("Active Profile", "N/A", compact=True)
        self._drive_topic_row = TelemetryRow("Drive Topic", "N/A", compact=True)
        self._sim_time_row = TelemetryRow("Sim Clock", "N/A", compact=True)
        self._bt_row = TelemetryRow("BT Navigator", "N/A", compact=True)
        self._cm_row = TelemetryRow("Collision Monitor", "N/A", compact=True)
        self._mission_row = TelemetryRow("Mission State", "N/A", compact=True)
        self._faults_row = TelemetryRow("Active Faults", "None", compact=True)
        self._verif_badge = StatusBadge("UNVERIFIED", "warn")

        for row in (
            self._profile_row,
            self._drive_topic_row,
            self._sim_time_row,
            self._bt_row,
            self._cm_row,
            self._mission_row,
            self._faults_row,
        ):
            rl.addWidget(row)

        vrow = QHBoxLayout()
        vlbl = QLabel("Hardware Verification")
        vlbl.setObjectName("MutedLabel")
        vrow.addWidget(vlbl)
        vrow.addStretch()
        vrow.addWidget(self._verif_badge)
        rl.addLayout(vrow)

        self._advisory_lbl = QLabel("")
        self._advisory_lbl.setWordWrap(True)
        self._advisory_lbl.setStyleSheet(f"color: {PALETTE['warn']}; font-size: 10px; background: transparent;")
        rl.addWidget(self._advisory_lbl)
        rl.addStretch()
        top_row.addWidget(right_panel, 1)

        root.addLayout(top_row, 1)

        # ---- Bottom: Event Log (only populated while dialog is visible) ----
        log_panel = QFrame()
        log_panel.setObjectName("SurfacePanel")
        log_l = QVBoxLayout(log_panel)
        log_l.setContentsMargins(10, 8, 10, 8)
        log_l.setSpacing(4)
        log_l.addWidget(SectionHeader("Event Log", "LATEST 120 EVENTS"))
        self._log_edit = QPlainTextEdit()
        self._log_edit.setReadOnly(True)
        self._log_edit.setMaximumBlockCount(120)
        log_l.addWidget(self._log_edit)
        root.addWidget(log_panel, 1)

        # Close button
        footer = QHBoxLayout()
        footer.addStretch()
        close_btn = QPushButton("Close")
        close_btn.clicked.connect(self.hide)
        footer.addWidget(close_btn)
        root.addLayout(footer)

        self.apply_config(config)

    def apply_config(self, cfg: GcsConfig) -> None:
        is_mock = cfg.transport_mode == "mock"
        ros_allowed = "ros2_sim" in cfg.allowed_transports

        self.btn_mode_ros.setEnabled(ros_allowed)
        self.btn_mode_mock.setProperty("active", "true" if is_mock else "false")
        self.btn_mode_ros.setProperty("active", "true" if not is_mock else "false")
        for b in (self.btn_mode_mock, self.btn_mode_ros):
            b.style().unpolish(b)
            b.style().polish(b)

        if not ros_allowed:
            if cfg.profile_name == "physical":
                self._transport_note.setText(
                    "Physical rover profile is locked to Offline MockTransport "
                    "(no hardware, serial, or Jetson connections)."
                )
            else:
                self._transport_note.setText(
                    f"Profile '{cfg.profile_name}' is in Phase 1 offline/mock mode "
                    "(live ROS 2 transport and command watchdog are deferred to Phase 2)."
                )
        elif is_mock:
            if cfg.ros_simulation and cfg.ros_simulation.read_only_mode:
                self._transport_note.setText(
                    "CAC 2026 profile using Offline Mock. Click 'ROS 2 Sim Live' for strictly "
                    "read-only observation of /home/lenovo/cac_sim_jazzy (zero drive/arm publishers)."
                )
            elif cfg.ros_simulation and cfg.ros_simulation.arbiter_mode:
                self._transport_note.setText(
                    "CAC 2026 Manual Drive profile using Offline Mock. Click 'ROS 2 Sim Live' to drive "
                    "through /teleop/cmd_vel -> drive_arbiter (300 ms) -> Gazebo CmdVelWatchdog (400 ms)."
                )
            else:
                self._transport_note.setText(
                    "Simulation profile using Offline Mock. Click 'ROS 2 Sim Live' to connect to Gazebo "
                    "via /cmd_vel_nav -> velocity_smoother -> collision_monitor."
                )
        else:
            if cfg.ros_simulation and cfg.ros_simulation.read_only_mode:
                self._transport_note.setText(
                    "Connected to ROS 2 Jazzy in READ-ONLY observation mode (Phase 2A). "
                    "Drive, actuator, and mission publishing are disabled."
                )
            elif cfg.ros_simulation and cfg.ros_simulation.arbiter_mode:
                self._transport_note.setText(
                    "Connected to ROS 2 Jazzy in CAC 2026 Safe Manual mode (Phase 3): "
                    "/teleop/cmd_vel -> drive_arbiter -> Gazebo watchdog. Actuators & autonomy remain disabled."
                )
            else:
                self._transport_note.setText(
                    "Connected to ROS 2 Jazzy Simulation transport (dedicated QThread). "
                    "Mock fault toggles are disabled while live ROS 2 is active."
                )

        self.btn_conn_loss.setEnabled(is_mock)
        for chk in (self.chk_rc, self.chk_power, self.chk_encoders, self.chk_imu, self.chk_freeze):
            chk.setEnabled(is_mock)

        for chk in (self.chk_rc, self.chk_power, self.chk_freeze):
            chk.blockSignals(True)
            chk.setChecked(False)
            chk.blockSignals(False)
        self.chk_encoders.blockSignals(True)
        self.chk_encoders.setChecked(cfg.drive.encoder_feedback_expected)
        self.chk_encoders.blockSignals(False)
        self.chk_imu.blockSignals(True)
        self.chk_imu.setChecked(True)
        self.chk_imu.blockSignals(False)

        self._profile_row.set_value(f"{cfg.profile_name.upper()} ({cfg.arm.kind})", "primary")
        if cfg.ros_simulation and cfg.ros_simulation.read_only_mode:
            self._drive_topic_row.set_value("DISABLED (READ-ONLY)", "warn")
        else:
            topic = cfg.ros_simulation.drive_cmd_topic if cfg.ros_simulation else cfg.topics.teleop_cmd_vel
            self._drive_topic_row.set_value(topic, "accent")
        verified = cfg.verification.as_built_verified and cfg.verification.firmware_verified
        self._verif_badge.set_state(
            "SIM REFERENCE" if verified else "UNVERIFIED HARDWARE",
            "ok" if verified else "warn",
        )

    def update_from_snapshot(self, snap: TelemetrySnapshot) -> None:
        if not self.isVisible():
            return

        diag = snap.ros_diagnostics
        if diag.status == DataStatus.SIMULATION_LIVE and diag.sim_time_sec is not None:
            self._sim_time_row.set_value(f"{diag.sim_time_sec:.1f} s [SIM]", "ok")
        else:
            self._sim_time_row.set_value("N/A", "muted")

        self._bt_row.set_value(diag.bt_navigator_state or "N/A", "primary" if diag.status.is_active else "muted")
        cm_txt = (
            f"{diag.collision_monitor_action} ({diag.collision_monitor_polygon})"
            if diag.collision_monitor_action not in ("N/A", "")
            else "N/A"
        )
        cm_tone = "warn" if "STOP" in cm_txt.upper() or "SLOW" in cm_txt.upper() else "primary"
        self._cm_row.set_value(cm_txt, cm_tone if diag.status.is_active else "muted")

        m_state = snap.mission.state or "UNAVAILABLE"
        m_tone = "fault" if m_state == "FAILED" else "ok" if snap.mission.status.is_active else "muted"
        self._mission_row.set_value(m_state, m_tone)

        if snap.active_faults:
            self._faults_row.set_value("; ".join(snap.active_faults[:2]), "fault")
        else:
            self._faults_row.set_value("None", "ok")

        self._advisory_lbl.setText(diag.advisory or "")

        # Refresh event log only when logger sequence advances
        seq = self._logger.sequence
        if seq != self._last_event_count:
            self._last_event_count = seq
            records = self._logger.records()[-120:]
            lines = [f"[{r.timestamp}] [{r.level}] [{r.source}] {r.message}" for r in records]
            self._log_edit.setPlainText("\n".join(lines))
            sb = self._log_edit.verticalScrollBar()
            sb.setValue(sb.maximum())
