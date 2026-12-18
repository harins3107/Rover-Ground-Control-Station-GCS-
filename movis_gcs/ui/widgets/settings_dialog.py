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
    competition_no_video_toggled = Signal(bool)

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
        self._ros_target_transport = "ros2_sim"
        self.btn_mode_mock.clicked.connect(lambda: self.transport_mode_requested.emit("mock"))
        self.btn_mode_ros.clicked.connect(lambda: self.transport_mode_requested.emit(self._ros_target_transport))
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

        self.chk_no_video = QCheckBox("Competition No-Video Mode (Disable /camera/image for Scored Runs)")
        self.chk_no_video.setToolTip(
            "Unsubscribes /camera/image in ROS 2 to comply with competition rules prohibiting video streaming during scored runs."
        )
        self.chk_no_video.toggled.connect(self.competition_no_video_toggled.emit)
        ll.addWidget(self.chk_no_video)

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
        self._bt_row = TelemetryRow("BT Navigator / Arbiter", "N/A", compact=True)
        self._cm_row = TelemetryRow("Collision / Watchdog", "N/A", compact=True)
        self._map_perf_row = TelemetryRow("Map / Perf", "N/A", compact=True)
        self._mission_row = TelemetryRow("Mission State", "N/A", compact=True)
        self._faults_row = TelemetryRow("Active Faults", "None", compact=True)
        self._verif_badge = StatusBadge("UNVERIFIED", "warn")

        for row in (
            self._profile_row,
            self._drive_topic_row,
            self._sim_time_row,
            self._bt_row,
            self._cm_row,
            self._map_perf_row,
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
        self._last_advisory_txt: str = ""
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
        phys_ros_allowed = "ros2_physical" in cfg.allowed_transports
        ros_allowed = ("ros2_sim" in cfg.allowed_transports) or phys_ros_allowed
        self._ros_target_transport = "ros2_physical" if phys_ros_allowed else "ros2_sim"
        self.btn_mode_ros.setText("ROS 2 Physical Live" if phys_ros_allowed else "ROS 2 Sim Live")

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
        elif phys_ros_allowed and is_mock:
            if cfg.profile_name == "cac2027_ops":
                self._transport_note.setText(
                    "CAC 2027 Physical Ops using Offline Mock. Click 'ROS 2 Physical Live' to connect "
                    "to origin/dev cac_rover (velocity_gate, esp32_bridge, Nav2, STOP-only mission monitor)."
                )
            else:
                self._transport_note.setText(
                    "Physical Manual profile using Offline Mock. Click 'ROS 2 Physical Live' to connect "
                    "to Jetson velocity_gate (/teleop/cmd_vel) + esp32_bridge (actuators & autonomy disabled)."
                )
        elif phys_ros_allowed and not is_mock:
            if cfg.profile_name == "cac2027_ops":
                self._transport_note.setText(
                    "Connected to ROS 2 Jazzy CAC 2027 Physical Ops (origin/dev cac_rover). "
                    "Mission control is STOP-only (/mission/stop); toggle No-Video for scored runs."
                )
            else:
                self._transport_note.setText(
                    "Connected to ROS 2 Jazzy Physical Manual transport (Jetson velocity_gate -> esp32_bridge). "
                    "Zero local serial ports, zero actuators, zero autonomy."
                )
        elif is_mock:
            if cfg.profile_name == "cac2027_sim":
                self._transport_note.setText(
                    "CAC 2027 Nav Sim profile using Offline Mock. Click 'ROS 2 Sim Live' to connect "
                    "to origin/navigation_simulation (Gazebo Harmonic + Nav2 + 2027 2D arena, START + STOP mission)."
                )
            elif cfg.ros_simulation and cfg.ros_simulation.read_only_mode:
                self._transport_note.setText(
                    "CAC 2026 profile using Offline Mock. Click 'ROS 2 Sim Live' for strictly "
                    "read-only observation of cac_sim_jazzy (zero drive/arm publishers)."
                )
            elif cfg.ros_simulation and cfg.ros_simulation.mission_control_enabled:
                self._transport_note.setText(
                    "CAC 2026 Full Ops profile using Offline Mock. Click 'ROS 2 Sim Live' for unified "
                    "MONITOR + MANUAL + AUTONOMOUS + 3-DOF Loader control through drive_arbiter & Gazebo watchdog."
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
            if cfg.profile_name == "cac2027_sim":
                self._transport_note.setText(
                    "Connected to ROS 2 Jazzy CAC 2027 Nav Sim (origin/navigation_simulation). "
                    "Drive via /cmd_vel_nav -> velocity_smoother -> collision_monitor; validated mission START + STOP."
                )
            elif cfg.ros_simulation and cfg.ros_simulation.read_only_mode:
                self._transport_note.setText(
                    "Connected to ROS 2 Jazzy in READ-ONLY observation mode (Phase 2A). "
                    "Drive, actuator, and mission publishing are disabled."
                )
            elif cfg.ros_simulation and cfg.ros_simulation.mission_control_enabled:
                self._transport_note.setText(
                    "Connected to ROS 2 Jazzy in CAC 2026 Full Ops mode: exclusive drive_arbiter "
                    "(/teleop/cmd_vel or /mission/cmd_vel -> /cmd_vel) + 3-DOF ramped loader control."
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
        elif cfg.ros_physical is not None:
            self._drive_topic_row.set_value(cfg.ros_physical.drive_cmd_topic, "accent")
        else:
            topic = cfg.ros_simulation.drive_cmd_topic if cfg.ros_simulation else cfg.topics.teleop_cmd_vel
            self._drive_topic_row.set_value(topic, "accent")
        verified = cfg.verification.as_built_verified and cfg.verification.firmware_verified
        self._verif_badge.set_state(
            "SIM REFERENCE" if verified else "UNVERIFIED HARDWARE",
            "ok" if verified else "warn",
        )

    def set_no_video_checked(self, enabled: bool) -> None:
        self.chk_no_video.blockSignals(True)
        self.chk_no_video.setChecked(bool(enabled))
        self.chk_no_video.blockSignals(False)

    def update_from_snapshot(self, snap: TelemetrySnapshot) -> None:
        if not self.isVisible():
            return

        diag = snap.ros_diagnostics
        if diag.status == DataStatus.SIMULATION_LIVE and diag.sim_time_sec is not None:
            self._sim_time_row.set_value(f"{diag.sim_time_sec:.1f} s [SIM]", "ok")
        else:
            self._sim_time_row.set_value("N/A", "muted")

        if diag.arbiter_mode:
            src = (diag.arbiter_active_source or "N/A").upper()
            arb_ok = "OK" if diag.arbiter_status_ok else ("TRIP" if diag.arbiter_watchdog_tripped else "OFFLINE")
            self._bt_row.set_value(f"Arbiter: {src} ({arb_ok})", "ok" if diag.arbiter_status_ok else "fault")
            gz_ok = "TRIP" if (diag.gz_watchdog_tripped or diag.gz_watchdog_require_zero) else ("OK" if diag.gz_watchdog_ok else "N/A")
            self._cm_row.set_value(f"Gazebo Watchdog: {gz_ok}", "ok" if gz_ok == "OK" else "fault" if gz_ok == "TRIP" else "muted")
        else:
            self._bt_row.set_value(diag.bt_navigator_state or "N/A", "primary" if diag.status.is_active else "muted")
            cm_txt = (
                f"{diag.collision_monitor_action} ({diag.collision_monitor_polygon})"
                if diag.collision_monitor_action not in ("N/A", "")
                else "N/A"
            )
            cm_tone = "warn" if "STOP" in cm_txt.upper() or "SLOW" in cm_txt.upper() else "primary"
            self._cm_row.set_value(cm_txt, cm_tone if diag.status.is_active else "muted")

        map_str = diag.map_summary or "No /map"
        cb_str = f"cb<{diag.ros_callback_max_ms:.1f}ms" if diag.ros_callback_max_ms is not None else "cb:N/A"
        self._map_perf_row.set_value(
            f"{map_str} · {cb_str} · drop:{diag.camera_dropped_frames}",
            "primary" if diag.status.is_active else "muted",
        )

        m_state = snap.mission.operational_state or snap.mission.state or "UNAVAILABLE"
        m_tone = "fault" if m_state in ("FAILED", "SAFETY_STOPPED") else "ok" if snap.mission.status.is_active else "muted"
        self._mission_row.set_value(m_state, m_tone)

        if snap.active_faults:
            self._faults_row.set_value("; ".join(snap.active_faults[:2]), "fault")
        else:
            self._faults_row.set_value("None", "ok")

        adv = diag.advisory or ""
        if adv != self._last_advisory_txt:
            self._advisory_lbl.setText(adv)
            self._last_advisory_txt = adv

        # Refresh event log only when logger sequence advances
        seq = self._logger.sequence
        if seq != self._last_event_count:
            self._last_event_count = seq
            records = self._logger.records()[-120:]
            lines = [f"[{r.timestamp}] [{r.level}] [{r.source}] {r.message}" for r in records]
            self._log_edit.setPlainText("\n".join(lines))
            sb = self._log_edit.verticalScrollBar()
            sb.setValue(sb.maximum())
