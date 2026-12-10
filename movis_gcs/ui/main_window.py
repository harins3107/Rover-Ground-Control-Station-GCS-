"""Single-page Jetson-optimized MainWindow coordinating ROS 2 / Mock transport, safety, and UI."""

from __future__ import annotations

from typing import Dict, Optional

from PySide6.QtCore import QEvent, QObject, Qt, QTimer
from PySide6.QtGui import QCloseEvent, QKeyEvent
from PySide6.QtWidgets import QApplication, QHBoxLayout, QMainWindow, QVBoxLayout, QWidget

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.comms.mock_transport import MockTransport
from movis_gcs.controllers.arm_base import ArmControllerInterface
from movis_gcs.controllers.arm_physical_2servo import PhysicalTwoServoController
from movis_gcs.controllers.arm_sim_5dof import SimFiveActuatorController
from movis_gcs.controllers.cac_actuator_controller import CacActuatorController
from movis_gcs.controllers.cac_manual_controller import CacManualController
from movis_gcs.controllers.cac_mission_controller import CacMissionController
from movis_gcs.controllers.control_mode_manager import ControlModeManager
from movis_gcs.controllers.drive_controller import DriveController
from movis_gcs.core.config_loader import load_config
from movis_gcs.core.config_schema import (
    GcsConfig,
    PhysicalTwoServoArmConfig,
    SimFiveActuatorArmConfig,
    SimThreeActuatorLoaderConfig,
)
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import ConnectionState, ControlMode, SafetyState
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager
from movis_gcs.ui.components.top_status_bar import TopStatusBar
from movis_gcs.ui.design_system import build_stylesheet
from movis_gcs.ui.widgets.actuator_panel import ActuatorPanel
from movis_gcs.ui.widgets.drive_panel import DrivePanel
from movis_gcs.ui.widgets.mission_panel import MissionPanel
from movis_gcs.ui.widgets.settings_dialog import SettingsDialog
from movis_gcs.ui.widgets.telemetry_panel import TelemetryPanel
from movis_gcs.ui.widgets.vision_panel import VisionPanel

KEY_TO_DIRECTION: Dict[Qt.Key, str] = {
    Qt.Key.Key_W: "forward",
    Qt.Key.Key_Up: "forward",
    Qt.Key.Key_S: "reverse",
    Qt.Key.Key_Down: "reverse",
    Qt.Key.Key_A: "left",
    Qt.Key.Key_Left: "left",
    Qt.Key.Key_D: "right",
    Qt.Key.Key_Right: "right",
}


class _Phase1ReadOnlyLoaderController(ArmControllerInterface):
    """Phase 1 read-only stub for CAC 2026 3-DOF loader (never transmits actuator commands)."""

    def __init__(self, config: SimThreeActuatorLoaderConfig) -> None:
        self._cfg = config
        self._targets = {name: float(spec.home_val) for name, spec in config.actuators.items()}

    @property
    def kind(self) -> str:
        return self._cfg.kind

    @property
    def has_position_feedback(self) -> bool:
        return self._cfg.has_position_feedback

    @property
    def mechanisms_enabled(self) -> bool:
        return False

    def current_targets(self) -> Dict[str, float]:
        return dict(self._targets)

    def command_actuator(self, name: str, value: float) -> tuple[bool, str]:
        _ = (name, value)
        return False, "CAC 2026 actuator commands are deferred to Phase 2 (requires ramped controller)"

    def command_neutral_or_home(self) -> tuple[bool, str]:
        return False, "CAC 2026 actuator homing is deferred to Phase 2 (requires ramped controller)"

    def trigger_mechanism_action(self, action: str) -> tuple[bool, str]:
        return False, f"Action '{action}' unavailable: deferred to Phase 2"


class MainWindow(QMainWindow):
    """Minimal, single-page MOVIS Rover Ground Control Station optimized for Jetson Orin Nano."""

    def __init__(
        self,
        profile: str = "physical",
        transport: str = "mock",
        enable_file_logging: bool = True,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._enable_file_logging = enable_file_logging
        self.resize(1280, 720)
        self.setMinimumSize(1024, 640)
        self.setStyleSheet(build_stylesheet())

        # Core subsystems (preserved Milestone 1 & Milestone 2 architecture)
        self.config: GcsConfig = load_config(
            profile=profile,
            enforce_offline_milestone1=False,
            transport_override=transport,
        )
        self.logger = EventLogger(self.config.logging, enable_file=enable_file_logging)
        self.store: TelemetryStore
        self.transport: TransportInterface
        self.safety: SafetyManager
        self.mode_manager: ControlModeManager
        self.cac_manual: Optional[CacManualController] = None
        self.cac_actuators: Optional[CacActuatorController] = None
        self.cac_mission: Optional[CacMissionController] = None
        self.drive: DriveController | CacManualController
        self.arm: ArmControllerInterface
        self._build_backend(self.config)
        self._update_window_title()

        # ---- Single-Page Dashboard Shell ----
        central = QWidget()
        self.setCentralWidget(central)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        self.top_bar = TopStatusBar(self.config.profile_name)
        self.top_bar.set_read_only(self.safety.is_read_only)
        self.top_bar.set_arbiter_mode(self.cac_manual is not None)
        self.top_bar.software_stop_clicked.connect(self._on_software_stop)
        self.top_bar.rearm_clicked.connect(self._on_rearm)
        self.top_bar.profile_changed.connect(self.switch_profile)
        self.top_bar.settings_clicked.connect(self.open_settings_dialog)
        outer.addWidget(self.top_bar)

        # Main 2-column body (Left: Single Switchable Viewport 59% | Right: Controls + Mission + Telemetry + Actuators 41%)
        body = QHBoxLayout()
        body.setContentsMargins(8, 8, 8, 8)
        body.setSpacing(8)

        self.vision_panel = VisionPanel(self.config)
        body.addWidget(self.vision_panel, 59)

        right_col = QVBoxLayout()
        right_col.setContentsMargins(0, 0, 0, 0)
        right_col.setSpacing(6)

        self.drive_panel = DrivePanel(self.config)
        self.drive_panel.set_control_capabilities(
            read_only=self.safety.is_read_only,
            arbiter_mode=self.cac_manual is not None,
            allow_autonomous=self.safety.allow_autonomous,
        )
        self.mission_panel = MissionPanel()
        self.mission_panel.setVisible(self.cac_mission is not None)
        self.telemetry_panel = TelemetryPanel()
        self.actuator_panel = ActuatorPanel(
            self.config.arm,
            loader_read_only=not self.safety.allow_actuator_commands,
        )

        right_col.addWidget(self.drive_panel)
        right_col.addWidget(self.mission_panel)
        right_col.addWidget(self.telemetry_panel)
        right_col.addWidget(self.actuator_panel)
        right_col.addStretch(1)

        body.addLayout(right_col, 41)
        outer.addLayout(body, 1)

        # Lazy secondary settings/diagnostics dialog (zero idle cost when unused)
        self._settings_dialog: Optional[SettingsDialog] = None

        self._wire_signals()

        # Global event filter for hold-to-move keys, Space/Esc STOP, and focus-loss zeroing
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

        # Decoupled refresh timers for low Jetson CPU overhead:
        # 1. Control & safety loop: 20 Hz (50 ms) — keeps deadman & STOP instantaneous
        self._tick_dt = 1.0 / max(5.0, self.config.application.ui_refresh_hz)
        self._ui_timer = QTimer(self)
        self._ui_timer.setInterval(int(round(self._tick_dt * 1000)))
        self._ui_timer.timeout.connect(self._on_tick)
        self._ui_timer.start()

        # 2. Vision (Camera + Arena Map): 10 Hz (100 ms) — sequence & dirty-flag gated
        self._vision_timer = QTimer(self)
        self._vision_timer.setInterval(100)
        self._vision_timer.timeout.connect(self._on_vision_tick)
        self._vision_timer.start()

        # 3. Telemetry & Actuators: ~6.7 Hz (150 ms) — numeric readouts don't need 20 Hz
        self._telemetry_timer = QTimer(self)
        self._telemetry_timer.setInterval(150)
        self._telemetry_timer.timeout.connect(self._on_telemetry_tick)
        self._telemetry_timer.start()

        # Immediate initial refresh
        self._refresh_all()

    # ------------------------------------------------------- backend lifecycle

    def _update_window_title(self) -> None:
        if self.config.transport_mode == "ros2_sim":
            self.setWindowTitle("MOVIS Ground Control Station — ROS 2 Simulation")
        else:
            self.setWindowTitle("MOVIS Ground Control Station — Offline · Mock Data")

    def _build_backend(self, cfg: GcsConfig) -> None:
        is_mock = cfg.transport_mode == "mock"
        self.store = TelemetryStore(
            arm_kind=cfg.arm.kind,
            is_mock_session=is_mock,
            stale_timeout_sec=cfg.safety.telemetry_stale_sec,
        )
        if is_mock:
            self.transport = MockTransport(cfg, self.store, self.logger)
        elif cfg.transport_mode == "ros2_sim":
            from movis_gcs.comms.ros_transport import RosTransport

            self.transport = RosTransport(cfg, self.store, self.logger)
        else:
            raise ValueError(f"Unsupported transport_mode: {cfg.transport_mode!r}")

        read_only = bool(cfg.ros_simulation and cfg.ros_simulation.read_only_mode)
        arbiter_mode = bool(cfg.ros_simulation and cfg.ros_simulation.arbiter_mode and not read_only)
        allow_autonomous = (
            bool(cfg.ros_simulation.allow_autonomous_mode)
            if cfg.ros_simulation is not None
            else True
        )
        allow_actuator_commands = (
            bool(cfg.ros_simulation.allow_actuator_commands)
            if cfg.ros_simulation is not None
            else True
        )
        mission_ctrl_enabled = bool(
            cfg.ros_simulation and cfg.ros_simulation.mission_control_enabled and not read_only
        )

        self.safety = SafetyManager(
            self.transport,
            self.store,
            self.logger,
            read_only=read_only,
            allow_autonomous=allow_autonomous,
            allow_actuator_commands=allow_actuator_commands,
        )
        self.mode_manager = ControlModeManager(self.safety)
        self.cac_actuators = None
        self.cac_mission = None

        if arbiter_mode and cfg.ros_simulation is not None:
            self.cac_manual = CacManualController(
                cfg.drive, cfg.ros_simulation, self.safety, self.transport, self.logger
            )
            self.drive = self.cac_manual
        else:
            self.cac_manual = None
            self.drive = DriveController(cfg.drive, self.safety, self.transport, self.logger)

        if isinstance(cfg.arm, PhysicalTwoServoArmConfig):
            self.arm = PhysicalTwoServoController(cfg.arm, self.safety, self.transport, self.logger)
        elif isinstance(cfg.arm, SimFiveActuatorArmConfig):
            self.arm = SimFiveActuatorController(cfg.arm, self.safety, self.transport, self.store, self.logger)
        elif isinstance(cfg.arm, SimThreeActuatorLoaderConfig):
            if allow_actuator_commands and not read_only:
                self.cac_actuators = CacActuatorController(
                    cfg.arm,
                    self.safety,
                    self.transport,
                    self.store,
                    self.logger,
                    is_drive_moving_fn=lambda: bool(
                        self.cac_manual is not None and self.cac_manual.deadman_active
                    ),
                    is_mission_active_fn=lambda: bool(
                        self.cac_mission is not None and self.cac_mission.is_mission_active
                    ),
                )
                self.arm = self.cac_actuators
            else:
                self.arm = _Phase1ReadOnlyLoaderController(cfg.arm)
        else:
            raise ValueError(f"Unsupported arm configuration: {cfg.arm!r}")

        if arbiter_mode and self.cac_manual is not None:
            if mission_ctrl_enabled:
                self.cac_mission = CacMissionController(
                    self.safety,
                    self.transport,
                    self.store,
                    self.logger,
                    self.cac_manual,
                    self.cac_actuators,
                )

            def _on_conn_change(conn: ConnectionState) -> None:
                if conn != ConnectionState.CONNECTED:
                    if self.cac_manual is not None:
                        self.cac_manual.on_connection_lost(conn.value)
                    if self.cac_actuators is not None:
                        self.cac_actuators.on_connection_lost(conn.value)
                    if self.cac_mission is not None:
                        self.cac_mission.on_connection_lost(conn.value)
                self.safety.on_connection_state_changed(conn)

            self.transport.set_safety_callbacks(
                on_connection_change=_on_conn_change,
                on_rc_override_change=self.safety.on_rc_override_changed,
                on_power_loss_change=self.safety.on_power_rail_loss_changed,
            )
            set_arb_cb = getattr(self.transport, "set_arbiter_status_callbacks", None)
            if callable(set_arb_cb):
                set_arb_cb(
                    on_arbiter_status=self.cac_manual.on_arbiter_status,
                    on_gz_watchdog_status=self.cac_manual.on_gz_watchdog_status,
                    on_mission_status_json=(
                        self.cac_mission.on_mission_status if self.cac_mission is not None else None
                    ),
                )
        else:
            self.transport.set_safety_callbacks(
                on_connection_change=self.safety.on_connection_state_changed,
                on_rc_override_change=self.safety.on_rc_override_changed,
                on_power_loss_change=self.safety.on_power_rail_loss_changed,
            )

        if is_mock and cfg.mock.default_connected:
            self.transport.connect()
        elif not is_mock:
            self.transport.connect()

        self.logger.info(
            "Application",
            f"Loaded profile '{cfg.profile_name}' ({cfg.display_name}) using transport '{cfg.transport_mode}'.",
        )

    def _wire_signals(self) -> None:
        self.vision_panel.view_changed.connect(self._on_vision_tick)

        self.drive_panel.mode_requested.connect(self._on_mode_requested)
        self.drive_panel.direction_held.connect(self._on_direction_held)
        self.drive_panel.linear_speed_changed.connect(lambda v: self.drive.set_linear_speed(v))
        self.drive_panel.angular_speed_changed.connect(lambda v: self.drive.set_angular_speed(v))
        self.drive_panel.software_stop_clicked.connect(self._on_software_stop)

        self.actuator_panel.actuator_commanded.connect(self._on_actuator_commanded)
        self.actuator_panel.home_requested.connect(self._on_arm_home)
        self.actuator_panel.action_requested.connect(self._on_arm_action)
        self.actuator_panel.actuator_stop_requested.connect(self._on_actuator_stop)
        self.actuator_panel.toggle_button.clicked.connect(self._on_telemetry_tick)

        self.mission_panel.start_clicked.connect(self._on_mission_start)
        self.mission_panel.pause_clicked.connect(self._on_mission_pause)
        self.mission_panel.resume_clicked.connect(self._on_mission_resume)
        self.mission_panel.abort_clicked.connect(self._on_mission_abort)
        self.mission_panel.reset_clicked.connect(self._on_mission_reset)

    def _ensure_settings_dialog(self) -> SettingsDialog:
        if self._settings_dialog is None:
            dlg = SettingsDialog(self.config, self.logger, parent=self)
            dlg.transport_mode_requested.connect(self.switch_transport)
            dlg.connect_clicked.connect(lambda: self.transport.connect())
            dlg.disconnect_clicked.connect(lambda: self.transport.disconnect("Operator disconnect"))
            dlg.mock_conn_loss_clicked.connect(self._on_mock_conn_loss)
            dlg.mock_rc_override_toggled.connect(self._on_mock_rc_override)
            dlg.mock_power_loss_toggled.connect(self._on_mock_power_loss)
            dlg.mock_encoders_toggled.connect(self._on_mock_encoders)
            dlg.mock_imu_toggled.connect(self._on_mock_imu)
            dlg.mock_freeze_toggled.connect(self._on_mock_freeze)
            self._settings_dialog = dlg
        return self._settings_dialog

    def open_settings_dialog(self) -> None:
        dlg = self._ensure_settings_dialog()
        dlg.apply_config(self.config)
        dlg.show()
        dlg.raise_()
        dlg.activateWindow()
        dlg.update_from_snapshot(self.store.snapshot())

    def _on_mock_conn_loss(self) -> None:
        if isinstance(self.transport, MockTransport):
            self.transport.simulate_connection_loss()

    def _on_mock_rc_override(self, on: bool) -> None:
        if isinstance(self.transport, MockTransport):
            self.transport.set_rc_override(on)

    def _on_mock_power_loss(self, on: bool) -> None:
        if isinstance(self.transport, MockTransport):
            self.transport.set_power_rail_loss(on)

    def _on_mock_encoders(self, on: bool) -> None:
        if isinstance(self.transport, MockTransport):
            self.transport.set_encoders_available(on)

    def _on_mock_imu(self, on: bool) -> None:
        if isinstance(self.transport, MockTransport):
            self.transport.set_imu_available(on)

    def _on_mock_freeze(self, on: bool) -> None:
        if isinstance(self.transport, MockTransport):
            self.transport.set_telemetry_frozen(on)

    def switch_profile(self, profile_name: str, transport: str = "mock") -> None:
        """Safely halt motion and swap between simulation and physical profiles."""
        self.drive.force_zero("Profile switch")
        self.transport.disconnect("Profile switch")

        self.config = load_config(
            profile=profile_name,
            enforce_offline_milestone1=False,
            transport_override=transport,
        )
        self._build_backend(self.config)
        self._update_window_title()

        self.top_bar.set_profile_silent(self.config.profile_name)
        self.top_bar.set_read_only(self.safety.is_read_only)
        self.top_bar.set_arbiter_mode(self.cac_manual is not None)
        self.vision_panel.apply_config(self.config)
        self.drive_panel.apply_config(self.config)
        self.drive_panel.set_control_capabilities(
            read_only=self.safety.is_read_only,
            arbiter_mode=self.cac_manual is not None,
            allow_autonomous=self.safety.allow_autonomous,
        )
        self.mission_panel.setVisible(self.cac_mission is not None)
        self.actuator_panel.rebuild_for_config(
            self.config.arm,
            loader_read_only=not self.safety.allow_actuator_commands,
        )
        if self._settings_dialog is not None:
            self._settings_dialog.apply_config(self.config)
        self._refresh_all()

    def switch_transport(self, transport_mode: str) -> None:
        """Safely switch transport backend (mock <-> ros2_sim on simulation profile only)."""
        if transport_mode == self.config.transport_mode:
            return
        if transport_mode not in self.config.allowed_transports:
            self.logger.warn(
                "Application",
                f"Transport '{transport_mode}' is not permitted for profile '{self.config.profile_name}'.",
            )
            return
        self.switch_profile(self.config.profile_name, transport=transport_mode)

    # -------------------------------------------------------- action handlers

    def _on_software_stop(self, reason: str = "Operator clicked SOFTWARE STOP") -> None:
        if self.cac_mission is not None:
            acks = self.cac_mission.trigger_global_stop(reason)
            self.actuator_panel.set_status_message(
                f"GLOBAL STOP ACK: {acks}", is_error=True
            )
        else:
            if self.cac_actuators is not None:
                self.cac_actuators.stop_motion(reason)
            self.safety.trigger_software_stop(reason)
        self.drive_panel.set_held_directions(set())
        self._refresh_fast()

    def _on_rearm(self) -> None:
        ok, msg = self.safety.request_rearm(operator_confirmed=True)
        if not ok:
            self.logger.warn("UI", f"Re-arm blocked: {msg}")
        self._refresh_fast()

    def _on_mode_requested(self, mode: ControlMode) -> None:
        if self.cac_manual is not None:
            if mode == ControlMode.AUTONOMOUS:
                if self.cac_mission is not None:
                    ok, msg = self.cac_mission.request_autonomous_mode()
                else:
                    ok, msg = False, "Autonomous missions are disabled in Phase 3 (manual driving only)"
            elif mode == ControlMode.MANUAL:
                if self.safety.control_mode == ControlMode.AUTONOMOUS and self.cac_mission is not None:
                    self.cac_mission.leave_autonomous_mode(ControlMode.MANUAL)
                    ok, msg = False, "Exited AUTONOMOUS -> MONITOR; press MANUAL again explicitly to select teleop"
                else:
                    ok, msg = self.cac_manual.request_manual_mode()
            elif mode == ControlMode.MONITOR:
                if self.safety.control_mode == ControlMode.AUTONOMOUS and self.cac_mission is not None:
                    ok, msg = self.cac_mission.leave_autonomous_mode(ControlMode.MONITOR)
                else:
                    ok, msg = self.cac_manual.request_monitor_mode()
            else:
                ok, msg = False, f"Unsupported mode {mode.value}"
            if not ok:
                self.logger.warn("UI", f"Mode switch to {mode.value} rejected: {msg}")
            self._refresh_fast()
            return
        ok, msg = self.mode_manager.request_mode(mode)
        if not ok:
            self.logger.warn("UI", f"Mode switch to {mode.value} rejected: {msg}")
        self._refresh_fast()

    def _on_direction_held(self, direction: str, held: bool) -> None:
        if self.cac_manual is not None:
            self.cac_manual.set_mouse_direction_held(direction, held)
            self.drive_panel.set_held_directions(self.cac_manual.held_directions)
            return
        self.drive.set_direction_held(direction, held)
        self.drive_panel.set_held_directions(self.drive.held_directions)

    def _on_actuator_commanded(self, name: str, value: float) -> None:
        ok, msg = self.arm.command_actuator(name, value)
        self.actuator_panel.set_status_message(msg, is_error=not ok)

    def _on_arm_home(self) -> None:
        ok, msg = self.arm.command_neutral_or_home()
        self.actuator_panel.set_status_message(msg, is_error=not ok)

    def _on_arm_action(self, action: str) -> None:
        ok, msg = self.arm.trigger_mechanism_action(action)
        self.actuator_panel.set_status_message(msg, is_error=not ok)

    def _on_actuator_stop(self, joint: str) -> None:
        if self.cac_actuators is not None:
            ok, msg = self.cac_actuators.stop_motion(
                f"Operator stopped {joint or 'all actuators'}",
                joint=joint or None,
            )
            self.actuator_panel.set_status_message(msg, is_error=not ok)

    def _on_mission_start(self) -> None:
        if self.cac_mission is not None:
            ok, msg = self.cac_mission.start_mission()
            if not ok:
                self.logger.warn("UI", f"Mission START rejected: {msg}")
            self._refresh_fast()

    def _on_mission_pause(self) -> None:
        if self.cac_mission is not None:
            ok, msg = self.cac_mission.pause_mission()
            if not ok:
                self.logger.warn("UI", f"Mission PAUSE rejected: {msg}")
            self._refresh_fast()

    def _on_mission_resume(self) -> None:
        if self.cac_mission is not None:
            ok, msg = self.cac_mission.resume_mission()
            if not ok:
                self.logger.warn("UI", f"Mission RESUME rejected: {msg}")
            self._refresh_fast()

    def _on_mission_abort(self) -> None:
        if self.cac_mission is not None:
            self.cac_mission.abort_mission("Operator clicked ABORT")
            self._refresh_fast()

    def _on_mission_reset(self) -> None:
        if self.cac_mission is not None:
            ok, msg = self.cac_mission.reset_mission()
            if not ok:
                self.logger.warn("UI", f"Mission RESET rejected: {msg}")
            self._refresh_fast()

    # ------------------------------------------------------- timers & refresh

    def _on_tick(self) -> None:
        self.transport.tick(self._tick_dt)
        self.drive.tick(self._tick_dt)
        if self.cac_actuators is not None:
            self.cac_actuators.tick(self._tick_dt)
        if self.cac_mission is not None:
            self.cac_mission.tick(self._tick_dt)
        self._refresh_fast()

    def _refresh_fast(self) -> None:
        snap = self.store.snapshot()
        if self.cac_manual is not None:
            perm = self.cac_manual.permission_state
            if (
                self.cac_mission is not None
                and snap.control_mode == ControlMode.AUTONOMOUS
                and perm not in ("DISCONNECTED", "STOPPED", "WATCHDOG FAULT")
            ):
                perm = "MISSION ACTIVE" if self.cac_mission.is_mission_active else "MISSION READY"
            can_drive = self.cac_manual.is_control_enabled
            self.top_bar.update_from_snapshot(snap, permission_state=perm)
            self.drive_panel.update_from_snapshot(
                snap,
                can_drive,
                permission_state=perm,
                command_rate_hz=self.cac_manual.command_rate_hz,
            )
            self.drive_panel.set_held_directions(self.cac_manual.held_directions)
            if self.cac_mission is not None and self.mission_panel.isVisible():
                self.mission_panel.update_from_snapshot(
                    snap,
                    autonomous_ready=self.cac_mission.is_autonomous_ready,
                    arbiter_owns_mission=(self.cac_manual.arbiter_active_source == "mission"),
                    stop_acks=self.cac_mission.stop_acknowledgments,
                )
            return
        can_drive, _ = self.safety.can_drive()
        self.top_bar.update_from_snapshot(snap)
        self.drive_panel.update_from_snapshot(snap, can_drive)
        self.drive_panel.set_held_directions(self.drive.held_directions)

    def _on_vision_tick(self, *_args) -> None:
        snap = self.store.snapshot()
        grid = (
            self.store.get_latest_occupancy_grid()
            if self.vision_panel.view_mode == "map"
            else None
        )
        self.vision_panel.update_map(snap, grid)
        if self.vision_panel.view_mode == "camera":
            cam_frame = self.store.get_latest_camera_frame()
            self.vision_panel.update_camera(cam_frame, snap.is_mock_session)

    def _on_telemetry_tick(self) -> None:
        snap = self.store.snapshot()
        self.telemetry_panel.update_from_snapshot(snap)
        if self.actuator_panel.is_expanded:
            can_arm, _ = self.safety.can_command_arm()
            if self.cac_actuators is not None:
                self.actuator_panel.update_from_snapshot(
                    snap,
                    can_arm,
                    motion_state=self.cac_actuators.motion_state,
                    targets=self.cac_actuators.current_targets(),
                )
            else:
                self.actuator_panel.update_from_snapshot(snap, can_arm)
        if self._settings_dialog is not None and self._settings_dialog.isVisible():
            self._settings_dialog.update_from_snapshot(snap)

    def _refresh_all(self) -> None:
        self._refresh_fast()
        self._on_vision_tick()
        self._on_telemetry_tick()

    # ---------------------------------------------- keyboard & focus safety

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:  # noqa: N802
        etype = event.type()
        if etype == QEvent.Type.ApplicationDeactivate or (
            etype == QEvent.Type.WindowDeactivate and watched is self
        ):
            self.drive.on_focus_lost()
            self.drive_panel.set_held_directions(set())
            return False

        if etype == QEvent.Type.ApplicationActivate or (
            etype == QEvent.Type.WindowActivate and watched is self
        ):
            if self.cac_manual is not None:
                self.cac_manual.on_focus_gained()
            return False

        if etype == QEvent.Type.MouseButtonRelease:
            if self.cac_manual is not None and self.cac_manual.mouse_direction is not None:
                self.cac_manual.release_all_mouse_directions()
                self.drive_panel.set_held_directions(self.cac_manual.held_directions)
            return False

        if etype == QEvent.Type.KeyPress and isinstance(event, QKeyEvent):
            if event.isAutoRepeat():
                return False
            key = Qt.Key(event.key())
            if key in (Qt.Key.Key_Space, Qt.Key.Key_Escape):
                self._on_software_stop("Keyboard SOFTWARE STOP shortcut")
                return True
            if self.cac_manual is not None:
                if key == Qt.Key.Key_Shift:
                    self.cac_manual.set_shift_held(True)
                    self.drive_panel.set_held_directions(self.cac_manual.held_directions)
                    return False
                if key == Qt.Key.Key_T:
                    self._on_mode_requested(ControlMode.MANUAL)
                    return True
                if key == Qt.Key.Key_N:
                    self._on_mode_requested(ControlMode.MONITOR)
                    return True
                if key in KEY_TO_DIRECTION:
                    self.cac_manual.set_keyboard_direction(KEY_TO_DIRECTION[key], True)
                    self.drive_panel.set_held_directions(self.cac_manual.held_directions)
                    return True
            elif key in KEY_TO_DIRECTION:
                self._on_direction_held(KEY_TO_DIRECTION[key], True)
                return True

        elif etype == QEvent.Type.KeyRelease and isinstance(event, QKeyEvent):
            if event.isAutoRepeat():
                return False
            key = Qt.Key(event.key())
            if self.cac_manual is not None:
                if key == Qt.Key.Key_Shift:
                    self.cac_manual.set_shift_held(False)
                    self.drive_panel.set_held_directions(self.cac_manual.held_directions)
                    return False
                if key in KEY_TO_DIRECTION:
                    self.cac_manual.set_keyboard_direction(KEY_TO_DIRECTION[key], False)
                    self.drive_panel.set_held_directions(self.cac_manual.held_directions)
                    return True
            elif key in KEY_TO_DIRECTION:
                self._on_direction_held(KEY_TO_DIRECTION[key], False)
                return True

        return super().eventFilter(watched, event)

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802
        self._ui_timer.stop()
        self._vision_timer.stop()
        self._telemetry_timer.stop()
        if self._settings_dialog is not None:
            self._settings_dialog.close()
        app = QApplication.instance()
        if app is not None:
            app.removeEventFilter(self)
        if self.cac_actuators is not None:
            self.cac_actuators.stop_motion("Application closing")
        if self.cac_mission is not None:
            self.cac_mission.trigger_global_stop("Application closing")
        self.drive.on_app_closing()
        self.transport.disconnect("Application closed")
        super().closeEvent(event)
