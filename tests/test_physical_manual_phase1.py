"""Phase 1D software-only unit, fault-injection, UI, and end-to-end ROS 2 + PTY fake-ESP32 tests.

Strictly software-only: zero physical hardware, zero physical serial ports, zero firmware flashing.
"""

from __future__ import annotations

import ast
import importlib.util
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import pytest

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.comms.physical_ros_transport import PhysicalRosTransport
from movis_gcs.comms.ros_codecs import (
    get_subscription_qos_spec,
    parse_esp32_status_json,
    parse_velocity_gate_status_json,
    parse_wheel_ticks_feedback,
)
from movis_gcs.comms.ros_transport import RosTransport
from movis_gcs.controllers.physical_manual_controller import (
    STOP_UNCONFIRMED_WARNING,
    PhysicalManualController,
)
from movis_gcs.core.config_loader import ConfigValidationError, load_config
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    ConnectionState,
    ControlMode,
    DataStatus,
    DriveCommand,
    MotorId,
    SafetyState,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager

REPO_ROOT = Path(__file__).resolve().parents[1]
FINAL_REPO = Path(os.environ.get("MOVIS_ROVER_REPO", str(Path.home() / "Caterpillar_2027_Final")))


class _ManualClock:
    def __init__(self, t: float = 10.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> float:
        self.t += dt
        return self.t


class _FakePhysicalTransport(TransportInterface):
    """Deterministic in-memory stub mimicking PhysicalRosTransport async gate callbacks."""

    def __init__(self) -> None:
        self._connected = True
        self.drive_cmds: List[DriveCommand] = []
        self.stops: List[str] = []
        self.select_teleop_calls = 0
        self.select_none_calls = 0
        self.resume_calls = 0
        self.resume_result: Tuple[bool, str] = (True, "resumed")
        self.select_teleop_result: Tuple[bool, str] = (True, "teleop selected")

    @property
    def name(self) -> str:
        return "FakePhysicalTransport"

    @property
    def is_mock(self) -> bool:
        return False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def set_connected(self, val: bool) -> None:
        self._connected = val

    def connect(self) -> bool:
        self._connected = True
        return True

    def disconnect(self, reason: str = "") -> None:
        _ = reason
        self._connected = False

    def send_drive_command(self, cmd: DriveCommand) -> Tuple[bool, str]:
        if not self._connected:
            return False, "Disconnected"
        self.drive_cmds.append(cmd)
        return True, "OK"

    def send_stop(self, reason: str) -> Tuple[bool, str]:
        self.stops.append(reason)
        return True, "STOP sent"

    def send_arm_command(self, targets: Dict[str, float]) -> Tuple[bool, str]:
        _ = targets
        return False, "Actuators disabled in Phase 1"

    def send_rearm(self) -> Tuple[bool, str]:
        return True, "Re-armed"

    def request_rearm_async(self, on_done: Optional[Callable[[bool, str], None]] = None) -> Tuple[bool, str]:
        self.resume_calls += 1
        ok, msg = self.resume_result
        if on_done is not None:
            on_done(ok, msg)
        return True, "Requested"

    def request_select_teleop(self, on_done: Optional[Callable[[bool, str], None]] = None) -> Tuple[bool, str]:
        self.select_teleop_calls += 1
        ok, msg = self.select_teleop_result
        if on_done is not None:
            on_done(ok, msg)
        return True, "Requested"

    def request_select_none(self, on_done: Optional[Callable[[bool, str], None]] = None) -> Tuple[bool, str]:
        self.select_none_calls += 1
        if on_done is not None:
            on_done(True, "none")
        return True, "Requested"

    def send_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        _ = mode
        return True, "OK"

    def tick(self, dt: float) -> None:
        _ = dt


def _make_controller(clock: _ManualClock):
    cfg = load_config("physical_manual", enforce_offline_milestone1=False, transport_override="ros2_physical")
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    logger = EventLogger(cfg.logging, enable_file=False)
    transport = _FakePhysicalTransport()
    safety = SafetyManager(
        transport,
        store,
        logger,
        read_only=False,
        allow_autonomous=False,
        allow_actuator_commands=False,
    )
    ctrl = PhysicalManualController(cfg.drive, cfg.ros_physical, safety, transport, logger, clock=clock)
    return cfg, store, transport, safety, ctrl


def _feed_healthy_status(
    ctrl: PhysicalManualController,
    *,
    active_source: str = "none",
    stopped: bool = False,
    stop_reason: str = "",
    stale_sensors: Tuple[str, ...] = (),
    rc_override: bool = False,
    rc_ch5: int = 0,
    esp32_connected: bool = True,
    enc_stale: bool = False,
    restarted: bool = False,
    serial_error: str = "",
) -> None:
    ctrl.on_esp32_status(
        {
            "connected": esp32_connected,
            "hello_ack": esp32_connected,
            "enc_stale": enc_stale,
            "rc_override": rc_override,
            "rc_ch5": rc_ch5,
            "restarted": restarted,
            "serial_error": serial_error,
        }
    )
    ctrl.on_gate_status(
        {
            "active_source": active_source,
            "stopped": stopped,
            "stop_reason": stop_reason,
            "stale_sensors": list(stale_sensors),
            "esp32_connected": esp32_connected,
            "rc_override_blocked": rc_override,
        }
    )


# ------------------------------------------------------------------ 1. Isolation & Static Checks


def test_profile_isolation_and_config_validation(tmp_path):
    # Default physical profile stays strictly mock-only
    phys = load_config("physical", enforce_offline_milestone1=False)
    assert phys.allowed_transports == ("mock",)
    assert phys.ros_physical is None
    with pytest.raises(ConfigValidationError):
        load_config("physical", enforce_offline_milestone1=False, transport_override="ros2_physical")
    with pytest.raises(ConfigValidationError):
        load_config("physical", enforce_offline_milestone1=False, transport_override="ros2_sim")

    # Opt-in physical_manual defaults to mock unless explicitly requested with ros2_physical
    pm_default = load_config("physical_manual", enforce_offline_milestone1=False)
    assert pm_default.transport_mode == "mock"
    assert pm_default.allowed_transports == ("mock", "ros2_physical")
    assert pm_default.use_sim_time is False
    assert pm_default.ros_physical is not None
    assert pm_default.ros_physical.drive_cmd_topic == "/teleop/cmd_vel"
    assert "/cmd_vel" in pm_default.ros_physical.forbidden_drive_topics
    assert "/cmd_vel_safe" in pm_default.ros_physical.forbidden_drive_topics
    assert pm_default.ros_physical.allow_autonomous_mode is False
    assert pm_default.ros_physical.allow_actuator_commands is False
    assert pm_default.ros_physical.encoder_freshness_sec == pytest.approx(0.5)

    # Reject ros2_sim on physical_manual
    with pytest.raises(ConfigValidationError):
        load_config("physical_manual", enforce_offline_milestone1=False, transport_override="ros2_sim")

    # Reject PhysicalRosTransport on default physical or simulation profiles, and reject RosTransport on physical_manual
    store = TelemetryStore(arm_kind="physical_2servo", is_mock_session=True)
    logger = EventLogger(phys.logging, enable_file=False)
    with pytest.raises(ValueError):
        PhysicalRosTransport(phys, store, logger)
    with pytest.raises(ValueError):
        RosTransport(pm_default, store, logger)

    # Forbidden topic / actuator / autonomy / serial_port mutations are rejected by config_loader
    cfg_dir = REPO_ROOT / "config"
    default_yaml = (cfg_dir / "default.yaml").read_text(encoding="utf-8")
    pm_yaml = (cfg_dir / "profile_physical_manual.yaml").read_text(encoding="utf-8")
    (tmp_path / "default.yaml").write_text(default_yaml, encoding="utf-8")

    for bad_replacement in (
        ('drive_cmd_topic: "/teleop/cmd_vel"', 'drive_cmd_topic: "/cmd_vel"'),
        ('drive_cmd_topic: "/teleop/cmd_vel"', 'drive_cmd_topic: "/cmd_vel_safe"'),
        ("allow_autonomous_mode: false", "allow_autonomous_mode: true"),
        ("allow_actuator_commands: false", "allow_actuator_commands: true"),
        ("use_sim_time: false", "use_sim_time: true"),
        ('estop_topic: "/estop"', 'estop_topic: "/estop"\n  serial_port: "/dev/ttyUSB0"'),
    ):
        (tmp_path / "profile_physical_manual.yaml").write_text(
            pm_yaml.replace(bad_replacement[0], bad_replacement[1]),
            encoding="utf-8",
        )
        with pytest.raises(ConfigValidationError):
            load_config("physical_manual", config_dir=tmp_path, enforce_offline_milestone1=False)


def test_no_pyserial_and_no_cac_sim_jazzy_in_physical_gcs_modules():
    """Enforce zero direct serial I/O and zero cac_sim_jazzy dependency in Phase 1 physical GCS modules."""
    targets = [
        REPO_ROOT / "movis_gcs" / "comms" / "physical_ros_transport.py",
        REPO_ROOT / "movis_gcs" / "comms" / "physical_ros_worker.py",
        REPO_ROOT / "movis_gcs" / "controllers" / "physical_manual_controller.py",
    ]
    for path in targets:
        text = path.read_text(encoding="utf-8")
        tree = ast.parse(text)
        # Skip only module docstring when checking runtime string constants
        doc_node = tree.body[0] if (tree.body and isinstance(tree.body[0], ast.Expr) and isinstance(tree.body[0].value, ast.Constant)) else None
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    root_mod = alias.name.split(".")[0]
                    assert root_mod not in ("serial", "pyserial", "cac_sim_jazzy"), f"Forbidden import {alias.name} in {path}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                root_mod = node.module.split(".")[0]
                assert root_mod not in ("serial", "pyserial", "cac_sim_jazzy"), f"Forbidden import {node.module} in {path}"
            elif isinstance(node, ast.Constant) and isinstance(node.value, str):
                if doc_node is not None and node is doc_node.value:
                    continue
                assert "cac_sim_jazzy" not in node.value and "safe_teleop_core" not in node.value, (
                    f"Forbidden simulation reference {node.value!r} in {path}"
                )


def test_physical_codecs_and_qos():
    assert get_subscription_qos_spec("physical_manual", "gate_status").reliability == "reliable"
    assert get_subscription_qos_spec("physical_manual", "odom_raw").reliability == "best_effort"

    esp = parse_esp32_status_json(
        '{"connected":true,"hello_ack":true,"enc_stale":false,"rc_override":true,"rc_ch5":1900,"serial_error":""}'
    )
    assert esp["connected"] is True and esp["rc_override"] is True and esp["rc_ch5"] == 1900
    assert parse_esp32_status_json("not-json") == {}

    gate = parse_velocity_gate_status_json(
        '{"manual_mode":true,"active_source":"teleop","stopped":false,"stale_sensors":["/odom_raw"]}'
    )
    assert gate["active_source"] == "teleop" and gate["stale_sensors"] == ("/odom_raw",)

    fb = parse_wheel_ticks_feedback([100, 100, 120, 120], [80, 80, 100, 100], 0.05, 1.0, counts_per_rev=2800.0)
    assert fb[MotorId.FL].encoder_ticks == 100
    assert fb[MotorId.FL].measured_direction == "FWD"
    assert fb[MotorId.FL].measured_rpm is not None and fb[MotorId.FL].measured_rpm > 0.0

    # Without calibrated counts_per_rev, RPM stays honestly None while ticks and direction are shown
    fb_uncal = parse_wheel_ticks_feedback([90, 90, 90, 90], [100, 100, 100, 100], 0.05, 1.0, counts_per_rev=None)
    assert fb_uncal[MotorId.FL].measured_rpm is None
    assert fb_uncal[MotorId.FL].measured_direction == "REV"


# ------------------------------------------------------------------ 2. Controller & Safety Invariants


def test_startup_explicit_rearm_manual_deadman_focus_loss_and_stop():
    clk = _ManualClock(10.0)
    _, _, transport, safety, ctrl = _make_controller(clk)

    # Startup is strictly MONITOR / DISARMED with zero teleop selection
    assert safety.state == SafetyState.DISARMED
    assert safety.control_mode == ControlMode.MONITOR
    assert transport.select_teleop_calls == 0

    _feed_healthy_status(ctrl, active_source="none", stopped=True, stop_reason="manual_startup")

    # Cannot select MANUAL before explicit RE-ARM
    ok, _ = ctrl.request_manual_mode()
    assert not ok and safety.control_mode == ControlMode.MONITOR

    # Explicit RE-ARM lands in ARMED + MONITOR (still zero motion)
    ok, msg = ctrl.request_rearm()
    assert ok, msg
    assert safety.state == SafetyState.ARMED and safety.control_mode == ControlMode.MONITOR
    assert transport.resume_calls == 1
    assert transport.select_teleop_calls == 0

    # Explicit MANUAL acquires teleop ownership
    _feed_healthy_status(ctrl, active_source="none", stopped=False)
    ok, msg = ctrl.request_manual_mode()
    assert ok, msg
    assert transport.select_teleop_calls == 1
    assert safety.control_mode == ControlMode.MANUAL
    assert ctrl.is_control_enabled is True

    # W without Shift produces ZERO motion
    ok, _ = ctrl.set_keyboard_direction("forward", True)
    assert not ok
    assert all(c.linear_mps == 0.0 and c.angular_rps == 0.0 for c in transport.drive_cmds)

    # Hold Shift + W drives forward (ramped & clamped)
    ok, _ = ctrl.set_shift_held(True)
    assert ok
    assert transport.drive_cmds[-1].linear_mps > 0.0

    # Deadman release emits immediate zero
    ctrl.set_shift_held(False)
    assert transport.drive_cmds[-1].linear_mps == 0.0 and transport.drive_cmds[-1].angular_rps == 0.0

    # Focus loss while driving emits immediate zero
    ctrl.set_mouse_direction_held("forward", True)
    assert transport.drive_cmds[-1].linear_mps > 0.0
    ctrl.on_focus_lost()
    assert transport.drive_cmds[-1].linear_mps == 0.0 and not ctrl.deadman_active

    # STOP during driving latches STOP_LATCHED, zeroes drive, and prevents drive until explicit RE-ARM
    ctrl.set_mouse_direction_held("forward", True)
    assert transport.drive_cmds[-1].linear_mps > 0.0
    safety.trigger_software_stop("Test STOP")
    assert safety.state == SafetyState.STOP_LATCHED
    assert safety.control_mode == ControlMode.MONITOR
    assert transport.drive_cmds[-1].linear_mps == 0.0
    assert len(transport.stops) >= 1
    assert not ctrl.request_manual_mode()[0]

    # Autonomous & actuator commands are strictly rejected
    assert not safety.can_set_control_mode(ControlMode.AUTONOMOUS)[0]
    assert not safety.can_command_arm()[0]
    assert not transport.send_arm_command({"servo_1": 1500})[0]


def test_rc_override_timeout_link_loss_reconnect_and_stale_encoders():
    clk = _ManualClock(20.0)
    _, _, transport, safety, ctrl = _make_controller(clk)
    _feed_healthy_status(ctrl, active_source="none", stopped=True, stop_reason="manual_startup")
    assert ctrl.request_rearm()[0]
    _feed_healthy_status(ctrl, active_source="none", stopped=False)
    assert ctrl.request_manual_mode()[0]

    # Hold forward, then activate RC override -> immediate lockout & zero
    ctrl.set_mouse_direction_held("forward", True)
    assert transport.drive_cmds[-1].linear_mps > 0.0
    _feed_healthy_status(ctrl, active_source="none", stopped=False, rc_override=True, rc_ch5=1900)
    assert safety.state == SafetyState.RC_OVERRIDE
    assert safety.control_mode == ControlMode.MONITOR
    assert transport.drive_cmds[-1].linear_mps == 0.0
    assert ctrl.permission_state == "RC OVERRIDE"
    assert not ctrl.request_rearm()[0]

    # RC release -> lands in DISARMED/MONITOR, never auto-restores MANUAL
    _feed_healthy_status(ctrl, active_source="none", stopped=False, rc_override=False, rc_ch5=1000)
    assert safety.state == SafetyState.DISARMED
    assert safety.control_mode == ControlMode.MONITOR
    assert not ctrl.is_control_enabled

    # Re-enter MANUAL, then simulate Jetson status timeout (> 1.0 s) -> LINK_LOST + zero
    assert ctrl.request_rearm()[0]
    assert ctrl.request_manual_mode()[0]
    ctrl.set_mouse_direction_held("forward", True)
    clk.advance(1.2)
    ctrl.tick(0.05)
    assert safety.state == SafetyState.LINK_LOST
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.permission_state == "LINK LOST"
    assert transport.drive_cmds[-1].linear_mps == 0.0

    # Status recovers -> remains DISARMED/MONITOR (no auto-resume!)
    _feed_healthy_status(ctrl, active_source="none", stopped=True, stop_reason="teleop_timeout")
    assert safety.state == SafetyState.STOP_LATCHED
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.permission_state == "STOP LATCHED"

    # Reconnect after STOP remains STOP_LATCHED / MONITOR
    ctrl.on_connection_lost("Simulated drop")
    safety.on_connection_state_changed(ConnectionState.DISCONNECTED)
    safety.on_connection_state_changed(ConnectionState.CONNECTED)
    assert safety.state == SafetyState.STOP_LATCHED
    assert safety.control_mode == ControlMode.MONITOR

    # Stale encoder sensor hold blocks MANUAL selection
    _feed_healthy_status(ctrl, active_source="none", stopped=False, stale_sensors=("/odom_raw",), enc_stale=True)
    assert ctrl.request_rearm()[0]
    ok, msg = ctrl.request_manual_mode()
    assert not ok and "/odom_raw" in msg
    assert ctrl.permission_state == "SENSOR HOLD"


# ------------------------------------------------------------------ 3. Headless Qt UI Verification


def test_main_window_physical_manual_badges_and_controls():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from movis_gcs.ui.main_window import MainWindow

    app = QApplication.instance() or QApplication([])
    win = MainWindow(profile="physical_manual", transport="mock", enable_file_logging=False)
    win.show()
    app.processEvents()
    try:
        assert win.phys_manual is not None
        assert win.cac_manual is None
        assert win.safety.state == SafetyState.DISARMED
        assert win.safety.control_mode == ControlMode.MONITOR
        assert win.mission_panel.isVisible() is False
        assert win.top_bar.mode_badge.text() == "MONITOR"

        # Explicit RE-ARM -> MANUAL -> STOP -> verify visible badges
        win._on_rearm()
        app.processEvents()
        assert win.safety.state == SafetyState.ARMED
        win._on_mode_requested(ControlMode.MANUAL)
        app.processEvents()
        assert win.safety.control_mode == ControlMode.MANUAL
        assert win.top_bar.mode_badge.text() == "MANUAL"
        assert win.top_bar.safety_badge.text() == "CONTROL ENABLED"

        # Autonomous mode is rejected
        win._on_mode_requested(ControlMode.AUTONOMOUS)
        assert win.safety.control_mode == ControlMode.MANUAL

        # SOFTWARE STOP shows STOP LATCHED and drops to MONITOR
        win._on_software_stop("UI test stop")
        app.processEvents()
        assert win.top_bar.mode_badge.text() == "MONITOR"
        assert win.top_bar.safety_badge.text() == "STOP LATCHED"

        # RC override and LINK LOST visible states
        win._on_rearm()
        win.safety.on_rc_override_changed(True, 1900)
        win.phys_manual.on_esp32_status({"connected": True, "rc_override": True, "rc_ch5": 1900, "enc_stale": False})
        win._refresh_fast()
        assert win.top_bar.safety_badge.text() == "RC OVERRIDE"
    finally:
        win.close()


def test_stop_ack_confirmed_timeout_and_failure_cases():
    clk = _ManualClock(50.0)
    _, store, transport, safety, ctrl = _make_controller(clk)
    _feed_healthy_status(ctrl, active_source="none", stopped=True, stop_reason="manual_startup")
    assert ctrl.request_rearm()[0]
    _feed_healthy_status(ctrl, active_source="none", stopped=False)
    assert ctrl.request_manual_mode()[0]

    # 1. Confirmed STOP within 1.0 s -> confirmed, no unconfirmed warning, STOP remains latched
    safety.trigger_software_stop("Operator STOP")
    assert safety.state == SafetyState.STOP_LATCHED
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.stop_ack_pending is True
    assert ctrl.stop_confirmed is False
    assert ctrl.stop_unconfirmed is False
    assert "awaiting" in ctrl.status_note.lower()

    clk.advance(0.4)
    ctrl.tick(0.05)
    assert ctrl.stop_unconfirmed is False
    ctrl.on_stop_ack(True, "stopped")
    assert ctrl.stop_ack_pending is False
    assert ctrl.stop_confirmed is True
    assert ctrl.stop_unconfirmed is False
    assert ctrl.stop_warning_message == ""
    assert safety.state == SafetyState.STOP_LATCHED

    # Recover explicitly
    assert ctrl.request_rearm()[0]
    _feed_healthy_status(ctrl, active_source="none", stopped=False)
    assert ctrl.request_manual_mode()[0]

    # 2. Timeout (> 1.0 s without /velocity_gate/stop ACK) -> STOP UNCONFIRMED warning, stays STOP_LATCHED
    safety.trigger_software_stop("Operator STOP timeout test")
    assert safety.state == SafetyState.STOP_LATCHED
    assert ctrl.stop_ack_pending is True
    assert ctrl.stop_unconfirmed is False

    clk.advance(0.9)
    ctrl.tick(0.05)
    assert ctrl.stop_unconfirmed is False

    clk.advance(0.2)
    ctrl.tick(0.05)
    assert ctrl.stop_ack_pending is False
    assert ctrl.stop_confirmed is False
    assert ctrl.stop_unconfirmed is True
    assert ctrl.stop_warning_message == STOP_UNCONFIRMED_WARNING
    assert ctrl.permission_state == "STOP UNCONFIRMED"
    assert safety.state == SafetyState.STOP_LATCHED
    assert safety.control_mode == ControlMode.MONITOR
    assert safety.reason == STOP_UNCONFIRMED_WARNING
    assert not safety.can_drive()[0]
    snap = store.snapshot()
    assert snap.safety_state == SafetyState.STOP_LATCHED
    assert STOP_UNCONFIRMED_WARNING in snap.safety_reason

    # A late ACK after the 1.0 s SLA must NOT clear STOP_LATCHED or hide the warning
    ctrl.on_stop_ack(True, "late")
    assert ctrl.stop_unconfirmed is True
    assert ctrl.stop_warning_message == STOP_UNCONFIRMED_WARNING
    assert safety.state == SafetyState.STOP_LATCHED

    # Explicit RE-ARM after link health confirmed clears the unconfirmed banner and lands in ARMED/MONITOR
    _feed_healthy_status(ctrl, active_source="none", stopped=True, stop_reason="service")
    assert ctrl.request_rearm()[0]
    assert safety.state == SafetyState.ARMED
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.stop_unconfirmed is False
    assert ctrl.stop_warning_message == ""

    # 3. Immediate ACK failure (e.g., service unavailable) -> immediate STOP UNCONFIRMED warning
    _feed_healthy_status(ctrl, active_source="none", stopped=False)
    assert ctrl.request_manual_mode()[0]
    safety.trigger_software_stop("Operator STOP unavailable test")
    ctrl.on_stop_ack(False, "Service velocity_gate/stop unavailable")
    assert ctrl.stop_unconfirmed is True
    assert ctrl.stop_confirmed is False
    assert ctrl.stop_warning_message == STOP_UNCONFIRMED_WARNING
    assert ctrl.permission_state == "STOP UNCONFIRMED"
    assert safety.state == SafetyState.STOP_LATCHED

    # 4. PhysicalRosTransport.send_stop while worker is not running -> invokes on_stop_ack(False) immediately
    cfg = load_config("physical_manual", enforce_offline_milestone1=False, transport_override="ros2_physical")
    real_store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    real_logger = EventLogger(cfg.logging, enable_file=False)
    phys_transport = PhysicalRosTransport(cfg, real_store, real_logger)
    acks: List[Tuple[bool, str]] = []
    phys_transport.set_physical_status_callbacks(on_stop_ack=lambda ok, msg: acks.append((ok, msg)))
    ok_stop, msg_stop = phys_transport.send_stop("Disconnected STOP")
    assert ok_stop is False
    assert msg_stop == STOP_UNCONFIRMED_WARNING
    assert len(acks) == 1 and acks[0][0] is False


def test_main_window_displays_stop_unconfirmed_banner_on_timeout():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from movis_gcs.ui.main_window import MainWindow

    app = QApplication.instance() or QApplication([])
    win = MainWindow(profile="physical_manual", transport="mock", enable_file_logging=False)
    win.show()
    app.processEvents()
    try:
        assert win.phys_manual is not None
        assert win.safety_alert_banner.isVisible() is False

        # Trigger STOP and simulate unconfirmed backend ACK failure / timeout
        win._on_software_stop("UI unconfirmed STOP test")
        win.phys_manual.on_stop_ack(False, "velocity_gate/stop timed out after 1.0 s")
        win._refresh_fast()
        app.processEvents()

        assert win.safety.state == SafetyState.STOP_LATCHED
        assert win.safety.control_mode == ControlMode.MONITOR
        assert win.safety_alert_banner.isVisible() is True
        assert win.safety_alert_banner.text() == STOP_UNCONFIRMED_WARNING
        assert win.top_bar.safety_badge.text() == "STOP UNCONFIRMED"

        # Explicit RE-ARM clears the banner while keeping MONITOR
        win._on_rearm()
        win._refresh_fast()
        app.processEvents()
        assert win.safety.state == SafetyState.ARMED
        assert win.safety.control_mode == ControlMode.MONITOR
        assert win.safety_alert_banner.isVisible() is False

        # Switching to default mock physical profile hides any banner and keeps profile isolated
        win.switch_profile("physical", transport="mock")
        app.processEvents()
        assert win.safety_alert_banner.isVisible() is False
        assert win.config.allowed_transports == ("mock",)
    finally:
        win.close()


# ------------------------------------------------------------------ 4. Full End-to-End ROS 2 + PTY Fake-ESP32 Integration


def test_end_to_end_gcs_to_jetson_velocity_gate_esp32_bridge_pty():
    """Full Phase 1D software-only E2E test executed in an isolated subprocess (keeps rclpy out of offline pytest)."""
    if importlib.util.find_spec("rclpy") is None:
        pytest.skip("rclpy not available in current environment")
    if not (FINAL_REPO / "src" / "cac_sim" / "test" / "test_manual_drive_loopback.py").is_file():
        pytest.skip(f"Jetson loopback emulator not found under {FINAL_REPO}")

    runner = REPO_ROOT / "tests" / "_physical_e2e_runner.py"
    proc = subprocess.run(
        [sys.executable, str(runner)],
        capture_output=True,
        text=True,
        timeout=45,
        check=False,
    )
    assert proc.returncode == 0, f"E2E failed (rc={proc.returncode}):\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
    assert "PHASE1_E2E_OK" in proc.stdout
    # Confirm parent offline pytest process STILL never imported rclpy
    assert "rclpy" not in sys.modules
