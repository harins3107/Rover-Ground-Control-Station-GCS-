"""Phase 3 automated tests: Unified GCS safe manual control for CAC 2026.

Covers all 25 required safety, deadman, arbiter, watchdog, UI, focus, shutdown,
and read-only regression invariants without requiring a live Gazebo process.
"""

from __future__ import annotations

import dataclasses
import math
from typing import Callable, Dict, List, Optional, Tuple

import pytest
from PySide6.QtCore import QEvent, QPointF, Qt
from PySide6.QtGui import QKeyEvent, QMouseEvent

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.comms.ros_codecs import get_subscription_qos_spec, validate_ros_drive_topic
from movis_gcs.comms.ros_transport import RosTransport
from movis_gcs.controllers.cac_manual_controller import (
    CacManualController,
    DEFAULT_SAFE_TELEOP_CORE_PATH,
    load_safe_teleop_core_module,
)
from movis_gcs.core.config_loader import load_config
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    ConnectionState,
    ControlMode,
    DriveCommand,
    SafetyState,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager
from movis_gcs.ui.main_window import MainWindow


class _FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.t = start

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += dt


class _FakeArbiterTransport(TransportInterface):
    """Deterministic in-memory transport recording /teleop/cmd_vel & arbiter calls."""

    def __init__(self, connected: bool = True) -> None:
        self._connected = connected
        self.drive_commands: List[DriveCommand] = []
        self.stops: List[str] = []
        self.select_teleop_callbacks: List[Callable[[bool, str], None]] = []
        self.select_none_count: int = 0
        self.rearm_count: int = 0
        self.arm_attempts: List[Dict[str, float]] = []
        self._on_conn: Optional[Callable[[ConnectionState], None]] = None

    @property
    def name(self) -> str:
        return "FakeArbiterTransport"

    @property
    def is_mock(self) -> bool:
        return False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def connect(self) -> bool:
        self._connected = True
        if self._on_conn:
            self._on_conn(ConnectionState.CONNECTED)
        return True

    def disconnect(self, reason: str = "disconnect") -> None:
        _ = reason
        self._connected = False
        if self._on_conn:
            self._on_conn(ConnectionState.DISCONNECTED)

    def simulate_loss(self) -> None:
        self._connected = False
        if self._on_conn:
            self._on_conn(ConnectionState.LOST)

    def set_safety_callbacks(
        self,
        *,
        on_connection_change=None,
        on_rc_override_change=None,
        on_power_loss_change=None,
    ) -> None:
        self._on_conn = on_connection_change
        _ = (on_rc_override_change, on_power_loss_change)

    def send_drive_command(self, cmd: DriveCommand) -> Tuple[bool, str]:
        if not self._connected:
            return False, "Disconnected"
        self.drive_commands.append(cmd)
        return True, "OK"

    def send_stop(self, reason: str) -> Tuple[bool, str]:
        self.stops.append(reason)
        return True, "STOP sent"

    def send_arm_command(self, targets: Dict[str, float]) -> Tuple[bool, str]:
        self.arm_attempts.append(dict(targets))
        return False, "Actuators are read-only"

    def send_rearm(self) -> Tuple[bool, str]:
        if not self._connected:
            return False, "Disconnected"
        self.rearm_count += 1
        return True, "Re-armed"

    def send_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        _ = mode
        return True, "OK"

    def request_select_teleop(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        if not self._connected:
            if on_done:
                on_done(False, "Disconnected")
            return False, "Disconnected"
        if on_done is not None:
            self.select_teleop_callbacks.append(on_done)
        return True, "Pending"

    def request_select_none(self) -> Tuple[bool, str]:
        self.select_none_count += 1
        return True, "OK"

    def tick(self, dt: float) -> None:
        _ = dt

    def last_vel(self) -> Tuple[float, float]:
        assert self.drive_commands, "No drive commands recorded"
        c = self.drive_commands[-1]
        return (c.linear_mps, c.angular_rps)


def _make_harness():
    cfg = load_config("cac2026_manual", transport_override="ros2_sim")
    assert cfg.ros_simulation is not None
    clock = _FakeClock()
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    logger = EventLogger(cfg.logging, enable_file=False)
    transport = _FakeArbiterTransport(connected=True)
    safety = SafetyManager(
        transport,
        store,
        logger,
        read_only=False,
        allow_autonomous=cfg.ros_simulation.allow_autonomous_mode,
        allow_actuator_commands=cfg.ros_simulation.allow_actuator_commands,
    )
    ctrl = CacManualController(
        cfg.drive, cfg.ros_simulation, safety, transport, logger, clock=clock
    )

    def _on_conn(state: ConnectionState) -> None:
        if state != ConnectionState.CONNECTED:
            ctrl.on_connection_lost(state.value)
        safety.on_connection_state_changed(state)

    transport.set_safety_callbacks(on_connection_change=_on_conn)
    # Feed healthy initial arbiter & Gazebo watchdog status (active_source='none')
    ctrl.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})
    ctrl.on_gz_watchdog_status({"watchdog_tripped": False, "require_zero_reset": False})
    return cfg, clock, store, transport, safety, ctrl


def _enable_manual(transport: _FakeArbiterTransport, ctrl: CacManualController) -> None:
    ok, _ = ctrl.request_manual_mode()
    assert ok is True
    assert len(transport.select_teleop_callbacks) >= 1
    cb = transport.select_teleop_callbacks.pop()
    cb(True, "Teleop selected")
    ctrl.on_arbiter_status({"active_source": "teleop", "watchdog_tripped": False})
    assert ctrl.is_control_enabled is True


# ---------------------------------------------------------------------------
# 1-4. Profile separation, zero /cmd_vel, /teleop/cmd_vel only, zero ground_truth
# ---------------------------------------------------------------------------


def test_default_cac2026_profile_remains_strictly_read_only():
    cfg = load_config("cac2026", transport_override="ros2_sim")
    assert cfg.ros_simulation is not None
    assert cfg.ros_simulation.read_only_mode is True
    assert cfg.ros_simulation.arbiter_mode is False
    assert cfg.ros_simulation.allow_autonomous_mode is False
    assert cfg.ros_simulation.allow_actuator_commands is False
    assert "/cmd_vel" in cfg.ros_simulation.forbidden_drive_topics
    assert "/ground_truth/pose" not in cfg.ros_simulation.subscriptions.values()

    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    logger = EventLogger(cfg.logging, enable_file=False)
    rt = RosTransport(cfg, store, logger)
    assert rt.is_read_only is True
    assert rt.is_arbiter_mode is False
    ok_d, _ = rt.send_drive_command(DriveCommand(0.1, 0.0, 0.0, "TEST"))
    ok_a, _ = rt.send_arm_command({"loader_lift_joint": -1.0})
    assert ok_d is False
    assert ok_a is False


def test_opt_in_cac2026_manual_profile_and_safety_boundaries():
    cfg = load_config("cac2026_manual", transport_override="ros2_sim")
    assert cfg.ros_simulation is not None
    rs = cfg.ros_simulation
    assert rs.read_only_mode is False
    assert rs.arbiter_mode is True
    assert rs.allow_autonomous_mode is False
    assert rs.allow_actuator_commands is False
    assert rs.drive_cmd_topic == "/teleop/cmd_vel"
    assert rs.arm_cmd_topics == {}
    assert "/cmd_vel" in rs.forbidden_drive_topics
    assert "/cac_rover/arbited_cmd_vel" in rs.forbidden_drive_topics
    assert "/cac_rover/diff_drive_cmd_vel" in rs.forbidden_drive_topics
    assert "/ground_truth/pose" not in rs.subscriptions.values()
    assert cfg.drive.default_linear_mps == pytest.approx(0.10)
    assert cfg.drive.default_angular_rps == pytest.approx(0.30)
    assert cfg.drive.max_linear_mps == pytest.approx(0.35)
    assert cfg.drive.max_angular_rps == pytest.approx(1.50)
    assert cfg.drive.command_rate_hz == pytest.approx(20.0)
    assert get_subscription_qos_spec("cac2026_manual", "map").durability == "transient_local"
    assert get_subscription_qos_spec("cac2026_manual", "arbiter_status").reliability == "reliable"
    assert get_subscription_qos_spec("cac2026_manual", "gz_watchdog_status").reliability == "reliable"

    # Reuses tested reference SafeTeleopCore module directly
    assert DEFAULT_SAFE_TELEOP_CORE_PATH.is_file()
    mod = load_safe_teleop_core_module()
    assert hasattr(mod, "SafeTeleopCore") and hasattr(mod, "SafeTeleopConfig")


def test_never_allows_direct_cmd_vel_publisher_or_actuators():
    cfg = load_config("cac2026_manual", transport_override="ros2_sim")
    assert cfg.ros_simulation is not None

    for bad_topic in ("/cmd_vel", "/cac_rover/arbited_cmd_vel", "/cac_rover/diff_drive_cmd_vel"):
        with pytest.raises(ValueError):
            validate_ros_drive_topic(
                bad_topic,
                cfg.ros_simulation.forbidden_drive_topics,
                cfg.safety.protected_bridge_topics,
            )

        bad_rs = dataclasses.replace(cfg.ros_simulation, drive_cmd_topic=bad_topic)
        bad_cfg = dataclasses.replace(cfg, ros_simulation=bad_rs)
        store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
        logger = EventLogger(cfg.logging, enable_file=False)
        with pytest.raises(ValueError):
            RosTransport(bad_cfg, store, logger)

    # RosTransport on valid cac2026_manual blocks actuator publishing
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    logger = EventLogger(cfg.logging, enable_file=False)
    rt = RosTransport(cfg, store, logger)
    assert rt.is_arbiter_mode is True
    ok_arm, reason = rt.send_arm_command({"loader_lift_joint": -1.2})
    assert ok_arm is False
    assert "read-only" in reason.lower()


# ---------------------------------------------------------------------------
# 5-7. Explicit manual selection, arbiter confirmation gate, Shift deadman
# ---------------------------------------------------------------------------


def test_explicit_manual_selection_and_no_motion_before_arbiter_confirms():
    _, clock, _, transport, safety, ctrl = _make_harness()

    # Starts in MONITOR / STANDBY — zero movement even if Shift+W held
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.permission_state == "STANDBY"
    assert ctrl.is_control_enabled is False
    assert len(transport.select_teleop_callbacks) == 0

    ctrl.set_shift_held(True)
    ctrl.set_keyboard_direction("forward", True)
    ctrl.tick(0.05)
    assert all(c.linear_mps == 0.0 and c.angular_rps == 0.0 for c in transport.drive_commands)
    ctrl.set_keyboard_direction("forward", False)
    ctrl.set_shift_held(False)

    # Request MANUAL — still MUST NOT move before arbiter callback confirms
    ok, _ = ctrl.request_manual_mode()
    assert ok is True
    assert ctrl.is_select_pending is True
    assert ctrl.permission_state == "SELECTING..."
    assert ctrl.is_control_enabled is False
    assert safety.control_mode == ControlMode.MONITOR

    ctrl.set_shift_held(True)
    ctrl.set_keyboard_direction("forward", True)
    ctrl.tick(0.05)
    assert all(c.linear_mps == 0.0 and c.angular_rps == 0.0 for c in transport.drive_commands)

    # If arbiter rejects select_teleop, stays strictly locked in MONITOR
    cb = transport.select_teleop_callbacks.pop()
    cb(False, "Arbiter busy")
    assert ctrl.is_control_enabled is False
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.permission_state == "STANDBY"

    # Now confirm select_teleop cleanly
    ctrl.set_keyboard_direction("forward", False)
    ctrl.set_shift_held(False)
    _enable_manual(transport, ctrl)
    assert ctrl.permission_state == "CONTROL ENABLED"
    assert safety.control_mode == ControlMode.MANUAL

    # Direction WITHOUT Shift still yields zero
    ctrl.set_keyboard_direction("forward", True)
    ctrl.tick(0.05)
    assert transport.last_vel() == (0.0, 0.0)

    # Shift + W moves forward at conservative 0.10 m/s
    ctrl.set_shift_held(True)
    assert transport.last_vel() == pytest.approx((0.10, 0.0))

    # Releasing Shift while W is still held immediately zeros
    ctrl.set_shift_held(False)
    assert transport.last_vel() == (0.0, 0.0)
    clock.advance(0.05)
    ctrl.tick(0.05)
    assert transport.last_vel() == (0.0, 0.0)


# ---------------------------------------------------------------------------
# 8-12. WASD, Arrows, Auto-repeat ignored, Mouse hold & release outside button
# ---------------------------------------------------------------------------


def test_keyboard_wasd_arrows_autorepeat_and_mouse_release_outside_button(qtbot):
    win = MainWindow(profile="cac2026_manual", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.show()
    qtbot.wait(30)

    assert win.cac_manual is not None
    # Verify AUTONOMOUS button is visibly disabled
    assert win.drive_panel._mode_buttons[ControlMode.AUTONOMOUS].isEnabled() is False
    ok_auto, _ = win.safety.can_set_control_mode(ControlMode.AUTONOMOUS)
    assert ok_auto is False

    # Feed healthy arbiter + gz status so mock window can enable MANUAL
    win.cac_manual.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})
    win.cac_manual.on_gz_watchdog_status({"watchdog_tripped": False, "require_zero_reset": False})
    win._refresh_fast()
    assert win.top_bar.mode_badge.text() == "MONITOR"
    assert win.top_bar.safety_badge.text() == "STANDBY"

    # Press 'T' shortcut -> selects MANUAL in mock arbiter
    qtbot.keyPress(win, Qt.Key.Key_T)
    win.cac_manual.on_arbiter_status({"active_source": "teleop", "watchdog_tripped": False})
    win._refresh_fast()
    assert win.cac_manual.is_control_enabled is True
    assert win.top_bar.mode_badge.text() == "MANUAL"
    assert win.top_bar.safety_badge.text() == "CONTROL ENABLED"

    # Test WASD + Arrows with Shift deadman via Qt eventFilter
    def _send_key(etype: QEvent.Type, key: Qt.Key, autorepeat: bool = False) -> None:
        ev = QKeyEvent(etype, key, Qt.KeyboardModifier.NoModifier, "", autorepeat)
        win.eventFilter(win, ev)

    _send_key(QEvent.Type.KeyPress, Qt.Key.Key_Shift)
    for key, expected in (
        (Qt.Key.Key_W, (0.10, 0.0)),
        (Qt.Key.Key_S, (-0.10, 0.0)),
        (Qt.Key.Key_A, (0.0, 0.30)),
        (Qt.Key.Key_D, (0.0, -0.30)),
        (Qt.Key.Key_Up, (0.10, 0.0)),
        (Qt.Key.Key_Down, (-0.10, 0.0)),
        (Qt.Key.Key_Left, (0.0, 0.30)),
        (Qt.Key.Key_Right, (0.0, -0.30)),
    ):
        _send_key(QEvent.Type.KeyPress, key)
        assert win.cac_manual.core.compute_command() == pytest.approx(expected)
        # Auto-repeat release MUST be ignored while key is physically held
        _send_key(QEvent.Type.KeyRelease, key, autorepeat=True)
        assert win.cac_manual.core.compute_command() == pytest.approx(expected)
        # Real release stops immediately
        _send_key(QEvent.Type.KeyRelease, key, autorepeat=False)
        assert win.cac_manual.core.compute_command() == (0.0, 0.0)

    # Auto-repeat press without real press MUST be ignored
    _send_key(QEvent.Type.KeyPress, Qt.Key.Key_W, autorepeat=True)
    assert win.cac_manual.core.compute_command() == (0.0, 0.0)
    _send_key(QEvent.Type.KeyRelease, Qt.Key.Key_Shift)

    # Mouse hold-to-drive button press & normal release
    fwd_btn = win.drive_panel._pad_buttons["forward"]
    assert fwd_btn.isEnabled() is True
    fwd_btn.pressed.emit()
    assert win.cac_manual.core.compute_command() == pytest.approx((0.10, 0.0))
    fwd_btn.released.emit()
    assert win.cac_manual.core.compute_command() == (0.0, 0.0)

    # Mouse hold-to-drive button pressed, then released OUTSIDE the button (global MouseButtonRelease)
    left_btn = win.drive_panel._pad_buttons["left"]
    left_btn.pressed.emit()
    assert win.cac_manual.core.compute_command() == pytest.approx((0.0, 0.30))
    outside_release = QMouseEvent(
        QEvent.Type.MouseButtonRelease,
        QPointF(5.0, 5.0),
        QPointF(5.0, 5.0),
        Qt.MouseButton.LeftButton,
        Qt.MouseButton.NoButton,
        Qt.KeyboardModifier.NoModifier,
    )
    win.eventFilter(win.vision_panel, outside_release)
    assert win.cac_manual.mouse_direction is None
    assert win.cac_manual.core.compute_command() == (0.0, 0.0)

    # Focus loss immediately zeros active Shift+W motion
    _send_key(QEvent.Type.KeyPress, Qt.Key.Key_Shift)
    _send_key(QEvent.Type.KeyPress, Qt.Key.Key_W)
    assert win.cac_manual.core.compute_command() == pytest.approx((0.10, 0.0))
    win.eventFilter(win, QEvent(QEvent.Type.WindowDeactivate))
    assert win.cac_manual.deadman_active is False
    assert win.cac_manual.core.compute_command() == (0.0, 0.0)

    # 'N' key returns to MONITOR cleanly
    win.eventFilter(win, QEvent(QEvent.Type.WindowActivate))
    _send_key(QEvent.Type.KeyPress, Qt.Key.Key_N)
    win._refresh_fast()
    assert win.safety.control_mode == ControlMode.MONITOR
    assert win.top_bar.mode_badge.text() == "MONITOR"
    assert win.top_bar.safety_badge.text() == "STANDBY"


# ---------------------------------------------------------------------------
# 14-19. STOP, MONITOR transition, disconnect/reconnect, arbiter & GZ watchdogs
# ---------------------------------------------------------------------------


def test_stop_monitor_disconnect_reconnect_and_watchdogs():
    _, clock, _, transport, safety, ctrl = _make_harness()
    _enable_manual(transport, ctrl)

    # Hold Shift + forward -> moving
    ctrl.set_shift_held(True)
    ctrl.set_keyboard_direction("forward", True)
    assert transport.last_vel() == pytest.approx((0.10, 0.0))

    # STOP latches STOPPED, forces MONITOR, sends zero + /drive_arbiter/stop
    safety.trigger_software_stop("Test STOP")
    assert safety.state == SafetyState.STOP_LATCHED
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.permission_state == "STOPPED"
    assert transport.last_vel() == (0.0, 0.0)
    assert len(transport.stops) >= 1

    # Cannot enter MANUAL while STOP is latched
    ok_sel, msg_sel = ctrl.request_manual_mode()
    assert ok_sel is False
    assert "STOP" in msg_sel

    # Explicit RE-ARM clears STOP into STANDBY/MONITOR (zero motion)
    ok_rearm, _ = safety.request_rearm(operator_confirmed=True)
    assert ok_rearm is True
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.permission_state == "STANDBY"

    # Re-select MANUAL, then transition MANUAL -> MONITOR calls select_none
    _enable_manual(transport, ctrl)
    prev_none = transport.select_none_count
    ctrl.request_monitor_mode("Operator switched to MONITOR")
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.is_control_enabled is False
    assert transport.select_none_count == prev_none + 1
    assert transport.last_vel() == (0.0, 0.0)

    # Disconnect immediately drops to DISCONNECTED; reconnect MUST NOT auto-resume
    _enable_manual(transport, ctrl)
    ctrl.set_shift_held(True)
    ctrl.set_keyboard_direction("forward", True)
    assert transport.last_vel() == pytest.approx((0.10, 0.0))

    transport.simulate_loss()
    assert ctrl.permission_state == "DISCONNECTED"
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.is_control_enabled is False

    transport.connect()
    ctrl.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})
    ctrl.tick(0.05)
    assert ctrl.permission_state == "STANDBY"
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.is_control_enabled is False
    assert transport.last_vel() == (0.0, 0.0)

    # Arbiter 300 ms watchdog fault drops MANUAL -> MONITOR and shows WATCHDOG FAULT
    _enable_manual(transport, ctrl)
    ctrl.set_shift_held(True)
    ctrl.set_keyboard_direction("forward", True)
    ctrl.on_arbiter_status({"active_source": "none", "watchdog_tripped": True})
    assert ctrl.permission_state == "WATCHDOG FAULT"
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.is_control_enabled is False
    assert transport.last_vel() == (0.0, 0.0)

    # Clear arbiter fault, re-enable MANUAL, then trip Gazebo 400 ms watchdog
    ctrl.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})
    _enable_manual(transport, ctrl)
    ctrl.set_shift_held(True)
    ctrl.set_keyboard_direction("left", True)
    ctrl.on_gz_watchdog_status({"watchdog_tripped": True, "require_zero_reset": True})
    assert ctrl.permission_state == "WATCHDOG FAULT"
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.is_control_enabled is False
    assert transport.last_vel() == (0.0, 0.0)

    # Cannot select MANUAL while Gazebo watchdog fault is active
    ok_gz, _ = ctrl.request_manual_mode()
    assert ok_gz is False

    # Arbiter status timeout (>1.0 s stale) drops active MANUAL cleanly
    ctrl.on_gz_watchdog_status({"watchdog_tripped": False, "require_zero_reset": False})
    ctrl.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})
    _enable_manual(transport, ctrl)
    clock.advance(1.5)
    ctrl.tick(0.05)
    assert safety.control_mode == ControlMode.MONITOR
    assert ctrl.permission_state == "DISCONNECTED"


# ---------------------------------------------------------------------------
# 20-23. Invalid command rejection, hard velocity ceilings, shutdown, actuators
# ---------------------------------------------------------------------------


def test_invalid_inputs_hard_velocity_ceilings_and_shutdown():
    _, _, _, transport, safety, ctrl = _make_harness()
    _enable_manual(transport, ctrl)

    # Hard velocity ceiling enforcement (<= 0.35 m/s linear, <= 1.50 rad/s angular)
    assert ctrl.set_linear_speed(2.5) == pytest.approx(0.35)
    assert ctrl.set_angular_speed(9.9) == pytest.approx(1.50)

    ctrl.set_shift_held(True)
    ctrl.set_keyboard_direction("forward", True)
    ctrl.set_keyboard_direction("left", True)
    assert transport.last_vel() == pytest.approx((0.35, 1.50))

    # Invalid speed values rejected (NaN, Inf, negative, bool) without weakening limits
    before_inv = ctrl.invalid_input_count
    ctrl.set_linear_speed(float("nan"))
    ctrl.set_linear_speed(float("inf"))
    ctrl.set_linear_speed(-0.5)
    ctrl.set_angular_speed(float("nan"))
    assert ctrl.invalid_input_count >= before_inv + 4
    assert ctrl.linear_speed == pytest.approx(0.35)
    assert ctrl.angular_speed == pytest.approx(1.50)

    # Invalid direction & deadman inputs reject and immediately zero motion
    ok_dir, _ = ctrl.set_keyboard_direction("diagonal", True)
    assert ok_dir is False
    assert transport.last_vel() == (0.0, 0.0)

    ok_dm, _ = ctrl.set_shift_held("yes")  # type: ignore[arg-type]
    assert ok_dm is False
    assert transport.last_vel() == (0.0, 0.0)

    # Malformed arbiter/gz status ignored safely
    inv_before = ctrl.invalid_input_count
    ctrl.on_arbiter_status("not-a-dict")
    ctrl.on_gz_watchdog_status(12345)
    assert ctrl.invalid_input_count >= inv_before + 2

    # Actuator commands strictly blocked
    can_arm, arm_reason = safety.can_command_arm()
    assert can_arm is False
    assert "read-only" in arm_reason.lower()

    # Shutdown hook sends zero velocity and STOP
    stops_before = len(transport.stops)
    ctrl.on_app_closing()
    assert transport.last_vel() == (0.0, 0.0)
    assert len(transport.stops) == stops_before + 1
    assert ctrl.is_control_enabled is False


def test_mainwindow_close_and_space_esc_stop_and_readonly_actuators(qtbot):
    win = MainWindow(profile="cac2026_manual", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.show()
    qtbot.wait(30)

    assert win.cac_manual is not None
    # Actuators strictly read-only
    ok_act, msg_act = win.arm.command_actuator("loader_lift_joint", -1.0)
    assert ok_act is False
    assert "Phase" in msg_act or "read-only" in msg_act.lower()

    # Space & Esc both latch STOP
    win.cac_manual.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})
    win.cac_manual.on_gz_watchdog_status({"watchdog_tripped": False, "require_zero_reset": False})
    qtbot.keyPress(win, Qt.Key.Key_T)
    win.cac_manual.on_arbiter_status({"active_source": "teleop", "watchdog_tripped": False})
    assert win.cac_manual.is_control_enabled is True

    qtbot.keyPress(win, Qt.Key.Key_Space)
    win._refresh_fast()
    assert win.safety.state == SafetyState.STOP_LATCHED
    assert win.top_bar.safety_badge.text() == "STOPPED"

    # Re-arm via top bar clears STOP into STANDBY/MONITOR
    qtbot.mouseClick(win.top_bar.rearm_button, Qt.MouseButton.LeftButton)
    win._refresh_fast()
    assert win.safety.state == SafetyState.ARMED
    assert win.safety.control_mode == ControlMode.MONITOR
    assert win.top_bar.safety_badge.text() == "STANDBY"

    # Esc latches STOP too
    qtbot.keyPress(win, Qt.Key.Key_T)
    win.cac_manual.on_arbiter_status({"active_source": "teleop", "watchdog_tripped": False})
    qtbot.keyPress(win, Qt.Key.Key_Escape)
    win._refresh_fast()
    assert win.safety.state == SafetyState.STOP_LATCHED

    # Clean close sends STOP and disconnects
    win.close()
    assert win.transport.is_connected is False
    assert any(r.kind == "STOP" for r in win.transport.command_log)
