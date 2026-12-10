"""Phase 4 automated tests: Autonomous mission integration + 3-DOF loader/hopper actuators.

Covers Section 16 (Autonomous), Section 17 (Actuators), and Section 18 (Unified UI & safety)
deterministically offline without moving the simulated rover.
"""

from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional, Tuple

import pytest
from PySide6.QtCore import Qt

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.comms.ros_codecs import get_subscription_qos_spec
from movis_gcs.comms.ros_transport import RosTransport
from movis_gcs.controllers.cac_actuator_controller import (
    AUTHORITATIVE_TOPICS,
    CacActuatorController,
    GATE_CLOSED_RAD,
    GATE_OPEN_RAD,
    SAFE_RAMP_VELOCITY_RPS,
    STOWED_POSITIONS_RAD,
    URDF_MAX_VELOCITY_RPS,
)
from movis_gcs.controllers.cac_manual_controller import CacManualController
from movis_gcs.controllers.cac_mission_controller import CacMissionController
from movis_gcs.core.config_loader import load_config
from movis_gcs.core.config_schema import SimThreeActuatorLoaderConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    ArmTelemetry,
    ConnectionState,
    ControlMode,
    DataStatus,
    DriveCommand,
    SafetyState,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager
from movis_gcs.ui.main_window import MainWindow


class _FakeClock:
    def __init__(self, start: float = 200.0) -> None:
        self.t = start

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += dt


class _FakeOpsTransport(TransportInterface):
    """In-memory transport recording drive, actuator, arbiter, and mission calls."""

    def __init__(self, connected: bool = True) -> None:
        self._connected = connected
        self.drive_cmds: List[DriveCommand] = []
        self.arm_cmds: List[Dict[str, float]] = []
        self.stops: List[str] = []
        self.mission_actions: List[str] = []
        self.select_teleop_cbs: List[Callable[[bool, str], None]] = []
        self.select_mission_cbs: List[Callable[[bool, str], None]] = []
        self.select_none_count: int = 0
        self._on_conn: Optional[Callable[[ConnectionState], None]] = None

    @property
    def name(self) -> str:
        return "FakeOpsTransport"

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

    def set_safety_callbacks(self, *, on_connection_change=None, on_rc_override_change=None, on_power_loss_change=None) -> None:
        self._on_conn = on_connection_change
        _ = (on_rc_override_change, on_power_loss_change)

    def send_drive_command(self, cmd: DriveCommand) -> Tuple[bool, str]:
        if not self._connected:
            return False, "Disconnected"
        self.drive_cmds.append(cmd)
        return True, "OK"

    def send_stop(self, reason: str) -> Tuple[bool, str]:
        self.stops.append(reason)
        return True, "STOP sent"

    def send_arm_command(self, targets: Dict[str, float]) -> Tuple[bool, str]:
        if not self._connected:
            return False, "Disconnected"
        self.arm_cmds.append(dict(targets))
        return True, "OK"

    def send_rearm(self) -> Tuple[bool, str]:
        return (True, "Re-armed") if self._connected else (False, "Disconnected")

    def send_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        _ = mode
        return True, "OK"

    def request_select_teleop(self, on_done=None) -> Tuple[bool, str]:
        if not self._connected:
            if on_done:
                on_done(False, "Disconnected")
            return False, "Disconnected"
        if on_done:
            self.select_teleop_cbs.append(on_done)
        return True, "Pending"

    def request_select_mission(self, on_done=None) -> Tuple[bool, str]:
        if not self._connected:
            if on_done:
                on_done(False, "Disconnected")
            return False, "Disconnected"
        if on_done:
            self.select_mission_cbs.append(on_done)
        return True, "Pending"

    def request_select_none(self) -> Tuple[bool, str]:
        self.select_none_count += 1
        return True, "OK"

    def request_mission_action(self, action: str) -> Tuple[bool, str]:
        if not self._connected:
            return False, "Disconnected"
        self.mission_actions.append(action)
        return True, f"Requested /mission/{action}"

    def tick(self, dt: float) -> None:
        _ = dt


def _make_ops_harness():
    cfg = load_config("cac2026_ops", transport_override="ros2_sim")
    assert cfg.ros_simulation is not None
    assert isinstance(cfg.arm, SimThreeActuatorLoaderConfig)
    clock = _FakeClock()
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, clock=clock)
    logger = EventLogger(cfg.logging, enable_file=False)
    transport = _FakeOpsTransport(connected=True)
    safety = SafetyManager(
        transport,
        store,
        logger,
        read_only=False,
        allow_autonomous=True,
        allow_actuator_commands=True,
    )
    manual = CacManualController(cfg.drive, cfg.ros_simulation, safety, transport, logger, clock=clock)
    drive_moving = [False]
    mission_ref: List[Optional[CacMissionController]] = [None]
    actuators = CacActuatorController(
        cfg.arm,
        safety,
        transport,
        store,
        logger,
        clock=clock,
        is_drive_moving_fn=lambda: drive_moving[0],
        is_mission_active_fn=lambda: bool(mission_ref[0] is not None and mission_ref[0].is_mission_active),
    )
    mission = CacMissionController(
        safety, transport, store, logger, manual, actuators, clock=clock
    )
    mission_ref[0] = mission

    def _on_conn(state: ConnectionState) -> None:
        if state != ConnectionState.CONNECTED:
            manual.on_connection_lost(state.value)
            actuators.on_connection_lost(state.value)
            mission.on_connection_lost(state.value)
        safety.on_connection_state_changed(state)

    transport.set_safety_callbacks(on_connection_change=_on_conn)
    manual.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})
    manual.on_gz_watchdog_status({"watchdog_tripped": False, "require_zero_reset": False})
    return cfg, clock, store, transport, safety, manual, actuators, mission, drive_moving


def _publish_joints(store: TelemetryStore, clock: _FakeClock, joints: Dict[str, float]) -> None:
    store.update_arm(
        ArmTelemetry(
            kind="sim_3dof_loader",
            commanded={},
            measured=dict(joints),
            has_feedback=True,
            calibrated=True,
            mechanisms_enabled=False,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=clock(),
        )
    )


def _arm_manual(transport: _FakeOpsTransport, manual: CacManualController) -> None:
    ok, _ = manual.request_manual_mode()
    assert ok is True
    cb = transport.select_teleop_cbs.pop()
    cb(True, "Teleop selected")
    manual.on_arbiter_status({"active_source": "teleop", "watchdog_tripped": False})
    assert manual.is_control_enabled is True


# ---------------------------------------------------------------------------
# Section 17: Authoritative Profile, Actuator Limits, Ramping, Interlocks, STOP
# ---------------------------------------------------------------------------


def test_cac2026_ops_profile_topics_limits_and_zero_ground_truth():
    cfg = load_config("cac2026_ops", transport_override="ros2_sim")
    assert cfg.ros_simulation is not None
    rs = cfg.ros_simulation
    assert rs.read_only_mode is False
    assert rs.arbiter_mode is True
    assert rs.allow_autonomous_mode is True
    assert rs.allow_actuator_commands is True
    assert rs.mission_control_enabled is True
    assert rs.drive_cmd_topic == "/teleop/cmd_vel"
    assert "/cmd_vel" in rs.forbidden_drive_topics
    assert "/ground_truth/pose" not in rs.subscriptions.values()
    assert rs.arm_cmd_topics == AUTHORITATIVE_TOPICS
    assert rs.mission_status_topic == "/mission/status"
    assert get_subscription_qos_spec("cac2026_ops", "mission_status").reliability == "reliable"

    assert isinstance(cfg.arm, SimThreeActuatorLoaderConfig)
    assert cfg.arm.actuators["loader_lift_joint"].min_val == pytest.approx(-2.10)
    assert cfg.arm.actuators["loader_lift_joint"].max_val == pytest.approx(0.50)
    assert cfg.arm.actuators["loader_lift_joint"].home_val == pytest.approx(-1.45)
    assert cfg.arm.actuators["loader_bucket_joint"].min_val == pytest.approx(-1.20)
    assert cfg.arm.actuators["loader_bucket_joint"].max_val == pytest.approx(2.00)
    assert cfg.arm.actuators["loader_bucket_joint"].home_val == pytest.approx(0.90)
    assert cfg.arm.actuators["hopper_gate_joint"].min_val == pytest.approx(0.00)
    assert cfg.arm.actuators["hopper_gate_joint"].max_val == pytest.approx(1.70)
    assert cfg.arm.actuators["hopper_gate_joint"].home_val == pytest.approx(0.00)

    # RosTransport accepts cac2026_ops cleanly without sending any command on init
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    logger = EventLogger(cfg.logging, enable_file=False)
    rt = RosTransport(cfg, store, logger)
    assert rt.is_arbiter_mode is True
    assert len(rt.command_log) == 0


def test_actuator_startup_limits_nan_stale_conflict_velocity_timeout_stop_stow():
    _, clock, store, transport, safety, manual, act, _, drive_moving = _make_ops_harness()

    # 1. Zero actuator commands emitted on startup
    assert len(transport.arm_cmds) == 0

    # 2. Rejected in MONITOR mode
    _publish_joints(store, clock, STOWED_POSITIONS_RAD)
    ok_mon, _ = act.command_actuator("loader_lift_joint", -1.20)
    assert ok_mon is False
    assert len(transport.arm_cmds) == 0

    # Enter MANUAL mode
    _arm_manual(transport, manual)

    # 3. Reject NaN, Inf, bool, unknown joint, and out-of-range targets
    for bad_val in (float("nan"), float("inf"), float("-inf"), True, -2.50, 0.90):
        ok_bad, _ = act.command_actuator("loader_lift_joint", bad_val)  # type: ignore[arg-type]
        assert ok_bad is False
    assert act.command_actuator("hopper_gate_joint", -0.10)[0] is False
    assert act.command_actuator("hopper_gate_joint", 2.00)[0] is False
    assert act.command_actuator("nonexistent_joint", 0.0)[0] is False
    assert len(transport.arm_cmds) == 0

    # 4. Reject while rover drive is actively moving
    drive_moving[0] = True
    ok_drv, msg_drv = act.command_actuator("loader_lift_joint", -1.20)
    assert ok_drv is False
    assert "zero velocity" in msg_drv.lower() or "stop rover" in msg_drv.lower()
    drive_moving[0] = False

    # 5. Reject stale joint feedback (> 1.5 s)
    clock.advance(2.5)
    ok_stale, msg_stale = act.command_actuator("loader_lift_joint", -1.20)
    assert ok_stale is False
    assert "stale" in msg_stale.lower()

    # 6. Fresh feedback -> bounded ramped move honoring URDF velocity limits
    _publish_joints(store, clock, STOWED_POSITIONS_RAD)
    ok_move, _ = act.command_actuator("loader_lift_joint", -0.95)
    assert ok_move is True
    assert act.is_moving is True
    assert act.motion_state == "MOVING"

    # 7. Reject conflicting command to another joint while lift is actively ramping
    ok_conf, msg_conf = act.command_actuator("loader_bucket_joint", 0.50)
    assert ok_conf is False
    assert "conflicting" in msg_conf.lower()

    # Step ramp at 20 Hz and verify step-to-step velocity NEVER exceeds URDF max (1.5 rad/s)
    prev_sp = transport.arm_cmds[-1]["loader_lift_joint"]
    dt = 0.05
    for _ in range(30):
        clock.advance(dt)
        _publish_joints(
            store,
            clock,
            {"loader_lift_joint": prev_sp, "loader_bucket_joint": 0.90, "hopper_gate_joint": 0.0},
        )
        act.tick(dt)
        sp = transport.arm_cmds[-1]["loader_lift_joint"]
        step_vel = abs(sp - prev_sp) / dt
        assert step_vel <= URDF_MAX_VELOCITY_RPS["loader_lift_joint"] + 1e-6
        assert -2.10 <= sp <= 0.50
        prev_sp = sp
        if not act.is_moving:
            break
    assert act.is_moving is False
    assert prev_sp == pytest.approx(-0.95, abs=0.02)

    # 8. Explicit STOP mid-ramp holds live measured angle cleanly
    ok_g, _ = act.command_gate_open()
    assert ok_g is True
    clock.advance(0.15)
    _publish_joints(
        store,
        clock,
        {"loader_lift_joint": -0.95, "loader_bucket_joint": 0.90, "hopper_gate_joint": 0.35},
    )
    act.tick(0.05)
    ok_stop, _ = act.stop_motion("Test stop")
    assert ok_stop is True
    assert act.is_moving is False
    assert act.stop_acknowledged is True
    assert transport.arm_cmds[-1]["hopper_gate_joint"] == pytest.approx(0.35, abs=1e-4)

    # 9. Command tracking timeout halts cleanly and reports FAULT
    ok_b, _ = act.command_actuator("loader_bucket_joint", 0.20)
    assert ok_b is True
    # Keep measured angle stuck at 0.90 past timeout_sec
    for _ in range(130):
        clock.advance(0.05)
        _publish_joints(
            store,
            clock,
            {"loader_lift_joint": -0.95, "loader_bucket_joint": 0.90, "hopper_gate_joint": 0.35},
        )
        act.tick(0.05)
        if not act.is_moving:
            break
    assert act.is_moving is False
    assert act.motion_state == "FAULT"
    assert "timeout" in act.fault_reason.lower()

    # 10. Coordinated STOW ramps cleanly back to (-1.45, +0.90, 0.00)
    ok_stow, _ = act.command_neutral_or_home()
    assert ok_stow is True
    assert act.motion_state == "STOWING"
    for _ in range(40):
        clock.advance(0.05)
        cur = transport.arm_cmds[-1]
        _publish_joints(
            store,
            clock,
            {
                "loader_lift_joint": cur.get("loader_lift_joint", -0.95),
                "loader_bucket_joint": cur.get("loader_bucket_joint", 0.90),
                "hopper_gate_joint": cur.get("hopper_gate_joint", 0.35),
            },
        )
        act.tick(0.05)
        if not act.is_moving:
            break
    assert act.motion_state == "STOWED"
    last = transport.arm_cmds[-1]
    assert last["loader_lift_joint"] == pytest.approx(STOWED_POSITIONS_RAD["loader_lift_joint"], abs=0.02)
    assert last["loader_bucket_joint"] == pytest.approx(STOWED_POSITIONS_RAD["loader_bucket_joint"], abs=0.02)
    assert last["hopper_gate_joint"] == pytest.approx(GATE_CLOSED_RAD, abs=0.02)

    # 11. Disconnect & reconnect emit ZERO actuator commands automatically
    cmds_before_loss = len(transport.arm_cmds)
    transport.simulate_loss()
    transport.connect()
    act.tick(0.05)
    assert len(transport.arm_cmds) == cmds_before_loss


# ---------------------------------------------------------------------------
# Section 16: Autonomous Mode Arbitration, Mission Lifecycle & Global STOP
# ---------------------------------------------------------------------------


def test_autonomous_readiness_exclusive_arbitration_lifecycle_and_global_stop():
    _, clock, store, transport, safety, manual, act, mission, _ = _make_ops_harness()

    # 1. Cannot enter AUTONOMOUS before /mission/status confirms controller connected
    ok_no_mc, _ = mission.request_autonomous_mode()
    assert ok_no_mc is False

    # Feed live READY /mission/status
    mission.on_mission_status(
        {
            "mission_name": "CAC 2026 Competition Dig-Carry-Unload",
            "state": "READY",
            "stage": "STANDBY",
            "cycle": 0,
            "total_cycles": 2,
            "progress_pct": 0.0,
            "ready": True,
            "readiness_reasons": [],
            "fault_reason": "",
        }
    )
    assert mission.mission_state == "READY"
    assert mission.is_autonomous_ready is True

    # 2. Cannot overlap MANUAL and AUTONOMOUS while deadman is held
    _arm_manual(transport, manual)
    manual.set_shift_held(True)
    ok_overlap, msg_ov = mission.request_autonomous_mode()
    assert ok_overlap is False
    assert "deadman" in msg_ov.lower()
    manual.set_shift_held(False)

    # 3. MANUAL -> AUTONOMOUS must deselect teleop and confirm active_source='none' first
    ok_handoff1, _ = mission.request_autonomous_mode()
    assert ok_handoff1 is False  # arbiter hasn't yet published active_source='none'
    assert transport.select_none_count >= 1
    manual.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})

    # Now MONITOR -> AUTONOMOUS requests /drive_arbiter/select_mission
    ok_auto, _ = mission.request_autonomous_mode()
    assert ok_auto is True
    assert len(transport.select_mission_cbs) == 1
    # Before arbiter confirms, START is strictly blocked
    assert mission.start_mission()[0] is False

    # Arbiter confirms mission ownership
    cb_m = transport.select_mission_cbs.pop()
    cb_m(True, "Mission selected")
    manual.on_arbiter_status({"active_source": "mission", "watchdog_tripped": False})
    assert safety.control_mode == ControlMode.AUTONOMOUS

    # 4. Explicit START -> sends /mission/start (never reports RUNNING until /mission/status confirms!)
    assert mission.start_mission()[0] is True
    assert transport.mission_actions[-1] == "start"
    assert mission.mission_state == "READY"  # still READY until controller publishes RUNNING!

    mission.on_mission_status(
        {
            "state": "RUNNING",
            "stage": "LOWER_BUCKET",
            "cycle": 1,
            "total_cycles": 2,
            "progress_pct": 20.0,
            "ready": True,
            "stationary_heartbeat_active": True,
        }
    )
    assert mission.mission_state == "RUNNING"
    assert mission.is_mission_active is True

    # Manual actuators are blocked while autonomous mission is RUNNING
    _publish_joints(store, clock, STOWED_POSITIONS_RAD)
    ok_act_during_auto, _ = act.command_actuator("loader_lift_joint", -1.20)
    assert ok_act_during_auto is False

    # 5. PAUSE -> PAUSED -> RESUME -> ABORT
    assert mission.pause_mission()[0] is True
    assert transport.mission_actions[-1] == "pause"
    mission.on_mission_status({"state": "PAUSED", "stage": "LOWER_BUCKET", "ready": True})
    assert mission.is_mission_paused is True
    assert mission.resume_mission()[0] is True
    assert transport.mission_actions[-1] == "resume"

    mission.on_mission_status({"state": "RUNNING", "stage": "LOWER_BUCKET", "ready": True})
    prev_none = transport.select_none_count
    assert mission.abort_mission("Test abort")[0] is True
    assert transport.mission_actions[-1] == "abort"
    assert transport.select_none_count == prev_none + 1

    # 6. Global STOP independently stops manual, arbiter, mission, and actuators with ACKs
    mission.on_mission_status({"state": "RUNNING", "stage": "NAVIGATE_TO_DIG", "ready": True})
    acks = mission.trigger_global_stop("Global STOP test")
    assert safety.state == SafetyState.STOP_LATCHED
    assert safety.control_mode == ControlMode.MONITOR
    assert acks["manual"] == "ACK"
    assert acks["arbiter"] == "ACK"
    assert acks["actuators"] == "ACK"
    assert acks["mission"] in ("SENT", "ACK")
    assert "stop" in transport.mission_actions
    assert len(transport.stops) >= 1

    # 7. Disconnect marks mission UNAVAILABLE and reconnect does NOT auto-resume
    transport.simulate_loss()
    assert mission.mission_state == "UNAVAILABLE"
    assert mission.is_controller_connected is False
    transport.connect()
    assert safety.control_mode == ControlMode.MONITOR
    assert mission.is_mission_active is False


# ---------------------------------------------------------------------------
# Unified UI Headless Smoke Test (MONITOR + MANUAL + AUTONOMOUS + LOADER)
# ---------------------------------------------------------------------------


def test_unified_cac2026_ops_ui_panels_and_profile_switching(qtbot):
    win = MainWindow(profile="cac2026_ops", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.show()
    qtbot.wait(30)

    assert win.config.profile_name == "cac2026_ops"
    assert win.cac_manual is not None
    assert win.cac_actuators is not None
    assert win.cac_mission is not None
    assert win.mission_panel.isVisible() is True
    assert win.drive_panel._mode_buttons[ControlMode.AUTONOMOUS].isEnabled() is True
    assert win.safety.control_mode == ControlMode.MONITOR

    # Expand loader actuator panel and verify 3 joints + per-joint STOP + Gate Open/Close + STOW
    win.actuator_panel.set_expanded(True)
    qtbot.wait(20)
    assert set(win.actuator_panel._sliders.keys()) == {
        "loader_lift_joint",
        "loader_bucket_joint",
        "hopper_gate_joint",
    }
    assert set(win.actuator_panel._joint_stop_btns.keys()) == {
        "loader_lift_joint",
        "loader_bucket_joint",
        "hopper_gate_joint",
    }
    assert win.actuator_panel._gate_open_btn is not None
    assert win.actuator_panel._gate_close_btn is not None
    assert win.actuator_panel._stop_all_btn is not None

    # Space triggers Global STOP across all subsystems
    qtbot.keyPress(win, Qt.Key.Key_Space)
    win._refresh_fast()
    assert win.safety.state == SafetyState.STOP_LATCHED
    assert win.cac_actuators.stop_acknowledged is True

    # Switching back to default cac2026 preserves strictly READ-ONLY mode & hides MissionPanel
    win.switch_profile("cac2026", transport="mock")
    qtbot.wait(30)
    assert win.safety.is_read_only is True
    assert win.mission_panel.isVisible() is False
    assert win.cac_mission is None
    assert win.cac_actuators is None

    # Switching to cac2026_manual preserves Phase 3 manual-only behavior (AUTONOMOUS disabled)
    win.switch_profile("cac2026_manual", transport="mock")
    qtbot.wait(30)
    assert win.safety.is_read_only is False
    assert win.safety.allow_autonomous is False
    assert win.safety.allow_actuator_commands is False
    assert win.mission_panel.isVisible() is False
    assert win.drive_panel._mode_buttons[ControlMode.AUTONOMOUS].isEnabled() is False
