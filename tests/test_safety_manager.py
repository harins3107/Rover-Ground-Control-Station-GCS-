"""SafetyManager tests: disarmed startup, STOP latch, explicit Re-Arm, link loss, RC override, power loss."""

from __future__ import annotations

from movis_gcs.core.telemetry_models import ControlMode, SafetyState


def test_starts_disarmed_and_rejects_drive(physical_stack):
    safety = physical_stack["safety"]
    drive = physical_stack["drive"]
    transport = physical_stack["transport"]
    transport.connect()

    assert safety.state == SafetyState.DISARMED
    assert safety.control_mode == ControlMode.MONITOR

    ok, _ = drive.set_direction_held("forward", True)
    assert ok is False
    assert all(c.kind != "DRIVE" for c in transport.command_log)


def test_stop_latches_and_requires_explicit_rearm(physical_stack):
    safety = physical_stack["safety"]
    modes = physical_stack["modes"]
    drive = physical_stack["drive"]
    transport = physical_stack["transport"]
    transport.connect()

    # Arm and enter MANUAL
    assert safety.request_rearm(operator_confirmed=True)[0] is True
    assert modes.request_mode(ControlMode.MANUAL)[0] is True
    assert drive.set_direction_held("forward", True)[0] is True

    # Trigger Software STOP
    safety.trigger_software_stop("Test STOP")
    assert safety.state == SafetyState.STOP_LATCHED
    assert safety.control_mode == ControlMode.MONITOR
    assert drive.deadman_active is False

    # Drive commands remain rejected while STOP latched
    assert drive.set_direction_held("forward", True)[0] is False
    assert modes.request_mode(ControlMode.MANUAL)[0] is False

    # Re-arm rejected without explicit confirmation
    assert safety.request_rearm(operator_confirmed=False)[0] is False
    assert safety.state == SafetyState.STOP_LATCHED

    # Explicit re-arm succeeds into safe MONITOR mode (never auto-MANUAL)
    assert safety.request_rearm(operator_confirmed=True)[0] is True
    assert safety.state == SafetyState.ARMED
    assert safety.control_mode == ControlMode.MONITOR


def test_connection_loss_stops_motion_and_reconnect_does_not_auto_resume(physical_stack):
    safety = physical_stack["safety"]
    modes = physical_stack["modes"]
    drive = physical_stack["drive"]
    transport = physical_stack["transport"]

    transport.connect()
    assert safety.request_rearm(operator_confirmed=True)[0] is True
    assert modes.request_mode(ControlMode.MANUAL)[0] is True
    assert drive.set_direction_held("forward", True)[0] is True

    # Simulate unexpected link drop
    transport.simulate_connection_loss()
    assert safety.state == SafetyState.LINK_LOST
    assert safety.control_mode == ControlMode.MONITOR
    assert drive.deadman_active is False

    # Reconnect must stay DISARMED and NOT auto-resume motion
    transport.connect()
    assert safety.state == SafetyState.DISARMED
    assert safety.control_mode == ControlMode.MONITOR
    assert drive.set_direction_held("forward", True)[0] is False


def test_rc_override_and_power_rail_loss_require_rearm_after_recovery(physical_stack):
    safety = physical_stack["safety"]
    modes = physical_stack["modes"]
    transport = physical_stack["transport"]
    transport.connect()

    assert safety.request_rearm(operator_confirmed=True)[0] is True
    assert modes.request_mode(ControlMode.MANUAL)[0] is True

    # Engage RC override
    transport.set_rc_override(True)
    assert safety.state == SafetyState.RC_OVERRIDE
    assert safety.control_mode == ControlMode.MONITOR
    assert safety.request_rearm(operator_confirmed=True)[0] is False

    # Clear RC override -> remains DISARMED until explicit re-arm
    transport.set_rc_override(False)
    assert safety.state == SafetyState.DISARMED
    assert safety.request_rearm(operator_confirmed=True)[0] is True

    # Power rail loss (E-Stop / rail fault) -> restore -> remains DISARMED
    transport.set_power_rail_loss(True)
    assert safety.state == SafetyState.POWER_RAIL_LOSS
    assert safety.request_rearm(operator_confirmed=True)[0] is False

    transport.set_power_rail_loss(False)
    assert safety.state == SafetyState.DISARMED
    assert safety.control_mode == ControlMode.MONITOR
    assert safety.request_rearm(operator_confirmed=True)[0] is True
