"""DriveController tests: hold-to-move, release zeroing, focus-loss zeroing, invalid commands."""

from __future__ import annotations

import math

from movis_gcs.core.telemetry_models import ControlMode


def _arm_manual(stack):
    stack["transport"].connect()
    assert stack["safety"].request_rearm(operator_confirmed=True)[0] is True
    assert stack["modes"].request_mode(ControlMode.MANUAL)[0] is True


def test_hold_produces_mock_commands_and_release_emits_zero(physical_stack):
    _arm_manual(physical_stack)
    drive = physical_stack["drive"]
    transport = physical_stack["transport"]

    ok, _ = drive.set_direction_held("forward", True)
    assert ok is True
    drive.tick(0.2)

    drive_cmds = [c for c in transport.command_log if c.kind == "DRIVE"]
    assert len(drive_cmds) >= 2
    assert drive_cmds[-1].payload["linear_mps"] > 0.0

    # Release must immediately send zero velocity
    drive.set_direction_held("forward", False)
    drive_cmds = [c for c in transport.command_log if c.kind == "DRIVE"]
    assert drive_cmds[-1].payload["linear_mps"] == 0.0
    assert drive_cmds[-1].payload["angular_rps"] == 0.0
    assert drive_cmds[-1].payload["source"] == "GCS_RELEASE_ZERO"


def test_focus_loss_and_app_close_stop_motion_immediately(physical_stack):
    _arm_manual(physical_stack)
    drive = physical_stack["drive"]
    transport = physical_stack["transport"]

    assert drive.set_direction_held("left", True)[0] is True
    drive.tick(0.1)
    assert drive.deadman_active is True

    # Focus loss immediately zeros
    drive.on_focus_lost()
    assert drive.deadman_active is False
    last_drive = [c for c in transport.command_log if c.kind == "DRIVE"][-1]
    assert last_drive.payload["linear_mps"] == 0.0
    assert last_drive.payload["angular_rps"] == 0.0
    assert last_drive.payload["source"] == "GCS_FOCUS_LOST_ZERO"

    # Re-hold and verify closeEvent safety stop
    assert drive.set_direction_held("reverse", True)[0] is True
    drive.on_app_closing()
    assert drive.deadman_active is False
    assert transport.command_log[-1].kind == "STOP"


def test_invalid_drive_commands_rejected(physical_stack):
    _arm_manual(physical_stack)
    drive = physical_stack["drive"]

    assert drive.set_direction_held("sideways", True)[0] is False
    assert drive.send_manual_velocity(math.nan, 0.0)[0] is False
    assert drive.send_manual_velocity(0.0, math.inf)[0] is False
    assert drive.send_manual_velocity(9.9, 0.0)[0] is False
    assert drive.send_manual_velocity(0.0, 5.0)[0] is False
