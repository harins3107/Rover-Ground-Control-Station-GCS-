"""Tests verifying independence of Physical 2-Servo vs Simulation 5-Actuator arm controllers."""

from __future__ import annotations

from movis_gcs.controllers.arm_physical_2servo import PhysicalTwoServoController
from movis_gcs.controllers.arm_sim_5dof import SimFiveActuatorController
from movis_gcs.core.telemetry_models import ControlMode


def test_physical_two_servo_controller_limits_open_loop_and_disabled_actions(physical_stack):
    cfg = physical_stack["cfg"]
    transport = physical_stack["transport"]
    safety = physical_stack["safety"]
    modes = physical_stack["modes"]

    arm = PhysicalTwoServoController(cfg.arm, safety, transport, physical_stack["logger"])
    assert arm.kind == "physical_2servo"
    assert arm.has_position_feedback is False
    assert arm.mechanisms_enabled is False

    # Rejected while disarmed
    transport.connect()
    assert arm.command_actuator("servo_1", 1600)[0] is False

    # Arm + MANUAL
    assert safety.request_rearm(operator_confirmed=True)[0] is True
    assert modes.request_mode(ControlMode.MANUAL)[0] is True

    # Unknown actuator (sim joint name) must be rejected
    assert arm.command_actuator("boom_joint", 0.5)[0] is False

    # Pulse clamping to configured min_us..max_us (1000..2000)
    assert arm.command_actuator("servo_1", 2500)[0] is True
    assert arm.current_targets()["servo_1"] == 2000.0
    assert arm.command_actuator("servo_2", 400)[0] is True
    assert arm.current_targets()["servo_2"] == 1000.0

    # Uncalibrated presets and EXCAVATE/DUMP remain strictly locked
    assert arm.apply_preset("dig")[0] is False
    assert arm.trigger_mechanism_action("EXCAVATE")[0] is False
    assert arm.trigger_mechanism_action("DUMP")[0] is False


def test_sim_five_actuator_controller_interlocks_and_disabled_actions(sim_stack):
    cfg = sim_stack["cfg"]
    transport = sim_stack["transport"]
    safety = sim_stack["safety"]
    modes = sim_stack["modes"]
    store = sim_stack["store"]

    arm = SimFiveActuatorController(cfg.arm, safety, transport, store, sim_stack["logger"])
    assert arm.kind == "sim_5dof"
    assert arm.has_position_feedback is True
    assert arm.mechanisms_enabled is False

    transport.connect()
    assert safety.request_rearm(operator_confirmed=True)[0] is True
    assert modes.request_mode(ControlMode.MANUAL)[0] is True

    # Physical servo name must be rejected
    assert arm.command_actuator("servo_1", 1500)[0] is False

    # Interlock: cannot push plate while gate is closed
    ok, msg = arm.command_actuator("pusher_joint", 0.40)
    assert ok is False
    assert "Interlock" in msg

    # Open gate and advance mock feedback -> pusher now allowed
    assert arm.command_actuator("gate_joint", 1.40)[0] is True
    for _ in range(25):
        transport.tick(0.1)
    assert arm.command_actuator("pusher_joint", 0.40)[0] is True
    for _ in range(15):
        transport.tick(0.1)

    # Interlock: cannot close gate while pusher is extended
    ok, msg = arm.command_actuator("gate_joint", 0.0)
    assert ok is False
    assert "Interlock" in msg

    # Retract pusher -> closing gate succeeds
    assert arm.command_actuator("pusher_joint", 0.0)[0] is True
    for _ in range(15):
        transport.tick(0.1)
    assert arm.command_actuator("gate_joint", 0.0)[0] is True

    # EXCAVATE / DUMP remain disabled in Milestone 1
    assert arm.trigger_mechanism_action("EXCAVATE")[0] is False
    assert arm.trigger_mechanism_action("DUMP")[0] is False
