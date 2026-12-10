"""Independent controller for the 5-actuator simulation excavator & container model."""

from __future__ import annotations

import math
from typing import Dict, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.controllers.arm_base import ArmControllerInterface
from movis_gcs.core.config_schema import SimFiveActuatorArmConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager


class SimFiveActuatorController(ArmControllerInterface):
    """Controls the simulation URDF's 3-DOF excavator arm + rear gate + push plate.

    Enforces URDF joint bounds and container mechanical interlocks:
    - `pusher_joint` may only advance (> home_max) when `gate_joint` is measured open (>= gate_open_min).
    - `gate_joint` may only close (< gate_open_min) when `pusher_joint` is measured home (<= pusher_home_max).
    """

    def __init__(
        self,
        config: SimFiveActuatorArmConfig,
        safety: SafetyManager,
        transport: TransportInterface,
        store: TelemetryStore,
        logger: EventLogger,
    ) -> None:
        self._cfg = config
        self._safety = safety
        self._transport = transport
        self._store = store
        self._logger = logger
        self._targets: Dict[str, float] = {
            name: float(spec.home_val) for name, spec in config.actuators.items()
        }

    @property
    def kind(self) -> str:
        return "sim_5dof"

    @property
    def has_position_feedback(self) -> bool:
        return self._cfg.has_position_feedback

    @property
    def mechanisms_enabled(self) -> bool:
        return self._cfg.mechanisms_enabled

    def current_targets(self) -> Dict[str, float]:
        return dict(self._targets)

    def _measured_joint(self, name: str) -> float:
        snap = self._store.snapshot()
        val = snap.arm.measured.get(name)
        if val is not None:
            return float(val)
        return self._targets.get(name, 0.0)

    def command_actuator(self, name: str, value: float) -> Tuple[bool, str]:
        if name not in self._cfg.actuators:
            return False, f"Unknown simulation actuator: {name!r}"
        if not math.isfinite(value):
            return False, f"Non-finite setpoint for {name}"
        ok, why = self._safety.can_command_arm()
        if not ok:
            return False, why

        spec = self._cfg.actuators[name]
        clamped = max(spec.min_val, min(spec.max_val, float(value)))
        inter = self._cfg.interlocks

        # Mechanical container interlocks matching cac_sim/mission_state_machine.py
        if name == "pusher_joint" and clamped > inter.pusher_home_max_m:
            gate_pos = self._measured_joint("gate_joint")
            if gate_pos < inter.gate_open_min_rad:
                msg = (
                    f"Interlock blocked pusher ({clamped:.2f} m): rear gate measured "
                    f"{gate_pos:.2f} rad < {inter.gate_open_min_rad:.2f} rad open threshold"
                )
                self._logger.warn("ArmSim5DOF", msg)
                return False, msg

        if name == "gate_joint" and clamped < inter.gate_open_min_rad:
            pusher_pos = self._measured_joint("pusher_joint")
            if pusher_pos > inter.pusher_home_max_m:
                msg = (
                    f"Interlock blocked gate close ({clamped:.2f} rad): push plate measured "
                    f"{pusher_pos:.3f} m > {inter.pusher_home_max_m:.3f} m home threshold"
                )
                self._logger.warn("ArmSim5DOF", msg)
                return False, msg

        sent, msg = self._transport.send_arm_command({name: clamped})
        if sent:
            self._targets[name] = clamped
            self._logger.info("ArmSim5DOF", f"Commanded {spec.label} -> {clamped:.3f} {spec.unit}.")
        return sent, msg

    def command_neutral_or_home(self) -> Tuple[bool, str]:
        ok, why = self._safety.can_command_arm()
        if not ok:
            return False, why
        inter = self._cfg.interlocks
        # Respect interlock: if plate is extended, retract plate before closing gate
        pusher_pos = self._measured_joint("pusher_joint")
        targets = {
            "boom_joint": self._cfg.actuators["boom_joint"].home_val,
            "stick_joint": self._cfg.actuators["stick_joint"].home_val,
            "bucket_joint": self._cfg.actuators["bucket_joint"].home_val,
            "pusher_joint": self._cfg.actuators["pusher_joint"].home_val,
        }
        if pusher_pos <= inter.pusher_home_max_m:
            targets["gate_joint"] = self._cfg.actuators["gate_joint"].home_val
        sent, msg = self._transport.send_arm_command(targets)
        if sent:
            self._targets.update(targets)
            self._logger.info("ArmSim5DOF", "Commanded simulation arm/container toward STOW/HOME.")
        return sent, msg

    def trigger_mechanism_action(self, action: str) -> Tuple[bool, str]:
        if not self._cfg.mechanisms_enabled:
            return False, f"Action '{action}' unavailable: {self._cfg.mechanisms_note or 'disabled'}"
        return False, f"Action '{action}' is not implemented in Milestone 1"
