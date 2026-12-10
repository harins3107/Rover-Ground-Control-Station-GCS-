"""Independent controller for the physical rover's 2-servo open-loop mechanism."""

from __future__ import annotations

import math
from typing import Dict, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.controllers.arm_base import ArmControllerInterface
from movis_gcs.core.config_schema import PhysicalTwoServoArmConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.safety.safety_manager import SafetyManager


class PhysicalTwoServoController(ArmControllerInterface):
    """Controls 2 independent open-loop RC servos (pulse widths in microseconds).

    Strictly independent of the 5-actuator simulation model:
    - Enforces `has_position_feedback == False` (open-loop commanded pulse widths only).
    - Blocks calibrated presets until `config.calibrated` is verified True.
    - Blocks `EXCAVATE` and `DUMP` while `config.mechanisms_enabled` is False.
    """

    def __init__(
        self,
        config: PhysicalTwoServoArmConfig,
        safety: SafetyManager,
        transport: TransportInterface,
        logger: EventLogger,
    ) -> None:
        self._cfg = config
        self._safety = safety
        self._transport = transport
        self._logger = logger
        self._targets: Dict[str, float] = {
            name: float(spec.neutral_us) for name, spec in config.servos.items()
        }

    @property
    def kind(self) -> str:
        return "physical_2servo"

    @property
    def has_position_feedback(self) -> bool:
        return self._cfg.has_position_feedback

    @property
    def calibrated(self) -> bool:
        return self._cfg.calibrated

    @property
    def mechanisms_enabled(self) -> bool:
        return self._cfg.mechanisms_enabled

    def current_targets(self) -> Dict[str, float]:
        return dict(self._targets)

    def command_actuator(self, name: str, value: float) -> Tuple[bool, str]:
        if name not in self._cfg.servos:
            return False, f"Unknown physical servo: {name!r}"
        if not math.isfinite(value):
            return False, f"Non-finite pulse width for {name}"
        ok, why = self._safety.can_command_arm()
        if not ok:
            return False, why

        spec = self._cfg.servos[name]
        clamped = float(max(spec.min_us, min(spec.max_us, int(round(value)))))
        sent, msg = self._transport.send_arm_command({name: clamped})
        if sent:
            self._targets[name] = clamped
            self._logger.info("ArmPhysical2Servo", f"Commanded {spec.label} -> {int(clamped)} us (open-loop).")
        return sent, msg

    def command_neutral_or_home(self) -> Tuple[bool, str]:
        ok, why = self._safety.can_command_arm()
        if not ok:
            return False, why
        targets = {name: float(spec.neutral_us) for name, spec in self._cfg.servos.items()}
        sent, msg = self._transport.send_arm_command(targets)
        if sent:
            self._targets.update(targets)
            self._logger.info("ArmPhysical2Servo", "Commanded both physical servos to neutral pulse width.")
        return sent, msg

    def apply_preset(self, preset_name: str) -> Tuple[bool, str]:
        if not self._cfg.calibrated:
            return False, "Presets locked: physical servo endpoints have not been calibrated on hardware"
        return False, f"Preset '{preset_name}' not defined"

    def trigger_mechanism_action(self, action: str) -> Tuple[bool, str]:
        if not self._cfg.mechanisms_enabled:
            return False, f"Action '{action}' unavailable: {self._cfg.mechanisms_note or 'disabled in firmware'}"
        return False, f"Action '{action}' is not implemented in Milestone 1"
