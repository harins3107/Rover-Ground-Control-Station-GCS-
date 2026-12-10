"""Control-mode manager coordinating MONITOR, MANUAL, and AUTONOMOUS transitions."""

from __future__ import annotations

from typing import Tuple

from movis_gcs.core.telemetry_models import ControlMode
from movis_gcs.safety.safety_manager import SafetyManager


class ControlModeManager:
    """Thin facade routing mode changes strictly through SafetyManager."""

    def __init__(self, safety: SafetyManager) -> None:
        self._safety = safety

    @property
    def current_mode(self) -> ControlMode:
        return self._safety.control_mode

    def request_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        return self._safety.set_control_mode(mode)

    def force_monitor(self) -> None:
        self._safety.set_control_mode(ControlMode.MONITOR)
