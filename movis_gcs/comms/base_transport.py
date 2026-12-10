"""Abstract transport interface decoupling GCS logic from backend implementations."""

from __future__ import annotations

import abc
from typing import Dict, Tuple

from movis_gcs.core.telemetry_models import ControlMode, DriveCommand


class TransportInterface(abc.ABC):
    """Contract implemented by MockTransport (Milestone 1) and RosTransport (Milestone 2)."""

    @property
    @abc.abstractmethod
    def name(self) -> str:
        """Human-readable transport name."""

    @property
    @abc.abstractmethod
    def is_mock(self) -> bool:
        """True if this transport generates offline mock data."""

    @property
    @abc.abstractmethod
    def is_connected(self) -> bool:
        """True if the transport link is currently established."""

    @abc.abstractmethod
    def connect(self) -> bool:
        """Establish connection (simulated for MockTransport)."""

    @abc.abstractmethod
    def disconnect(self, reason: str = "Operator disconnect") -> None:
        """Close connection cleanly."""

    @abc.abstractmethod
    def send_drive_command(self, cmd: DriveCommand) -> Tuple[bool, str]:
        """Transmit a velocity command. Returns (accepted, message)."""

    @abc.abstractmethod
    def send_stop(self, reason: str) -> Tuple[bool, str]:
        """Transmit an immediate software STOP command."""

    @abc.abstractmethod
    def send_arm_command(self, targets: Dict[str, float]) -> Tuple[bool, str]:
        """Transmit arm/mechanism targets. Returns (accepted, message)."""

    @abc.abstractmethod
    def send_rearm(self) -> Tuple[bool, str]:
        """Request explicit re-arm after safety checks pass."""

    @abc.abstractmethod
    def send_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        """Notify backend of active control mode."""

    @abc.abstractmethod
    def tick(self, dt: float) -> None:
        """Advance transport state / poll incoming telemetry."""
