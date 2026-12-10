"""Abstract interface for profile-specific arm/mechanism controllers."""

from __future__ import annotations

import abc
from typing import Dict, Tuple


class ArmControllerInterface(abc.ABC):
    """Common contract implemented independently by 2-servo physical and 5-actuator sim controllers."""

    @property
    @abc.abstractmethod
    def kind(self) -> str:
        """Identifier: 'physical_2servo' or 'sim_5dof'."""

    @property
    @abc.abstractmethod
    def has_position_feedback(self) -> bool:
        """True only when measured position feedback exists."""

    @property
    @abc.abstractmethod
    def mechanisms_enabled(self) -> bool:
        """True only when EXCAVATE / DUMP actions are enabled in firmware/profile."""

    @abc.abstractmethod
    def command_actuator(self, name: str, value: float) -> Tuple[bool, str]:
        """Validate, clamp/interlock, and dispatch a single actuator target."""

    @abc.abstractmethod
    def command_neutral_or_home(self) -> Tuple[bool, str]:
        """Return actuators to configured safe home/neutral pose."""

    @abc.abstractmethod
    def trigger_mechanism_action(self, action: str) -> Tuple[bool, str]:
        """Trigger EXCAVATE or DUMP — strictly rejected while mechanisms_enabled is False."""

    @abc.abstractmethod
    def current_targets(self) -> Dict[str, float]:
        """Return currently commanded targets."""
