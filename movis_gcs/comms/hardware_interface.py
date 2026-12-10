"""Future-ready Jetson/ESP32 hardware communication contract (Milestone 2+ reference).

This module deliberately contains NO `serial` / `pyserial` imports and opens NO ports.
The Jetson hardware bridge will be implemented as a separate ROS 2 Jazzy package;
this contract defines the shared logical state vocabulary expected from that bridge.
"""

from __future__ import annotations

import abc
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class Esp32ProtocolSpec:
    """Reference parameters from the supplied ESP32 firmware spec (unverified on as-built MCU)."""

    baud_rate: int = 115200
    host_watchdog_ms: int = 300
    ibus_watchdog_ms: int = 300
    rc_override_ch5_threshold: int = 1500
    pwm_min: int = -255
    pwm_max: int = 255
    protocol_version_current: int = 1
    protocol_version_proposed: int = 2


@dataclass(frozen=True)
class HardwareBridgeHealth:
    """Logical health summary published by the future Jetson hardware bridge."""

    jetson_online: bool = False
    esp32_connected: bool = False
    serial_rtt_ms: Optional[float] = None
    mcu_mode: str = "UNKNOWN"
    rc_override_active: bool = False
    bus_power_present: Optional[bool] = None
    aux_estop_engaged: Optional[bool] = None


class HardwareBridgeContract(abc.ABC):
    """Abstract interface describing capabilities provided by the separate Jetson ROS 2 bridge."""

    @abc.abstractmethod
    def get_bridge_health(self) -> HardwareBridgeHealth:
        """Return latest hardware bridge health snapshot."""
