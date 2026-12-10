"""Future-ready ROS 2 Jazzy transport contract (Milestone 2 — NOT active in Milestone 1).

This module deliberately contains NO `rclpy` imports so Milestone 1 remains
100% standalone and offline. Milestone 2 will implement `RosTransport`
conforming to this contract using standard ROS 2 messages first.
"""

from __future__ import annotations

import abc
from dataclasses import dataclass
from typing import Tuple

from movis_gcs.comms.base_transport import TransportInterface


@dataclass(frozen=True)
class RosTopicContract:
    """Standard ROS 2 topic/service endpoints consumed by the future RosTransport."""

    teleop_cmd_vel: str = "/teleop/cmd_vel"
    teleop_arm_cmd: str = "/teleop/arm_cmd"
    software_stop_service: str = "/hw/software_stop"
    arm_system_service: str = "/hw/arm_system"
    control_mode_service: str = "/hw/control_mode"
    odom_topic: str = "/odometry/filtered"
    imu_topic: str = "/imu"
    joint_states_topic: str = "/joint_states"
    scan_topic: str = "/scan_filtered"
    camera_topic: str = "/camera/image"
    battery_topic: str = "/hw/battery_state"
    diagnostics_topic: str = "/diagnostics"
    mission_state_topic: str = "/mission_state"
    mission_status_topic: str = "/mission_status"
    localization_status_topic: str = "/localization/status"


class RosTransportContract(TransportInterface, abc.ABC):
    """Abstract base for the Milestone 2 ROS 2 Jazzy transport implementation."""

    @property
    def is_mock(self) -> bool:
        return False

    @abc.abstractmethod
    def validate_arbiter_isolation(self, protected_topics: Tuple[str, ...]) -> None:
        """Verify no publisher targets protected Jetson bridge/arbiter output topics."""
