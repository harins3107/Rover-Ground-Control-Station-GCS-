"""Isolated ROS 2 Jazzy physical manual-control transport (Phase 1C).

Strict isolation & safety invariants:
- Accepts ONLY `profile_name == "physical_manual"` with `ros_physical` config.
- Leaves `profile_physical.yaml` strictly offline/mock and leaves `RosTransport`
  (simulation / CAC profiles) 100% untouched.
- Zero `pyserial` imports; communicates exclusively with Jetson `velocity_gate` +
  `esp32_bridge` over ROS 2 Jazzy DDS.
- Blocks all direct `/cmd_vel` and `/cmd_vel_safe` publishing via `validate_ros_drive_topic`.
- Unconditionally blocks all actuator commands in Phase 1.
"""

from __future__ import annotations

import math
import time
from collections import deque
from typing import Callable, Deque, Dict, Optional, Tuple

from movis_gcs.comms.mock_transport import RecordedCommand
from movis_gcs.comms.ros_codecs import validate_ros_drive_topic
from movis_gcs.comms.ros_interface import RosTransportContract
from movis_gcs.core.config_schema import GcsConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    ConnectionState,
    ControlMode,
    DataStatus,
    DriveCommand,
    ImuTelemetry,
    LinkTelemetry,
    MissionTelemetry,
    MotorId,
    OdometryTelemetry,
    PowerTelemetry,
    RosDiagnosticsTelemetry,
    SensorHealthEntry,
)
from movis_gcs.core.telemetry_store import TelemetryStore


class PhysicalRosTransport(RosTransportContract):
    """Thin opt-in ROS 2 transport for Phase 1 physical manual driving via Jetson `velocity_gate`."""

    def __init__(
        self,
        config: GcsConfig,
        store: TelemetryStore,
        logger: EventLogger,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        if config.profile_name not in ("physical_manual", "cac2027_ops") or config.ros_physical is None:
            raise ValueError(
                "PhysicalRosTransport is strictly restricted to opt-in physical ROS 2 profiles "
                "('physical_manual', 'cac2027_ops'). Default 'physical' profile remains offline mock-only."
            )
        self._cfg = config
        self._phys_cfg = config.ros_physical
        validate_ros_drive_topic(
            self._phys_cfg.drive_cmd_topic,
            self._phys_cfg.forbidden_drive_topics,
            config.safety.protected_bridge_topics,
        )

        self._store = store
        self._logger = logger
        self._clock = clock or time.monotonic
        self._worker = None
        self._connected = False
        self._connection_state = ConnectionState.DISCONNECTED
        self._resume_confirmed = False
        self.command_log: Deque[RecordedCommand] = deque(maxlen=500)

        self._on_connection_change: Optional[Callable[[ConnectionState], None]] = None
        self._on_rc_override_change: Optional[Callable[[bool, int], None]] = None
        self._on_gate_status: Optional[Callable[[Dict[str, object]], None]] = None
        self._on_esp32_status: Optional[Callable[[Dict[str, object]], None]] = None
        self._on_stop_ack: Optional[Callable[[bool, str], None]] = None
        self._publish_disconnected_state()

    def validate_arbiter_isolation(self, protected_topics: Tuple[str, ...]) -> None:
        validate_ros_drive_topic(
            self._phys_cfg.drive_cmd_topic,
            self._phys_cfg.forbidden_drive_topics,
            protected_topics,
        )

    def set_safety_callbacks(
        self,
        *,
        on_connection_change: Optional[Callable[[ConnectionState], None]] = None,
        on_rc_override_change: Optional[Callable[[bool, int], None]] = None,
        on_power_loss_change: Optional[Callable[[bool], None]] = None,
    ) -> None:
        self._on_connection_change = on_connection_change
        self._on_rc_override_change = on_rc_override_change
        _ = on_power_loss_change

    def set_physical_status_callbacks(
        self,
        *,
        on_gate_status: Optional[Callable[[Dict[str, object]], None]] = None,
        on_esp32_status: Optional[Callable[[Dict[str, object]], None]] = None,
        on_stop_ack: Optional[Callable[[bool, str], None]] = None,
    ) -> None:
        self._on_gate_status = on_gate_status
        self._on_esp32_status = on_esp32_status
        self._on_stop_ack = on_stop_ack

    @property
    def name(self) -> str:
        return "PhysicalRosTransport (ROS 2 Physical)"

    @property
    def is_mock(self) -> bool:
        return False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def connect(self) -> bool:
        if self._worker is not None and self._worker.isRunning():
            return True

        from movis_gcs.comms.physical_ros_worker import PhysicalRosWorkerThread

        self._connection_state = ConnectionState.CONNECTING
        self._resume_confirmed = False
        self._store.update_link(
            LinkTelemetry(
                connection_state=ConnectionState.CONNECTING,
                transport_name=self.name,
                is_mock=False,
                watchdog_ok=False,
                mcu_mode="CONNECTING",
                status=DataStatus.UNAVAILABLE,
            )
        )

        self._worker = PhysicalRosWorkerThread(
            config=self._cfg,
            store=self._store,
            logger=self._logger,
            on_connection_change=self._handle_worker_conn_change,
            on_gate_status=self._handle_gate_status,
            on_esp32_status=self._handle_esp32_status,
        )
        self._worker.start()
        ok, msg = self._worker.wait_until_ready(timeout_sec=5.0)
        if not ok:
            self._logger.error("PhysicalRosTransport", f"Failed to start ROS 2 physical worker: {msg}")
            self.disconnect("Startup failure")
            return False
        self._logger.info(
            "PhysicalRosTransport",
            f"Physical ROS 2 worker active on {self._phys_cfg.drive_cmd_topic} (awaiting Jetson velocity_gate + esp32_bridge).",
        )
        return True

    def disconnect(self, reason: str = "Operator disconnect") -> None:
        worker = self._worker
        self._worker = None
        if worker is not None:
            try:
                worker.enqueue_drive(0.0, 0.0)
                worker.enqueue_select_none()
                worker.request_shutdown()
                worker.wait(2500)
            except Exception:  # noqa: BLE001
                pass
        was_connected = self._connected
        self._connected = False
        self._resume_confirmed = False
        self._connection_state = ConnectionState.DISCONNECTED
        self._publish_disconnected_state()
        if was_connected:
            self._logger.warn("PhysicalRosTransport", f"Disconnected from physical ROS 2 stack ({reason}).")
        if self._on_connection_change is not None:
            self._on_connection_change(ConnectionState.DISCONNECTED)

    def _handle_worker_conn_change(self, state: ConnectionState) -> None:
        self._connection_state = state
        self._connected = state == ConnectionState.CONNECTED
        if not self._connected:
            self._resume_confirmed = False
            self._store.clear_camera_frame()
        if self._on_connection_change is not None:
            self._on_connection_change(state)

    def _handle_gate_status(self, status: Dict[str, object]) -> None:
        if status.get("stopped"):
            self._resume_confirmed = False
        if self._on_gate_status is not None:
            self._on_gate_status(status)

    def _handle_esp32_status(self, status: Dict[str, object]) -> None:
        if self._on_esp32_status is not None:
            self._on_esp32_status(status)

    # ------------------------------------------------- gate ownership & rearm

    def request_rearm_async(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        if not self._connected or self._worker is None:
            msg = "Physical ROS 2 transport is not connected"
            if on_done is not None:
                on_done(False, msg)
            return False, msg

        def _wrapped(ok: bool, msg: str) -> None:
            self._resume_confirmed = bool(ok)
            if on_done is not None:
                on_done(ok, msg)

        now = self._clock()
        self._worker.enqueue_resume(_wrapped)
        self.command_log.append(RecordedCommand(timestamp=now, kind="GATE_RESUME", payload={}))
        return True, "Requested /velocity_gate/resume"

    def request_select_teleop(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        if not self._connected or self._worker is None:
            msg = "Physical ROS 2 transport is not connected"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        now = self._clock()
        self._worker.enqueue_select_teleop(on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind="SELECT_TELEOP", payload={}))
        return True, "Requested /velocity_gate/select_teleop"

    def request_select_none(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        now = self._clock()
        if self._worker is not None:
            self._worker.enqueue_select_none(on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind="SELECT_NONE", payload={}))
        return True, "Requested /velocity_gate/select_none"

    def request_select_auto(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        if not self._phys_cfg.allow_autonomous_mode:
            msg = "Autonomous mode is disabled in this physical profile"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        if not self._connected or self._worker is None:
            msg = "Physical ROS 2 transport is not connected"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        now = self._clock()
        self._worker.enqueue_select_auto(on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind="SELECT_AUTO", payload={}))
        return True, "Requested /velocity_gate/select_auto"

    def request_mission_stop(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        if self._phys_cfg.mission_control_mode != "stop_only":
            msg = "Mission STOP is not enabled in this profile"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        if self._worker is None:
            msg = "Physical ROS 2 worker is not running"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        now = self._clock()
        self._worker.enqueue_mission_stop(on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind="MISSION_STOP", payload={}))
        self._logger.warn("PhysicalRosTransport", "Mission STOP requested via /mission/stop.")
        return True, "Requested /mission/stop"

    def set_competition_no_video(self, enabled: bool) -> None:
        if self._worker is not None:
            self._worker.set_competition_no_video(bool(enabled))
        if enabled:
            self._store.clear_camera_frame()
        self._logger.info(
            "PhysicalRosTransport",
            f"Competition No-Video mode {'ENABLED (/camera/image unsubscribed)' if enabled else 'DISABLED'}.",
        )

    # --------------------------------------------------- TransportInterface API

    def send_drive_command(self, cmd: DriveCommand) -> Tuple[bool, str]:
        if not math.isfinite(cmd.linear_mps) or not math.isfinite(cmd.angular_rps):
            return False, "Rejected non-finite velocity command"
        if not self._connected or self._worker is None:
            return False, "Physical ROS 2 transport is not connected"

        now = self._clock()
        self._worker.enqueue_drive(cmd.linear_mps, cmd.angular_rps)
        self.command_log.append(
            RecordedCommand(
                timestamp=now,
                kind="DRIVE",
                payload={
                    "linear_mps": round(cmd.linear_mps, 4),
                    "angular_rps": round(cmd.angular_rps, 4),
                    "topic": self._phys_cfg.drive_cmd_topic,
                    "source": cmd.source,
                },
            )
        )
        pwm_est = self._mix_display_pwm(cmd.linear_mps, cmd.angular_rps)
        self._store.update_motor_command(
            linear_mps=cmd.linear_mps,
            angular_rps=cmd.angular_rps,
            wheel_pwm=pwm_est,
            source=f"ROS:{self._phys_cfg.drive_cmd_topic}",
            status=DataStatus.LIVE,
            timestamp=now,
        )
        return True, f"Published to {self._phys_cfg.drive_cmd_topic}"

    def send_stop(
        self,
        reason: str,
        *,
        on_done: Optional[Callable[[bool, str], None]] = None,
    ) -> Tuple[bool, str]:
        now = self._clock()
        self._resume_confirmed = False

        def _notify_stop_ack(ok: bool, msg: str) -> None:
            if on_done is not None:
                on_done(ok, msg)
            if self._on_stop_ack is not None:
                self._on_stop_ack(ok, msg)

        self.command_log.append(RecordedCommand(timestamp=now, kind="STOP", payload={"reason": reason}))
        self._store.update_motor_command(
            linear_mps=0.0,
            angular_rps=0.0,
            wheel_pwm={m: 0 for m in MotorId},
            source="ROS:SOFTWARE_STOP",
            status=DataStatus.LIVE if self._connected else DataStatus.UNAVAILABLE,
            timestamp=now if self._connected else None,
        )
        if self._worker is None:
            self._logger.error(
                "PhysicalRosTransport",
                f"STOP UNCONFIRMED — USE PHYSICAL E-STOP (ROS 2 worker not running; reason={reason}).",
            )
            _notify_stop_ack(False, "Physical ROS 2 worker is not running")
            return False, "STOP UNCONFIRMED — USE PHYSICAL E-STOP"

        self._worker.enqueue_stop(reason, on_done=_notify_stop_ack)
        self._logger.warn(
            "PhysicalRosTransport",
            f"Software STOP requested on {self._phys_cfg.drive_cmd_topic} + {self._phys_cfg.estop_topic} + "
            f"/velocity_gate/stop ({reason}); awaiting /velocity_gate/stop acknowledgement.",
        )
        return True, "Software STOP requested — awaiting /velocity_gate/stop confirmation"

    def send_arm_command(self, targets: Dict[str, float]) -> Tuple[bool, str]:
        _ = targets
        return False, "Blocked: all physical actuator commands are disabled in Phase 1 manual control"

    def send_rearm(self) -> Tuple[bool, str]:
        if not self._connected or self._worker is None:
            return False, "Cannot re-arm: physical ROS 2 transport is disconnected"
        if not self._resume_confirmed:
            return False, "Cannot re-arm: awaiting /velocity_gate/resume confirmation"
        now = self._clock()
        self._worker.enqueue_drive(0.0, 0.0)
        self.command_log.append(RecordedCommand(timestamp=now, kind="REARM", payload={}))
        self._logger.info("PhysicalRosTransport", "Physical transport re-armed into MONITOR (zero velocity).")
        return True, "Re-armed (Jetson velocity_gate confirmed)"

    def send_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        if mode == ControlMode.AUTONOMOUS and not self._phys_cfg.allow_autonomous_mode:
            return False, "Blocked: autonomous mode is disabled in Phase 1 physical manual control"
        now = self._clock()
        if mode != ControlMode.MANUAL and self._worker is not None:
            self._worker.enqueue_drive(0.0, 0.0)
        self.command_log.append(RecordedCommand(timestamp=now, kind="MODE", payload={"mode": mode.value}))
        return True, f"Mode set to {mode.value}"

    def tick(self, dt: float) -> None:
        _ = dt

    def _mix_display_pwm(self, linear_mps: float, angular_rps: float) -> Dict[MotorId, int]:
        max_lin = max(self._cfg.drive.max_linear_mps, 1e-6)
        max_ang = max(self._cfg.drive.max_angular_rps, 1e-6)
        v_norm = linear_mps / max_lin
        w_norm = angular_rps / max_ang
        left = v_norm - w_norm
        right = v_norm + w_norm
        scale = max(1.0, abs(left), abs(right))
        max_pwm = self._cfg.drive.max_pwm
        l_val = int(round((left / scale) * max_pwm))
        r_val = int(round((right / scale) * max_pwm))
        return {MotorId.FL: l_val, MotorId.RL: l_val, MotorId.FR: r_val, MotorId.RR: r_val}

    def _publish_disconnected_state(self) -> None:
        self._store.clear_camera_frame()
        self._store.update_link(
            LinkTelemetry(
                connection_state=self._connection_state,
                transport_name=self.name,
                is_mock=False,
                rtt_ms=None,
                watchdog_ok=False,
                rc_override=False,
                rc_ch5=None,
                mcu_mode="OFFLINE",
                status=DataStatus.UNAVAILABLE,
                timestamp=None,
            )
        )
        self._store.update_motor_command(
            linear_mps=0.0,
            angular_rps=0.0,
            wheel_pwm={m: 0 for m in MotorId},
            source="NONE",
            status=DataStatus.UNAVAILABLE,
            timestamp=None,
        )
        self._store.mark_encoders_unavailable()
        self._store.update_imu(ImuTelemetry(status=DataStatus.UNAVAILABLE))
        self._store.update_power(PowerTelemetry(status=DataStatus.UNAVAILABLE))
        self._store.update_odometry(OdometryTelemetry(status=DataStatus.UNAVAILABLE))
        self._store.update_mission(
            MissionTelemetry(
                state="UNAVAILABLE" if self._phys_cfg.mission_control_mode == "stop_only" else "DISABLED",
                operational_state="UNAVAILABLE" if self._phys_cfg.mission_control_mode == "stop_only" else "DISABLED",
                mission_control_mode=self._phys_cfg.mission_control_mode,
                note=(
                    "Awaiting /mission_state & /mission_status (STOP-only control)"
                    if self._phys_cfg.mission_control_mode == "stop_only"
                    else "Autonomous mission disabled in Phase 1 physical manual control"
                ),
                status=DataStatus.UNAVAILABLE,
            )
        )
        self._store.update_ros_diagnostics(RosDiagnosticsTelemetry(status=DataStatus.UNAVAILABLE))
        self._store.update_map_overlays((), ())
        for name in ("IMU", "Encoders", "LiDAR", "Camera", "Power ADC", "Localization"):
            self._store.update_sensor_health(
                SensorHealthEntry(name=name, status=DataStatus.UNAVAILABLE, detail="Physical ROS 2 disconnected")
            )
