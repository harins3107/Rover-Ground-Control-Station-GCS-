"""ROS 2 Jazzy Simulation Transport (Milestone 2 — strictly simulation-only).

Safeguards enforced:
- Refuses to connect on the `physical` rover profile (physical remains offline-only).
- Validates drive command topic against forbidden bypass topics (`/cmd_vel`, `/cmd_vel_smoothed`,
  `/cmd_vel_muxed`, `/arbiter/cmd_vel`) so commands ALWAYS traverse `velocity_smoother` ->
  `collision_monitor` -> `/cmd_vel`.
- Runs `rclpy` strictly inside `RosWorkerThread` (never on the Qt GUI thread).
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


class RosTransport(RosTransportContract):
    """Live ROS 2 Jazzy transport targeting simulation profiles (M2, read-only CAC 2026, or opt-in CAC 2026 manual)."""

    def __init__(
        self,
        config: GcsConfig,
        store: TelemetryStore,
        logger: EventLogger,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        if config.profile_name not in ("simulation", "cac2026", "cac2026_manual", "cac2026_ops", "cac2027_sim") or config.ros_simulation is None:
            raise ValueError(
                "RosTransport is strictly restricted to simulation profiles "
                "('simulation', 'cac2026', 'cac2026_manual', 'cac2026_ops', 'cac2027_sim'). "
                "Physical rover profile remains offline-only."
            )
        self._cfg = config
        self._ros_cfg = config.ros_simulation
        self._read_only = bool(self._ros_cfg.read_only_mode)
        self._arbiter_mode = bool(self._ros_cfg.arbiter_mode) and not self._read_only
        self._allow_actuators = bool(self._ros_cfg.allow_actuator_commands) and not self._read_only
        self._mission_ctrl = bool(self._ros_cfg.mission_control_enabled) and not self._read_only
        validate_ros_drive_topic(
            self._ros_cfg.drive_cmd_topic,
            self._ros_cfg.forbidden_drive_topics,
            config.safety.protected_bridge_topics,
        )

        self._store = store
        self._logger = logger
        self._clock = clock or time.monotonic
        self._worker = None
        self._connected = False
        self._connection_state = ConnectionState.DISCONNECTED
        self._active_mission_state = "UNKNOWN"
        self.command_log: Deque[RecordedCommand] = deque(maxlen=500)

        self._on_connection_change: Optional[Callable[[ConnectionState], None]] = None
        self._on_arbiter_status: Optional[Callable[[object], None]] = None
        self._on_gz_watchdog_status: Optional[Callable[[object], None]] = None
        self._on_mission_status_json: Optional[Callable[[object], None]] = None
        self._publish_disconnected_state()

    @property
    def is_read_only(self) -> bool:
        return self._read_only

    @property
    def is_arbiter_mode(self) -> bool:
        return self._arbiter_mode

    def set_arbiter_status_callbacks(
        self,
        *,
        on_arbiter_status: Optional[Callable[[object], None]] = None,
        on_gz_watchdog_status: Optional[Callable[[object], None]] = None,
        on_mission_status_json: Optional[Callable[[object], None]] = None,
    ) -> None:
        self._on_arbiter_status = on_arbiter_status
        self._on_gz_watchdog_status = on_gz_watchdog_status
        self._on_mission_status_json = on_mission_status_json

    def validate_arbiter_isolation(self, protected_topics: Tuple[str, ...]) -> None:
        validate_ros_drive_topic(
            self._ros_cfg.drive_cmd_topic,
            self._ros_cfg.forbidden_drive_topics,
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
        # RC override and physical 12V power rail do not exist in Gazebo simulation.
        _ = (on_rc_override_change, on_power_loss_change)

    @property
    def name(self) -> str:
        return "RosTransport (ROS 2 Jazzy Sim)"

    @property
    def is_mock(self) -> bool:
        return False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def connect(self) -> bool:
        if self._worker is not None and self._worker.isRunning():
            return True

        # Lazy import ensures UI thread never imports rclpy until ROS simulation connect
        from movis_gcs.comms.ros_worker import RosWorkerThread

        self._connection_state = ConnectionState.CONNECTING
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

        self._worker = RosWorkerThread(
            config=self._cfg,
            store=self._store,
            logger=self._logger,
            on_connection_change=self._handle_worker_conn_change,
            on_mission_state=self._handle_mission_state,
            on_arbiter_status=self._handle_arbiter_status,
            on_gz_watchdog_status=self._handle_gz_watchdog_status,
            on_mission_status_json=self._handle_mission_status_json,
        )
        self._worker.start()
        ok, msg = self._worker.wait_until_ready(timeout_sec=5.0)
        if not ok:
            self._logger.error("RosTransport", f"Failed to start ROS 2 worker: {msg}")
            self.disconnect("Startup failure")
            return False
        if self._read_only:
            self._logger.info(
                "RosTransport",
                f"ROS 2 read-only observer active for profile '{self._cfg.profile_name}' (zero command publishers).",
            )
        else:
            self._logger.info(
                "RosTransport",
                f"ROS 2 node active; waiting for live simulation topics on {self._ros_cfg.drive_cmd_topic}.",
            )
        return True

    def disconnect(self, reason: str = "Operator disconnect") -> None:
        worker = self._worker
        self._worker = None
        if worker is not None:
            try:
                if not self._read_only:
                    worker.enqueue_drive(0.0, 0.0)
                worker.request_shutdown()
                worker.wait(2500)
            except Exception:  # noqa: BLE001
                pass
        was_connected = self._connected
        self._connected = False
        self._connection_state = ConnectionState.DISCONNECTED
        self._publish_disconnected_state()
        if was_connected:
            self._logger.warn("RosTransport", f"Disconnected from ROS 2 simulation ({reason}).")
        if self._on_connection_change:
            self._on_connection_change(ConnectionState.DISCONNECTED)

    def _handle_worker_conn_change(self, state: ConnectionState) -> None:
        self._connection_state = state
        self._connected = state == ConnectionState.CONNECTED
        if not self._connected:
            self._store.clear_camera_frame()
            self._store.clear_occupancy_grid()
        if self._on_connection_change:
            self._on_connection_change(state)

    def _handle_mission_state(self, state: str) -> None:
        self._active_mission_state = state

    def _handle_arbiter_status(self, status: object) -> None:
        if self._on_arbiter_status is not None:
            self._on_arbiter_status(status)

    def _handle_gz_watchdog_status(self, status: object) -> None:
        if self._on_gz_watchdog_status is not None:
            self._on_gz_watchdog_status(status)

    def _handle_mission_status_json(self, status: object) -> None:
        if self._on_mission_status_json is not None:
            self._on_mission_status_json(status)

    def request_select_teleop(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        if self._read_only or not self._arbiter_mode:
            msg = "Blocked: drive_arbiter teleop selection not enabled for this profile"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        if not self._connected or self._worker is None:
            msg = "ROS 2 simulation transport is not connected"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        now = self._clock()
        self._worker.enqueue_select_teleop(on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind="SELECT_TELEOP", payload={}))
        return True, "Requested /drive_arbiter/select_teleop"

    def request_select_mission(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        if self._read_only or not self._arbiter_mode or not self._mission_ctrl:
            msg = "Blocked: drive_arbiter mission selection not enabled for this profile"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        if not self._connected or self._worker is None:
            msg = "ROS 2 simulation transport is not connected"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        now = self._clock()
        self._worker.enqueue_select_mission(on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind="SELECT_MISSION", payload={}))
        return True, "Requested /drive_arbiter/select_mission"

    def request_select_none(self) -> Tuple[bool, str]:
        if self._read_only or not self._arbiter_mode:
            return False, "Blocked: drive_arbiter not enabled for this profile"
        now = self._clock()
        if self._worker is not None:
            self._worker.enqueue_select_none()
        self.command_log.append(RecordedCommand(timestamp=now, kind="SELECT_NONE", payload={}))
        return True, "Requested /drive_arbiter/select_none"

    def request_mission_action(
        self,
        action: str,
        on_done: Optional[Callable[[bool, str], None]] = None,
    ) -> Tuple[bool, str]:
        act = str(action).strip().lower()
        if act not in ("start", "pause", "resume", "abort", "stop", "reset"):
            msg = f"Unsupported mission action: {action!r}"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        if self._read_only or not self._mission_ctrl:
            msg = "Blocked: mission control is disabled in this profile"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        if not self._connected or self._worker is None:
            msg = "ROS 2 simulation transport is not connected"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        now = self._clock()
        self._worker.enqueue_mission_action(act, on_done=on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind=f"MISSION_{act.upper()}", payload={}))
        return True, f"Requested /mission/{act}"

    def request_mission_stop(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        """Trigger /mission/stop (Empty topic + Trigger service) for 2027 navigation stacks."""
        if self._read_only:
            msg = "Blocked: profile is read-only"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        if self._worker is None:
            msg = "ROS 2 simulation worker is not running"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        now = self._clock()
        self._worker.enqueue_mission_stop(on_done=on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind="MISSION_STOP", payload={}))
        self._logger.warn("RosTransport", "Mission STOP requested via /mission/stop.")
        return True, "Requested /mission/stop"

    def request_mission_start(
        self, on_done: Optional[Callable[[bool, str], None]] = None
    ) -> Tuple[bool, str]:
        """Trigger validated /mission/start (std_srvs/Trigger) for CAC 2027 simulation stack."""
        if self._read_only or self._ros_cfg.mission_control_mode != "start_stop":
            msg = "Blocked: /mission/start is not enabled for this profile"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        if not self._connected or self._worker is None:
            msg = "ROS 2 simulation transport is not connected"
            if on_done is not None:
                on_done(False, msg)
            return False, msg
        now = self._clock()
        self._worker.enqueue_mission_start(on_done=on_done)
        self.command_log.append(RecordedCommand(timestamp=now, kind="MISSION_START", payload={}))
        self._logger.info("RosTransport", "Mission START requested via /mission/start.")
        return True, "Requested /mission/start"

    def set_competition_no_video(self, enabled: bool) -> None:
        if self._worker is not None:
            self._worker.set_competition_no_video(bool(enabled))
        if enabled:
            self._store.clear_camera_frame()
        self._logger.info(
            "RosTransport",
            f"Competition No-Video mode {'ENABLED (/camera/image unsubscribed)' if enabled else 'DISABLED'}.",
        )

    def send_drive_command(self, cmd: DriveCommand) -> Tuple[bool, str]:
        if self._read_only:
            return False, "Blocked: profile is in read-only observation mode (no drive publishing)"
        if not math.isfinite(cmd.linear_mps) or not math.isfinite(cmd.angular_rps):
            return False, "Rejected non-finite velocity command"
        if not self._connected or self._worker is None:
            return False, "ROS 2 simulation transport is not connected"
        if (cmd.linear_mps != 0.0 or cmd.angular_rps != 0.0) and self._active_mission_state == "FAILED":
            return False, "Blocked: simulation mission_state_machine is FAILED (10 Hz zero /cmd_vel conflict)"

        now = self._clock()
        self._worker.enqueue_drive(cmd.linear_mps, cmd.angular_rps)
        self.command_log.append(
            RecordedCommand(
                timestamp=now,
                kind="DRIVE",
                payload={
                    "linear_mps": round(cmd.linear_mps, 4),
                    "angular_rps": round(cmd.angular_rps, 4),
                    "topic": self._ros_cfg.drive_cmd_topic,
                    "source": cmd.source,
                },
            )
        )
        pwm_est = self._mix_display_pwm(cmd.linear_mps, cmd.angular_rps)
        self._store.update_motor_command(
            linear_mps=cmd.linear_mps,
            angular_rps=cmd.angular_rps,
            wheel_pwm=pwm_est,
            source=f"ROS:{self._ros_cfg.drive_cmd_topic}",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now,
        )
        return True, f"Published to {self._ros_cfg.drive_cmd_topic}"

    def send_stop(
        self,
        reason: str,
        *,
        on_arbiter_ack: Optional[Callable[[bool, str], None]] = None,
        on_mission_ack: Optional[Callable[[bool, str], None]] = None,
    ) -> Tuple[bool, str]:
        now = self._clock()
        if self._read_only:
            self.command_log.append(
                RecordedCommand(timestamp=now, kind="STOP_LOCAL_ONLY", payload={"reason": reason})
            )
            self._logger.warn(
                "RosTransport",
                f"Local Software STOP latched ({reason}); read-only mode — no ROS commands published.",
            )
            return True, "Local Software STOP latched (read-only mode)"
        if self._worker is not None:
            self._worker.enqueue_stop(
                reason,
                on_arbiter_ack=on_arbiter_ack,
                on_mission_ack=on_mission_ack,
            )
        self.command_log.append(RecordedCommand(timestamp=now, kind="STOP", payload={"reason": reason}))
        self._store.update_motor_command(
            linear_mps=0.0,
            angular_rps=0.0,
            wheel_pwm={m: 0 for m in MotorId},
            source="ROS:SOFTWARE_STOP",
            status=DataStatus.SIMULATION_LIVE if self._connected else DataStatus.UNAVAILABLE,
            timestamp=now if self._connected else None,
        )
        stop_target = (
            self._ros_cfg.services.get("arbiter_stop_service", "/drive_arbiter/stop")
            if self._arbiter_mode
            else "/mission/stop"
        )
        self._logger.warn(
            "RosTransport",
            f"Software STOP sent on {self._ros_cfg.drive_cmd_topic} + {stop_target} ({reason}).",
        )
        return True, "Software STOP sent to ROS 2 simulation"

    def send_arm_command(self, targets: Dict[str, float]) -> Tuple[bool, str]:
        if self._read_only:
            return False, "Blocked: profile is in read-only observation mode (no actuator publishing)"
        if not self._allow_actuators:
            return False, "Blocked: loader/hopper actuators are strictly read-only in this profile"
        if not self._connected or self._worker is None:
            return False, "ROS 2 simulation transport is not connected"
        for k, v in targets.items():
            if not math.isfinite(v):
                return False, f"Non-finite setpoint for {k}"
            if k not in self._ros_cfg.arm_cmd_topics:
                return False, f"No ROS simulation topic mapped for actuator '{k}'"
        now = self._clock()
        self._worker.enqueue_arm(targets)
        self.command_log.append(RecordedCommand(timestamp=now, kind="ARM", payload=dict(targets)))
        return True, "Published simulation actuator setpoint(s)"

    def send_rearm(self) -> Tuple[bool, str]:
        if self._read_only:
            return False, "Blocked: profile is in read-only observation mode (arming disabled)"
        if not self._connected or self._worker is None:
            return False, "Cannot re-arm: ROS 2 simulation is disconnected"
        now = self._clock()
        self._worker.enqueue_drive(0.0, 0.0)
        self.command_log.append(RecordedCommand(timestamp=now, kind="REARM", payload={}))
        self._logger.info("RosTransport", "Simulation transport re-armed (zero velocity enforced).")
        return True, "Re-armed (ROS 2 Simulation)"

    def send_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        if self._read_only and mode != ControlMode.MONITOR:
            return False, "Blocked: profile is in read-only observation mode (MONITOR only)"
        now = self._clock()
        if not self._read_only and mode != ControlMode.MANUAL and self._worker is not None:
            self._worker.enqueue_drive(0.0, 0.0)
        self.command_log.append(RecordedCommand(timestamp=now, kind="MODE", payload={"mode": mode.value}))
        return True, f"Mode set to {mode.value}"

    def tick(self, dt: float) -> None:
        # ROS callbacks execute asynchronously in RosWorkerThread.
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
        self._store.clear_occupancy_grid()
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
        self._store.update_mission(MissionTelemetry(status=DataStatus.UNAVAILABLE))
        self._store.update_ros_diagnostics(RosDiagnosticsTelemetry(status=DataStatus.UNAVAILABLE))
        self._store.update_map_overlays((), ())
        for name in ("IMU", "Encoders", "LiDAR", "Camera", "Power ADC", "Localization"):
            self._store.update_sensor_health(
                SensorHealthEntry(name=name, status=DataStatus.UNAVAILABLE, detail="ROS 2 simulation disconnected")
            )
