"""Offline MockTransport for Milestone 1 testing without ROS 2 or physical hardware.

STRICT GUARANTEES:
- Imports NO `rclpy` and NO `serial`/`pyserial`.
- Opens NO network sockets, serial ports, or hardware devices.
- Tags all simulated telemetry explicitly with `DataStatus.MOCK` (or `UNAVAILABLE`).
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Deque, Dict, Optional, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.core.config_schema import (
    GcsConfig,
    PhysicalTwoServoArmConfig,
    SimFiveActuatorArmConfig,
    SimThreeActuatorLoaderConfig,
)
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    ArmTelemetry,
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
    SensorHealthEntry,
    WheelFeedbackState,
)
from movis_gcs.core.telemetry_store import TelemetryStore


@dataclass(frozen=True)
class RecordedCommand:
    timestamp: float
    kind: str  # "DRIVE" | "STOP" | "ARM" | "REARM" | "MODE"
    payload: Dict[str, object]


class MockTransport(TransportInterface):
    """Deterministic offline rover backend with fault-injection controls."""

    def __init__(
        self,
        config: GcsConfig,
        store: TelemetryStore,
        logger: EventLogger,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        self._cfg = config
        self._store = store
        self._logger = logger
        self._clock = clock or time.monotonic

        self._connected = False
        self._connection_state = ConnectionState.DISCONNECTED
        self._control_mode = ControlMode.MONITOR
        self._armed = False
        self._stopped = False

        # Fault-injection / availability toggles
        self._encoders_available = bool(config.drive.encoder_feedback_expected)
        self._imu_available = True
        self._lidar_available = True
        self._camera_available = True
        self._power_available = bool(config.power.battery_monitoring_available)
        self._rc_override = False
        self._rc_ch5 = 1000
        self._power_rail_loss = False
        self._telemetry_frozen = False

        # Internal mock rover kinematic state
        self._sim_t = 0.0
        self._pose_x = -3.40
        self._pose_y = 0.00
        self._pose_yaw = 0.00
        self._cmd_linear = 0.0
        self._cmd_angular = 0.0
        self._last_drive_ts = 0.0
        self._ticks: Dict[MotorId, float] = {m: 0.0 for m in MotorId}

        # Arm commanded & mock-measured state
        self._arm_cmd: Dict[str, float] = {}
        self._arm_meas: Dict[str, Optional[float]] = {}
        self._init_arm_state()

        # Bounded outbound command history (prevents unbounded memory growth on Jetson)
        self.command_log: Deque[RecordedCommand] = deque(maxlen=500)

        # Callbacks for safety notifications
        self._on_connection_change: Optional[Callable[[ConnectionState], None]] = None
        self._on_rc_override_change: Optional[Callable[[bool, int], None]] = None
        self._on_power_loss_change: Optional[Callable[[bool], None]] = None

        self._publish_disconnected_state()

    def _init_arm_state(self) -> None:
        if isinstance(self._cfg.arm, PhysicalTwoServoArmConfig):
            for name, spec in self._cfg.arm.servos.items():
                self._arm_cmd[name] = float(spec.neutral_us)
                self._arm_meas[name] = None  # Open-loop RC servos: NO feedback
        elif isinstance(self._cfg.arm, (SimFiveActuatorArmConfig, SimThreeActuatorLoaderConfig)):
            for name, spec in self._cfg.arm.actuators.items():
                self._arm_cmd[name] = float(spec.home_val)
                self._arm_meas[name] = float(spec.home_val)

    def set_safety_callbacks(
        self,
        *,
        on_connection_change: Optional[Callable[[ConnectionState], None]] = None,
        on_rc_override_change: Optional[Callable[[bool, int], None]] = None,
        on_power_loss_change: Optional[Callable[[bool], None]] = None,
    ) -> None:
        self._on_connection_change = on_connection_change
        self._on_rc_override_change = on_rc_override_change
        self._on_power_loss_change = on_power_loss_change

    # ------------------------------------------------- TransportInterface API

    @property
    def name(self) -> str:
        return "MockTransport (Offline)"

    @property
    def is_mock(self) -> bool:
        return True

    @property
    def is_connected(self) -> bool:
        return self._connected

    def connect(self) -> bool:
        if self._connected:
            return True
        self._connected = True
        self._connection_state = ConnectionState.CONNECTED
        self._cmd_linear = 0.0
        self._cmd_angular = 0.0
        self._armed = False  # Never auto-arm on connect/reconnect
        self._logger.info("MockTransport", "Connected to offline MockTransport (MOCK DATA only).")
        if self._on_connection_change:
            self._on_connection_change(self._connection_state)
        self.tick(0.0)
        return True

    def disconnect(self, reason: str = "Operator disconnect") -> None:
        was_connected = self._connected
        self._connected = False
        self._connection_state = ConnectionState.DISCONNECTED
        self._cmd_linear = 0.0
        self._cmd_angular = 0.0
        self._armed = False
        if was_connected:
            self._logger.warn("MockTransport", f"Disconnected ({reason}). Active mock commands cleared.")
        self._publish_disconnected_state()
        if self._on_connection_change:
            self._on_connection_change(self._connection_state)

    def simulate_connection_loss(self) -> None:
        """Simulate unexpected link drop (Wi-Fi/serial loss)."""
        self._connected = False
        self._connection_state = ConnectionState.LOST
        self._cmd_linear = 0.0
        self._cmd_angular = 0.0
        self._armed = False
        self._logger.error("MockTransport", "Simulated connection loss — motion halted.")
        self._publish_disconnected_state()
        if self._on_connection_change:
            self._on_connection_change(self._connection_state)

    def send_drive_command(self, cmd: DriveCommand) -> Tuple[bool, str]:
        if not math.isfinite(cmd.linear_mps) or not math.isfinite(cmd.angular_rps):
            return False, "Rejected non-finite velocity command"
        if not self._connected:
            return False, "MockTransport disconnected"
        if self._power_rail_loss:
            return False, "Rejected: simulated 12V power rail loss"
        if self._rc_override:
            return False, "Rejected: simulated FlySky RC override active"

        self._cmd_linear = float(cmd.linear_mps)
        self._cmd_angular = float(cmd.angular_rps)
        self._last_drive_ts = self._clock()
        self.command_log.append(
            RecordedCommand(
                timestamp=self._last_drive_ts,
                kind="DRIVE",
                payload={
                    "linear_mps": round(self._cmd_linear, 4),
                    "angular_rps": round(self._cmd_angular, 4),
                    "source": cmd.source,
                },
            )
        )
        pwm = self._mix_pwm(self._cmd_linear, self._cmd_angular)
        self._store.update_motor_command(
            linear_mps=self._cmd_linear,
            angular_rps=self._cmd_angular,
            wheel_pwm=pwm,
            source=f"MOCK:{cmd.source}",
            status=DataStatus.MOCK,
            timestamp=self._last_drive_ts,
        )
        return True, "Accepted by MockTransport"

    def send_stop(self, reason: str) -> Tuple[bool, str]:
        now = self._clock()
        self._cmd_linear = 0.0
        self._cmd_angular = 0.0
        self._armed = False
        self._stopped = True
        self.command_log.append(RecordedCommand(timestamp=now, kind="STOP", payload={"reason": reason}))
        self._store.update_motor_command(
            linear_mps=0.0,
            angular_rps=0.0,
            wheel_pwm={m: 0 for m in MotorId},
            source="MOCK:SOFTWARE_STOP",
            status=DataStatus.MOCK if self._connected else DataStatus.UNAVAILABLE,
            timestamp=now if self._connected else None,
        )
        self._logger.warn("MockTransport", f"Software STOP received ({reason}); mock velocity zeroed.")
        return True, "Software STOP acknowledged (MOCK)"

    def send_arm_command(self, targets: Dict[str, float]) -> Tuple[bool, str]:
        if not self._connected:
            return False, "MockTransport disconnected"
        if self._power_rail_loss:
            return False, "Rejected: simulated power rail loss"
        now = self._clock()
        for k, v in targets.items():
            if not math.isfinite(v):
                return False, f"Non-finite arm command for {k}"
            self._arm_cmd[k] = float(v)
        self.command_log.append(RecordedCommand(timestamp=now, kind="ARM", payload=dict(targets)))
        return True, "Arm command accepted (MOCK)"

    def send_rearm(self) -> Tuple[bool, str]:
        if not self._connected:
            return False, "Cannot re-arm while disconnected"
        if self._power_rail_loss:
            return False, "Cannot re-arm while simulated 12V rail is down"
        if self._rc_override:
            return False, "Cannot re-arm while simulated RC override is active"
        now = self._clock()
        self._stopped = False
        self._armed = True
        self._cmd_linear = 0.0
        self._cmd_angular = 0.0
        self.command_log.append(RecordedCommand(timestamp=now, kind="REARM", payload={}))
        self._logger.info("MockTransport", "Mock backend re-armed (velocity remains 0.0).")
        return True, "Re-armed (MOCK)"

    def send_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        now = self._clock()
        self._control_mode = mode
        if mode != ControlMode.MANUAL:
            self._cmd_linear = 0.0
            self._cmd_angular = 0.0
        self.command_log.append(RecordedCommand(timestamp=now, kind="MODE", payload={"mode": mode.value}))
        return True, f"Mode set to {mode.value} (MOCK)"

    # ----------------------------------------------- fault-injection controls

    @property
    def encoders_available(self) -> bool:
        return self._encoders_available

    def set_encoders_available(self, available: bool) -> None:
        self._encoders_available = bool(available)
        if not self._encoders_available:
            self._store.mark_encoders_unavailable()
        self._logger.info(
            "MockScenario",
            f"Mock encoder telemetry {'ENABLED (MOCK)' if available else 'DISABLED (UNAVAILABLE)'}.",
        )

    def set_imu_available(self, available: bool) -> None:
        self._imu_available = bool(available)
        self._logger.info("MockScenario", f"Mock IMU {'ENABLED' if available else 'DISABLED (UNAVAILABLE)'}.")

    def set_rc_override(self, active: bool) -> None:
        self._rc_override = bool(active)
        self._rc_ch5 = 1900 if active else 1000
        if active:
            self._cmd_linear = 0.0
            self._cmd_angular = 0.0
        self._logger.warn(
            "MockScenario",
            f"Simulated FlySky RC override {'ENGAGED (CH5=1900)' if active else 'CLEARED (CH5=1000)'}.",
        )
        if self._on_rc_override_change:
            self._on_rc_override_change(self._rc_override, self._rc_ch5)

    def set_power_rail_loss(self, lost: bool) -> None:
        self._power_rail_loss = bool(lost)
        if lost:
            self._cmd_linear = 0.0
            self._cmd_angular = 0.0
            self._armed = False
        self._logger.error(
            "MockScenario",
            "Simulated 12V busbar power loss (E-Stop/Rail Loss)."
            if lost
            else "Simulated 12V busbar power restored (remains DISARMED).",
        )
        if self._on_power_loss_change:
            self._on_power_loss_change(self._power_rail_loss)

    def set_telemetry_frozen(self, frozen: bool) -> None:
        """Freeze timestamps to test STALE telemetry indicators."""
        self._telemetry_frozen = bool(frozen)
        self._logger.warn(
            "MockScenario",
            "Mock telemetry updates FROZEN (testing STALE detection)."
            if frozen
            else "Mock telemetry updates RESUMED.",
        )

    # -------------------------------------------------------- simulation tick

    def _mix_pwm(self, linear_mps: float, angular_rps: float) -> Dict[MotorId, int]:
        max_lin = max(self._cfg.drive.max_linear_mps, 1e-6)
        max_ang = max(self._cfg.drive.max_angular_rps, 1e-6)
        v_norm = linear_mps / max_lin
        w_norm = angular_rps / max_ang
        left = v_norm - w_norm
        right = v_norm + w_norm
        scale = max(1.0, abs(left), abs(right))
        max_pwm = self._cfg.drive.max_pwm
        l_pwm = int(round((left / scale) * max_pwm))
        r_pwm = int(round((right / scale) * max_pwm))
        return {MotorId.FL: l_pwm, MotorId.RL: l_pwm, MotorId.FR: r_pwm, MotorId.RR: r_pwm}

    def _publish_disconnected_state(self) -> None:
        self._store.update_link(
            LinkTelemetry(
                connection_state=self._connection_state,
                transport_name=self.name,
                is_mock=True,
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
        for name in ("IMU", "Encoders", "LiDAR", "Camera", "Power ADC", "Localization"):
            self._store.update_sensor_health(
                SensorHealthEntry(name=name, status=DataStatus.UNAVAILABLE, detail="Transport disconnected")
            )

    def tick(self, dt: float) -> None:
        if not self._connected or self._telemetry_frozen:
            return
        now = self._clock()
        self._sim_t += max(0.0, dt)

        # Enforce mock 300 ms host drive watchdog
        wd_sec = self._cfg.safety.drive_watchdog_ms / 1000.0
        if (self._cmd_linear != 0.0 or self._cmd_angular != 0.0) and (now - self._last_drive_ts) > wd_sec:
            self._cmd_linear = 0.0
            self._cmd_angular = 0.0
            self._store.update_motor_command(
                linear_mps=0.0,
                angular_rps=0.0,
                wheel_pwm={m: 0 for m in MotorId},
                source="MOCK:WATCHDOG_ZERO",
                status=DataStatus.MOCK,
                timestamp=now,
            )

        eff_lin = 0.0 if (self._power_rail_loss or self._rc_override or not self._armed) else self._cmd_linear
        eff_ang = 0.0 if (self._power_rail_loss or self._rc_override or not self._armed) else self._cmd_angular

        # Integrate simple planar mock pose inside arena bounds
        if dt > 0.0:
            self._pose_yaw = math.atan2(
                math.sin(self._pose_yaw + eff_ang * dt),
                math.cos(self._pose_yaw + eff_ang * dt),
            )
            nx = self._pose_x + eff_lin * math.cos(self._pose_yaw) * dt
            ny = self._pose_y + eff_lin * math.sin(self._pose_yaw) * dt
            half_l = self._cfg.arena.length_m / 2.0 - 0.6
            half_w = self._cfg.arena.width_m / 2.0 - 0.5
            self._pose_x = max(-half_l, min(half_l, nx))
            self._pose_y = max(-half_w, min(half_w, ny))

        # Update arm simulated feedback (ONLY for sim profiles; physical_2servo stays open-loop None!)
        if isinstance(self._cfg.arm, (SimFiveActuatorArmConfig, SimThreeActuatorLoaderConfig)):
            for k, target in self._arm_cmd.items():
                curr = self._arm_meas.get(k)
                if curr is None:
                    self._arm_meas[k] = target
                elif not self._power_rail_loss and dt > 0.0:
                    step = min(abs(target - curr), 1.0 * dt)
                    self._arm_meas[k] = curr + math.copysign(step, target - curr)
        else:
            for k in self._arm_cmd:
                self._arm_meas[k] = None

        # 1. Link telemetry
        mcu_mode = (
            "POWER_OFF"
            if self._power_rail_loss
            else "RC_OVERRIDE"
            if self._rc_override
            else "ESTOP"
            if self._stopped
            else "HOST_ARMED"
            if self._armed
            else "DISARMED"
        )
        self._store.update_link(
            LinkTelemetry(
                connection_state=ConnectionState.CONNECTED,
                transport_name=self.name,
                is_mock=True,
                rtt_ms=round(1.8 + 0.4 * math.sin(self._sim_t * 1.3), 2),
                watchdog_ok=not self._power_rail_loss,
                rc_override=self._rc_override,
                rc_ch5=None if self._power_rail_loss else self._rc_ch5,
                mcu_mode=mcu_mode,
                status=DataStatus.MOCK,
                timestamp=now,
            )
        )

        # 2. Wheel feedback (ONLY when encoders_available AND rail power present)
        if self._encoders_available and not self._power_rail_loss:
            track = self._cfg.drive.track_width_m or 0.66
            radius = self._cfg.drive.wheel_radius_m or 0.12
            v_l = eff_lin - eff_ang * track / 2.0
            v_r = eff_lin + eff_ang * track / 2.0
            rpm_l = (v_l / (2.0 * math.pi * radius)) * 60.0
            rpm_r = (v_r / (2.0 * math.pi * radius)) * 60.0
            wheels: Dict[MotorId, WheelFeedbackState] = {}
            for mid, rpm in (
                (MotorId.FL, rpm_l),
                (MotorId.RL, rpm_l),
                (MotorId.FR, rpm_r),
                (MotorId.RR, rpm_r),
            ):
                self._ticks[mid] += (rpm / 60.0) * 600.0 * dt
                direction = "FWD" if rpm > 0.3 else "REV" if rpm < -0.3 else "STOP"
                wheels[mid] = WheelFeedbackState(
                    motor_id=mid,
                    encoder_ticks=int(round(self._ticks[mid])),
                    measured_rpm=round(rpm, 1),
                    measured_direction=direction,
                    status=DataStatus.MOCK,
                    timestamp=now,
                )
            self._store.update_wheel_feedback(wheels)
            self._store.update_sensor_health(
                SensorHealthEntry(
                    name="Encoders",
                    status=DataStatus.MOCK,
                    rate_hz=20.0,
                    detail="Mock quadrature ticks (not hardware)",
                    timestamp=now,
                )
            )
        else:
            self._store.mark_encoders_unavailable()

        # 3. IMU telemetry (6-DOF: accel + gyro + gravity roll/pitch; yaw=None per CAC no-compass rule)
        if self._imu_available:
            pitch = 1.2 + 0.4 * math.sin(self._sim_t * 0.9) + eff_lin * 2.5
            roll = 0.2 * math.cos(self._sim_t * 0.7)
            self._store.update_imu(
                ImuTelemetry(
                    accel_x=round(0.18 * math.sin(self._sim_t * 1.7) + eff_lin * 0.35, 3),
                    accel_y=round(0.08 * math.cos(self._sim_t * 1.3), 3),
                    accel_z=round(9.81 + 0.05 * math.sin(self._sim_t * 2.4), 3),
                    gyro_x=round(0.01 * math.sin(self._sim_t * 2.1), 4),
                    gyro_y=round(0.012 * math.cos(self._sim_t * 1.9), 4),
                    gyro_z=round(eff_ang + 0.005 * math.sin(self._sim_t * 1.1), 4),
                    roll_deg=round(roll, 2),
                    pitch_deg=round(pitch, 2),
                    yaw_deg=None,  # No magnetometer/compass yaw
                    rate_hz=50.0,
                    status=DataStatus.MOCK,
                    timestamp=now,
                )
            )
            self._store.update_sensor_health(
                SensorHealthEntry(
                    name="IMU",
                    status=DataStatus.MOCK,
                    rate_hz=50.0,
                    detail="6-DOF mock stream (no magnetometer yaw)",
                    timestamp=now,
                )
            )
        else:
            self._store.update_imu(ImuTelemetry(status=DataStatus.UNAVAILABLE))
            self._store.update_sensor_health(
                SensorHealthEntry(name="IMU", status=DataStatus.UNAVAILABLE, detail="IMU unavailable")
            )

        # 4. Power telemetry (UNAVAILABLE on simulation profile; MOCK on physical profile)
        if self._power_available:
            if self._power_rail_loss:
                self._store.update_power(
                    PowerTelemetry(
                        bus_voltage_v=0.1,
                        main_current_a=0.0,
                        md1_current_a=0.0,
                        md2_current_a=0.0,
                        bus_power_present=False,
                        aux_estop_engaged=None,
                        status=DataStatus.MOCK,
                        timestamp=now,
                    )
                )
            else:
                load = abs(eff_lin) * 14.0 + abs(eff_ang) * 9.0
                md1 = round(0.45 + load * 0.48, 2)
                md2 = round(0.45 + load * 0.52, 2)
                main_i = round(md1 + md2 + 0.65, 2)
                bus_v = round(12.25 - main_i * 0.03 + 0.02 * math.sin(self._sim_t * 0.4), 2)
                self._store.update_power(
                    PowerTelemetry(
                        bus_voltage_v=bus_v,
                        main_current_a=main_i,
                        md1_current_a=md1,
                        md2_current_a=md2,
                        bus_power_present=True,
                        aux_estop_engaged=None,  # Not installed per profile_physical.yaml
                        status=DataStatus.MOCK,
                        timestamp=now,
                    )
                )
            self._store.update_sensor_health(
                SensorHealthEntry(
                    name="Power ADC",
                    status=DataStatus.MOCK,
                    rate_hz=10.0,
                    detail="Mock 12V rail (ADC uncalibrated)",
                    timestamp=now,
                )
            )
        else:
            self._store.update_power(PowerTelemetry(status=DataStatus.UNAVAILABLE))
            self._store.update_sensor_health(
                SensorHealthEntry(
                    name="Power ADC",
                    status=DataStatus.UNAVAILABLE,
                    detail="Not modelled in simulation profile",
                )
            )

        # 5. Odometry, Arm, Mission, Sensors, Map placeholders
        self._store.update_odometry(
            OdometryTelemetry(
                x_m=round(self._pose_x, 3),
                y_m=round(self._pose_y, 3),
                yaw_rad=round(self._pose_yaw, 4),
                vx_mps=round(eff_lin, 3),
                wz_rps=round(eff_ang, 3),
                frame_id="map (MOCK)",
                status=DataStatus.MOCK,
                timestamp=now,
            )
        )
        self._store.update_arm(
            ArmTelemetry(
                kind=self._cfg.arm.kind,
                commanded=dict(self._arm_cmd),
                measured=dict(self._arm_meas),
                has_feedback=self._cfg.arm.has_position_feedback,
                calibrated=self._cfg.arm.calibrated,
                mechanisms_enabled=self._cfg.arm.mechanisms_enabled,
                interlock_status=(
                    "Open-loop (no feedback)"
                    if isinstance(self._cfg.arm, PhysicalTwoServoArmConfig)
                    else "Interlocks nominal"
                ),
                status=DataStatus.MOCK,
                timestamp=now,
            )
        )
        self._store.update_mission(
            MissionTelemetry(
                state="IDLE (MOCK)",
                cycles_ok=0,
                cycles_started=0,
                elapsed_sec=round(self._sim_t, 1),
                budget_sec=600.0,
                bucket_l=None,
                container_l=None,
                berm_target_l=None,
                note=self._cfg.arm.mechanisms_note,
                status=DataStatus.MOCK,
                timestamp=now,
            )
        )
        self._store.update_sensor_health(
            SensorHealthEntry(
                name="LiDAR",
                status=DataStatus.MOCK if self._lidar_available else DataStatus.UNAVAILABLE,
                rate_hz=10.0 if self._lidar_available else None,
                detail="Offline placeholder scan" if self._lidar_available else "Unavailable",
                timestamp=now if self._lidar_available else None,
            )
        )
        self._store.update_sensor_health(
            SensorHealthEntry(
                name="Camera",
                status=DataStatus.MOCK if self._camera_available else DataStatus.UNAVAILABLE,
                rate_hz=self._cfg.mock.camera_rate_hz if self._camera_available else None,
                detail="Offline placeholder feed" if self._camera_available else "Unavailable",
                timestamp=now if self._camera_available else None,
            )
        )
        self._store.update_sensor_health(
            SensorHealthEntry(
                name="Localization",
                status=DataStatus.MOCK,
                rate_hz=1.0,
                detail="Mock arena frame (no live ArUco/SLAM)",
                timestamp=now,
            )
        )
        # Static offline placeholder obstacle points for visual orientation only
        self._store.update_map_overlays(
            scan_points_xy=((0.85, -0.40), (-0.75, 0.95), (1.30, 0.85)),
            crater_points_xy=((-1.35, -0.80), (0.15, 0.35)),
        )
