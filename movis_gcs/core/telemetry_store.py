"""Thread-safe centralized TelemetryStore with staleness detection and IMU ring buffers."""

from __future__ import annotations

import dataclasses
import math
import threading
import time
from collections import deque
from typing import Callable, Deque, Dict, Iterable, List, Optional, Tuple

import numpy as np

from movis_gcs.core.telemetry_models import (
    ArmTelemetry,
    CameraFrameData,
    ConnectionState,
    ControlMode,
    DataStatus,
    ImuTelemetry,
    LinkTelemetry,
    MissionTelemetry,
    MotorCommandState,
    MotorId,
    OccupancyGridData,
    OdometryTelemetry,
    PowerTelemetry,
    RosDiagnosticsTelemetry,
    SafetyState,
    SensorHealthEntry,
    TelemetrySnapshot,
    WheelFeedbackState,
)


class TelemetryStore:
    """Centralized, thread-safe repository for all GCS telemetry and system states.

    Design invariants:
    - Commanded motor values (`MotorCommandState`) and measured encoder feedback
      (`WheelFeedbackState`) are stored and updated completely independently.
    - Missing/disabled sensors remain `DataStatus.UNAVAILABLE` with `None` fields
      (never fabricated zeros).
    - Any live/mock channel whose timestamp ages beyond `stale_timeout_sec` is
      automatically classified as `DataStatus.STALE` in snapshots.
    """

    def __init__(
        self,
        arm_kind: str,
        is_mock_session: bool = True,
        stale_timeout_sec: float = 1.5,
        mission_stale_timeout_sec: float = 4.5,
        imu_history_len: int = 300,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        self._lock = threading.RLock()
        self._clock = clock or time.monotonic
        self._stale_timeout = float(stale_timeout_sec)
        self._mission_stale_timeout = max(float(stale_timeout_sec), float(mission_stale_timeout_sec))
        self._is_mock = bool(is_mock_session)

        self._control_mode = ControlMode.MONITOR
        self._safety_state = SafetyState.DISARMED
        self._safety_reason = "System initialized in safe DISARMED state"
        self._deadman_active = False

        self._motor_command = MotorCommandState()
        self._wheel_feedback: Dict[MotorId, WheelFeedbackState] = {
            m: WheelFeedbackState(motor_id=m) for m in MotorId
        }
        self._imu = ImuTelemetry()
        self._power = PowerTelemetry()
        self._odometry = OdometryTelemetry()
        self._arm = ArmTelemetry(kind=arm_kind)
        self._mission = MissionTelemetry()
        self._link = LinkTelemetry(is_mock=is_mock_session)
        self._sensors: Dict[str, SensorHealthEntry] = {
            "IMU": SensorHealthEntry(name="IMU"),
            "Encoders": SensorHealthEntry(name="Encoders"),
            "LiDAR": SensorHealthEntry(name="LiDAR"),
            "Camera": SensorHealthEntry(name="Camera"),
            "Power ADC": SensorHealthEntry(name="Power ADC"),
            "Localization": SensorHealthEntry(name="Localization"),
        }
        self._active_faults: List[str] = []
        self._scan_points_xy: Tuple[Tuple[float, float], ...] = ()
        self._crater_points_xy: Tuple[Tuple[float, float], ...] = ()
        self._camera_frame = CameraFrameData()
        self._camera_seq = 0
        self._occupancy_grid = OccupancyGridData()
        self._occupancy_grid_seq = 0
        self._global_costmap = OccupancyGridData()
        self._global_costmap_seq = 0
        self._local_costmap = OccupancyGridData()
        self._local_costmap_seq = 0
        self._arena_boundary = OccupancyGridData()
        self._arena_boundary_seq = 0
        self._map_version = 0
        self._ros_diagnostics = RosDiagnosticsTelemetry()
        self._trajectory_xy: Deque[Tuple[float, float]] = deque(maxlen=600)
        self._trajectory_frame: str = ""
        self._trajectory_cached_tuple: Tuple[Tuple[float, float], ...] = ()
        self._last_map_pose_key: Optional[Tuple[int, int, int, str, DataStatus]] = None

        # Fixed-size rolling ring buffers for smooth PyQtGraph plotting (10 s @ 30 Hz = 300 pts)
        self._hist_len = int(imu_history_len)
        self._hist_idx = 0
        self._hist_count = 0
        self._hist_t = np.zeros(self._hist_len, dtype=np.float64)
        self._hist_ax = np.zeros(self._hist_len, dtype=np.float64)
        self._hist_ay = np.zeros(self._hist_len, dtype=np.float64)
        self._hist_az = np.zeros(self._hist_len, dtype=np.float64)
        self._hist_gx = np.zeros(self._hist_len, dtype=np.float64)
        self._hist_gy = np.zeros(self._hist_len, dtype=np.float64)
        self._hist_gz = np.zeros(self._hist_len, dtype=np.float64)
        self._t0 = self._clock()

    def _effective_status(self, status: DataStatus, ts: Optional[float], now: float) -> DataStatus:
        if status in (DataStatus.UNAVAILABLE, DataStatus.STALE):
            return status
        if ts is None:
            return DataStatus.UNAVAILABLE
        if (now - ts) > self._stale_timeout:
            return DataStatus.STALE
        return status

    # ---------------------------------------------------------------- updates

    def set_system_states(
        self,
        *,
        control_mode: Optional[ControlMode] = None,
        safety_state: Optional[SafetyState] = None,
        safety_reason: Optional[str] = None,
        deadman_active: Optional[bool] = None,
        active_faults: Optional[Iterable[str]] = None,
    ) -> None:
        with self._lock:
            if control_mode is not None:
                self._control_mode = control_mode
            if safety_state is not None:
                self._safety_state = safety_state
            if safety_reason is not None:
                self._safety_reason = safety_reason
            if deadman_active is not None:
                self._deadman_active = deadman_active
            if active_faults is not None:
                self._active_faults = list(active_faults)

    def update_motor_command(
        self,
        linear_mps: float,
        angular_rps: float,
        wheel_pwm: Dict[MotorId, int],
        source: str,
        status: DataStatus,
        timestamp: Optional[float] = None,
    ) -> None:
        """Update ONLY commanded motor values. Never touches measured wheel feedback."""
        ts = self._clock() if timestamp is None else timestamp
        with self._lock:
            self._motor_command = MotorCommandState(
                linear_mps=float(linear_mps),
                angular_rps=float(angular_rps),
                wheel_pwm={m: int(wheel_pwm.get(m, 0)) for m in MotorId},
                source=source,
                status=status,
                timestamp=ts,
            )

    def update_wheel_feedback(self, feedback: Dict[MotorId, WheelFeedbackState]) -> None:
        """Update ONLY measured wheel/encoder feedback."""
        with self._lock:
            for mid, state in feedback.items():
                self._wheel_feedback[mid] = dataclasses.replace(state)

    def mark_encoders_unavailable(self) -> None:
        with self._lock:
            for m in MotorId:
                self._wheel_feedback[m] = WheelFeedbackState(
                    motor_id=m,
                    encoder_ticks=None,
                    measured_rpm=None,
                    measured_direction=None,
                    status=DataStatus.UNAVAILABLE,
                    timestamp=None,
                )
            self._sensors["Encoders"] = SensorHealthEntry(
                name="Encoders",
                status=DataStatus.UNAVAILABLE,
                rate_hz=None,
                detail="Encoder telemetry not available",
                timestamp=None,
            )

    def update_imu(self, imu: ImuTelemetry) -> None:
        now = self._clock()
        with self._lock:
            self._imu = dataclasses.replace(imu)
            if (
                imu.status.is_active
                and imu.accel_x is not None
                and imu.gyro_x is not None
            ):
                idx = self._hist_idx
                self._hist_t[idx] = (imu.timestamp if imu.timestamp is not None else now) - self._t0
                self._hist_ax[idx] = imu.accel_x
                self._hist_ay[idx] = imu.accel_y or 0.0
                self._hist_az[idx] = imu.accel_z or 0.0
                self._hist_gx[idx] = imu.gyro_x
                self._hist_gy[idx] = imu.gyro_y or 0.0
                self._hist_gz[idx] = imu.gyro_z or 0.0
                self._hist_idx = (idx + 1) % self._hist_len
                self._hist_count = min(self._hist_count + 1, self._hist_len)

    def update_power(self, power: PowerTelemetry) -> None:
        with self._lock:
            self._power = dataclasses.replace(power)

    def update_odometry(self, odom: OdometryTelemetry) -> None:
        with self._lock:
            self._odometry = dataclasses.replace(odom)
            if (
                odom.status.is_active
                and odom.x_m is not None
                and odom.y_m is not None
                and math.isfinite(odom.x_m)
                and math.isfinite(odom.y_m)
            ):
                if odom.frame_id != self._trajectory_frame:
                    self._trajectory_xy.clear()
                    self._trajectory_frame = odom.frame_id
                    self._trajectory_cached_tuple = ()
                pt = (round(float(odom.x_m), 3), round(float(odom.y_m), 3))
                if not self._trajectory_xy:
                    self._trajectory_xy.append(pt)
                    self._trajectory_cached_tuple = tuple(self._trajectory_xy)
                else:
                    lx, ly = self._trajectory_xy[-1]
                    if math.hypot(pt[0] - lx, pt[1] - ly) >= 0.04:
                        self._trajectory_xy.append(pt)
                        self._trajectory_cached_tuple = tuple(self._trajectory_xy)

                # Quantize pose changes to 5 mm / 0.3 deg so stationary 50 Hz odom does not spam map repaints
                pose_key = (
                    int(round(odom.x_m * 200.0)),
                    int(round(odom.y_m * 200.0)),
                    int(round((odom.yaw_rad or 0.0) * 200.0)),
                    odom.frame_id,
                    odom.status,
                )
            else:
                pose_key = (0, 0, 0, odom.frame_id, odom.status)

            if pose_key != self._last_map_pose_key:
                self._last_map_pose_key = pose_key
                self._map_version += 1

    def clear_trajectory(self) -> None:
        with self._lock:
            self._trajectory_xy.clear()
            self._trajectory_frame = ""
            self._trajectory_cached_tuple = ()
            self._map_version += 1

    def update_arm(self, arm: ArmTelemetry) -> None:
        with self._lock:
            self._arm = dataclasses.replace(
                arm,
                commanded=dict(arm.commanded),
                measured=dict(arm.measured),
            )

    def update_mission(self, mission: MissionTelemetry) -> None:
        with self._lock:
            self._mission = dataclasses.replace(mission)

    def update_link(self, link: LinkTelemetry) -> None:
        with self._lock:
            self._link = dataclasses.replace(link)

    def update_sensor_health(self, entry: SensorHealthEntry) -> None:
        with self._lock:
            self._sensors[entry.name] = dataclasses.replace(entry)

    def update_map_overlays(
        self,
        scan_points_xy: Iterable[Tuple[float, float]],
        crater_points_xy: Iterable[Tuple[float, float]],
    ) -> None:
        with self._lock:
            self._scan_points_xy = tuple((float(x), float(y)) for x, y in scan_points_xy)
            self._crater_points_xy = tuple((float(x), float(y)) for x, y in crater_points_xy)
            self._map_version += 1

    def update_camera_frame(self, frame: CameraFrameData) -> None:
        with self._lock:
            self._camera_seq += 1
            self._camera_frame = dataclasses.replace(frame, seq=self._camera_seq)

    def clear_camera_frame(self) -> None:
        with self._lock:
            self._camera_seq += 1
            self._camera_frame = CameraFrameData(status=DataStatus.UNAVAILABLE, seq=self._camera_seq)

    def get_latest_camera_frame(self) -> CameraFrameData:
        now = self._clock()
        with self._lock:
            eff = self._effective_status(
                self._camera_frame.status, self._camera_frame.timestamp, now
            )
            return dataclasses.replace(self._camera_frame, status=eff)

    def update_occupancy_grid(self, grid: OccupancyGridData) -> None:
        """Store latched SLAM OccupancyGrid snapshot (retains exact metadata and cells)."""
        with self._lock:
            self._occupancy_grid_seq += 1
            self._occupancy_grid = dataclasses.replace(grid, seq=self._occupancy_grid_seq)
            self._map_version += 1

    def clear_occupancy_grid(self) -> None:
        with self._lock:
            self._occupancy_grid_seq += 1
            self._occupancy_grid = OccupancyGridData(
                status=DataStatus.UNAVAILABLE, seq=self._occupancy_grid_seq
            )
            self._global_costmap_seq += 1
            self._global_costmap = OccupancyGridData(
                status=DataStatus.UNAVAILABLE, seq=self._global_costmap_seq
            )
            self._local_costmap_seq += 1
            self._local_costmap = OccupancyGridData(
                status=DataStatus.UNAVAILABLE, seq=self._local_costmap_seq
            )
            self._arena_boundary_seq += 1
            self._arena_boundary = OccupancyGridData(
                status=DataStatus.UNAVAILABLE, seq=self._arena_boundary_seq
            )
            self._trajectory_xy.clear()
            self._trajectory_frame = ""
            self._trajectory_cached_tuple = ()
            self._map_version += 1

    def get_latest_occupancy_grid(self) -> OccupancyGridData:
        """Return latest latched SLAM OccupancyGrid (does not expire on stationary robot while linked)."""
        with self._lock:
            return dataclasses.replace(self._occupancy_grid)

    def update_global_costmap(self, grid: OccupancyGridData) -> None:
        """Store independent /global_costmap/costmap overlay without overwriting primary SLAM /map."""
        with self._lock:
            self._global_costmap_seq += 1
            self._global_costmap = dataclasses.replace(grid, seq=self._global_costmap_seq)
            self._map_version += 1

    def get_latest_global_costmap(self) -> OccupancyGridData:
        with self._lock:
            return dataclasses.replace(self._global_costmap)

    def update_local_costmap(self, grid: OccupancyGridData) -> None:
        """Store independent /local_costmap/costmap overlay without overwriting primary SLAM /map."""
        with self._lock:
            self._local_costmap_seq += 1
            self._local_costmap = dataclasses.replace(grid, seq=self._local_costmap_seq)
            self._map_version += 1

    def get_latest_local_costmap(self) -> OccupancyGridData:
        with self._lock:
            return dataclasses.replace(self._local_costmap)

    def update_arena_boundary(self, grid: OccupancyGridData) -> None:
        """Store independent /arena_boundary keepout overlay without overwriting primary SLAM /map."""
        with self._lock:
            self._arena_boundary_seq += 1
            self._arena_boundary = dataclasses.replace(grid, seq=self._arena_boundary_seq)
            self._map_version += 1

    def get_latest_arena_boundary(self) -> OccupancyGridData:
        with self._lock:
            return dataclasses.replace(self._arena_boundary)

    def update_ros_diagnostics(self, diag: RosDiagnosticsTelemetry) -> None:
        with self._lock:
            self._ros_diagnostics = dataclasses.replace(diag)

    # --------------------------------------------------------------- queries

    def get_imu_history(self) -> Dict[str, np.ndarray]:
        """Return ordered time-series NumPy arrays for PyQtGraph plotting."""
        with self._lock:
            n = self._hist_count
            if n == 0:
                empty = np.zeros(0, dtype=np.float64)
                return {k: empty for k in ("t", "ax", "ay", "az", "gx", "gy", "gz")}
            if n < self._hist_len:
                sl = slice(0, n)
                return {
                    "t": self._hist_t[sl].copy(),
                    "ax": self._hist_ax[sl].copy(),
                    "ay": self._hist_ay[sl].copy(),
                    "az": self._hist_az[sl].copy(),
                    "gx": self._hist_gx[sl].copy(),
                    "gy": self._hist_gy[sl].copy(),
                    "gz": self._hist_gz[sl].copy(),
                }
            # Ring wrapped: stitch oldest..end + 0..newest
            i = self._hist_idx
            return {
                "t": np.concatenate((self._hist_t[i:], self._hist_t[:i])),
                "ax": np.concatenate((self._hist_ax[i:], self._hist_ax[:i])),
                "ay": np.concatenate((self._hist_ay[i:], self._hist_ay[:i])),
                "az": np.concatenate((self._hist_az[i:], self._hist_az[:i])),
                "gx": np.concatenate((self._hist_gx[i:], self._hist_gx[:i])),
                "gy": np.concatenate((self._hist_gy[i:], self._hist_gy[:i])),
                "gz": np.concatenate((self._hist_gz[i:], self._hist_gz[:i])),
            }

    def snapshot(self) -> TelemetrySnapshot:
        """Return a thread-safe lightweight snapshot with fresh staleness classification."""
        now = self._clock()
        with self._lock:
            mc = self._motor_command
            cmd = dataclasses.replace(
                mc,
                wheel_pwm=dict(mc.wheel_pwm),
                status=self._effective_status(mc.status, mc.timestamp, now),
            )

            wheels: Dict[MotorId, WheelFeedbackState] = {
                m: dataclasses.replace(
                    wf, status=self._effective_status(wf.status, wf.timestamp, now)
                )
                for m, wf in self._wheel_feedback.items()
            }

            imu = dataclasses.replace(
                self._imu,
                status=self._effective_status(self._imu.status, self._imu.timestamp, now),
            )

            power = dataclasses.replace(
                self._power,
                status=self._effective_status(self._power.status, self._power.timestamp, now),
            )

            odom = dataclasses.replace(
                self._odometry,
                status=self._effective_status(self._odometry.status, self._odometry.timestamp, now),
            )

            arm = dataclasses.replace(
                self._arm,
                commanded=dict(self._arm.commanded),
                measured=dict(self._arm.measured),
                status=self._effective_status(self._arm.status, self._arm.timestamp, now),
            )

            mission_age: Optional[float] = (
                None
                if self._mission.timestamp is None
                else round(max(0.0, now - self._mission.timestamp), 1)
            )
            if self._mission.mission_control_mode in ("stop_only", "start_stop"):
                if self._mission.status in (DataStatus.UNAVAILABLE, DataStatus.STALE):
                    m_status = self._mission.status
                elif self._mission.timestamp is None:
                    m_status = DataStatus.UNAVAILABLE
                elif not self._mission.controller_present and (now - self._mission.timestamp) > self._mission_stale_timeout:
                    m_status = DataStatus.STALE
                elif self._mission.status_has_heartbeat and (now - self._mission.timestamp) > self._mission_stale_timeout:
                    m_status = DataStatus.STALE
                else:
                    # Either heartbeat is fresh OR a transition-only controller is alive on the graph
                    m_status = self._mission.status
            else:
                m_status = self._effective_status(self._mission.status, self._mission.timestamp, now)
            mission = dataclasses.replace(
                self._mission,
                status=m_status,
                last_update_age_sec=mission_age,
            )

            lk_status = (
                self._effective_status(self._link.status, self._link.timestamp, now)
                if self._link.connection_state == ConnectionState.CONNECTED
                else self._link.status
            )
            link = dataclasses.replace(self._link, status=lk_status)

            sensors: Dict[str, SensorHealthEntry] = {
                name: dataclasses.replace(
                    entry, status=self._effective_status(entry.status, entry.timestamp, now)
                )
                for name, entry in self._sensors.items()
            }

            ros_diag = dataclasses.replace(
                self._ros_diagnostics,
                status=self._effective_status(
                    self._ros_diagnostics.status, self._ros_diagnostics.timestamp, now
                ),
            )

            return TelemetrySnapshot(
                captured_at=now,
                is_mock_session=self._is_mock,
                control_mode=self._control_mode,
                safety_state=self._safety_state,
                safety_reason=self._safety_reason,
                deadman_active=self._deadman_active,
                motor_command=cmd,
                wheel_feedback=wheels,
                imu=imu,
                power=power,
                odometry=odom,
                arm=arm,
                mission=mission,
                link=link,
                sensors=sensors,
                active_faults=list(self._active_faults),
                scan_points_xy=self._scan_points_xy,
                crater_points_xy=self._crater_points_xy,
                ros_diagnostics=ros_diag,
                map_version=self._map_version,
                map_grid_seq=self._occupancy_grid_seq,
                global_costmap_seq=self._global_costmap_seq,
                local_costmap_seq=self._local_costmap_seq,
                arena_boundary_seq=self._arena_boundary_seq,
                rover_trajectory_xy=self._trajectory_cached_tuple,
                rover_trajectory_frame=self._trajectory_frame,
            )
