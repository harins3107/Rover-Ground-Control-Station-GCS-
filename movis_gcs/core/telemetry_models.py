"""Telemetry and system-state data models with strict commanded vs. measured separation."""

from __future__ import annotations

import enum
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


class DataStatus(str, enum.Enum):
    """Provenance and freshness classification for every telemetry block."""

    MOCK = "MOCK"
    SIMULATION_LIVE = "SIMULATION LIVE"
    LIVE = "LIVE"
    STALE = "STALE"
    UNAVAILABLE = "UNAVAILABLE"

    @property
    def is_active(self) -> bool:
        return self in (DataStatus.MOCK, DataStatus.SIMULATION_LIVE, DataStatus.LIVE)

    @property
    def short_tag(self) -> str:
        return {
            DataStatus.MOCK: "MOCK",
            DataStatus.SIMULATION_LIVE: "SIM",
            DataStatus.LIVE: "LIVE",
            DataStatus.STALE: "STALE",
            DataStatus.UNAVAILABLE: "N/A",
        }[self]


class ConnectionState(str, enum.Enum):
    DISCONNECTED = "DISCONNECTED"
    CONNECTING = "CONNECTING"
    CONNECTED = "CONNECTED"
    LOST = "CONNECTION LOST"


class ControlMode(str, enum.Enum):
    MONITOR = "MONITOR"
    MANUAL = "MANUAL"
    AUTONOMOUS = "AUTONOMOUS"


class SafetyState(str, enum.Enum):
    DISARMED = "DISARMED"
    ARMED = "ARMED"
    STOP_LATCHED = "SOFTWARE STOP"
    RC_OVERRIDE = "RC OVERRIDE"
    POWER_RAIL_LOSS = "POWER LOSS"
    LINK_LOST = "LINK LOST"


class MotorId(str, enum.Enum):
    FL = "FL"
    FR = "FR"
    RL = "RL"
    RR = "RR"

    @property
    def label(self) -> str:
        return {
            "FL": "Front Left",
            "FR": "Front Right",
            "RL": "Rear Left",
            "RR": "Rear Right",
        }[self.value]


@dataclass(frozen=True)
class DriveCommand:
    """Velocity command emitted by DriveController."""

    linear_mps: float = 0.0
    angular_rps: float = 0.0
    timestamp: float = 0.0
    source: str = "GCS_IDLE"


@dataclass
class MotorCommandState:
    """Strictly COMMANDED drive values — never conflated with measured encoder feedback."""

    linear_mps: float = 0.0
    angular_rps: float = 0.0
    wheel_pwm: Dict[MotorId, int] = field(
        default_factory=lambda: {m: 0 for m in MotorId}
    )
    source: str = "NONE"
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class WheelFeedbackState:
    """Strictly MEASURED wheel/encoder feedback for one motor (None when unavailable)."""

    motor_id: MotorId
    encoder_ticks: Optional[int] = None
    measured_rpm: Optional[float] = None
    measured_direction: Optional[str] = None  # "FWD" | "REV" | "STOP" | None
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class ImuTelemetry:
    accel_x: Optional[float] = None
    accel_y: Optional[float] = None
    accel_z: Optional[float] = None
    gyro_x: Optional[float] = None
    gyro_y: Optional[float] = None
    gyro_z: Optional[float] = None
    roll_deg: Optional[float] = None
    pitch_deg: Optional[float] = None
    yaw_deg: Optional[float] = None  # None unless valid (no compass in CAC rules)
    rate_hz: Optional[float] = None
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class PowerTelemetry:
    bus_voltage_v: Optional[float] = None
    main_current_a: Optional[float] = None
    md1_current_a: Optional[float] = None
    md2_current_a: Optional[float] = None
    bus_power_present: Optional[bool] = None
    aux_estop_engaged: Optional[bool] = None  # None when auxiliary contact not fitted
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class OdometryTelemetry:
    x_m: Optional[float] = None
    y_m: Optional[float] = None
    yaw_rad: Optional[float] = None
    vx_mps: Optional[float] = None
    wz_rps: Optional[float] = None
    frame_id: str = "map"
    stamp_sec: Optional[float] = None
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class SensorHealthEntry:
    name: str
    status: DataStatus = DataStatus.UNAVAILABLE
    rate_hz: Optional[float] = None
    detail: str = "Unavailable"
    timestamp: Optional[float] = None


@dataclass
class ArmTelemetry:
    kind: str  # "physical_2servo" | "sim_5dof"
    commanded: Dict[str, float] = field(default_factory=dict)
    measured: Dict[str, Optional[float]] = field(default_factory=dict)
    has_feedback: bool = False
    calibrated: bool = False
    mechanisms_enabled: bool = False
    interlock_status: str = "Standby"
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class MissionTelemetry:
    state: str = "UNAVAILABLE"
    cycles_ok: Optional[int] = None
    cycles_started: Optional[int] = None
    elapsed_sec: Optional[float] = None
    budget_sec: float = 600.0
    bucket_l: Optional[float] = None
    container_l: Optional[float] = None
    berm_target_l: Optional[float] = None
    note: str = "Offline mock preview — EXCAVATE/DUMP disabled"
    mission_name: str = ""
    stage: str = "STANDBY"
    stage_index: int = 0
    total_stages: int = 11
    cycle: int = 0
    total_cycles: int = 2
    progress_pct: float = 0.0
    nav_goal: str = "None"
    nav_state: str = "IDLE"
    ready: bool = False
    readiness_reasons: Tuple[str, ...] = ()
    fault_reason: str = ""
    stationary_heartbeat_active: bool = False
    stop_acknowledged: bool = False
    operational_state: str = "UNAVAILABLE"
    last_action_status: str = ""
    mission_control_mode: str = "full"
    stop_requests: int = 0
    autonomy_enabled: Optional[bool] = None
    controller_present: bool = False
    status_has_heartbeat: bool = False
    last_update_age_sec: Optional[float] = None
    start_service_available: bool = False
    startable: bool = False
    start_blockers: Tuple[str, ...] = ()
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class LinkTelemetry:
    connection_state: ConnectionState = ConnectionState.DISCONNECTED
    transport_name: str = "MockTransport"
    is_mock: bool = True
    rtt_ms: Optional[float] = None
    watchdog_ok: bool = False
    rc_override: bool = False
    rc_ch5: Optional[int] = None
    mcu_mode: str = "DISARMED"
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class CameraFrameData:
    """Thread-safe raw RGB camera frame (GUI renders bytes directly without extra copies)."""

    rgb_bytes: Optional[bytes] = None
    width: int = 0
    height: int = 0
    encoding: str = "rgb8"
    fps: Optional[float] = None
    frame_id: str = ""
    topic: str = "/camera/image"
    stamp_sec: Optional[float] = None
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None
    seq: int = 0


@dataclass
class OccupancyGridData:
    """Thread-safe SLAM OccupancyGrid snapshot preserving original map-frame metadata and cells."""

    width: int = 0
    height: int = 0
    resolution: float = 0.0
    origin_x: float = 0.0
    origin_y: float = 0.0
    origin_yaw: float = 0.0
    frame_id: str = "map"
    stamp_sec: Optional[float] = None
    cells: Optional[bytes] = None  # Raw int8 occupancy values (-1 unknown, 0..100 occupied)
    rgba_bytes: Optional[bytes] = None  # 4-byte-aligned top-down RGBA8888 view (width * height * 4)
    bytes_per_line: int = 0  # Always width * 4 (32-bit aligned for every grid width)
    free_cells: int = 0
    occupied_cells: int = 0
    unknown_cells: int = 0
    explored_pct: float = 0.0
    explored_area_m2: float = 0.0
    occupied_area_m2: float = 0.0
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None
    seq: int = 0


@dataclass
class RosDiagnosticsTelemetry:
    """ROS 2 simulation graph & safety-chain health."""

    sim_time_sec: Optional[float] = None
    bt_navigator_state: str = "N/A"
    collision_monitor_action: str = "N/A"
    collision_monitor_polygon: str = "N/A"
    localization_initialized: Optional[bool] = None
    localization_fixes: Optional[int] = None
    scan_filtered_active: bool = False
    scan_raw_valid_points: Optional[int] = None
    scan_raw_total_beams: Optional[int] = None
    scan_filtered_valid_points: Optional[int] = None
    drive_topic: str = "N/A"
    advisory: str = ""
    read_only_mode: bool = False
    lidar_mode: str = "scan_2d"
    lidar_cloud_points: Optional[int] = None
    lidar_cloud_frame_id: str = ""
    lidar_cloud_stamp_sec: Optional[float] = None
    lidar_cloud_rate_hz: Optional[float] = None
    depth_encoding: str = ""
    depth_resolution: str = ""
    depth_rate_hz: Optional[float] = None
    camera_info_summary: str = ""
    map_summary: str = ""
    arbiter_mode: bool = False
    arbiter_active_source: str = "N/A"
    arbiter_watchdog_tripped: bool = False
    arbiter_command_age_ms: Optional[float] = None
    arbiter_status_ok: bool = False
    gz_watchdog_tripped: bool = False
    gz_watchdog_require_zero: bool = False
    gz_watchdog_ok: bool = False
    arena_map_tf_available: bool = False
    arena_map_tf_pose: Optional[Tuple[float, float, float]] = None  # (tx, ty, yaw) of arena in map frame
    arena_map_tf_frame: str = ""
    map_update_rate_hz: Optional[float] = None
    camera_dropped_frames: int = 0
    ros_callback_max_ms: Optional[float] = None
    competition_no_video: bool = False
    localization_last_fix_age_sec: Optional[float] = None
    costmap_summary: str = ""
    slam_map_summary: str = ""
    local_costmap_summary: str = ""
    arena_boundary_summary: str = ""
    map_to_odom_tf_available: bool = False
    map_to_odom_tf: Optional[Tuple[float, float, float]] = None
    detected_apriltag_ids: Tuple[int, ...] = ()
    status: DataStatus = DataStatus.UNAVAILABLE
    timestamp: Optional[float] = None


@dataclass
class TelemetrySnapshot:
    """Thread-safe point-in-time snapshot consumed by the UI layer."""

    captured_at: float
    is_mock_session: bool
    control_mode: ControlMode
    safety_state: SafetyState
    safety_reason: str
    deadman_active: bool
    motor_command: MotorCommandState
    wheel_feedback: Dict[MotorId, WheelFeedbackState]
    imu: ImuTelemetry
    power: PowerTelemetry
    odometry: OdometryTelemetry
    arm: ArmTelemetry
    mission: MissionTelemetry
    link: LinkTelemetry
    sensors: Dict[str, SensorHealthEntry]
    active_faults: List[str]
    scan_points_xy: Tuple[Tuple[float, float], ...]
    crater_points_xy: Tuple[Tuple[float, float], ...]
    ros_diagnostics: RosDiagnosticsTelemetry = field(default_factory=RosDiagnosticsTelemetry)
    map_version: int = 0
    map_grid_seq: int = 0
    global_costmap_seq: int = 0
    local_costmap_seq: int = 0
    arena_boundary_seq: int = 0
    rover_trajectory_xy: Tuple[Tuple[float, float], ...] = ()
    rover_trajectory_frame: str = ""
