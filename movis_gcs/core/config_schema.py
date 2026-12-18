"""Typed configuration dataclasses separating simulation and physical rover profiles."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Literal, Optional, Tuple, Union


@dataclass(frozen=True)
class ApplicationConfig:
    name: str
    version: str
    milestone: str
    ui_refresh_hz: float
    plot_refresh_hz: float
    diagnostics_refresh_hz: float


@dataclass(frozen=True)
class SafetyConfig:
    telemetry_stale_sec: float
    link_timeout_sec: float
    drive_watchdog_ms: int
    rearm_zero_hold_ms: int
    protected_bridge_topics: Tuple[str, ...]


@dataclass(frozen=True)
class LoggingConfig:
    log_dir: str
    log_file: str
    max_bytes: int
    backup_count: int
    ui_ring_buffer_size: int
    level: str


@dataclass(frozen=True)
class MockConfig:
    tick_rate_hz: float
    imu_rate_hz: float
    camera_rate_hz: float
    default_connected: bool


@dataclass(frozen=True)
class ProfileVerificationConfig:
    as_built_verified: bool
    firmware_verified: bool
    wiring_diagram_assumed_final: bool
    notes: Tuple[str, ...] = ()


@dataclass(frozen=True)
class TopicsConfig:
    teleop_cmd_vel: str
    teleop_arm_cmd: str
    software_stop_service: str
    arm_system_service: str
    control_mode_service: str


@dataclass(frozen=True)
class RosSimulationConfig:
    """ROS 2 Jazzy simulation topic/service contract (supports M2 and CAC 2026 profiles)."""

    drive_cmd_topic: str
    forbidden_drive_topics: Tuple[str, ...]
    arm_cmd_topics: Dict[str, str]
    subscriptions: Dict[str, str]
    services: Dict[str, str]
    tf_map_frame: str = "map"
    tf_odom_frame: str = "odom"
    tf_base_frame: str = "base_footprint"
    camera_max_fps: float = 10.0
    localhost_only_expected: bool = True
    wheel_joint_map: Dict[str, str] = field(
        default_factory=lambda: {
            "front_left_wheel_joint": "FL",
            "front_right_wheel_joint": "FR",
            "rear_left_wheel_joint": "RL",
            "rear_right_wheel_joint": "RR",
        }
    )
    odom_fallback_topic: Optional[str] = None
    map_topic: Optional[str] = None
    camera_info_topic: Optional[str] = None
    depth_image_topic: Optional[str] = None
    lidar_mode: Literal["scan_2d", "cloud_3d", "none"] = "scan_2d"
    arena_frame_mode: Literal["fixed_world", "slam_map"] = "fixed_world"
    enable_nav2_diagnostics: bool = True
    read_only_mode: bool = False
    arbiter_mode: bool = False
    allow_autonomous_mode: bool = True
    allow_actuator_commands: bool = True
    mission_control_enabled: bool = False
    arbiter_status_topic: Optional[str] = None
    gz_watchdog_status_topic: Optional[str] = None
    mission_status_topic: Optional[str] = None
    mission_control_mode: Literal["none", "stop_only", "start_stop", "full"] = "none"
    competition_no_video_default: bool = False
    arena_boundary_topic: Optional[str] = None
    global_costmap_topic: Optional[str] = None
    local_costmap_topic: Optional[str] = None
    slam_map_topic: Optional[str] = None
    payload_level_topic: Optional[str] = None
    container_level_topic: Optional[str] = None
    mission_stop_topic: Optional[str] = None


@dataclass(frozen=True)
class RosPhysicalConfig:
    """ROS 2 Jazzy physical manual-control contract targeting Jetson velocity_gate + esp32_bridge."""

    drive_cmd_topic: str
    estop_topic: str
    forbidden_drive_topics: Tuple[str, ...]
    subscriptions: Dict[str, str]
    services: Dict[str, str]
    encoder_freshness_sec: float = 0.5
    status_timeout_sec: float = 1.0
    camera_max_fps: float = 10.0
    localhost_only_expected: bool = False
    allow_autonomous_mode: bool = False
    allow_actuator_commands: bool = False
    wheel_tick_channels: Dict[str, int] = field(
        default_factory=lambda: {"FL": 0, "RL": 1, "FR": 2, "RR": 3}
    )
    mission_control_mode: Literal["none", "stop_only"] = "none"
    competition_no_video_default: bool = False
    arena_boundary_topic: Optional[str] = None
    global_costmap_topic: Optional[str] = None
    local_costmap_topic: Optional[str] = None
    slam_map_topic: Optional[str] = None
    mission_stop_topic: Optional[str] = None
    enable_nav2_diagnostics: bool = False


@dataclass(frozen=True)
class DriveConfig:
    architecture: str
    wheel_radius_m: Optional[float]
    track_width_m: Optional[float]
    effective_track_width_m: Optional[float]
    encoder_cpr: Optional[int]
    max_linear_mps: float
    default_linear_mps: float
    max_angular_rps: float
    default_angular_rps: float
    linear_accel_mps2: float
    angular_accel_rps2: float
    command_rate_hz: float
    deadman_timeout_ms: int
    max_pwm: int
    encoder_feedback_expected: bool


@dataclass(frozen=True)
class SimActuatorSpec:
    name: str
    label: str
    group: str
    unit: str
    min_val: float
    max_val: float
    home_val: float


@dataclass(frozen=True)
class SimArmInterlocks:
    gate_open_min_rad: float
    gate_closed_max_rad: float
    pusher_home_max_m: float


@dataclass(frozen=True)
class SimFiveActuatorArmConfig:
    kind: Literal["sim_5dof"]
    display_name: str
    has_position_feedback: bool
    calibrated: bool
    mechanisms_enabled: bool
    mechanisms_note: str
    interlocks: SimArmInterlocks
    actuators: Dict[str, SimActuatorSpec]


@dataclass(frozen=True)
class SimThreeActuatorLoaderConfig:
    """CAC 2026 3-actuator simulation model (loader lift, loader bucket, rear hopper gate)."""

    kind: Literal["sim_3dof_loader"]
    display_name: str
    has_position_feedback: bool
    calibrated: bool
    mechanisms_enabled: bool
    mechanisms_note: str
    actuators: Dict[str, SimActuatorSpec]


@dataclass(frozen=True)
class PhysicalServoSpec:
    name: str
    label: str
    channel: int
    unit: str
    min_us: int
    max_us: int
    neutral_us: int
    calibrated: bool


@dataclass(frozen=True)
class PhysicalTwoServoArmConfig:
    kind: Literal["physical_2servo"]
    display_name: str
    has_position_feedback: bool
    calibrated: bool
    mechanisms_enabled: bool
    mechanisms_note: str
    servos: Dict[str, PhysicalServoSpec]


ArmProfileConfig = Union[
    SimFiveActuatorArmConfig,
    SimThreeActuatorLoaderConfig,
    PhysicalTwoServoArmConfig,
]


@dataclass(frozen=True)
class PowerConfig:
    battery_monitoring_available: bool
    nominal_bus_v: Optional[float]
    low_voltage_warn_v: Optional[float]
    rail_loss_threshold_v: Optional[float]
    adc_calibrated: bool
    aux_estop_contact_installed: bool


@dataclass(frozen=True)
class ArenaConfig:
    length_m: float
    width_m: float
    footprint_front_m: float
    footprint_rear_m: float
    footprint_half_width_m: float
    zones: Dict[str, Tuple[float, float]] = field(default_factory=dict)
    berm_target_x: float = 4.0
    berm_target_y: float = 0.0
    berm_target_size_x: float = 0.9
    berm_target_size_y: float = 1.25
    layout_version: Literal["2026_1d", "2027_2d"] = "2026_1d"
    zones_y: Dict[str, Tuple[float, float]] = field(default_factory=dict)
    apriltag_markers: Tuple[Tuple[int, float, float, float], ...] = ()


@dataclass(frozen=True)
class GcsConfig:
    profile_name: str
    display_name: str
    transport_mode: str
    allowed_transports: Tuple[str, ...]
    use_sim_time: bool
    application: ApplicationConfig
    safety: SafetyConfig
    logging: LoggingConfig
    mock: MockConfig
    verification: ProfileVerificationConfig
    topics: TopicsConfig
    drive: DriveConfig
    arm: ArmProfileConfig
    power: PowerConfig
    arena: ArenaConfig
    ros_simulation: Optional[RosSimulationConfig] = None
    ros_physical: Optional[RosPhysicalConfig] = None
