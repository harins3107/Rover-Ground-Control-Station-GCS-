"""YAML configuration profile loader and safety-policy validator."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Iterable, Optional

import yaml

from movis_gcs.core.config_schema import (
    ApplicationConfig,
    ArenaConfig,
    ArmProfileConfig,
    DriveConfig,
    GcsConfig,
    LoggingConfig,
    MockConfig,
    PhysicalServoSpec,
    PhysicalTwoServoArmConfig,
    PowerConfig,
    ProfileVerificationConfig,
    RosPhysicalConfig,
    RosSimulationConfig,
    SafetyConfig,
    SimActuatorSpec,
    SimArmInterlocks,
    SimFiveActuatorArmConfig,
    SimThreeActuatorLoaderConfig,
    TopicsConfig,
)

PROFILE_FILES = {
    "simulation": "profile_sim.yaml",
    "sim": "profile_sim.yaml",
    "cac2026": "profile_cac2026.yaml",
    "cac2026_manual": "profile_cac2026_manual.yaml",
    "cac2026_ops": "profile_cac2026_ops.yaml",
    "cac2027_ops": "profile_cac2027_ops.yaml",
    "cac2027_sim": "profile_cac2027_sim.yaml",
    "physical": "profile_physical.yaml",
    "physical_manual": "profile_physical_manual.yaml",
}

EXPECTED_SIM_5DOF_JOINTS = frozenset(
    {"boom_joint", "stick_joint", "bucket_joint", "gate_joint", "pusher_joint"}
)
EXPECTED_CAC2026_3DOF_JOINTS = frozenset(
    {"loader_lift_joint", "loader_bucket_joint", "hopper_gate_joint"}
)
DEFAULT_M2_WHEEL_JOINT_MAP: Dict[str, str] = {
    "front_left_wheel_joint": "FL",
    "front_right_wheel_joint": "FR",
    "rear_left_wheel_joint": "RL",
    "rear_right_wheel_joint": "RR",
}
VALID_MOTOR_IDS = frozenset({"FL", "FR", "RL", "RR"})
VALID_LIDAR_MODES = frozenset({"scan_2d", "cloud_3d", "none"})
VALID_ARENA_FRAME_MODES = frozenset({"fixed_world", "slam_map"})
SIM_ALLOWED_TRANSPORT_SET = frozenset({"mock", "ros2_sim"})
PHYSICAL_MANUAL_ALLOWED_TRANSPORT_SET = frozenset({"mock", "ros2_physical"})
PHYSICAL_FORBIDDEN_DRIVE_TOPICS = frozenset({"/cmd_vel", "/cmd_vel_safe"})


class ConfigValidationError(ValueError):
    """Raised when a profile violates safety or schema invariants."""


def default_config_dir() -> Path:
    return Path(__file__).resolve().parents[2] / "config"


def _load_yaml(path: Path) -> Dict[str, Any]:
    if not path.is_file():
        raise ConfigValidationError(f"Configuration file not found: {path}")
    with path.open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise ConfigValidationError(f"Configuration file must contain a YAML mapping: {path}")
    return data


def _validate_topics(topics: TopicsConfig, protected: Iterable[str]) -> None:
    protected_set = {t.strip() for t in protected}
    for field_name, topic in (
        ("teleop_cmd_vel", topics.teleop_cmd_vel),
        ("teleop_arm_cmd", topics.teleop_arm_cmd),
    ):
        if topic.strip() in protected_set:
            raise ConfigValidationError(
                f"Topic '{field_name}' ('{topic}') is forbidden: GCS cannot bypass the Jetson control arbiter."
            )


def _parse_sim_actuators(
    raw_actuators: Any,
    *,
    profile_kind: str,
    expected_joints: frozenset[str],
) -> Dict[str, SimActuatorSpec]:
    if not isinstance(raw_actuators, dict):
        raise ConfigValidationError(f"{profile_kind} profile requires an 'actuators' mapping.")
    actuators: Dict[str, SimActuatorSpec] = {}
    for name, spec in raw_actuators.items():
        if not isinstance(spec, dict):
            raise ConfigValidationError(f"Invalid actuator specification for '{name}'.")
        min_v = float(spec["min_val"])
        max_v = float(spec["max_val"])
        home_v = float(spec["home_val"])
        if min_v >= max_v:
            raise ConfigValidationError(f"Invalid actuator limits for '{name}': {min_v} >= {max_v}")
        if not (min_v <= home_v <= max_v):
            raise ConfigValidationError(
                f"Invalid home_val for '{name}': {home_v} outside [{min_v}, {max_v}]"
            )
        actuators[str(name)] = SimActuatorSpec(
            name=str(name),
            label=str(spec["label"]),
            group=str(spec["group"]),
            unit=str(spec["unit"]),
            min_val=min_v,
            max_val=max_v,
            home_val=home_v,
        )
    if len(actuators) != len(expected_joints):
        raise ConfigValidationError(
            f"{profile_kind} profile requires exactly {len(expected_joints)} actuators, found {len(actuators)}"
        )
    if set(actuators.keys()) != expected_joints:
        raise ConfigValidationError(
            f"{profile_kind} profile joint set mismatch: expected {sorted(expected_joints)}, "
            f"got {sorted(actuators.keys())}"
        )
    return actuators


def _parse_arm(arm_raw: Dict[str, Any]) -> ArmProfileConfig:
    kind = arm_raw.get("kind")
    if kind == "sim_5dof":
        inter = arm_raw["interlocks"]
        actuators = _parse_sim_actuators(
            arm_raw.get("actuators"),
            profile_kind="sim_5dof",
            expected_joints=EXPECTED_SIM_5DOF_JOINTS,
        )
        return SimFiveActuatorArmConfig(
            kind="sim_5dof",
            display_name=str(arm_raw["display_name"]),
            has_position_feedback=bool(arm_raw["has_position_feedback"]),
            calibrated=bool(arm_raw["calibrated"]),
            mechanisms_enabled=bool(arm_raw.get("mechanisms_enabled", False)),
            mechanisms_note=str(arm_raw.get("mechanisms_note", "")),
            interlocks=SimArmInterlocks(
                gate_open_min_rad=float(inter["gate_open_min_rad"]),
                gate_closed_max_rad=float(inter["gate_closed_max_rad"]),
                pusher_home_max_m=float(inter["pusher_home_max_m"]),
            ),
            actuators=actuators,
        )

    if kind == "sim_3dof_loader":
        actuators = _parse_sim_actuators(
            arm_raw.get("actuators"),
            profile_kind="sim_3dof_loader",
            expected_joints=EXPECTED_CAC2026_3DOF_JOINTS,
        )
        return SimThreeActuatorLoaderConfig(
            kind="sim_3dof_loader",
            display_name=str(arm_raw["display_name"]),
            has_position_feedback=bool(arm_raw["has_position_feedback"]),
            calibrated=bool(arm_raw["calibrated"]),
            mechanisms_enabled=bool(arm_raw.get("mechanisms_enabled", False)),
            mechanisms_note=str(arm_raw.get("mechanisms_note", "")),
            actuators=actuators,
        )

    if kind == "physical_2servo":
        servos: Dict[str, PhysicalServoSpec] = {}
        for name, spec in arm_raw["servos"].items():
            min_us = int(spec["min_us"])
            max_us = int(spec["max_us"])
            neutral_us = int(spec["neutral_us"])
            if not (min_us < neutral_us < max_us):
                raise ConfigValidationError(
                    f"Invalid servo bounds for '{name}': min={min_us}, neutral={neutral_us}, max={max_us}"
                )
            servos[name] = PhysicalServoSpec(
                name=name,
                label=str(spec["label"]),
                channel=int(spec["channel"]),
                unit=str(spec.get("unit", "us")),
                min_us=min_us,
                max_us=max_us,
                neutral_us=neutral_us,
                calibrated=bool(spec.get("calibrated", False)),
            )
        if len(servos) != 2:
            raise ConfigValidationError(f"physical_2servo profile requires exactly 2 servos, found {len(servos)}")
        return PhysicalTwoServoArmConfig(
            kind="physical_2servo",
            display_name=str(arm_raw["display_name"]),
            has_position_feedback=bool(arm_raw.get("has_position_feedback", False)),
            calibrated=bool(arm_raw.get("calibrated", False)),
            mechanisms_enabled=bool(arm_raw.get("mechanisms_enabled", False)),
            mechanisms_note=str(arm_raw.get("mechanisms_note", "")),
            servos=servos,
        )

    raise ConfigValidationError(f"Unsupported arm profile kind: {kind!r}")


def _validate_optional_topic(name: str, value: Any) -> Optional[str]:
    if value is None:
        return None
    s = str(value).strip()
    if not s or not s.startswith("/"):
        raise ConfigValidationError(f"Invalid optional ROS topic '{name}': {value!r}")
    return s


def _parse_wheel_joint_map(raw_map: Any) -> Dict[str, str]:
    if raw_map is None:
        return dict(DEFAULT_M2_WHEEL_JOINT_MAP)
    if not isinstance(raw_map, dict) or len(raw_map) != 4:
        raise ConfigValidationError("wheel_joint_map must map exactly 4 wheel joint names to FL/FR/RL/RR.")
    parsed = {str(k).strip(): str(v).strip().upper() for k, v in raw_map.items()}
    if any(not k for k in parsed) or set(parsed.values()) != VALID_MOTOR_IDS:
        raise ConfigValidationError(
            f"wheel_joint_map must map 4 non-empty joint names to {sorted(VALID_MOTOR_IDS)}, got {parsed!r}"
        )
    return parsed


def load_config(
    profile: str = "physical",
    config_dir: Optional[Path] = None,
    enforce_offline_milestone1: bool = True,
    transport_override: Optional[str] = None,
) -> GcsConfig:
    """Load default.yaml merged with the requested profile and validate all invariants."""
    base_dir = Path(config_dir) if config_dir is not None else default_config_dir()
    key = profile.lower().strip()
    if key not in PROFILE_FILES:
        raise ConfigValidationError(f"Unknown profile {profile!r}. Expected one of: {sorted(PROFILE_FILES)}")

    defaults = _load_yaml(base_dir / "default.yaml")
    prof = _load_yaml(base_dir / PROFILE_FILES[key])

    app_raw = defaults["application"]
    safety_raw = defaults["safety"]
    log_raw = defaults["logging"]
    mock_raw = defaults["mock"]

    profile_meta = prof["profile"]
    profile_name = str(profile_meta["name"]).lower().strip()
    allowed_transports = tuple(
        str(t).lower() for t in profile_meta.get("allowed_transports", ("mock",))
    )
    if profile_name == "physical":
        if any(t != "mock" for t in allowed_transports):
            raise ConfigValidationError(
                f"Physical rover profile is strictly offline-only: allowed_transports must be ('mock',), got {allowed_transports}."
            )
    elif profile_name in ("physical_manual", "cac2027_ops"):
        invalid_phys_t = [t for t in allowed_transports if t not in PHYSICAL_MANUAL_ALLOWED_TRANSPORT_SET]
        if invalid_phys_t:
            raise ConfigValidationError(
                f"Physical profile '{profile_name}' permits only {sorted(PHYSICAL_MANUAL_ALLOWED_TRANSPORT_SET)}, got {invalid_phys_t}"
            )
        if bool(profile_meta.get("use_sim_time", False)):
            raise ConfigValidationError(f"Physical profile '{profile_name}' must have use_sim_time: false.")
    else:
        invalid_sim_t = [t for t in allowed_transports if t not in SIM_ALLOWED_TRANSPORT_SET]
        if invalid_sim_t:
            raise ConfigValidationError(
                f"Simulation profile '{profile_name}' cannot permit physical/unsupported transports: {invalid_sim_t}"
            )

    transport_mode = str(
        transport_override if transport_override is not None else profile_meta.get("transport_mode", "mock")
    ).lower()

    if transport_mode not in allowed_transports:
        if profile_name == "physical":
            raise ConfigValidationError(
                f"Physical rover profile is strictly offline-only: transport_mode '{transport_mode}' is forbidden "
                f"(allowed: {allowed_transports})."
            )
        raise ConfigValidationError(
            f"Unsupported transport_mode {transport_mode!r} for profile {profile!r} (allowed: {allowed_transports})."
        )
    if enforce_offline_milestone1 and transport_override is None and transport_mode != "mock":
        raise ConfigValidationError(
            f"Milestone 1 is strictly offline-only: transport_mode must be 'mock', got {transport_mode!r}"
        )
    if "serial_port" in prof or "serial_port" in profile_meta:
        raise ConfigValidationError("Direct serial_port configuration is forbidden in the standalone GCS.")

    safety_cfg = SafetyConfig(
        telemetry_stale_sec=float(safety_raw["telemetry_stale_sec"]),
        link_timeout_sec=float(safety_raw["link_timeout_sec"]),
        drive_watchdog_ms=int(safety_raw["drive_watchdog_ms"]),
        rearm_zero_hold_ms=int(safety_raw["rearm_zero_hold_ms"]),
        protected_bridge_topics=tuple(str(t) for t in safety_raw.get("protected_bridge_topics", ())),
    )

    topics_raw = prof["topics"]
    topics_cfg = TopicsConfig(
        teleop_cmd_vel=str(topics_raw["teleop_cmd_vel"]),
        teleop_arm_cmd=str(topics_raw["teleop_arm_cmd"]),
        software_stop_service=str(topics_raw["software_stop_service"]),
        arm_system_service=str(topics_raw["arm_system_service"]),
        control_mode_service=str(topics_raw["control_mode_service"]),
    )
    _validate_topics(topics_cfg, safety_cfg.protected_bridge_topics)

    drive_raw = prof["drive"]
    max_lin = float(drive_raw["max_linear_mps"])
    max_ang = float(drive_raw["max_angular_rps"])
    if max_lin <= 0.0 or max_ang <= 0.0:
        raise ConfigValidationError("Drive max velocities must be positive.")

    drive_cfg = DriveConfig(
        architecture=str(drive_raw["architecture"]),
        wheel_radius_m=None if drive_raw.get("wheel_radius_m") is None else float(drive_raw["wheel_radius_m"]),
        track_width_m=None if drive_raw.get("track_width_m") is None else float(drive_raw["track_width_m"]),
        effective_track_width_m=(
            None
            if drive_raw.get("effective_track_width_m") is None
            else float(drive_raw["effective_track_width_m"])
        ),
        encoder_cpr=None if drive_raw.get("encoder_cpr") is None else int(drive_raw["encoder_cpr"]),
        max_linear_mps=max_lin,
        default_linear_mps=min(float(drive_raw["default_linear_mps"]), max_lin),
        max_angular_rps=max_ang,
        default_angular_rps=min(float(drive_raw["default_angular_rps"]), max_ang),
        linear_accel_mps2=float(drive_raw["linear_accel_mps2"]),
        angular_accel_rps2=float(drive_raw["angular_accel_rps2"]),
        command_rate_hz=float(drive_raw["command_rate_hz"]),
        deadman_timeout_ms=int(drive_raw["deadman_timeout_ms"]),
        max_pwm=int(drive_raw["max_pwm"]),
        encoder_feedback_expected=bool(drive_raw["encoder_feedback_expected"]),
    )

    arm_cfg = _parse_arm(prof["arm"])
    if profile_name in ("physical", "physical_manual", "cac2027_ops") and not isinstance(arm_cfg, PhysicalTwoServoArmConfig):
        raise ConfigValidationError(
            f"Physical rover profile '{profile_name}' requires 'physical_2servo' arm configuration, got {arm_cfg.kind!r}."
        )
    if profile_name not in ("physical", "physical_manual", "cac2027_ops") and isinstance(arm_cfg, PhysicalTwoServoArmConfig):
        raise ConfigValidationError(
            f"Simulation profile '{profile_name}' cannot use physical_2servo arm configuration."
        )

    pwr_raw = prof["power"]
    power_cfg = PowerConfig(
        battery_monitoring_available=bool(pwr_raw["battery_monitoring_available"]),
        nominal_bus_v=None if pwr_raw.get("nominal_bus_v") is None else float(pwr_raw["nominal_bus_v"]),
        low_voltage_warn_v=(
            None if pwr_raw.get("low_voltage_warn_v") is None else float(pwr_raw["low_voltage_warn_v"])
        ),
        rail_loss_threshold_v=(
            None if pwr_raw.get("rail_loss_threshold_v") is None else float(pwr_raw["rail_loss_threshold_v"])
        ),
        adc_calibrated=bool(pwr_raw.get("adc_calibrated", False)),
        aux_estop_contact_installed=bool(pwr_raw.get("aux_estop_contact_installed", False)),
    )

    ver_raw = prof["verification"]
    ver_cfg = ProfileVerificationConfig(
        as_built_verified=bool(ver_raw["as_built_verified"]),
        firmware_verified=bool(ver_raw["firmware_verified"]),
        wiring_diagram_assumed_final=bool(ver_raw.get("wiring_diagram_assumed_final", False)),
        notes=tuple(str(n) for n in ver_raw.get("notes", ())),
    )

    arena_raw = prof["arena"]
    berm = arena_raw.get("berm_target", {})
    layout_version = str(arena_raw.get("layout_version", "2026_1d")).strip().lower()
    if layout_version not in ("2026_1d", "2027_2d"):
        raise ConfigValidationError(f"Invalid arena.layout_version: {layout_version!r}")
    raw_markers = arena_raw.get("apriltag_markers", ())
    parsed_markers = tuple(
        (int(m["id"]), float(m["x"]), float(m["y"]), float(m.get("yaw", 0.0)))
        for m in raw_markers
        if isinstance(m, dict)
    )
    arena_cfg = ArenaConfig(
        length_m=float(arena_raw["length_m"]),
        width_m=float(arena_raw["width_m"]),
        footprint_front_m=float(arena_raw["footprint_front_m"]),
        footprint_rear_m=float(arena_raw["footprint_rear_m"]),
        footprint_half_width_m=float(arena_raw["footprint_half_width_m"]),
        zones={k: (float(v[0]), float(v[1])) for k, v in arena_raw.get("zones", {}).items()},
        berm_target_x=float(berm.get("x", 4.0)),
        berm_target_y=float(berm.get("y", 0.0)),
        berm_target_size_x=float(berm.get("size_x", 0.9)),
        berm_target_size_y=float(berm.get("size_y", 1.25)),
        layout_version=layout_version,  # type: ignore[arg-type]
        zones_y={k: (float(v[0]), float(v[1])) for k, v in arena_raw.get("zones_y", {}).items()},
        apriltag_markers=parsed_markers,
    )

    ros_sim_cfg: Optional[RosSimulationConfig] = None
    if "ros_simulation" in prof and isinstance(prof["ros_simulation"], dict):
        rs = prof["ros_simulation"]
        drive_topic = str(rs["drive_cmd_topic"]).strip()
        forbidden = tuple(str(t).strip() for t in rs.get("forbidden_drive_topics", ()))
        if drive_topic in forbidden or drive_topic in safety_cfg.protected_bridge_topics:
            raise ConfigValidationError(
                f"Simulation drive_cmd_topic '{drive_topic}' is forbidden: must not bypass velocity_smoother / collision_monitor."
            )
        lidar_mode = str(rs.get("lidar_mode", "scan_2d")).strip().lower()
        if lidar_mode not in VALID_LIDAR_MODES:
            raise ConfigValidationError(
                f"Invalid lidar_mode {lidar_mode!r}; expected one of {sorted(VALID_LIDAR_MODES)}"
            )
        arena_frame_mode = str(rs.get("arena_frame_mode", "fixed_world")).strip().lower()
        if arena_frame_mode not in VALID_ARENA_FRAME_MODES:
            raise ConfigValidationError(
                f"Invalid arena_frame_mode {arena_frame_mode!r}; expected one of {sorted(VALID_ARENA_FRAME_MODES)}"
            )
        wheel_joint_map = _parse_wheel_joint_map(rs.get("wheel_joint_map"))
        sim_mission_mode = str(
            rs.get(
                "mission_control_mode",
                "full"
                if (bool(rs.get("mission_control_enabled", False)) and not bool(rs.get("read_only_mode", False)))
                else "none",
            )
        ).strip().lower()
        if sim_mission_mode not in ("none", "stop_only", "start_stop", "full"):
            raise ConfigValidationError(
                f"Simulation profile mission_control_mode must be one of ('none', 'stop_only', 'start_stop', 'full'), got {sim_mission_mode!r}"
            )
        ros_sim_cfg = RosSimulationConfig(
            drive_cmd_topic=drive_topic,
            forbidden_drive_topics=forbidden,
            arm_cmd_topics={str(k): str(v) for k, v in rs.get("arm_cmd_topics", {}).items()},
            subscriptions={str(k): str(v) for k, v in rs.get("subscriptions", {}).items()},
            services={str(k): str(v) for k, v in rs.get("services", {}).items()},
            tf_map_frame=str(rs.get("tf_map_frame", "map")),
            tf_odom_frame=str(rs.get("tf_odom_frame", "odom")),
            tf_base_frame=str(rs.get("tf_base_frame", "base_footprint")),
            camera_max_fps=float(rs.get("camera_max_fps", 10.0)),
            localhost_only_expected=bool(rs.get("localhost_only_expected", True)),
            wheel_joint_map=wheel_joint_map,
            odom_fallback_topic=_validate_optional_topic(
                "odom_fallback_topic", rs.get("odom_fallback_topic")
            ),
            map_topic=_validate_optional_topic("map_topic", rs.get("map_topic")),
            camera_info_topic=_validate_optional_topic(
                "camera_info_topic", rs.get("camera_info_topic")
            ),
            depth_image_topic=_validate_optional_topic(
                "depth_image_topic", rs.get("depth_image_topic")
            ),
            lidar_mode=lidar_mode,  # type: ignore[arg-type]
            arena_frame_mode=arena_frame_mode,  # type: ignore[arg-type]
            enable_nav2_diagnostics=bool(rs.get("enable_nav2_diagnostics", True)),
            read_only_mode=bool(rs.get("read_only_mode", False)),
            arbiter_mode=bool(rs.get("arbiter_mode", False)) and not bool(rs.get("read_only_mode", False)),
            allow_autonomous_mode=bool(
                rs.get("allow_autonomous_mode", not bool(rs.get("read_only_mode", False)))
            )
            and not bool(rs.get("read_only_mode", False)),
            allow_actuator_commands=bool(
                rs.get("allow_actuator_commands", not bool(rs.get("read_only_mode", False)))
            )
            and not bool(rs.get("read_only_mode", False)),
            mission_control_enabled=bool(rs.get("mission_control_enabled", False))
            and not bool(rs.get("read_only_mode", False)),
            arbiter_status_topic=_validate_optional_topic(
                "arbiter_status_topic", rs.get("arbiter_status_topic")
            ),
            gz_watchdog_status_topic=_validate_optional_topic(
                "gz_watchdog_status_topic", rs.get("gz_watchdog_status_topic")
            ),
            mission_status_topic=_validate_optional_topic(
                "mission_status_topic", rs.get("mission_status_topic")
            ),
            mission_control_mode=sim_mission_mode,  # type: ignore[arg-type]
            competition_no_video_default=bool(rs.get("competition_no_video_default", False)),
            arena_boundary_topic=_validate_optional_topic(
                "arena_boundary_topic", rs.get("arena_boundary_topic")
            ),
            global_costmap_topic=_validate_optional_topic(
                "global_costmap_topic", rs.get("global_costmap_topic")
            ),
            local_costmap_topic=_validate_optional_topic(
                "local_costmap_topic", rs.get("local_costmap_topic")
            ),
            slam_map_topic=_validate_optional_topic(
                "slam_map_topic", rs.get("slam_map_topic")
            ),
            payload_level_topic=_validate_optional_topic(
                "payload_level_topic", rs.get("payload_level_topic")
            ),
            container_level_topic=_validate_optional_topic(
                "container_level_topic", rs.get("container_level_topic")
            ),
            mission_stop_topic=_validate_optional_topic(
                "mission_stop_topic", rs.get("mission_stop_topic")
            ),
        )

    ros_physical_cfg: Optional[RosPhysicalConfig] = None
    if "ros_physical" in prof and isinstance(prof["ros_physical"], dict):
        if profile_name not in ("physical_manual", "cac2027_ops"):
            raise ConfigValidationError(
                f"'ros_physical' configuration is only permitted on 'physical_manual' or 'cac2027_ops', not {profile_name!r}."
            )
        rp = prof["ros_physical"]
        if "serial_port" in rp:
            raise ConfigValidationError("Direct serial_port configuration is forbidden in MOVIS GCS.")
        drive_topic = str(rp["drive_cmd_topic"]).strip()
        estop_topic = str(rp.get("estop_topic", "/estop")).strip()
        forbidden = tuple(str(t).strip() for t in rp.get("forbidden_drive_topics", ()))
        blocked_phys = set(forbidden) | set(safety_cfg.protected_bridge_topics) | set(PHYSICAL_FORBIDDEN_DRIVE_TOPICS)
        if not drive_topic.startswith("/") or drive_topic in blocked_phys:
            raise ConfigValidationError(
                f"Physical drive_cmd_topic '{drive_topic}' is forbidden: must route via /teleop/cmd_vel -> velocity_gate."
            )
        if not estop_topic.startswith("/"):
            raise ConfigValidationError(f"Invalid physical estop_topic: {estop_topic!r}")
        if profile_name == "physical_manual" and bool(rp.get("allow_autonomous_mode", False)):
            raise ConfigValidationError("Phase 1 physical_manual profile forbids allow_autonomous_mode: true.")
        if bool(rp.get("allow_actuator_commands", False)):
            raise ConfigValidationError(f"Physical profile '{profile_name}' forbids allow_actuator_commands: true.")
        enc_fresh = float(rp.get("encoder_freshness_sec", 0.5))
        status_to = float(rp.get("status_timeout_sec", 1.0))
        if enc_fresh <= 0.0 or status_to <= 0.0:
            raise ConfigValidationError("Physical freshness and status timeouts must be positive.")
        raw_channels = rp.get("wheel_tick_channels", {"FL": 0, "RL": 1, "FR": 2, "RR": 3})
        if not isinstance(raw_channels, dict) or set(raw_channels.keys()) != VALID_MOTOR_IDS:
            raise ConfigValidationError(f"wheel_tick_channels must map {sorted(VALID_MOTOR_IDS)} to 0..3.")
        tick_channels = {str(k).upper(): int(v) for k, v in raw_channels.items()}
        if any(v < 0 or v > 3 for v in tick_channels.values()):
            raise ConfigValidationError(f"Invalid wheel_tick_channels indices: {tick_channels!r}")
        phys_mission_mode = str(rp.get("mission_control_mode", "none")).strip().lower()
        if phys_mission_mode not in ("none", "stop_only"):
            raise ConfigValidationError(
                f"Physical profile mission_control_mode must be 'none' or 'stop_only', got {phys_mission_mode!r}"
            )
        ros_physical_cfg = RosPhysicalConfig(
            drive_cmd_topic=drive_topic,
            estop_topic=estop_topic,
            forbidden_drive_topics=tuple(sorted(set(forbidden) | set(PHYSICAL_FORBIDDEN_DRIVE_TOPICS))),
            subscriptions={str(k): str(v) for k, v in rp.get("subscriptions", {}).items()},
            services={str(k): str(v) for k, v in rp.get("services", {}).items()},
            encoder_freshness_sec=enc_fresh,
            status_timeout_sec=status_to,
            camera_max_fps=float(rp.get("camera_max_fps", 10.0)),
            localhost_only_expected=bool(rp.get("localhost_only_expected", False)),
            allow_autonomous_mode=bool(rp.get("allow_autonomous_mode", False)),
            allow_actuator_commands=False,
            wheel_tick_channels=tick_channels,
            mission_control_mode=phys_mission_mode,  # type: ignore[arg-type]
            competition_no_video_default=bool(rp.get("competition_no_video_default", False)),
            arena_boundary_topic=_validate_optional_topic(
                "arena_boundary_topic", rp.get("arena_boundary_topic")
            ),
            global_costmap_topic=_validate_optional_topic(
                "global_costmap_topic", rp.get("global_costmap_topic")
            ),
            slam_map_topic=_validate_optional_topic(
                "slam_map_topic", rp.get("slam_map_topic")
            ),
            mission_stop_topic=_validate_optional_topic(
                "mission_stop_topic", rp.get("mission_stop_topic")
            ),
            enable_nav2_diagnostics=bool(rp.get("enable_nav2_diagnostics", False)),
        )
    elif profile_name in ("physical_manual", "cac2027_ops"):
        raise ConfigValidationError(f"Profile '{profile_name}' requires a 'ros_physical' configuration block.")

    return GcsConfig(
        profile_name=str(profile_meta["name"]),
        display_name=str(profile_meta["display_name"]),
        transport_mode=transport_mode,
        allowed_transports=allowed_transports,
        use_sim_time=bool(profile_meta.get("use_sim_time", False)),
        application=ApplicationConfig(
            name=str(app_raw["name"]),
            version=str(app_raw["version"]),
            milestone=str(app_raw["milestone"]),
            ui_refresh_hz=float(app_raw["ui_refresh_hz"]),
            plot_refresh_hz=float(app_raw["plot_refresh_hz"]),
            diagnostics_refresh_hz=float(app_raw["diagnostics_refresh_hz"]),
        ),
        safety=safety_cfg,
        logging=LoggingConfig(
            log_dir=str(log_raw["log_dir"]),
            log_file=str(log_raw["log_file"]),
            max_bytes=int(log_raw["max_bytes"]),
            backup_count=int(log_raw["backup_count"]),
            ui_ring_buffer_size=int(log_raw["ui_ring_buffer_size"]),
            level=str(log_raw["level"]),
        ),
        mock=MockConfig(
            tick_rate_hz=float(mock_raw["tick_rate_hz"]),
            imu_rate_hz=float(mock_raw["imu_rate_hz"]),
            camera_rate_hz=float(mock_raw["camera_rate_hz"]),
            default_connected=bool(mock_raw["default_connected"]),
        ),
        verification=ver_cfg,
        topics=topics_cfg,
        drive=drive_cfg,
        arm=arm_cfg,
        power=power_cfg,
        arena=arena_cfg,
        ros_simulation=ros_sim_cfg,
        ros_physical=ros_physical_cfg,
    )
