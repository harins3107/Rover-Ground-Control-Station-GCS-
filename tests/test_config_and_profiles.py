"""Configuration profile and safety-invariant validation tests (Physical, M2 Sim, CAC 2026)."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from movis_gcs.core.config_loader import ConfigValidationError, default_config_dir, load_config
from movis_gcs.core.config_schema import (
    PhysicalTwoServoArmConfig,
    SimFiveActuatorArmConfig,
    SimThreeActuatorLoaderConfig,
)


def _copy_default_and_profile(tmp_path: Path, profile_filename: str) -> tuple[Path, dict]:
    src = default_config_dir()
    (tmp_path / "default.yaml").write_text((src / "default.yaml").read_text(encoding="utf-8"), encoding="utf-8")
    data = yaml.safe_load((src / profile_filename).read_text(encoding="utf-8"))
    return tmp_path / profile_filename, data


def test_simulation_profile_loads_five_actuators():
    cfg = load_config("simulation")
    assert cfg.profile_name == "simulation"
    assert cfg.transport_mode == "mock"
    assert isinstance(cfg.arm, SimFiveActuatorArmConfig)
    assert set(cfg.arm.actuators.keys()) == {
        "boom_joint",
        "stick_joint",
        "bucket_joint",
        "gate_joint",
        "pusher_joint",
    }
    assert cfg.arm.has_position_feedback is True
    assert cfg.arm.mechanisms_enabled is False
    assert cfg.ros_simulation is not None
    assert cfg.ros_simulation.drive_cmd_topic == "/cmd_vel_nav"
    assert cfg.ros_simulation.lidar_mode == "scan_2d"
    assert cfg.ros_simulation.arena_frame_mode == "fixed_world"
    assert cfg.ros_simulation.enable_nav2_diagnostics is True
    assert cfg.ros_simulation.wheel_joint_map == {
        "front_left_wheel_joint": "FL",
        "front_right_wheel_joint": "FR",
        "rear_left_wheel_joint": "RL",
        "rear_right_wheel_joint": "RR",
    }


def test_cac2026_profile_loads_three_actuators_and_verified_topics():
    cfg = load_config("cac2026")
    assert cfg.profile_name == "cac2026"
    assert cfg.transport_mode == "mock"
    assert cfg.allowed_transports == ("mock", "ros2_sim")
    assert cfg.use_sim_time is True

    assert isinstance(cfg.arm, SimThreeActuatorLoaderConfig)
    assert set(cfg.arm.actuators.keys()) == {
        "loader_lift_joint",
        "loader_bucket_joint",
        "hopper_gate_joint",
    }
    assert cfg.arm.actuators["loader_lift_joint"].min_val == pytest.approx(-2.10)
    assert cfg.arm.actuators["loader_lift_joint"].max_val == pytest.approx(0.50)
    assert cfg.arm.actuators["loader_lift_joint"].home_val == pytest.approx(-1.45)
    assert cfg.arm.actuators["loader_bucket_joint"].min_val == pytest.approx(-1.20)
    assert cfg.arm.actuators["loader_bucket_joint"].max_val == pytest.approx(2.00)
    assert cfg.arm.actuators["loader_bucket_joint"].home_val == pytest.approx(0.90)
    assert cfg.arm.actuators["hopper_gate_joint"].min_val == pytest.approx(0.0)
    assert cfg.arm.actuators["hopper_gate_joint"].max_val == pytest.approx(1.70)
    assert cfg.arm.actuators["hopper_gate_joint"].home_val == pytest.approx(0.0)
    assert cfg.arm.has_position_feedback is True
    assert cfg.arm.mechanisms_enabled is False

    rs = cfg.ros_simulation
    assert rs is not None
    # Phase 1: /cmd_vel remains explicitly forbidden until Phase 2 watchdog
    assert "/cmd_vel" in rs.forbidden_drive_topics
    assert rs.drive_cmd_topic != "/cmd_vel"
    assert rs.arm_cmd_topics == {
        "loader_lift_joint": "/arm/lift_cmd",
        "loader_bucket_joint": "/arm/bucket_cmd",
        "hopper_gate_joint": "/hopper/gate_cmd",
    }
    assert rs.wheel_joint_map == {
        "front_left_joint": "FL",
        "front_right_joint": "FR",
        "rear_left_joint": "RL",
        "rear_right_joint": "RR",
    }
    assert rs.subscriptions["camera_image"] == "/rgbd/image"
    assert rs.subscriptions["lidar_points"] == "/lidar/points"
    assert rs.subscriptions["odom_filtered"] == "/odometry/filtered"
    assert rs.subscriptions["scan_raw"] == "/scan"
    assert rs.subscriptions["imu"] == "/imu"
    assert rs.subscriptions["joint_states"] == "/joint_states"
    assert rs.odom_fallback_topic == "/odom"
    assert rs.map_topic == "/map"
    assert rs.camera_info_topic == "/rgbd/camera_info"
    assert rs.depth_image_topic == "/rgbd/depth_image"
    assert rs.lidar_mode == "cloud_3d"
    assert rs.arena_frame_mode == "slam_map"
    assert rs.enable_nav2_diagnostics is False
    assert rs.read_only_mode is True
    # Never subscribe to simulator ground truth
    assert "/ground_truth/pose" not in rs.subscriptions.values()


def test_physical_profile_loads_two_uncalibrated_servos_and_unknown_kinematics():
    cfg = load_config("physical")
    assert cfg.profile_name == "physical"
    assert cfg.transport_mode == "mock"
    assert isinstance(cfg.arm, PhysicalTwoServoArmConfig)
    assert set(cfg.arm.servos.keys()) == {"servo_1", "servo_2"}
    assert cfg.arm.has_position_feedback is False
    assert cfg.arm.calibrated is False
    assert cfg.arm.mechanisms_enabled is False
    # Unverified hardware parameters must remain None / unverified
    assert cfg.drive.wheel_radius_m is None
    assert cfg.drive.track_width_m is None
    assert cfg.drive.encoder_cpr is None
    assert cfg.drive.encoder_feedback_expected is False
    assert cfg.verification.as_built_verified is False
    assert cfg.verification.firmware_verified is False
    assert cfg.verification.wiring_diagram_assumed_final is False


def test_arbiter_bypass_topic_is_rejected(tmp_path: Path):
    prof_path, phys = _copy_default_and_profile(tmp_path, "profile_physical.yaml")
    phys["topics"]["teleop_cmd_vel"] = "/cmd_vel_muxed"
    prof_path.write_text(yaml.safe_dump(phys), encoding="utf-8")

    with pytest.raises(ConfigValidationError, match="bypass"):
        load_config("physical", config_dir=tmp_path)


def test_cac2026_forbids_direct_cmd_vel_and_protected_topics_in_phase1(tmp_path: Path):
    for bad_topic in ("/cmd_vel", "/cmd_vel_muxed", "/arbiter/cmd_vel"):
        prof_path, cac = _copy_default_and_profile(tmp_path, "profile_cac2026.yaml")
        cac["ros_simulation"]["drive_cmd_topic"] = bad_topic
        prof_path.write_text(yaml.safe_dump(cac), encoding="utf-8")
        with pytest.raises(ConfigValidationError, match="forbidden"):
            load_config("cac2026", config_dir=tmp_path)


def test_non_mock_transport_rejected_in_milestone1(tmp_path: Path):
    prof_path, phys = _copy_default_and_profile(tmp_path, "profile_physical.yaml")
    phys["profile"]["transport_mode"] = "ros2"
    prof_path.write_text(yaml.safe_dump(phys), encoding="utf-8")

    with pytest.raises(ConfigValidationError, match="offline-only"):
        load_config("physical", config_dir=tmp_path)


def test_simulation_profiles_cannot_activate_physical_transport(tmp_path: Path):
    for prof_key, fname in (("cac2026", "profile_cac2026.yaml"), ("simulation", "profile_sim.yaml")):
        prof_path, data = _copy_default_and_profile(tmp_path, fname)
        data["profile"]["allowed_transports"] = ["mock", "physical_serial"]
        prof_path.write_text(yaml.safe_dump(data), encoding="utf-8")
        with pytest.raises(ConfigValidationError, match="cannot permit physical"):
            load_config(prof_key, config_dir=tmp_path)


def test_invalid_actuator_counts_and_joint_definitions_are_rejected(tmp_path: Path):
    # 1. Wrong actuator count in CAC 2026 (2 instead of 3)
    prof_path, cac = _copy_default_and_profile(tmp_path, "profile_cac2026.yaml")
    del cac["arm"]["actuators"]["hopper_gate_joint"]
    prof_path.write_text(yaml.safe_dump(cac), encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="exactly 3 actuators"):
        load_config("cac2026", config_dir=tmp_path)

    # 2. Wrong joint name in CAC 2026
    prof_path, cac = _copy_default_and_profile(tmp_path, "profile_cac2026.yaml")
    cac["arm"]["actuators"]["boom_joint"] = cac["arm"]["actuators"].pop("loader_lift_joint")
    prof_path.write_text(yaml.safe_dump(cac), encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="joint set mismatch"):
        load_config("cac2026", config_dir=tmp_path)

    # 3. home_val outside [min_val, max_val]
    prof_path, cac = _copy_default_and_profile(tmp_path, "profile_cac2026.yaml")
    cac["arm"]["actuators"]["loader_lift_joint"]["home_val"] = 1.50
    prof_path.write_text(yaml.safe_dump(cac), encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="home_val"):
        load_config("cac2026", config_dir=tmp_path)

    # 4. Wrong actuator count in M2 simulation (4 instead of 5)
    prof_path, sim = _copy_default_and_profile(tmp_path, "profile_sim.yaml")
    del sim["arm"]["actuators"]["pusher_joint"]
    prof_path.write_text(yaml.safe_dump(sim), encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="exactly 5 actuators"):
        load_config("simulation", config_dir=tmp_path)

    # 5. Physical profile rejecting non-2-servo arm
    prof_path, phys = _copy_default_and_profile(tmp_path, "profile_physical.yaml")
    phys["arm"]["servos"]["servo_3"] = dict(phys["arm"]["servos"]["servo_1"], channel=3)
    prof_path.write_text(yaml.safe_dump(phys), encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="exactly 2 servos"):
        load_config("physical", config_dir=tmp_path)

    # 6. Invalid wheel_joint_map, lidar_mode, arena_frame_mode
    prof_path, cac = _copy_default_and_profile(tmp_path, "profile_cac2026.yaml")
    cac["ros_simulation"]["wheel_joint_map"] = {"front_left_joint": "FL"}
    prof_path.write_text(yaml.safe_dump(cac), encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="wheel_joint_map"):
        load_config("cac2026", config_dir=tmp_path)

    prof_path, cac = _copy_default_and_profile(tmp_path, "profile_cac2026.yaml")
    cac["ros_simulation"]["lidar_mode"] = "invalid_mode"
    prof_path.write_text(yaml.safe_dump(cac), encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="lidar_mode"):
        load_config("cac2026", config_dir=tmp_path)

    prof_path, cac = _copy_default_and_profile(tmp_path, "profile_cac2026.yaml")
    cac["ros_simulation"]["arena_frame_mode"] = "bad_frame"
    prof_path.write_text(yaml.safe_dump(cac), encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="arena_frame_mode"):
        load_config("cac2026", config_dir=tmp_path)


def test_direct_serial_port_forbidden(tmp_path: Path):
    prof_path, phys = _copy_default_and_profile(tmp_path, "profile_physical.yaml")
    phys["serial_port"] = "/dev/ttyUSB0"
    prof_path.write_text(yaml.safe_dump(phys), encoding="utf-8")

    with pytest.raises(ConfigValidationError, match="serial_port"):
        load_config("physical", config_dir=tmp_path)
