"""Milestone 2 automated tests: ROS 2 simulation transport, codecs, safety guards, and UI rendering."""

from __future__ import annotations

import math
import struct
import sys

import pytest

from movis_gcs.comms.ros_codecs import (
    decode_image_to_rgb8,
    parse_arm_measured_from_joint_state,
    parse_pointcloud2_xy,
    parse_wheel_feedback_from_joint_state,
    quat_to_euler,
    scan_to_world_xy,
    validate_ros_drive_topic,
)
from movis_gcs.comms.ros_transport import RosTransport
from movis_gcs.core.config_loader import ConfigValidationError, load_config
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    CameraFrameData,
    ConnectionState,
    ControlMode,
    DataStatus,
    DriveCommand,
    MotorId,
    SafetyState,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager
from movis_gcs.ui.widgets.vision_panel import CameraFeedWidget


def test_simulation_profile_allows_ros2_sim_and_physical_rejects_it():
    sim_cfg = load_config("simulation", enforce_offline_milestone1=False, transport_override="ros2_sim")
    assert sim_cfg.transport_mode == "ros2_sim"
    assert sim_cfg.ros_simulation is not None
    assert sim_cfg.ros_simulation.drive_cmd_topic == "/cmd_vel_nav"

    with pytest.raises(ConfigValidationError, match="offline-only"):
        load_config("physical", enforce_offline_milestone1=False, transport_override="ros2_sim")


def test_ros_transport_rejects_physical_profile_and_bypass_topics(clock):
    phys_cfg = load_config("physical")
    logger = EventLogger(phys_cfg.logging, enable_file=False)
    store = TelemetryStore(arm_kind=phys_cfg.arm.kind, is_mock_session=False, clock=clock)
    with pytest.raises(ValueError, match="simulation"):
        RosTransport(phys_cfg, store, logger, clock=clock)

    # Forbidden direct drive topics must always be rejected
    for forbidden in ("/cmd_vel", "/cmd_vel_smoothed", "/cmd_vel_muxed", "/arbiter/cmd_vel"):
        with pytest.raises(ValueError, match="forbidden"):
            validate_ros_drive_topic(
                forbidden,
                ("/cmd_vel", "/cmd_vel_smoothed"),
                ("/cmd_vel_muxed", "/arbiter/cmd_vel"),
            )
    # Safe Nav2 entry point is allowed
    validate_ros_drive_topic("/cmd_vel_nav", ("/cmd_vel", "/cmd_vel_smoothed"), ("/cmd_vel_muxed",))


def test_ros_codecs_wheel_rpm_arm_image_scan_and_craters():
    # Wheel velocities (rad/s -> RPM); encoder_ticks must remain None (honest sim behavior)
    wheels = parse_wheel_feedback_from_joint_state(
        names=["front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint"],
        positions=[0.1, 0.2, 0.3, 0.4],
        velocities=[2.0 * math.pi, -math.pi, 2.0 * math.pi, 0.0],
        timestamp=123.0,
    )
    assert wheels[MotorId.FL].measured_rpm == pytest.approx(60.0, abs=0.1)
    assert wheels[MotorId.FL].measured_direction == "FWD"
    assert wheels[MotorId.FL].encoder_ticks is None
    assert wheels[MotorId.FL].status == DataStatus.SIMULATION_LIVE
    assert wheels[MotorId.FR].measured_rpm == pytest.approx(-30.0, abs=0.1)
    assert wheels[MotorId.FR].measured_direction == "REV"
    assert wheels[MotorId.RR].measured_direction == "STOP"

    # Arm positions
    arm = parse_arm_measured_from_joint_state(
        names=["boom_joint", "gate_joint"],
        positions=[0.45, 1.40],
        expected_joints=("boom_joint", "stick_joint", "gate_joint"),
    )
    assert arm["boom_joint"] == pytest.approx(0.45)
    assert arm["stick_joint"] is None
    assert arm["gate_joint"] == pytest.approx(1.40)

    # Image decoding: BGR8 -> RGB8
    bgr = bytes([10, 20, 30, 40, 50, 60])  # 2x1 BGR pixels
    rgb = decode_image_to_rgb8(bgr, width=2, height=1, encoding="bgr8", step=6)
    assert rgb == bytes([30, 20, 10, 60, 50, 40])

    # Image decoding: MONO8 -> RGB8
    mono = bytes([128, 255])
    rgb_m = decode_image_to_rgb8(mono, width=2, height=1, encoding="mono8", step=2)
    assert rgb_m == bytes([128, 128, 128, 255, 255, 255])

    # Quaternion to Euler
    r, p, y = quat_to_euler(0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
    assert r == pytest.approx(0.0, abs=1e-6)
    assert p == pytest.approx(0.0, abs=1e-6)
    assert y == pytest.approx(math.pi / 2.0, abs=1e-6)

    # Scan projection & PointCloud2 xy parsing
    pts = scan_to_world_xy([1.0, float("inf"), 2.0], angle_min=0.0, angle_increment=math.pi / 2.0, range_min=0.1, range_max=5.0, pose_x=1.0, pose_y=0.0, pose_yaw=0.0, stride=1)
    assert pts == ((2.0, 0.0), (-1.0, 0.0))

    cloud_bytes = struct.pack("<fff", 1.25, -0.5, 0.05) + struct.pack("<fff", 2.0, 0.75, 0.05)
    craters = parse_pointcloud2_xy(cloud_bytes, point_step=12, width=2, height=1, x_offset=0, y_offset=4)
    assert craters == ((1.25, -0.5), (2.0, 0.75))


def test_ros_transport_safety_connection_loss_and_failed_mission_guard(clock):
    cfg = load_config("simulation", enforce_offline_milestone1=False, transport_override="ros2_sim")
    logger = EventLogger(cfg.logging, enable_file=False)
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, stale_timeout_sec=1.5, clock=clock)
    transport = RosTransport(cfg, store, logger, clock=clock)
    safety = SafetyManager(transport, store, logger)
    transport.set_safety_callbacks(on_connection_change=safety.on_connection_state_changed)

    # Simulate live worker link up without needing live Gazebo
    class _DummyWorker:
        def __init__(self):
            self.drives = []
            self.stops = []
            self.arms = []

        def enqueue_drive(self, lin, ang):
            self.drives.append((lin, ang))

        def enqueue_stop(self, reason):
            self.stops.append(reason)

        def enqueue_arm(self, targets):
            self.arms.append(targets)

        def request_shutdown(self):
            pass

        def wait(self, _ms):
            return True

    dummy = _DummyWorker()
    transport._worker = dummy
    transport._handle_worker_conn_change(ConnectionState.CONNECTED)

    # Must stay DISARMED on connect (never auto-arm)
    assert safety.state == SafetyState.DISARMED
    assert safety.control_mode == ControlMode.MONITOR

    # Explicit Re-Arm + MANUAL -> sends command cleanly to /cmd_vel_nav
    assert safety.request_rearm(operator_confirmed=True)[0] is True
    assert safety.set_control_mode(ControlMode.MANUAL)[0] is True
    ok, _ = transport.send_drive_command(DriveCommand(0.15, 0.0, clock(), "TEST"))
    assert ok is True
    assert dummy.drives[-1] == (0.15, 0.0)
    assert store.snapshot().motor_command.status == DataStatus.SIMULATION_LIVE

    # FAILED mission state blocks non-zero drive commands (prevents 10 Hz /cmd_vel fight)
    transport._handle_mission_state("FAILED")
    ok, why = transport.send_drive_command(DriveCommand(0.10, 0.0, clock(), "TEST"))
    assert ok is False
    assert "FAILED" in why

    # Connection loss -> LINK_LOST + MONITOR; reconnect -> DISARMED (no auto-resume!)
    transport._handle_worker_conn_change(ConnectionState.LOST)
    assert safety.state == SafetyState.LINK_LOST
    assert safety.control_mode == ControlMode.MONITOR

    transport._handle_worker_conn_change(ConnectionState.CONNECTED)
    assert safety.state == SafetyState.DISARMED
    assert safety.control_mode == ControlMode.MONITOR

    # Stale transition verified for SIMULATION_LIVE
    clock.advance(2.0)
    assert store.snapshot().motor_command.status == DataStatus.STALE


def test_camera_widget_renders_live_and_unavailable_frames(qtbot):
    w = CameraFeedWidget()
    qtbot.addWidget(w)
    w.show()

    # Live RGB8 frame
    rgb = bytes([60, 140, 180] * (32 * 24))
    w.update_camera_frame(
        CameraFrameData(
            rgb_bytes=rgb,
            width=32,
            height=24,
            encoding="rgb8",
            fps=15.0,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=10.0,
            seq=1,
        ),
        is_mock_session=False,
    )
    qtbot.wait(20)
    assert w.has_frame is True
    assert "SIMULATION LIVE" in w._frame_meta

    # Unavailable frame clears image cleanly
    w.update_camera_frame(CameraFrameData(status=DataStatus.UNAVAILABLE, seq=2), is_mock_session=False)
    assert w.has_frame is False
    assert "UNAVAILABLE" in w._frame_meta


def test_ui_layer_does_not_import_rclpy():
    """ROS 2 modules must never be imported by the UI layer or offline tests."""
    assert "rclpy" not in sys.modules
