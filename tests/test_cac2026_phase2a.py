"""Phase 2A automated tests: CAC 2026 strictly read-only ROS 2 observation."""

from __future__ import annotations

import math
import struct
import sys
import time
import types
from types import SimpleNamespace

import numpy as np
import pytest

from main import parse_args
from movis_gcs.comms.ros_codecs import (
    build_wheel_joint_map,
    decode_depth_image_stats,
    decode_image_to_rgb8,
    decode_occupancy_grid,
    get_subscription_qos_spec,
    parse_camera_info,
    parse_wheel_feedback_from_joint_state,
)
from movis_gcs.comms.ros_transport import RosTransport
from movis_gcs.core.config_loader import load_config
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    CameraFrameData,
    ConnectionState,
    ControlMode,
    DataStatus,
    DriveCommand,
    MotorId,
    OdometryTelemetry,
    SafetyState,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager
from movis_gcs.ui.main_window import MainWindow
from movis_gcs.ui.widgets.vision_panel import ArenaMapWidget, CameraFeedWidget


def test_cac2026_cli_and_config_load_with_ros2_sim_and_m2_unchanged():
    args = parse_args(["--profile", "cac2026", "--transport", "ros2_sim"])
    assert args.profile == "cac2026"
    assert args.transport == "ros2_sim"

    cac_cfg = load_config("cac2026", enforce_offline_milestone1=False, transport_override="ros2_sim")
    assert cac_cfg.transport_mode == "ros2_sim"
    assert cac_cfg.ros_simulation is not None
    assert cac_cfg.ros_simulation.read_only_mode is True
    assert cac_cfg.ros_simulation.enable_nav2_diagnostics is False
    assert "/cmd_vel" in cac_cfg.ros_simulation.forbidden_drive_topics

    # M2 simulation profile remains completely unchanged
    m2_cfg = load_config("simulation", enforce_offline_milestone1=False, transport_override="ros2_sim")
    assert m2_cfg.ros_simulation is not None
    assert m2_cfg.ros_simulation.read_only_mode is False
    assert m2_cfg.ros_simulation.enable_nav2_diagnostics is True
    assert m2_cfg.ros_simulation.drive_cmd_topic == "/cmd_vel_nav"


def test_cac2026_remains_in_monitor_and_blocks_all_drive_and_actuator_publishing(clock):
    cfg = load_config("cac2026", enforce_offline_milestone1=False, transport_override="ros2_sim")
    logger = EventLogger(cfg.logging, enable_file=False)
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, clock=clock)
    transport = RosTransport(cfg, store, logger, clock=clock)
    safety = SafetyManager(transport, store, logger, read_only=True)
    transport.set_safety_callbacks(on_connection_change=safety.on_connection_state_changed)

    class _SpyWorker:
        def __init__(self):
            self.drives = []
            self.arms = []
            self.stops = []

        def enqueue_drive(self, lin, ang):
            self.drives.append((lin, ang))

        def enqueue_arm(self, targets):
            self.arms.append(targets)

        def enqueue_stop(self, reason):
            self.stops.append(reason)

        def request_shutdown(self):
            pass

        def wait(self, _ms):
            return True

    spy = _SpyWorker()
    transport._worker = spy
    transport._handle_worker_conn_change(ConnectionState.CONNECTED)

    assert safety.control_mode == ControlMode.MONITOR
    assert safety.is_read_only is True
    assert safety.request_rearm(operator_confirmed=True)[0] is False
    assert safety.set_control_mode(ControlMode.MANUAL)[0] is False
    assert safety.set_control_mode(ControlMode.AUTONOMOUS)[0] is False
    assert safety.control_mode == ControlMode.MONITOR
    assert safety.can_drive()[0] is False
    assert safety.can_command_arm()[0] is False

    # Direct transport calls are also blocked and never reach worker
    assert transport.send_drive_command(DriveCommand(0.2, 0.0, clock(), "TEST"))[0] is False
    assert transport.send_arm_command({"loader_lift_joint": -1.0})[0] is False
    assert transport.send_rearm()[0] is False
    assert transport.send_control_mode(ControlMode.MANUAL)[0] is False
    transport.send_stop("Local stop test")
    transport.disconnect("Done")

    assert spy.drives == []
    assert spy.arms == []
    assert spy.stops == []


def test_cac2026_qos_specs_match_simulator_publishers_and_transient_local_map():
    for sensor_key in (
        "camera_image",
        "depth_image",
        "camera_info",
        "lidar_points",
        "odom_fallback",
        "joint_states",
        "imu",
        "scan_raw",
        "clock",
    ):
        spec = get_subscription_qos_spec("cac2026", sensor_key)
        assert spec.reliability == "best_effort", f"{sensor_key} must be best_effort"
        assert spec.durability == "volatile"

    map_spec = get_subscription_qos_spec("cac2026", "map")
    assert map_spec.reliability == "reliable"
    assert map_spec.durability == "transient_local"
    assert map_spec.depth == 1

    # M2 QoS remains unchanged
    assert get_subscription_qos_spec("simulation", "camera_image").reliability == "reliable"
    assert get_subscription_qos_spec("simulation", "odom_filtered").reliability == "reliable"


def test_cac2026_wheel_joints_decode_and_missing_joints_handled_safely():
    cac_cfg = load_config("cac2026")
    assert cac_cfg.ros_simulation is not None
    wmap = build_wheel_joint_map(cac_cfg.ros_simulation.wheel_joint_map)
    assert wmap == {
        "front_left_joint": MotorId.FL,
        "front_right_joint": MotorId.FR,
        "rear_left_joint": MotorId.RL,
        "rear_right_joint": MotorId.RR,
    }

    wheels = parse_wheel_feedback_from_joint_state(
        names=["front_left_joint", "front_right_joint", "rear_left_joint", "rear_right_joint", "loader_lift_joint"],
        positions=[0.0, 0.0, 0.0, 0.0, -1.45],
        velocities=[2.0 * math.pi, -math.pi, 2.0 * math.pi, 0.0, 0.0],
        timestamp=10.0,
        joint_to_motor=wmap,
    )
    assert wheels[MotorId.FL].measured_rpm == pytest.approx(60.0, abs=0.1)
    assert wheels[MotorId.FR].measured_rpm == pytest.approx(-30.0, abs=0.1)
    assert wheels[MotorId.RL].measured_direction == "FWD"
    assert wheels[MotorId.RR].measured_direction == "STOP"

    # Empty, missing, partial, or NaN joint states never crash
    assert parse_wheel_feedback_from_joint_state([], [], [], 10.0, joint_to_motor=wmap) == {}
    partial = parse_wheel_feedback_from_joint_state(
        names=["front_left_joint", "rear_left_joint"],
        positions=[0.1, 0.2],
        velocities=[float("nan")],
        timestamp=10.0,
        joint_to_motor=wmap,
    )
    assert partial[MotorId.FL].status == DataStatus.UNAVAILABLE
    assert partial[MotorId.RL].status == DataStatus.UNAVAILABLE


def test_camera_848x480_depth_camera_info_and_malformed_frames():
    # 848x480 rgb8 zero-copy fast path
    w, h = 848, 480
    raw_rgb = bytes([30, 90, 150]) * (w * h)
    out = decode_image_to_rgb8(raw_rgb, width=w, height=h, encoding="rgb8", step=w * 3)
    assert out is raw_rgb  # Verified zero-copy!

    # Malformed / truncated frames safely return None
    assert decode_image_to_rgb8(b"\x00\x01", width=848, height=480, encoding="rgb8", step=848 * 3) is None
    assert decode_image_to_rgb8(raw_rgb, width=848, height=480, encoding="rgb8", step=100) is None
    assert decode_image_to_rgb8(raw_rgb, width=0, height=480, encoding="rgb8", step=0) is None

    # 32FC1 depth decoding
    d32 = np.array([[0.5, 2.5], [float("nan"), 12.0]], dtype=np.float32).tobytes()
    s32 = decode_depth_image_stats(d32, width=2, height=2, encoding="32FC1", step=8)
    assert s32 is not None
    assert s32["encoding"] == "32FC1"
    assert s32["valid_pixels"] == 3
    assert s32["min_m"] == pytest.approx(0.5)
    assert s32["max_m"] == pytest.approx(12.0)

    # 16UC1 depth decoding (millimetres -> metres)
    d16 = np.array([[0, 800], [3200, 5000]], dtype=np.uint16).tobytes()
    s16 = decode_depth_image_stats(d16, width=2, height=2, encoding="16UC1", step=4)
    assert s16 is not None
    assert s16["encoding"] == "16UC1"
    assert s16["valid_pixels"] == 3
    assert s16["min_m"] == pytest.approx(0.8)
    assert s16["max_m"] == pytest.approx(5.0)
    assert decode_depth_image_stats(b"\x00", width=4, height=4, encoding="32FC1", step=16) is None

    # CameraInfo intrinsics (matches cac_sim_jazzy rover.urdf.xacro)
    k = [446.998, 0.0, 424.0, 0.0, 446.998, 240.0, 0.0, 0.0, 1.0]
    info = parse_camera_info(848, 480, k, "camera_optical_frame")
    assert info["calibrated"] is True
    assert "848x480" in str(info["summary"])
    assert "447.0" in str(info["summary"])


def test_occupancy_grid_preserves_metadata_cells_and_slam_widget_label(qtbot, clock):
    cells = [-1, 0, 100, 0, 50, -1]
    grid = decode_occupancy_grid(
        data=cells,
        width=3,
        height=2,
        resolution=0.05,
        origin_x=-1.25,
        origin_y=-0.75,
        origin_yaw=0.0,
        frame_id="map",
        stamp_sec=42.5,
        timestamp=clock(),
    )
    assert grid is not None
    assert grid.width == 3
    assert grid.height == 2
    assert grid.resolution == pytest.approx(0.05)
    assert grid.origin_x == pytest.approx(-1.25)
    assert grid.origin_y == pytest.approx(-0.75)
    assert grid.frame_id == "map"
    assert grid.stamp_sec == pytest.approx(42.5)
    assert np.frombuffer(grid.cells, dtype=np.int8).tolist() == cells
    assert grid.bytes_per_line == 3 * 4
    assert len(grid.rgba_bytes) == 3 * 2 * 4

    cac_cfg = load_config("cac2026")
    store = TelemetryStore(arm_kind=cac_cfg.arm.kind, is_mock_session=False, clock=clock)
    w = ArenaMapWidget(cac_cfg)
    qtbot.addWidget(w)
    w.show()
    assert w.is_slam_mode is True

    # Before /map arrives: truthful unavailable state, explicitly NOT arena-fixed
    w.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)
    assert "NOT ARENA-FIXED" in w.map_caption
    assert "UNAVAILABLE" in w.map_caption

    # After /map arrives: preserves grid & renders in map frame
    store.update_occupancy_grid(grid)
    store.update_odometry(
        OdometryTelemetry(x_m=0.1, y_m=0.0, yaw_rad=0.0, vx_mps=0.0, wz_rps=0.0, frame_id="map", status=DataStatus.SIMULATION_LIVE, timestamp=clock())
    )
    w.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)
    assert "NOT ARENA-FIXED" in w.map_caption
    assert "3x2 @ 0.05m" in w.map_caption
    assert w._grid_qimage is not None and not w._grid_qimage.isNull()


def test_cac2026_ros_worker_runs_without_nav2_uses_sim_time_zero_publishers_odom_fallback_and_3d_lidar(monkeypatch):
    """End-to-end mocked rclpy verification of RosWorkerThread in CAC 2026 Phase 2A mode."""
    created_nodes = []
    created_publishers = []
    created_subscriptions = {}

    class _FakeParameter:
        def __init__(self, name, value=None):
            self.name = name
            self.value = value

    class _FakeContext:
        def ok(self):
            return True

        def try_shutdown(self):
            pass

    class _FakeNode:
        def __init__(self, name, context=None, parameter_overrides=None):
            self.name = name
            self.parameter_overrides = list(parameter_overrides or [])
            created_nodes.append(self)

        def create_publisher(self, msg_type, topic, qos):
            created_publishers.append((self.name, topic))
            return SimpleNamespace(publish=lambda _m: None)

        def create_client(self, srv_type, srv_name):
            return SimpleNamespace(service_is_ready=lambda: False)

        def create_subscription(self, msg_type, topic, cb, qos):
            created_subscriptions[topic] = (msg_type, cb, qos)
            return SimpleNamespace()

        def destroy_node(self):
            pass

    class _FakeExecutor:
        def __init__(self, context=None):
            pass

        def add_node(self, node):
            pass

        def spin_once(self, timeout_sec=0.0):
            pass

        def shutdown(self, timeout_sec=0.0):
            pass

    class _FakeBuffer:
        def lookup_transform(self, target, source, t):
            raise _FakeTransformException("no map tf yet")

    class _FakeTransformException(Exception):
        pass

    class _FakeQoSProfile:
        def __init__(self, **kwargs):
            self.__dict__.update(kwargs)

    # Build fake ROS 2 modules & explicitly block nav2_msgs and lifecycle_msgs!
    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy.init = lambda args=None, context=None: None
    fake_rclpy.time = SimpleNamespace(Time=lambda: 0)
    fake_rclpy_ctx = types.ModuleType("rclpy.context")
    fake_rclpy_ctx.Context = _FakeContext
    fake_rclpy_exec = types.ModuleType("rclpy.executors")
    fake_rclpy_exec.SingleThreadedExecutor = _FakeExecutor
    fake_rclpy_node = types.ModuleType("rclpy.node")
    fake_rclpy_node.Node = _FakeNode
    fake_rclpy_param = types.ModuleType("rclpy.parameter")
    fake_rclpy_param.Parameter = _FakeParameter
    fake_rclpy_qos = types.ModuleType("rclpy.qos")
    fake_rclpy_qos.QoSProfile = _FakeQoSProfile
    fake_rclpy_qos.ReliabilityPolicy = SimpleNamespace(BEST_EFFORT="BEST_EFFORT", RELIABLE="RELIABLE")
    fake_rclpy_qos.DurabilityPolicy = SimpleNamespace(VOLATILE="VOLATILE", TRANSIENT_LOCAL="TRANSIENT_LOCAL")
    fake_rclpy_qos.HistoryPolicy = SimpleNamespace(KEEP_LAST="KEEP_LAST")

    fake_geom = types.ModuleType("geometry_msgs.msg")
    fake_geom.Twist = type("Twist", (), {})
    fake_nav = types.ModuleType("nav_msgs.msg")
    fake_nav.Odometry = type("Odometry", (), {})
    fake_nav.OccupancyGrid = type("OccupancyGrid", (), {})
    fake_rosgraph = types.ModuleType("rosgraph_msgs.msg")
    fake_rosgraph.Clock = type("Clock", (), {})
    fake_sensor = types.ModuleType("sensor_msgs.msg")
    for cls_name in ("CameraInfo", "Image", "Imu", "JointState", "LaserScan", "PointCloud2"):
        setattr(fake_sensor, cls_name, type(cls_name, (), {}))
    fake_std = types.ModuleType("std_msgs.msg")
    for cls_name in ("Empty", "Float64", "String"):
        setattr(fake_std, cls_name, type(cls_name, (), {}))
    fake_std_srvs = types.ModuleType("std_srvs.srv")
    fake_std_srvs.Trigger = type("Trigger", (), {})
    fake_tf2 = types.ModuleType("tf2_ros")
    fake_tf2.Buffer = _FakeBuffer
    fake_tf2.TransformException = _FakeTransformException
    fake_tf2.TransformListener = lambda buf, node: SimpleNamespace()

    modules_patch = {
        "rclpy": fake_rclpy,
        "rclpy.context": fake_rclpy_ctx,
        "rclpy.executors": fake_rclpy_exec,
        "rclpy.node": fake_rclpy_node,
        "rclpy.parameter": fake_rclpy_param,
        "rclpy.qos": fake_rclpy_qos,
        "geometry_msgs": types.ModuleType("geometry_msgs"),
        "geometry_msgs.msg": fake_geom,
        "nav_msgs": types.ModuleType("nav_msgs"),
        "nav_msgs.msg": fake_nav,
        "rosgraph_msgs": types.ModuleType("rosgraph_msgs"),
        "rosgraph_msgs.msg": fake_rosgraph,
        "sensor_msgs": types.ModuleType("sensor_msgs"),
        "sensor_msgs.msg": fake_sensor,
        "std_msgs": types.ModuleType("std_msgs"),
        "std_msgs.msg": fake_std,
        "std_srvs": types.ModuleType("std_srvs"),
        "std_srvs.srv": fake_std_srvs,
        "tf2_ros": fake_tf2,
        # Simulate missing nav2_msgs and lifecycle_msgs!
        "nav2_msgs": None,
        "nav2_msgs.msg": None,
        "lifecycle_msgs": None,
        "lifecycle_msgs.srv": None,
    }
    for mod_name, mod_obj in modules_patch.items():
        monkeypatch.setitem(sys.modules, mod_name, mod_obj)

    from movis_gcs.comms.ros_worker import RosWorkerThread

    cfg = load_config("cac2026", enforce_offline_milestone1=False, transport_override="ros2_sim")
    logger = EventLogger(cfg.logging, enable_file=False)
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    worker = RosWorkerThread(cfg, store, logger)
    worker.start()
    ok, msg = worker.wait_until_ready(timeout_sec=3.0)
    assert ok is True, f"Worker failed without nav2_msgs: {msg}"

    try:
        # 1. ZERO publishers created in read-only Phase 2A!
        assert created_publishers == []
        # 2. NEVER subscribes to /ground_truth/pose
        assert "/ground_truth/pose" not in created_subscriptions
        # 3. Both nodes configured with use_sim_time=True
        assert len(created_nodes) == 2
        for n in created_nodes:
            assert any(p.name == "use_sim_time" and p.value is True for p in n.parameter_overrides)
        # 4. Exact QoS verified on subscriptions
        assert created_subscriptions["/map"][2].durability == "TRANSIENT_LOCAL"
        assert created_subscriptions["/map"][2].reliability == "RELIABLE"
        for t in ("/rgbd/image", "/rgbd/depth_image", "/rgbd/camera_info", "/lidar/points", "/odom", "/joint_states"):
            assert t in created_subscriptions, f"Missing subscription {t}"
            assert created_subscriptions[t][2].reliability == "BEST_EFFORT"

        # 5. Invoke /odom fallback callback -> updates store cleanly
        odom_msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="odom", stamp=SimpleNamespace(sec=12, nanosec=500_000_000)),
            pose=SimpleNamespace(
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=1.2, y=-0.4, z=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                )
            ),
            twist=SimpleNamespace(
                twist=SimpleNamespace(
                    linear=SimpleNamespace(x=0.18),
                    angular=SimpleNamespace(z=-0.05),
                )
            ),
        )
        created_subscriptions["/odom"][1](odom_msg)
        snap = store.snapshot()
        assert snap.odometry.status == DataStatus.SIMULATION_LIVE
        assert snap.odometry.x_m == pytest.approx(1.2)
        assert snap.odometry.frame_id == "odom"
        assert snap.odometry.stamp_sec == pytest.approx(12.5)

        # 6. Invoke tilted 3D /lidar/points callback -> diagnostics updated, flat 2D scan_points_xy stays EMPTY!
        cloud_msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="lidar_link", stamp=SimpleNamespace(sec=13, nanosec=0)),
            width=800,
            height=1,
            point_step=16,
            fields=[],
            data=b"",
        )
        created_subscriptions["/lidar/points"][1](cloud_msg)
        snap = store.snapshot()
        assert snap.scan_points_xy == ()
        assert snap.sensors["LiDAR"].status == DataStatus.SIMULATION_LIVE
        assert "800 pts" in snap.sensors["LiDAR"].detail
        assert "lidar_link" in snap.sensors["LiDAR"].detail

        # 7. Invoke /joint_states with CAC 2026 wheel & loader joints
        js_msg = SimpleNamespace(
            name=[
                "front_left_joint",
                "front_right_joint",
                "rear_left_joint",
                "rear_right_joint",
                "loader_lift_joint",
                "loader_bucket_joint",
                "hopper_gate_joint",
            ],
            position=[0.0, 0.0, 0.0, 0.0, -1.45, 0.90, 0.0],
            velocity=[2.0 * math.pi, 2.0 * math.pi, 2.0 * math.pi, 2.0 * math.pi, 0.0, 0.0, 0.0],
        )
        created_subscriptions["/joint_states"][1](js_msg)
        snap = store.snapshot()
        assert snap.wheel_feedback[MotorId.FL].measured_rpm == pytest.approx(60.0, abs=0.1)
        assert snap.arm.kind == "sim_3dof_loader"
        assert snap.arm.commanded == {}
        assert snap.arm.measured["loader_lift_joint"] == pytest.approx(-1.45)

        # 8. Invoke /map OccupancyGrid callback
        map_msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=SimpleNamespace(sec=14, nanosec=0)),
            info=SimpleNamespace(
                width=2,
                height=2,
                resolution=0.05,
                origin=SimpleNamespace(
                    position=SimpleNamespace(x=-0.5, y=-0.5),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                ),
            ),
            data=[-1, 0, 100, 0],
        )
        created_subscriptions["/map"][1](map_msg)
        grid = store.get_latest_occupancy_grid()
        assert grid.status == DataStatus.SIMULATION_LIVE
        assert grid.width == 2 and grid.height == 2
        assert grid.origin_x == pytest.approx(-0.5)
    finally:
        worker.request_shutdown()
        worker.wait(2000)


def test_cac2026_ui_locks_motion_modes_and_displays_camera_topic(qtbot):
    win = MainWindow(profile="cac2026", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.resize(1280, 720)
    win.show()
    qtbot.wait(50)

    assert win.safety.is_read_only is True
    assert win.safety.control_mode == ControlMode.MONITOR
    assert win.drive_panel._mode_buttons[ControlMode.MONITOR].isEnabled() is True
    assert win.drive_panel._mode_buttons[ControlMode.MANUAL].isEnabled() is False
    assert win.drive_panel._mode_buttons[ControlMode.AUTONOMOUS].isEnabled() is False
    assert win.top_bar.rearm_button.isEnabled() is False
    assert win.vision_panel.arena_widget.is_slam_mode is True
    assert "NOT ARENA-FIXED" in win.vision_panel.arena_widget.map_caption

    # Camera widget renders 848x480 frame with configured /rgbd/image topic label
    win.vision_panel.set_view_mode("camera")
    rgb = bytes([50, 100, 150]) * (848 * 480)
    win.store.update_camera_frame(
        CameraFrameData(
            rgb_bytes=rgb,
            width=848,
            height=480,
            encoding="rgb8",
            fps=15.0,
            topic="/rgbd/image",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=time.monotonic(),
        )
    )
    win.vision_panel.update_camera(win.store.get_latest_camera_frame(), is_mock_session=False)
    assert win.vision_panel.camera_widget.has_frame is True
    assert "/rgbd/image" in win.vision_panel.camera_widget._frame_meta
    assert "848x480" in win.vision_panel.camera_widget._frame_meta

    win.close()
