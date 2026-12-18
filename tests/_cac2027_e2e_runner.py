"""Subprocess runner for Phase 2 end-to-end ROS 2 software-only validation.

Tests TWO authoritative 2027 stacks in isolated ROS domains (zero physical hardware,
zero real serial ports, zero auto-started missions):
1. `cac2027_ops`: real `cac_rover.velocity_gate` + real `cac_rover.esp32_bridge` (PTY fake ESP32)
   + 2027 mission/localization/costmap/camera/obstacle stub <-> GCS `PhysicalRosTransport`.
2. `cac2027_sim`: real `origin/navigation_simulation` `cac_sim.arena_boundary_publisher`
   + real `cac_sim.mission_state_machine` (`autonomy:=false`) + sim sensor stub
   <-> GCS `RosTransport`.
"""

from __future__ import annotations

import importlib.util
import json
import os
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
DEV_INT_REPO = Path(os.environ.get("MOVIS_DEV_INT_REPO", str(Path.home() / "Caterpillar_2027_dev_integration")))
NAV_SIM_REPO = Path(os.environ.get("MOVIS_NAV_SIM_REPO", str(Path.home() / "Caterpillar_2027_nav_sim")))
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


def _load_fake_esp32_class():
    mod_path = DEV_INT_REPO / "src" / "cac_rover" / "test" / "test_manual_drive_loopback.py"
    spec = importlib.util.spec_from_file_location("cac_rover_fake_esp32_test", str(mod_path))
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.FakeMotorControllerEnc


def _wait_for(
    predicate: Callable[[], bool],
    *,
    tick_fn: Optional[Callable[[], None]] = None,
    timeout_s: float = 8.0,
) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if tick_fn is not None:
            tick_fn()
        if predicate():
            return True
        time.sleep(0.03)
    return False


def _stop_proc(proc: Optional[subprocess.Popen]) -> None:
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=2.0)


def _start_stub_thread(mode: str, domain: str):
    """Run an in-process ROS 2 stub node in a dedicated context/thread."""
    import rclpy
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan, PointCloud2, PointField
    from std_msgs.msg import Empty, Float32, String
    from std_srvs.srv import Trigger

    stop_evt = threading.Event()
    state = {
        "mission_state": "TRAVEL_TO_EXCAVATION",
        "stop_requests": 0,
        "cam_subs": -1,
        "cmd_vel_pubs": -1,
        "ready": False,
    }

    def _run():
        ctx = Context()
        rclpy.init(args=[], context=ctx)
        node = Node(f"cac2027_e2e_stub_{mode}", context=ctx)
        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        pub_loc = node.create_publisher(String, "/localization/status", 10)
        pub_costmap = node.create_publisher(OccupancyGrid, "/global_costmap/costmap", latched_qos)
        pub_scan_f = node.create_publisher(LaserScan, "/scan_filtered", 10)
        pub_craters = node.create_publisher(PointCloud2, "/crater_cells", 10)
        pub_cam = node.create_publisher(Image, "/camera/image", 2)
        pub_depth = node.create_publisher(Image, "/camera/depth_image", 2)
        pub_cinfo = node.create_publisher(CameraInfo, "/camera/camera_info", 5)

        pub_m_state = None
        pub_m_status = None
        pub_payload = None
        pub_container = None
        pub_clock = None
        pub_odom = None
        pub_imu = None
        pub_joints = None

        if mode == "ops":
            pub_m_state = node.create_publisher(String, "/mission_state", 10)
            pub_m_status = node.create_publisher(String, "/mission_status", 10)
            pub_payload = node.create_publisher(Float32, "/payload_level", 10)
            pub_container = node.create_publisher(Float32, "/container_level", 10)

            def _on_stop_topic(_msg):
                state["stop_requests"] += 1
                state["mission_state"] = "STOPPED"

            def _on_stop_srv(_req, resp):
                state["stop_requests"] += 1
                state["mission_state"] = "STOPPED"
                resp.success = True
                resp.message = "mission stopped by e2e stub"
                return resp

            node.create_subscription(Empty, "/mission/stop", _on_stop_topic, 10)
            node.create_service(Trigger, "/mission/stop", _on_stop_srv)
        else:
            pub_clock = node.create_publisher(Clock, "/clock", 10)
            pub_odom = node.create_publisher(Odometry, "/odometry/filtered", 10)
            pub_imu = node.create_publisher(Imu, "/imu", 10)
            pub_joints = node.create_publisher(JointState, "/joint_states", 10)

        # Publish initial latched global costmap (9m x 5m @ 0.25m -> 36x20)
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.resolution = 0.25
        grid.info.width = 36
        grid.info.height = 20
        grid.info.origin.position.x = -4.5
        grid.info.origin.position.y = -2.5
        grid.info.origin.orientation.w = 1.0
        cells = [0] * (36 * 20)
        cells[0] = 100
        cells[35] = 100
        grid.data = cells
        pub_costmap.publish(grid)

        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        state["ready"] = True
        seq = 0
        t0 = time.monotonic()

        while not stop_evt.is_set() and ctx.ok():
            executor.spin_once(timeout_sec=0.05)
            seq += 1
            now_s = time.monotonic() - t0
            state["cam_subs"] = node.count_subscribers("/camera/image")
            state["cmd_vel_pubs"] = node.count_publishers("/cmd_vel")

            # Localization status
            pub_loc.publish(
                String(
                    data=json.dumps(
                        {
                            "initialized": True,
                            "fixes": 3,
                            "last_fix_age_sec": 0.2,
                            "map_to_odom": [0.1, -0.05, 0.02],
                        }
                    )
                )
            )
            # Filtered scan
            scan = LaserScan()
            scan.header.frame_id = "lidar_link"
            scan.angle_min = -1.57
            scan.angle_max = 1.57
            scan.angle_increment = 0.314
            scan.range_min = 0.1
            scan.range_max = 8.0
            scan.ranges = [2.0] * 11
            pub_scan_f.publish(scan)

            # Crater cloud (2 points)
            pc = PointCloud2()
            pc.header.frame_id = "map"
            pc.height = 1
            pc.width = 2
            pc.point_step = 12
            pc.row_step = 24
            pc.fields = [
                PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            pc.data = list(struct.pack("<ffffff", 0.5, 0.2, 0.0, 1.2, -0.4, 0.0))
            pub_craters.publish(pc)

            # RGB image (32x24 rgb8) + depth (16x12 32FC1) + camera_info
            img = Image()
            img.header.frame_id = "camera_optical_link"
            img.width = 32
            img.height = 24
            img.encoding = "rgb8"
            img.step = 32 * 3
            img.data = bytes([(seq * 17) % 255, 110, 200] * (32 * 24))
            pub_cam.publish(img)

            if seq % 4 == 0:
                depth = Image()
                depth.header.frame_id = "camera_optical_link"
                depth.width = 16
                depth.height = 12
                depth.encoding = "32FC1"
                depth.step = 16 * 4
                depth.data = struct.pack("<" + "f" * (16 * 12), *([1.5] * (16 * 12)))
                pub_depth.publish(depth)

                ci = CameraInfo()
                ci.header.frame_id = "camera_optical_link"
                ci.width = 640
                ci.height = 480
                ci.k = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
                pub_cinfo.publish(ci)

            if mode == "ops" and pub_m_state is not None and pub_m_status is not None:
                pub_m_state.publish(String(data=state["mission_state"]))
                pub_m_status.publish(
                    String(
                        data=json.dumps(
                            {
                                "state": state["mission_state"],
                                "note": "e2e stub",
                                "cycles_left": 1,
                                "fail_reason": "",
                                "stop_requests": state["stop_requests"],
                                "summary": {
                                    "run_time_sec": round(now_s, 1),
                                    "time_budget_sec": 600.0,
                                    "cycles_started": 1,
                                    "cycles_ok": 0,
                                    "material": {
                                        "bucket_l": 0.35,
                                        "container_l": 0.70,
                                        "berm_target_l": 0.0,
                                    },
                                },
                            }
                        )
                    )
                )
                assert pub_payload is not None and pub_container is not None
                pub_payload.publish(Float32(data=0.35))
                pub_container.publish(Float32(data=0.70))
            elif mode == "sim":
                assert pub_clock is not None and pub_odom is not None and pub_imu is not None and pub_joints is not None
                clk = Clock()
                clk.clock.sec = int(now_s)
                clk.clock.nanosec = int((now_s % 1.0) * 1e9)
                pub_clock.publish(clk)
                od = Odometry()
                od.header.frame_id = "map"
                od.pose.pose.position.x = -3.5
                od.pose.pose.position.y = 1.5
                od.pose.pose.orientation.w = 1.0
                pub_odom.publish(od)
                im = Imu()
                im.linear_acceleration.z = 9.81
                pub_imu.publish(im)
                js = JointState()
                js.name = [
                    "front_left_joint",
                    "front_right_joint",
                    "rear_left_joint",
                    "rear_right_joint",
                    "loader_lift_joint",
                    "loader_bucket_joint",
                    "hopper_gate_joint",
                ]
                js.position = [0.0, 0.0, 0.0, 0.0, -1.45, 0.90, 0.0]
                js.velocity = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
                pub_joints.publish(js)

        executor.remove_node(node)
        node.destroy_node()
        ctx.try_shutdown()

    th = threading.Thread(target=_run, daemon=True)
    th.start()
    assert _wait_for(lambda: state["ready"], timeout_s=5.0)
    return stop_evt, th, state


def run_cac2027_ops_e2e() -> None:
    """Validate `cac2027_ops` against REAL `cac_rover` velocity_gate + esp32_bridge (PTY)."""
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    from movis_gcs.comms.physical_ros_transport import PhysicalRosTransport
    from movis_gcs.controllers.physical_manual_controller import PhysicalManualController
    from movis_gcs.core.config_loader import load_config
    from movis_gcs.core.event_logger import EventLogger
    from movis_gcs.core.telemetry_models import ControlMode, DataStatus, SafetyState
    from movis_gcs.core.telemetry_store import TelemetryStore
    from movis_gcs.safety.safety_manager import SafetyManager

    _ = QApplication.instance() or QApplication([])
    FakeMotorControllerEnc = _load_fake_esp32_class()

    domain = "97"
    os.environ["ROS_DOMAIN_ID"] = domain
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    ros_env = {
        **os.environ,
        "ROS_DOMAIN_ID": domain,
        "ROS_LOCALHOST_ONLY": "1",
        "PYTHONPATH": f"{DEV_INT_REPO / 'src' / 'cac_rover'}:{os.environ.get('PYTHONPATH', '')}",
    }

    fake = FakeMotorControllerEnc()
    gate_proc = None
    bridge_proc = None
    stub_stop = None
    stub_th = None
    transport = None

    try:
        # Non-manual competition velocity_gate started STOPPED so both teleop and auto ownership work
        gate_proc = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "cac_rover.velocity_gate",
                "--ros-args",
                "-p", "manual_mode:=false",
                "-p", "start_stopped:=true",
                "-p", 'require:=["/odom_raw:0.5"]',
                "-p", "timeout:=0.3",
                "-p", "max_v:=0.35",
                "-p", "max_w:=0.60",
            ],
            env=ros_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        bridge_proc = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "cac_rover.esp32_bridge",
                "--ros-args",
                "-p", f"port:={fake.slave_path}",
                "-p", "cmd_vel_topic:=/cmd_vel_safe",
                "-p", "odom_topic:=/odom_raw",
                "-p", "publish_tf:=false",
                "-p", "wheel_diameter:=0.169",
                "-p", "track_width:=0.426",
                "-p", "max_pwm:=120",
                "-p", "min_pwm:=80",
            ],
            env=ros_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        stub_stop, stub_th, stub_state = _start_stub_thread("ops", domain)

        cfg = load_config("cac2027_ops", enforce_offline_milestone1=False, transport_override="ros2_physical")
        logger = EventLogger(cfg.logging, enable_file=False)
        store = TelemetryStore(cfg.arm.kind, is_mock_session=False, stale_timeout_sec=1.5)
        transport = PhysicalRosTransport(cfg, store, logger)
        safety = SafetyManager(
            transport,
            store,
            logger,
            read_only=False,
            allow_autonomous=True,
            allow_actuator_commands=False,
        )
        ctrl = PhysicalManualController(cfg.drive, cfg.ros_physical, safety, transport, logger)
        transport.set_safety_callbacks(on_connection_change=safety.on_connection_state_changed)
        transport.set_physical_status_callbacks(
            on_gate_status=ctrl.on_gate_status,
            on_esp32_status=ctrl.on_esp32_status,
            on_stop_ack=ctrl.on_stop_ack,
        )

        assert transport.connect() is True

        # Wait for full 2027 telemetry ingestion (gate + esp32 + mission + loc + costmap + craters + camera)
        assert _wait_for(
            lambda: (
                transport.is_connected
                and ctrl.esp32_connected
                and store.snapshot().mission.state == "TRAVEL_TO_EXCAVATION"
                and store.snapshot().ros_diagnostics.localization_initialized is True
                and len(store.snapshot().crater_points_xy) >= 2
                and store.get_latest_occupancy_grid().width == 36
                and store.get_latest_camera_frame().status == DataStatus.LIVE
            ),
            tick_fn=lambda: ctrl.tick(0.05),
            timeout_s=10.0,
        ), f"2027 ops telemetry incomplete: mission={store.snapshot().mission}, diag={store.snapshot().ros_diagnostics}"

        assert stub_state["cam_subs"] >= 1

        # Competition No-Video toggle -> must unsubscribe /camera/image and clear camera frame
        transport.set_competition_no_video(True)
        assert _wait_for(
            lambda: stub_state["cam_subs"] == 0 and store.get_latest_camera_frame().rgb_bytes is None,
            timeout_s=4.0,
        ), f"No-video failed to unsubscribe /camera/image (subs={stub_state['cam_subs']})"

        # Re-enabling video restores /camera/image subscription
        transport.set_competition_no_video(False)
        assert _wait_for(
            lambda: stub_state["cam_subs"] >= 1 and store.get_latest_camera_frame().status == DataStatus.LIVE,
            timeout_s=4.0,
        )

        # Explicit RE-ARM -> MANUAL -> drive fake ESP32 via /teleop/cmd_vel
        assert ctrl.request_rearm()[0] is True
        assert _wait_for(lambda: safety.state == SafetyState.ARMED, tick_fn=lambda: ctrl.tick(0.05), timeout_s=4.0)
        assert ctrl.request_manual_mode()[0] is True
        assert _wait_for(lambda: ctrl.is_control_enabled, tick_fn=lambda: ctrl.tick(0.05), timeout_s=4.0)

        ctrl.set_shift_held(True)
        ctrl.set_keyboard_direction("forward", True)
        assert _wait_for(lambda: fake.applied_left > 0 and fake.applied_right > 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=3.0)
        ctrl.set_shift_held(False)
        assert _wait_for(lambda: fake.applied_left == 0 and fake.applied_right == 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=2.0)

        # Explicit AUTONOMOUS -> switches velocity_gate ownership to 'auto'
        assert ctrl.request_autonomous_mode()[0] is True
        assert _wait_for(
            lambda: safety.control_mode == ControlMode.AUTONOMOUS and ctrl.gate_active_source == "auto",
            tick_fn=lambda: ctrl.tick(0.05),
            timeout_s=4.0,
        )

        # Mission STOP -> confirms ACK & transitions mission state to STOPPED
        ack_holder = []
        assert transport.request_mission_stop(lambda ok, msg: ack_holder.append((ok, msg)))[0] is True
        assert _wait_for(
            lambda: bool(ack_holder) and store.snapshot().mission.state == "STOPPED",
            tick_fn=lambda: ctrl.tick(0.05),
            timeout_s=4.0,
        )
        assert ack_holder[0][0] is True

        # Software STOP -> latches velocity_gate & confirms ACK
        safety.trigger_software_stop("E2E software stop")
        assert _wait_for(lambda: ctrl.stop_confirmed and ctrl.gate_stopped, tick_fn=lambda: ctrl.tick(0.05), timeout_s=3.0)
        assert safety.state == SafetyState.STOP_LATCHED

    finally:
        if transport is not None:
            transport.disconnect("E2E cleanup")
        if stub_stop is not None:
            stub_stop.set()
        if stub_th is not None:
            stub_th.join(timeout=2.0)
        _stop_proc(bridge_proc)
        _stop_proc(gate_proc)
        fake.close()


def run_cac2027_sim_e2e() -> None:
    """Validate `cac2027_sim` against REAL origin/navigation_simulation `cac_sim` nodes."""
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    from movis_gcs.comms.ros_transport import RosTransport
    from movis_gcs.core.config_loader import load_config
    from movis_gcs.core.event_logger import EventLogger
    from movis_gcs.core.telemetry_models import DataStatus
    from movis_gcs.core.telemetry_store import TelemetryStore

    _ = QApplication.instance() or QApplication([])

    domain = "98"
    os.environ["ROS_DOMAIN_ID"] = domain
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    ros_env = {
        **os.environ,
        "ROS_DOMAIN_ID": domain,
        "ROS_LOCALHOST_ONLY": "1",
        "PYTHONPATH": f"{NAV_SIM_REPO / 'src' / 'cac_sim'}:{os.environ.get('PYTHONPATH', '')}",
    }

    arena_yaml = str(NAV_SIM_REPO / "src" / "cac_sim" / "config" / "arena_params.yaml")
    boundary_proc = None
    mission_proc = None
    stub_stop = None
    stub_th = None
    transport = None

    try:
        stub_stop, stub_th, stub_state = _start_stub_thread("sim", domain)

        boundary_proc = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "cac_sim.arena_boundary_publisher",
                "--ros-args",
                "--params-file",
                arena_yaml,
                "-p",
                "use_sim_time:=false",
            ],
            env=ros_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        # autonomy:=false keeps rover strictly stationary (never auto-starts autonomous mission!)
        mission_proc = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "cac_sim.mission_state_machine",
                "--ros-args",
                "--params-file",
                arena_yaml,
                "-p",
                "autonomy:=false",
                "-p",
                "use_sim_time:=false",
            ],
            env=ros_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )

        cfg = load_config("cac2027_sim", enforce_offline_milestone1=False, transport_override="ros2_sim")
        logger = EventLogger(cfg.logging, enable_file=False)
        store = TelemetryStore(cfg.arm.kind, is_mock_session=False, stale_timeout_sec=2.0)
        transport = RosTransport(cfg, store, logger)
        assert transport.connect() is True

        # Wait for real mission_state_machine + costmap/boundary + localization + camera + craters + joints
        assert _wait_for(
            lambda: (
                transport.is_connected
                and store.snapshot().mission.status == DataStatus.SIMULATION_LIVE
                and store.snapshot().mission.state == "START"
                and store.snapshot().ros_diagnostics.localization_initialized is True
                and store.get_latest_global_costmap().width >= 36
                and store.get_latest_arena_boundary().width >= 192
                and store.get_latest_occupancy_grid().status == DataStatus.UNAVAILABLE
                and len(store.snapshot().crater_points_xy) >= 2
                and store.get_latest_camera_frame().status == DataStatus.SIMULATION_LIVE
                and store.snapshot().arm.measured.get("loader_lift_joint") is not None
            ),
            timeout_s=10.0,
        ), f"2027 sim telemetry incomplete: mission={store.snapshot().mission}, diag={store.snapshot().ros_diagnostics}"

        # Verify GCS NEVER publishes directly to /cmd_vel (only mission_state_machine or nothing)
        assert cfg.ros_simulation is not None
        assert cfg.ros_simulation.drive_cmd_topic == "/cmd_vel_nav"
        assert "/cmd_vel" in cfg.ros_simulation.forbidden_drive_topics

        # Verify Competition No-Video dynamically unsubscribes /camera/image
        assert stub_state["cam_subs"] >= 1
        transport.set_competition_no_video(True)
        assert _wait_for(lambda: stub_state["cam_subs"] == 0, timeout_s=4.0)
        transport.set_competition_no_video(False)
        assert _wait_for(lambda: stub_state["cam_subs"] >= 1, timeout_s=4.0)

        # Verify Mission STOP hits REAL `origin/navigation_simulation` `mission_state_machine` /mission/stop!
        ack_holder = []
        assert transport.request_mission_stop(lambda ok, msg: ack_holder.append((ok, msg)))[0] is True
        assert _wait_for(
            lambda: bool(ack_holder) and store.snapshot().mission.state == "STOPPED",
            timeout_s=5.0,
        ), f"Real mission_state_machine did not transition to STOPPED: ack={ack_holder}, state={store.snapshot().mission.state}"
        assert ack_holder[0][0] is True

    finally:
        if transport is not None:
            transport.disconnect("E2E sim cleanup")
        if stub_stop is not None:
            stub_stop.set()
        if stub_th is not None:
            stub_th.join(timeout=2.0)
        _stop_proc(mission_proc)
        _stop_proc(boundary_proc)


def main() -> int:
    target = sys.argv[1] if len(sys.argv) > 1 else "all"
    if target in ("ops", "all"):
        run_cac2027_ops_e2e()
        print("CAC2027_OPS_E2E_OK")
    if target in ("sim", "all"):
        run_cac2027_sim_e2e()
        print("CAC2027_SIM_E2E_OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
