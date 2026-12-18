"""Phase 5 E2E ROS 2 subprocess test: real `cac_sim.mission_state_machine` + GCS `RosTransport`.

Exercises the full software sequence on an isolated ROS 2 domain (ROS_DOMAIN_ID=96):
  1. IDLE (`autonomy:=false`) with unmet preconditions -> `/mission/start` rejected & `startable=False`.
  2. Localization (`map->odom` TF + `/localization/status`) + Nav2 (`bt_navigator` ACTIVE) +
     global costmap + `/joint_states` + sensors -> GCS sees `start_service_available=True, startable=True`.
  3. GCS `request_mission_start()` -> `/mission/start` accepted -> real FSM advances
     `START -> LOCALIZE -> SURVEY -> TRAVEL_TO_EXCAVATION` and sends a `NavigateToPose` goal.
  4. Duplicate `request_mission_start()` -> rejected (`already active`).
  5. GCS `request_mission_stop()` -> real FSM transitions to `STOPPED`, cancels active Nav2 goal,
     publishes safe zero velocity (`linear.x == 0.0, angular.z == 0.0`) on `/cmd_vel`.
  6. Post-STOP `request_mission_start()` -> rejected (`STOP is latched`).
  7. Disconnect + reconnect GCS `RosTransport` -> zero automatic `/mission/start` calls.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
NAV_SIM_REPO = Path(os.environ.get("MOVIS_NAV_SIM_REPO", str(Path.home() / "Caterpillar_2027_nav_sim")))
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


def _wait_for(predicate: Callable[[], bool], *, timeout_s: float = 10.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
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


def run_phase5_e2e() -> None:
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    domain = "96"
    os.environ["ROS_DOMAIN_ID"] = domain
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"

    import rclpy
    from geometry_msgs.msg import TransformStamped, Twist
    from lifecycle_msgs.msg import State as LifecycleState
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from PySide6.QtWidgets import QApplication
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, Imu, JointState, LaserScan
    from std_msgs.msg import String
    from tf2_ros import TransformBroadcaster

    from movis_gcs.comms.ros_transport import RosTransport
    from movis_gcs.core.config_loader import load_config
    from movis_gcs.core.event_logger import EventLogger
    from movis_gcs.core.telemetry_models import DataStatus
    from movis_gcs.core.telemetry_store import TelemetryStore
    from movis_gcs.ui.widgets.mission_panel import evaluate_cac2027_start_preconditions

    _ = QApplication.instance() or QApplication([])

    stop_evt = threading.Event()
    sim_state = {
        "localized": False,
        "nav2_active": False,
        "ready": False,
        "goals_received": 0,
        "goals_canceled": 0,
        "cmd_vel_msgs": [],
        "cmd_vel_after_stop": [],
        "stop_ts": None,
    }

    def _run_stub():
        ctx = Context()
        rclpy.init(args=[], context=ctx)
        node = Node("phase5_sim_stub", context=ctx)
        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        tf_br = TransformBroadcaster(node)
        pub_odom = node.create_publisher(Odometry, "/odometry/filtered", 10)
        pub_imu = node.create_publisher(Imu, "/imu", 10)
        pub_scan = node.create_publisher(LaserScan, "/scan", 10)
        pub_cam = node.create_publisher(Image, "/camera/image", 2)
        pub_joints = node.create_publisher(JointState, "/joint_states", 20)
        pub_loc = node.create_publisher(String, "/localization/status", 10)
        pub_costmap = node.create_publisher(OccupancyGrid, "/global_costmap/costmap", latched)

        cb_group = ReentrantCallbackGroup()

        def _on_cmd_vel(msg: Twist):
            val = (float(msg.linear.x), float(msg.angular.z))
            sim_state["cmd_vel_msgs"].append(val)
            if sim_state["stop_ts"] is not None:
                sim_state["cmd_vel_after_stop"].append(val)

        node.create_subscription(Twist, "/cmd_vel", _on_cmd_vel, 20, callback_group=cb_group)

        def _on_bt_state(_req, resp):
            resp.current_state.id = (
                LifecycleState.PRIMARY_STATE_ACTIVE
                if sim_state["nav2_active"]
                else LifecycleState.PRIMARY_STATE_INACTIVE
            )
            resp.current_state.label = "active" if sim_state["nav2_active"] else "inactive"
            return resp

        node.create_service(GetState, "/bt_navigator/get_state", _on_bt_state, callback_group=cb_group)

        def _goal_cb(_goal_req):
            sim_state["goals_received"] += 1
            return GoalResponse.ACCEPT

        def _cancel_cb(_goal_handle):
            sim_state["goals_canceled"] += 1
            return CancelResponse.ACCEPT

        def _exec_cb(goal_handle):
            # Hold active until canceled by /mission/stop
            while not stop_evt.is_set() and not goal_handle.is_cancel_requested:
                time.sleep(0.05)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return NavigateToPose.Result()

        ActionServer(
            node,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=_exec_cb,
            goal_callback=_goal_cb,
            cancel_callback=_cancel_cb,
            callback_group=cb_group,
        )

        # Publish clean free global costmap
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.resolution = 0.25
        grid.info.width = 36
        grid.info.height = 20
        grid.info.origin.position.x = -4.5
        grid.info.origin.position.y = -2.5
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (36 * 20)
        pub_costmap.publish(grid)

        executor = MultiThreadedExecutor(num_threads=4, context=ctx)
        executor.add_node(node)
        spin_th = threading.Thread(
            target=lambda: executor.spin() if ctx.ok() else None, daemon=True
        )
        spin_th.start()
        sim_state["ready"] = True

        while not stop_evt.is_set() and ctx.ok():
            time.sleep(0.05)
            now_msg = node.get_clock().now().to_msg()

            t_ob = TransformStamped()
            t_ob.header.stamp = now_msg
            t_ob.header.frame_id = "odom"
            t_ob.child_frame_id = "base_footprint"
            t_ob.transform.rotation.w = 1.0
            tf_br.sendTransform(t_ob)

            if sim_state["localized"]:
                t_mo = TransformStamped()
                t_mo.header.stamp = now_msg
                t_mo.header.frame_id = "map"
                t_mo.child_frame_id = "odom"
                t_mo.transform.translation.x = -3.5
                t_mo.transform.translation.y = 1.5
                t_mo.transform.rotation.w = 1.0
                tf_br.sendTransform(t_mo)

            od = Odometry()
            od.header.stamp = now_msg
            od.header.frame_id = "odom"
            od.pose.pose.orientation.w = 1.0
            pub_odom.publish(od)

            im = Imu()
            im.linear_acceleration.z = 9.81
            pub_imu.publish(im)

            sc = LaserScan()
            sc.header.frame_id = "lidar_link"
            sc.angle_min = -1.57
            sc.angle_max = 1.57
            sc.angle_increment = 0.314
            sc.range_min = 0.1
            sc.range_max = 8.0
            sc.ranges = [2.5] * 11
            pub_scan.publish(sc)

            img = Image()
            img.header.frame_id = "camera_optical_link"
            img.width = 16
            img.height = 12
            img.encoding = "rgb8"
            img.step = 16 * 3
            img.data = bytes([90, 120, 150] * (16 * 12))
            pub_cam.publish(img)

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
            # Already at stow pose & zero velocity so _handle_start advances immediately after START
            js.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            js.velocity = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            pub_joints.publish(js)

            pub_loc.publish(
                String(
                    data=json.dumps(
                        {
                            "initialized": bool(sim_state["localized"]),
                            "fixes": 9 if sim_state["localized"] else 0,
                            "last_fix_age_sec": 0.1 if sim_state["localized"] else None,
                            "map_to_odom": [-3.5, 1.5, 0.0] if sim_state["localized"] else None,
                        }
                    )
                )
            )

        executor.shutdown(timeout_sec=1.0)
        spin_th.join(timeout=1.0)
        node.destroy_node()
        ctx.try_shutdown()

    stub_th = threading.Thread(target=_run_stub, daemon=True)
    stub_th.start()
    assert _wait_for(lambda: sim_state["ready"], timeout_s=5.0)

    arena_yaml = str(NAV_SIM_REPO / "src" / "cac_sim" / "config" / "arena_params.yaml")
    ros_env = {
        **os.environ,
        "ROS_DOMAIN_ID": domain,
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "ROS_LOCALHOST_ONLY": "1",
        "PYTHONPATH": f"{NAV_SIM_REPO / 'src' / 'cac_sim'}:{os.environ.get('PYTHONPATH', '')}",
    }

    mission_proc = None
    transport = None
    try:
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
                "-p",
                "mission.survey_headings:=[0.0]",
                "-p",
                "mission.survey_hold_sec:=0.1",
                "-p",
                "arm.rest_sec:=0.1",
            ],
            env=ros_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )

        cfg = load_config("cac2027_sim", enforce_offline_milestone1=False, transport_override="ros2_sim")
        logger = EventLogger(cfg.logging, enable_file=False)
        store = TelemetryStore(cfg.arm.kind, is_mock_session=False, stale_timeout_sec=2.5)
        transport = RosTransport(cfg, store, logger)
        assert transport.connect() is True

        # 1. Verify IDLE state with unmet preconditions blocks START
        assert _wait_for(
            lambda: (
                transport.is_connected
                and store.snapshot().mission.status == DataStatus.SIMULATION_LIVE
                and store.snapshot().mission.state == "START"
                and store.snapshot().mission.autonomy_enabled is False
                and store.snapshot().mission.start_service_available is True
            ),
            timeout_s=10.0,
        ), f"Did not reach IDLE: {store.snapshot().mission}"

        can_start_unready, blockers_unready = evaluate_cac2027_start_preconditions(store.snapshot())
        assert can_start_unready is False
        assert any("Localization" in b for b in blockers_unready)
        assert any("Nav2" in b for b in blockers_unready)

        # Direct /mission/start call while unready MUST be rejected by navigation stack
        rej = []
        assert transport.request_mission_start(lambda ok, msg: rej.append((ok, msg)))[0] is True
        assert _wait_for(lambda: bool(rej), timeout_s=5.0)
        assert rej[0][0] is False
        assert "rejected" in rej[0][1].lower()

        # 2. Satisfy localization + Nav2 ACTIVE -> GCS preconditions & server startable both become True!
        sim_state["localized"] = True
        sim_state["nav2_active"] = True
        assert _wait_for(
            lambda: evaluate_cac2027_start_preconditions(store.snapshot())[0] is True,
            timeout_s=10.0,
        ), f"Preconditions never satisfied: {evaluate_cac2027_start_preconditions(store.snapshot())}, mission={store.snapshot().mission}"

        # 3. Call /mission/start -> transitions IDLE -> autonomous mission (TRAVEL_TO_EXCAVATION + Nav2 goal!)
        ack_start = []
        assert transport.request_mission_start(lambda ok, msg: ack_start.append((ok, msg)))[0] is True
        assert _wait_for(lambda: bool(ack_start), timeout_s=5.0)
        assert ack_start[0][0] is True, f"/mission/start failed: {ack_start}"

        assert _wait_for(
            lambda: (
                store.snapshot().mission.state == "TRAVEL_TO_EXCAVATION"
                and sim_state["goals_received"] >= 1
            ),
            timeout_s=12.0,
        ), f"Mission did not advance to TRAVEL_TO_EXCAVATION: state={store.snapshot().mission.state}, goals={sim_state['goals_received']}"

        # 4. Duplicate /mission/start while running MUST be rejected!
        dup = []
        assert transport.request_mission_start(lambda ok, msg: dup.append((ok, msg)))[0] is True
        assert _wait_for(lambda: bool(dup), timeout_s=5.0)
        assert dup[0][0] is False

        # 5. Call /mission/stop -> STOPPED, Nav2 goal canceled, safe zero velocity published!
        sim_state["stop_ts"] = time.monotonic()
        ack_stop = []
        assert transport.request_mission_stop(lambda ok, msg: ack_stop.append((ok, msg)))[0] is True
        assert _wait_for(
            lambda: (
                bool(ack_stop)
                and store.snapshot().mission.state == "STOPPED"
                and sim_state["goals_canceled"] >= 1
                and len(sim_state["cmd_vel_after_stop"]) >= 1
            ),
            timeout_s=6.0,
        ), f"STOP failed: ack={ack_stop}, state={store.snapshot().mission.state}, canceled={sim_state['goals_canceled']}"
        assert ack_stop[0][0] is True
        assert all(vx == 0.0 and wz == 0.0 for vx, wz in sim_state["cmd_vel_after_stop"])

        # 6. Post-STOP /mission/start MUST be rejected (STOP latched!)
        post_stop = []
        assert transport.request_mission_start(lambda ok, msg: post_stop.append((ok, msg)))[0] is True
        assert _wait_for(lambda: bool(post_stop), timeout_s=5.0)
        assert post_stop[0][0] is False
        assert "stop" in post_stop[0][1].lower()
        assert store.snapshot().mission.state == "STOPPED"

        # 7. Disconnect + reconnect GCS -> zero automatic START commands issued!
        transport.disconnect("Reconnect test")
        transport.command_log.clear()
        assert transport.connect() is True
        assert _wait_for(
            lambda: transport.is_connected and store.snapshot().mission.state == "STOPPED",
            timeout_s=6.0,
        )
        assert not any(c.kind == "MISSION_START" for c in transport.command_log)

    finally:
        if transport is not None:
            transport.disconnect("Phase 5 E2E cleanup")
        stop_evt.set()
        stub_th.join(timeout=2.0)
        _stop_proc(mission_proc)


if __name__ == "__main__":
    run_phase5_e2e()
    print("PHASE5_MISSION_START_E2E_OK")
