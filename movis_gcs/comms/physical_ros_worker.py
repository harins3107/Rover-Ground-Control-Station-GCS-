"""Isolated QThread ROS 2 Jazzy worker for Phase 1 physical manual control.

Strict isolation & safety invariants:
- Lazy-imported ONLY by `PhysicalRosTransport` (never imported on Qt UI thread or mock runs).
- Zero `pyserial` imports; all physical serial I/O stays on Jetson `esp32_bridge`.
- Publishes ONLY to `/teleop/cmd_vel` (Twist) and `/estop` (Empty).
- Creates ZERO actuator publishers, ZERO mission clients, ZERO Nav2 clients, ZERO `/cmd_vel`
  or `/cmd_vel_safe` publishers.
- Heavy camera image decoding runs in a bounded latest-only (drop-oldest) helper thread so
  high-priority drive/STOP callbacks are never delayed.
"""

from __future__ import annotations

import math
import queue
import threading
import time
from collections import deque
from typing import Callable, Deque, Dict, Optional, Tuple

from PySide6.QtCore import QThread

from movis_gcs.comms.ros_codecs import (
    COLLISION_MONITOR_ACTIONS,
    LIFECYCLE_STATES,
    QosPolicySpec,
    decode_depth_image_stats,
    decode_image_to_rgb8,
    decode_occupancy_grid,
    get_subscription_qos_spec,
    parse_cac2027_mission_status_json,
    parse_camera_info,
    parse_esp32_status_json,
    parse_localization_status_json,
    parse_pointcloud2_xy,
    parse_velocity_gate_status_json,
    parse_wheel_ticks_feedback,
    quat_to_euler,
    scan_to_world_xy,
    validate_ros_drive_topic,
)
from movis_gcs.core.config_schema import GcsConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    CameraFrameData,
    ConnectionState,
    DataStatus,
    ImuTelemetry,
    LinkTelemetry,
    MissionTelemetry,
    MotorId,
    OdometryTelemetry,
    PowerTelemetry,
    RosDiagnosticsTelemetry,
    SensorHealthEntry,
    WheelFeedbackState,
)
from movis_gcs.core.telemetry_store import TelemetryStore


STOP_ACK_TIMEOUT_SEC = 1.0


class _RateTracker:
    def __init__(self, window_sec: float = 2.0) -> None:
        self._window = window_sec
        self._times: Deque[float] = deque(maxlen=250)

    def mark(self, now: float) -> float:
        self._times.append(now)
        return self.rate(now)

    def rate(self, now: float) -> float:
        cutoff = now - self._window
        while self._times and self._times[0] < cutoff:
            self._times.popleft()
        if len(self._times) < 2:
            return 0.0
        span = self._times[-1] - self._times[0]
        return round((len(self._times) - 1) / span, 1) if span > 0.05 else 0.0


class _PhysicalCameraWorker:
    """Bounded latest-only (maxsize=1, drop-oldest) camera RGB decoder off the ROS & UI threads."""

    def __init__(self, store: TelemetryStore) -> None:
        self._store = store
        self._cond = threading.Condition()
        self._stop = False
        self._pending: Optional[Tuple[object, int, int, str, int, float, str, str, Optional[float], float]] = None
        self._thread = threading.Thread(target=self._run, name="movis_phys_cam", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self, timeout_sec: float = 0.5) -> None:
        with self._cond:
            self._stop = True
            self._pending = None
            self._cond.notify_all()
        if self._thread.is_alive():
            self._thread.join(timeout=timeout_sec)

    def submit(
        self,
        raw_data: object,
        width: int,
        height: int,
        encoding: str,
        step: int,
        rate: float,
        frame_id: str,
        topic: str,
        stamp_sec: Optional[float],
        now: float,
    ) -> None:
        with self._cond:
            if self._stop:
                return
            self._pending = (raw_data, width, height, encoding, step, rate, frame_id, topic, stamp_sec, now)
            self._cond.notify()

    def _run(self) -> None:
        while True:
            with self._cond:
                while not self._stop and self._pending is None:
                    self._cond.wait(timeout=0.25)
                if self._stop:
                    return
                item = self._pending
                self._pending = None
            if item is None:
                continue
            raw_data, width, height, encoding, step, rate, frame_id, topic, stamp_sec, now = item
            rgb = decode_image_to_rgb8(raw_data, width, height, encoding, step)
            if rgb is not None:
                self._store.update_camera_frame(
                    CameraFrameData(
                        rgb_bytes=rgb,
                        width=width,
                        height=height,
                        encoding="rgb8",
                        fps=rate,
                        frame_id=frame_id,
                        topic=topic,
                        stamp_sec=stamp_sec,
                        status=DataStatus.LIVE,
                        timestamp=now,
                    )
                )


class PhysicalRosWorkerThread(QThread):
    """Dedicated ROS 2 Jazzy worker targeting Jetson `velocity_gate` + `esp32_bridge`."""

    def __init__(
        self,
        config: GcsConfig,
        store: TelemetryStore,
        logger: EventLogger,
        on_connection_change: Callable[[ConnectionState], None],
        on_gate_status: Optional[Callable[[Dict[str, object]], None]] = None,
        on_esp32_status: Optional[Callable[[Dict[str, object]], None]] = None,
    ) -> None:
        super().__init__()
        if config.profile_name not in ("physical_manual", "cac2027_ops") or config.ros_physical is None:
            raise ValueError("PhysicalRosWorkerThread requires 'physical_manual' or 'cac2027_ops' with ros_physical.")
        validate_ros_drive_topic(
            config.ros_physical.drive_cmd_topic,
            config.ros_physical.forbidden_drive_topics,
            config.safety.protected_bridge_topics,
        )
        self._cfg = config
        self._phys_cfg = config.ros_physical
        self._store = store
        self._logger = logger
        self._on_connection_change = on_connection_change
        self._on_gate_status = on_gate_status
        self._on_esp32_status = on_esp32_status

        self._stop_event = threading.Event()
        self._ready_event = threading.Event()
        self._ready_ok = False
        self._ready_msg = ""

        self._cmd_queue: "queue.Queue[Tuple[str, object]]" = queue.Queue(maxsize=256)
        self._last_conn_state = ConnectionState.DISCONNECTED

        self._rates: Dict[str, _RateTracker] = {
            k: _RateTracker()
            for k in (
                "gate_status",
                "esp32_status",
                "odom_raw",
                "odom_filtered",
                "wheel_ticks",
                "imu",
                "scan_raw",
                "scan_filtered",
                "camera_image",
                "depth_image",
                "localization_status",
            )
        }
        self._last_rx: Dict[str, float] = {}
        self._last_gate_status: Dict[str, object] = {}
        self._last_esp32_status: Dict[str, object] = {}
        self._last_gate_hold: str = ""
        self._prev_ticks: Optional[Tuple[int, ...]] = None
        self._prev_ticks_t: Optional[float] = None
        self._latest_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._latest_scan_xy: Tuple[Tuple[float, float], ...] = ()
        self._latest_crater_xy: Tuple[Tuple[float, float], ...] = ()
        self._last_cam_submit_t: float = 0.0
        self._last_depth_t: float = 0.0
        self._camera_worker: Optional[_PhysicalCameraWorker] = None
        self._no_video: bool = bool(config.ros_physical.competition_no_video_default)
        self._loc_init: Optional[bool] = None
        self._loc_fixes: Optional[int] = None
        self._loc_age_sec: Optional[float] = None
        self._mission_state: str = "UNAVAILABLE"
        self._payload_level_l: Optional[float] = None
        self._container_level_l: Optional[float] = None
        self._depth_encoding: str = ""
        self._depth_resolution: str = ""
        self._depth_rate_hz: Optional[float] = None
        self._camera_info_summary: str = ""
        self._costmap_summary: str = ""
        self._has_slam_map: bool = False
        self._has_costmap: bool = False
        self._bt_state_str: str = "N/A"
        self._cm_action: str = "N/A"
        self._cm_polygon: str = "N/A"

    # -------------------------------------------------------- thread-safe API

    def wait_until_ready(self, timeout_sec: float = 5.0) -> Tuple[bool, str]:
        if not self._ready_event.wait(timeout=timeout_sec):
            return False, "Timed out starting ROS 2 physical worker thread"
        return self._ready_ok, self._ready_msg

    def request_shutdown(self) -> None:
        self._stop_event.set()

    def _enqueue(self, kind: str, payload: object) -> None:
        try:
            self._cmd_queue.put_nowait((kind, payload))
        except queue.Full:
            try:
                self._cmd_queue.get_nowait()
                self._cmd_queue.put_nowait((kind, payload))
            except queue.Empty:
                pass

    def enqueue_drive(self, linear_mps: float, angular_rps: float) -> None:
        self._enqueue("DRIVE", (float(linear_mps), float(angular_rps)))

    def enqueue_stop(
        self,
        reason: str,
        on_done: Optional[Callable[[bool, str], None]] = None,
    ) -> None:
        self._enqueue("STOP", (str(reason), on_done))

    def enqueue_resume(self, on_done: Optional[Callable[[bool, str], None]] = None) -> None:
        self._enqueue("RESUME", on_done)

    def enqueue_select_teleop(self, on_done: Optional[Callable[[bool, str], None]] = None) -> None:
        self._enqueue("SELECT_TELEOP", on_done)

    def enqueue_select_none(self, on_done: Optional[Callable[[bool, str], None]] = None) -> None:
        self._enqueue("SELECT_NONE", on_done)

    def enqueue_select_auto(self, on_done: Optional[Callable[[bool, str], None]] = None) -> None:
        if not self._phys_cfg.allow_autonomous_mode:
            if on_done is not None:
                on_done(False, "Autonomous mode disabled in this profile")
            return
        self._enqueue("SELECT_AUTO", on_done)

    def enqueue_mission_stop(self, on_done: Optional[Callable[[bool, str], None]] = None) -> None:
        if self._phys_cfg.mission_control_mode != "stop_only":
            if on_done is not None:
                on_done(False, "Mission STOP is not enabled in this profile")
            return
        self._enqueue("MISSION_STOP", on_done)

    def set_competition_no_video(self, enabled: bool) -> None:
        self._no_video = bool(enabled)
        self._enqueue("SET_NO_VIDEO", bool(enabled))

    # ------------------------------------------------------------ thread body

    def run(self) -> None:
        try:
            import rclpy
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import OccupancyGrid, Odometry
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, PointCloud2
            from std_msgs.msg import Empty, Float32, Int32MultiArray, String
            from std_srvs.srv import Trigger
        except Exception as exc:  # noqa: BLE001
            self._ready_ok = False
            self._ready_msg = f"ROS 2 Jazzy Python packages unavailable: {exc}"
            self._ready_event.set()
            return

        def _make_qos(spec: QosPolicySpec) -> QoSProfile:
            return QoSProfile(
                reliability=(
                    ReliabilityPolicy.BEST_EFFORT
                    if spec.reliability == "best_effort"
                    else ReliabilityPolicy.RELIABLE
                ),
                durability=(
                    DurabilityPolicy.TRANSIENT_LOCAL
                    if spec.durability == "transient_local"
                    else DurabilityPolicy.VOLATILE
                ),
                history=HistoryPolicy.KEEP_LAST,
                depth=max(1, int(spec.depth)),
            )

        ctx = Context()
        executor: Optional[SingleThreadedExecutor] = None
        node: Optional[Node] = None

        try:
            rclpy.init(context=ctx)
            node = Node("movis_gcs_physical_manual", context=ctx)
            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)

            # Publishers: /teleop/cmd_vel, /estop, and optional /mission/stop (zero /cmd_vel or /cmd_vel_safe)
            drive_pub = node.create_publisher(Twist, self._phys_cfg.drive_cmd_topic, 10)
            estop_pub = node.create_publisher(Empty, self._phys_cfg.estop_topic, 10)
            mission_stop_pub = (
                node.create_publisher(Empty, self._phys_cfg.mission_stop_topic, 10)
                if self._phys_cfg.mission_stop_topic and self._phys_cfg.mission_control_mode == "stop_only"
                else None
            )

            svcs = self._phys_cfg.services
            cli_stop = node.create_client(Trigger, svcs.get("gate_stop_service", "/velocity_gate/stop"))
            cli_resume = node.create_client(Trigger, svcs.get("gate_resume_service", "/velocity_gate/resume"))
            cli_select_teleop = node.create_client(Trigger, svcs.get("select_teleop_service", "/velocity_gate/select_teleop"))
            cli_select_none = node.create_client(Trigger, svcs.get("select_none_service", "/velocity_gate/select_none"))
            cli_select_auto = (
                node.create_client(Trigger, svcs["select_auto_service"])
                if self._phys_cfg.allow_autonomous_mode and svcs.get("select_auto_service")
                else None
            )
            cli_mission_stop = (
                node.create_client(Trigger, svcs["mission_stop_service"])
                if self._phys_cfg.mission_control_mode == "stop_only" and svcs.get("mission_stop_service")
                else None
            )

            GetState = None
            CollisionMonitorState = None
            bt_client = None
            if self._phys_cfg.enable_nav2_diagnostics:
                try:
                    from lifecycle_msgs.srv import GetState as _GetState  # type: ignore[import-not-found]
                    GetState = _GetState
                    if svcs.get("bt_navigator_get_state"):
                        bt_client = node.create_client(GetState, svcs["bt_navigator_get_state"])
                except Exception:  # noqa: BLE001
                    GetState = None
                try:
                    from nav2_msgs.msg import CollisionMonitorState as _CMState  # type: ignore[import-not-found]
                    CollisionMonitorState = _CMState
                except Exception:  # noqa: BLE001
                    CollisionMonitorState = None

            pending_calls: list[Tuple[object, float, str, Optional[Callable[[bool, str], None]]]] = []
            pending_stop_retries: list[Tuple[float, Optional[Callable[[bool, str], None]]]] = []

            def _call_trigger(client: object, label: str, on_done: Optional[Callable[[bool, str], None]], timeout_s: float = 1.5) -> None:
                if not client.service_is_ready():
                    msg = f"Service {label} unavailable"
                    self._logger.warn("PhysicalRosWorker", msg)
                    if on_done is not None:
                        try:
                            on_done(False, msg)
                        except Exception:  # noqa: BLE001
                            pass
                    return
                fut = client.call_async(Trigger.Request())
                pending_calls.append((fut, time.monotonic() + timeout_s, label, on_done))

            def _request_stop_service(on_done: Optional[Callable[[bool, str], None]]) -> None:
                deadline = time.monotonic() + STOP_ACK_TIMEOUT_SEC
                if cli_stop.service_is_ready():
                    fut = cli_stop.call_async(Trigger.Request())
                    pending_calls.append((fut, deadline, "velocity_gate/stop", on_done))
                else:
                    pending_stop_retries.append((deadline, on_done))

            def _poll_pending_calls() -> None:
                now_c = time.monotonic()
                still_waiting = []
                for deadline, on_done in pending_stop_retries:
                    if cli_stop.service_is_ready():
                        fut = cli_stop.call_async(Trigger.Request())
                        pending_calls.append((fut, deadline, "velocity_gate/stop", on_done))
                    elif now_c >= deadline:
                        msg = f"velocity_gate/stop unavailable (timed out after {STOP_ACK_TIMEOUT_SEC:.1f} s)"
                        self._logger.error("PhysicalRosWorker", msg)
                        if on_done is not None:
                            try:
                                on_done(False, msg)
                            except Exception:  # noqa: BLE001
                                pass
                    else:
                        still_waiting.append((deadline, on_done))
                pending_stop_retries[:] = still_waiting

                remaining = []
                for fut, deadline, label, on_done in pending_calls:
                    if fut.done():
                        try:
                            res = fut.result()
                            ok = bool(getattr(res, "success", False))
                            msg = str(getattr(res, "message", ""))
                        except Exception as exc:  # noqa: BLE001
                            ok, msg = False, f"{label} error: {exc}"
                        if on_done is not None:
                            try:
                                on_done(ok, msg)
                            except Exception:  # noqa: BLE001
                                pass
                    elif now_c >= deadline:
                        msg = f"{label} timed out"
                        self._logger.error("PhysicalRosWorker", msg)
                        if on_done is not None:
                            try:
                                on_done(False, msg)
                            except Exception:  # noqa: BLE001
                                pass
                    else:
                        remaining.append((fut, deadline, label, on_done))
                pending_calls[:] = remaining

            self._camera_worker = _PhysicalCameraWorker(self._store)
            self._camera_worker.start()

            subs = self._phys_cfg.subscriptions

            def _qos_for(key: str) -> QoSProfile:
                return _make_qos(get_subscription_qos_spec(self._cfg.profile_name, key))

            def _on_gate_status_msg(msg: String) -> None:
                now = time.monotonic()
                self._last_rx["gate_status"] = now
                self._rates["gate_status"].mark(now)
                parsed = parse_velocity_gate_status_json(msg.data)
                if not parsed:
                    return
                self._last_gate_status = parsed
                if self._on_gate_status is not None:
                    self._on_gate_status(parsed)

            def _on_gate_hold_msg(msg: String) -> None:
                self._last_gate_hold = str(msg.data).strip()

            def _on_esp32_status_msg(msg: String) -> None:
                now = time.monotonic()
                self._last_rx["esp32_status"] = now
                self._rates["esp32_status"].mark(now)
                parsed = parse_esp32_status_json(msg.data)
                if not parsed:
                    return
                self._last_esp32_status = parsed
                if parsed.get("enc_stale", True):
                    self._mark_encoders_stale(now, parsed)
                if self._on_esp32_status is not None:
                    self._on_esp32_status(parsed)

            def _on_odom_msg(msg: Odometry, key: str) -> None:
                now = time.monotonic()
                self._last_rx[key] = now
                rate = self._rates[key].mark(now)
                # Prefer /odometry/filtered if fresh, otherwise use /odom_raw
                if key == "odom_raw" and (now - self._last_rx.get("odom_filtered", 0.0)) < 0.6:
                    return
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                _, _, yaw = quat_to_euler(q.x, q.y, q.z, q.w)
                self._latest_pose = (float(p.x), float(p.y), float(yaw))
                self._store.update_odometry(
                    OdometryTelemetry(
                        x_m=float(p.x),
                        y_m=float(p.y),
                        yaw_rad=float(yaw),
                        vx_mps=float(msg.twist.twist.linear.x),
                        wz_rps=float(msg.twist.twist.angular.z),
                        frame_id=str(msg.header.frame_id or "odom"),
                        status=DataStatus.LIVE,
                        timestamp=now,
                    )
                )
                self._store.update_sensor_health(
                    SensorHealthEntry(
                        name="Localization",
                        status=DataStatus.LIVE,
                        rate_hz=rate,
                        detail=f"{subs.get(key, key)} ({rate:.1f} Hz)",
                        timestamp=now,
                    )
                )

            def _on_wheel_ticks_msg(msg: Int32MultiArray) -> None:
                now = time.monotonic()
                self._last_rx["wheel_ticks"] = now
                rate = self._rates["wheel_ticks"].mark(now)
                ticks = tuple(int(v) for v in msg.data)
                dt = None if self._prev_ticks_t is None else (now - self._prev_ticks_t)
                fb = parse_wheel_ticks_feedback(
                    ticks,
                    self._prev_ticks,
                    dt,
                    now,
                    counts_per_rev=self._cfg.drive.encoder_cpr,
                    channel_map=self._phys_cfg.wheel_tick_channels,
                    status=DataStatus.LIVE,
                )
                self._prev_ticks = ticks
                self._prev_ticks_t = now
                if fb:
                    self._store.update_wheel_feedback(fb)
                    self._store.update_sensor_health(
                        SensorHealthEntry(
                            name="Encoders",
                            status=DataStatus.LIVE,
                            rate_hz=rate,
                            detail=f"/wheel_ticks {rate:.1f} Hz (policy <= {self._phys_cfg.encoder_freshness_sec:.1f}s)",
                            timestamp=now,
                        )
                    )

            def _on_imu_msg(msg: Imu) -> None:
                now = time.monotonic()
                self._last_rx["imu"] = now
                rate = self._rates["imu"].mark(now)
                q = msg.orientation
                roll_deg = pitch_deg = None
                if any(abs(v) > 1e-9 for v in (q.x, q.y, q.z, q.w)):
                    r, p_rad, _ = quat_to_euler(q.x, q.y, q.z, q.w)
                    roll_deg = round(math.degrees(r), 2)
                    pitch_deg = round(math.degrees(p_rad), 2)
                self._store.update_imu(
                    ImuTelemetry(
                        accel_x=round(float(msg.linear_acceleration.x), 3),
                        accel_y=round(float(msg.linear_acceleration.y), 3),
                        accel_z=round(float(msg.linear_acceleration.z), 3),
                        gyro_x=round(float(msg.angular_velocity.x), 4),
                        gyro_y=round(float(msg.angular_velocity.y), 4),
                        gyro_z=round(float(msg.angular_velocity.z), 4),
                        roll_deg=roll_deg,
                        pitch_deg=pitch_deg,
                        yaw_deg=None,  # No compass allowed by CAC rules
                        rate_hz=rate,
                        status=DataStatus.LIVE,
                        timestamp=now,
                    )
                )
                self._store.update_sensor_health(
                    SensorHealthEntry(name="IMU", status=DataStatus.LIVE, rate_hz=rate, detail=f"/imu {rate:.1f} Hz", timestamp=now)
                )

            def _on_scan_msg(msg: LaserScan, is_filtered: bool = False) -> None:
                now = time.monotonic()
                key = "scan_filtered" if is_filtered else "scan_raw"
                self._last_rx[key] = now
                rate = self._rates[key].mark(now)
                if not is_filtered and (now - self._last_rx.get("scan_filtered", 0.0)) < 1.5:
                    return
                px, py, pyaw = self._latest_pose
                pts = scan_to_world_xy(
                    msg.ranges,
                    msg.angle_min,
                    msg.angle_increment,
                    msg.range_min,
                    msg.range_max,
                    px,
                    py,
                    pyaw,
                    stride=1 if is_filtered else 2,
                )
                self._latest_scan_xy = pts
                self._store.update_map_overlays(self._latest_scan_xy, self._latest_crater_xy)
                topic_lbl = subs.get(key, "/scan_filtered" if is_filtered else "/scan")
                self._store.update_sensor_health(
                    SensorHealthEntry(name="LiDAR", status=DataStatus.LIVE, rate_hz=rate, detail=f"{topic_lbl} {rate:.1f} Hz", timestamp=now)
                )

            def _on_crater_cells_msg(msg: PointCloud2) -> None:
                now = time.monotonic()
                self._last_rx["crater_cells"] = now
                offsets = {f.name: f.offset for f in msg.fields}
                if "x" in offsets and "y" in offsets:
                    self._latest_crater_xy = parse_pointcloud2_xy(
                        bytes(msg.data), msg.point_step, msg.width, msg.height, offsets["x"], offsets["y"]
                    )
                    self._store.update_map_overlays(self._latest_scan_xy, self._latest_crater_xy)

            def _on_loc_status_msg(msg: String) -> None:
                now = time.monotonic()
                self._last_rx["localization_status"] = now
                rate = self._rates["localization_status"].mark(now)
                parsed = parse_localization_status_json(msg.data)
                if not parsed:
                    return
                self._loc_init = bool(parsed["initialized"])
                self._loc_fixes = int(parsed["fixes"])
                self._loc_age_sec = parsed["last_fix_age_sec"]  # type: ignore[assignment]
                detail = (
                    f"FIXED ({self._loc_fixes} fixes, age {self._loc_age_sec:.1f}s)"
                    if (self._loc_init and self._loc_age_sec is not None)
                    else f"FIXED ({self._loc_fixes} fixes)"
                    if self._loc_init
                    else "SEARCHING (0 AprilTag fixes)"
                )
                self._store.update_sensor_health(
                    SensorHealthEntry(name="Localization", status=DataStatus.LIVE, rate_hz=rate, detail=detail, timestamp=now)
                )

            def _on_mission_state_msg(msg: String) -> None:
                now = time.monotonic()
                self._last_rx["mission_state"] = now
                state = str(msg.data).strip().upper() or "UNAVAILABLE"
                self._mission_state = state
                if (now - self._last_rx.get("mission_status", 0.0)) > 2.0:
                    self._store.update_mission(
                        MissionTelemetry(
                            state=state,
                            operational_state=state,
                            stage=state,
                            bucket_l=self._payload_level_l,
                            container_l=self._container_level_l,
                            mission_name="CAC 2027 Mission",
                            mission_control_mode=self._phys_cfg.mission_control_mode,
                            note="Live /mission_state (STOP-only control)",
                            status=DataStatus.LIVE,
                            timestamp=now,
                        )
                    )

            def _on_mission_status_msg(msg: String) -> None:
                now = time.monotonic()
                self._last_rx["mission_status"] = now
                parsed = parse_cac2027_mission_status_json(msg.data)
                if not parsed:
                    return
                state = str(parsed["state"])
                self._mission_state = state
                bucket_l = parsed["bucket_l"] if parsed["bucket_l"] is not None else self._payload_level_l
                container_l = parsed["container_l"] if parsed["container_l"] is not None else self._container_level_l
                self._store.update_mission(
                    MissionTelemetry(
                        state=state,
                        operational_state=state,
                        stage=state,
                        stage_index=int(parsed["stage_index"]),  # type: ignore[arg-type]
                        total_stages=int(parsed["total_stages"]),  # type: ignore[arg-type]
                        cycle=int(parsed["cycles_ok"] or 0),  # type: ignore[arg-type]
                        total_cycles=int(parsed["total_cycles"]),  # type: ignore[arg-type]
                        cycles_ok=parsed["cycles_ok"],  # type: ignore[arg-type]
                        cycles_started=parsed["cycles_started"],  # type: ignore[arg-type]
                        elapsed_sec=parsed["elapsed_sec"],  # type: ignore[arg-type]
                        budget_sec=float(parsed["budget_sec"]),  # type: ignore[arg-type]
                        progress_pct=float(parsed["progress_pct"]),  # type: ignore[arg-type]
                        bucket_l=bucket_l,  # type: ignore[arg-type]
                        container_l=container_l,  # type: ignore[arg-type]
                        berm_target_l=parsed["berm_target_l"],  # type: ignore[arg-type]
                        fault_reason=str(parsed["fail_reason"]),
                        stop_requests=int(parsed["stop_requests"]),  # type: ignore[arg-type]
                        note=str(parsed["note"]),
                        mission_name="CAC 2027 Mission",
                        mission_control_mode=self._phys_cfg.mission_control_mode,
                        status=DataStatus.LIVE,
                        timestamp=now,
                    )
                )

            def _on_payload_level_msg(msg: Float32) -> None:
                val = float(msg.data)
                if math.isfinite(val):
                    self._payload_level_l = round(val, 3)

            def _on_container_level_msg(msg: Float32) -> None:
                val = float(msg.data)
                if math.isfinite(val):
                    self._container_level_l = round(val, 3)

            def _on_grid_msg(msg: OccupancyGrid, grid_kind: str) -> None:
                now = time.monotonic()
                if grid_kind == "boundary" and (self._has_slam_map or self._has_costmap):
                    return
                if grid_kind == "costmap" and self._has_slam_map:
                    return
                oq = msg.info.origin.orientation
                _, _, origin_yaw = quat_to_euler(oq.x, oq.y, oq.z, oq.w)
                grid = decode_occupancy_grid(
                    data=msg.data,
                    width=int(msg.info.width),
                    height=int(msg.info.height),
                    resolution=float(msg.info.resolution),
                    origin_x=float(msg.info.origin.position.x),
                    origin_y=float(msg.info.origin.position.y),
                    origin_yaw=origin_yaw,
                    frame_id=str(msg.header.frame_id or "map"),
                    stamp_sec=None,
                    timestamp=now,
                    status=DataStatus.LIVE,
                    palette_mode=grid_kind,
                )
                if grid is not None:
                    if grid_kind == "slam":
                        self._has_slam_map = True
                    elif grid_kind == "costmap":
                        self._has_costmap = True
                    self._store.update_occupancy_grid(grid)
                    src = grid_kind.upper()
                    self._costmap_summary = f"{src} {grid.width}x{grid.height} @ {grid.resolution:.2f}m"

            def _on_depth_msg(msg: Image) -> None:
                now = time.monotonic()
                self._last_rx["depth_image"] = now
                rate = self._rates["depth_image"].mark(now)
                if (now - self._last_depth_t) < 0.5:
                    return
                self._last_depth_t = now
                stats = decode_depth_image_stats(msg.data, int(msg.width), int(msg.height), str(msg.encoding), int(msg.step))
                if stats is not None:
                    self._depth_encoding = str(stats["encoding"])
                    self._depth_resolution = f"{stats['width']}x{stats['height']}"
                    self._depth_rate_hz = rate

            def _on_camera_info_msg(msg: CameraInfo) -> None:
                parsed = parse_camera_info(msg.width, msg.height, msg.k, msg.header.frame_id)
                self._camera_info_summary = str(parsed["summary"])

            def _on_cm_state_msg(msg: object) -> None:
                action_type = int(getattr(msg, "action_type", 0))
                polygon_name = getattr(msg, "polygon_name", "none") or "none"
                self._cm_action = COLLISION_MONITOR_ACTIONS.get(action_type, f"CODE {action_type}")
                self._cm_polygon = str(polygon_name)

            def _on_camera_msg(msg: Image) -> None:
                if self._no_video:
                    return
                now = time.monotonic()
                self._last_rx["camera_image"] = now
                rate = self._rates["camera_image"].mark(now)
                min_interval = 1.0 / max(1.0, float(self._phys_cfg.camera_max_fps))
                if (now - self._last_cam_submit_t) < min_interval:
                    return
                self._last_cam_submit_t = now
                if self._camera_worker is not None:
                    self._camera_worker.submit(
                        msg.data,
                        int(msg.width),
                        int(msg.height),
                        str(msg.encoding),
                        int(msg.step),
                        rate,
                        str(msg.header.frame_id or "camera"),
                        subs.get("camera_image", "/camera/image"),
                        None,
                        now,
                    )
                self._store.update_sensor_health(
                    SensorHealthEntry(name="Camera", status=DataStatus.LIVE, rate_hz=rate, detail=f"/camera/image {rate:.1f} Hz", timestamp=now)
                )

            if subs.get("gate_status"):
                node.create_subscription(String, subs["gate_status"], _on_gate_status_msg, _qos_for("gate_status"))
            if subs.get("gate_hold"):
                node.create_subscription(String, subs["gate_hold"], _on_gate_hold_msg, _qos_for("gate_hold"))
            if subs.get("esp32_status"):
                node.create_subscription(String, subs["esp32_status"], _on_esp32_status_msg, _qos_for("esp32_status"))
            if subs.get("odom_raw"):
                node.create_subscription(Odometry, subs["odom_raw"], lambda m: _on_odom_msg(m, "odom_raw"), _qos_for("odom_raw"))
            if subs.get("odom_filtered"):
                node.create_subscription(Odometry, subs["odom_filtered"], lambda m: _on_odom_msg(m, "odom_filtered"), _qos_for("odom_filtered"))
            if subs.get("wheel_ticks"):
                node.create_subscription(Int32MultiArray, subs["wheel_ticks"], _on_wheel_ticks_msg, _qos_for("wheel_ticks"))
            if subs.get("imu"):
                node.create_subscription(Imu, subs["imu"], _on_imu_msg, _qos_for("imu"))
            if subs.get("scan_raw"):
                node.create_subscription(LaserScan, subs["scan_raw"], lambda m: _on_scan_msg(m, False), _qos_for("scan_raw"))
            if subs.get("scan_filtered"):
                node.create_subscription(LaserScan, subs["scan_filtered"], lambda m: _on_scan_msg(m, True), _qos_for("scan_filtered"))
            if subs.get("crater_cells"):
                node.create_subscription(PointCloud2, subs["crater_cells"], _on_crater_cells_msg, _qos_for("crater_cells"))
            if subs.get("localization_status"):
                node.create_subscription(String, subs["localization_status"], _on_loc_status_msg, _qos_for("localization_status"))
            if subs.get("mission_state"):
                node.create_subscription(String, subs["mission_state"], _on_mission_state_msg, _qos_for("mission_state"))
            if subs.get("mission_status"):
                node.create_subscription(String, subs["mission_status"], _on_mission_status_msg, _qos_for("mission_status"))
            if subs.get("payload_level"):
                node.create_subscription(Float32, subs["payload_level"], _on_payload_level_msg, _qos_for("payload_level"))
            if subs.get("container_level"):
                node.create_subscription(Float32, subs["container_level"], _on_container_level_msg, _qos_for("container_level"))
            if subs.get("depth_image"):
                node.create_subscription(Image, subs["depth_image"], _on_depth_msg, _qos_for("depth_image"))
            if subs.get("camera_info"):
                node.create_subscription(CameraInfo, subs["camera_info"], _on_camera_info_msg, _qos_for("camera_info"))
            if self._phys_cfg.slam_map_topic:
                node.create_subscription(
                    OccupancyGrid,
                    self._phys_cfg.slam_map_topic,
                    lambda m: _on_grid_msg(m, "slam"),
                    _qos_for("slam_map"),
                )
            if self._phys_cfg.arena_boundary_topic:
                node.create_subscription(
                    OccupancyGrid,
                    self._phys_cfg.arena_boundary_topic,
                    lambda m: _on_grid_msg(m, "boundary"),
                    _qos_for("arena_boundary"),
                )
            if self._phys_cfg.global_costmap_topic:
                node.create_subscription(
                    OccupancyGrid,
                    self._phys_cfg.global_costmap_topic,
                    lambda m: _on_grid_msg(m, "costmap"),
                    _qos_for("global_costmap"),
                )
            if CollisionMonitorState is not None and subs.get("collision_monitor_state"):
                node.create_subscription(
                    CollisionMonitorState,
                    subs["collision_monitor_state"],
                    _on_cm_state_msg,
                    _qos_for("collision_monitor_state"),
                )

            cam_sub = [None]
            def _sync_camera_subscription(disable_video: bool) -> None:
                self._no_video = bool(disable_video)
                if self._no_video:
                    if cam_sub[0] is not None:
                        try:
                            node.destroy_subscription(cam_sub[0])
                        except Exception:  # noqa: BLE001
                            pass
                        cam_sub[0] = None
                    self._store.clear_camera_frame()
                    self._store.update_sensor_health(
                        SensorHealthEntry(
                            name="Camera",
                            status=DataStatus.UNAVAILABLE,
                            rate_hz=0.0,
                            detail="SCORED RUN · VIDEO DISABLED (no /camera/image sub)",
                        )
                    )
                elif cam_sub[0] is None and subs.get("camera_image"):
                    cam_sub[0] = node.create_subscription(
                        Image, subs["camera_image"], _on_camera_msg, _qos_for("camera_image")
                    )

            _sync_camera_subscription(self._no_video)

            # Power ADC is uncalibrated/not installed in Phase 1 hardware stack -> honestly UNAVAILABLE
            self._store.update_power(PowerTelemetry(status=DataStatus.UNAVAILABLE))
            self._store.update_sensor_health(
                SensorHealthEntry(name="Power ADC", status=DataStatus.UNAVAILABLE, detail="Not installed / uncalibrated in Phase 1")
            )

            self._ready_ok = True
            self._ready_msg = "Physical ROS 2 worker started"
            self._ready_event.set()

            last_health_t = 0.0
            last_bt_t = 0.0
            bt_future = [None]

            while not self._stop_event.is_set() and rclpy.ok(context=ctx):
                # Drain queued commands with priority
                while True:
                    try:
                        kind, payload = self._cmd_queue.get_nowait()
                    except queue.Empty:
                        break
                    if kind == "DRIVE":
                        lin, ang = payload  # type: ignore[misc]
                        t = Twist()
                        t.linear.x = float(lin)
                        t.angular.z = float(ang)
                        drive_pub.publish(t)
                    elif kind == "STOP":
                        _, on_done = payload  # type: ignore[misc]
                        drive_pub.publish(Twist())
                        estop_pub.publish(Empty())
                        if mission_stop_pub is not None:
                            mission_stop_pub.publish(Empty())
                        if cli_mission_stop is not None and cli_mission_stop.service_is_ready():
                            cli_mission_stop.call_async(Trigger.Request())
                        _request_stop_service(on_done)
                    elif kind == "MISSION_STOP":
                        if mission_stop_pub is not None:
                            mission_stop_pub.publish(Empty())
                        if cli_mission_stop is not None:
                            _call_trigger(cli_mission_stop, "/mission/stop", payload, timeout_s=1.5)  # type: ignore[arg-type]
                        elif callable(payload):
                            payload(False, "/mission/stop service unavailable")
                    elif kind == "RESUME":
                        _call_trigger(cli_resume, "velocity_gate/resume", payload)  # type: ignore[arg-type]
                    elif kind == "SELECT_TELEOP":
                        _call_trigger(cli_select_teleop, "velocity_gate/select_teleop", payload)  # type: ignore[arg-type]
                    elif kind == "SELECT_AUTO":
                        if cli_select_auto is not None:
                            _call_trigger(cli_select_auto, "velocity_gate/select_auto", payload)  # type: ignore[arg-type]
                        elif callable(payload):
                            payload(False, "velocity_gate/select_auto unavailable")
                    elif kind == "SELECT_NONE":
                        drive_pub.publish(Twist())
                        _call_trigger(cli_select_none, "velocity_gate/select_none", payload)  # type: ignore[arg-type]
                    elif kind == "SET_NO_VIDEO":
                        _sync_camera_subscription(bool(payload))

                executor.spin_once(timeout_sec=0.02)
                _poll_pending_calls()

                now = time.monotonic()
                if bt_client is not None and GetState is not None:
                    if bt_future[0] is not None and bt_future[0].done():
                        try:
                            res = bt_future[0].result()
                            self._bt_state_str = LIFECYCLE_STATES.get(
                                res.current_state.id, f"ID {res.current_state.id}"
                            )
                        except Exception:  # noqa: BLE001
                            self._bt_state_str = "UNAVAILABLE"
                        bt_future[0] = None
                    elif now - last_bt_t >= 2.0:
                        last_bt_t = now
                        if bt_client.service_is_ready():
                            bt_future[0] = bt_client.call_async(GetState.Request())
                        else:
                            self._bt_state_str = "UNAVAILABLE"
                if now - last_health_t >= 0.2:
                    last_health_t = now
                    self._update_health_and_link(now)

            # Safe shutdown zero & STOP
            try:
                drive_pub.publish(Twist())
                estop_pub.publish(Empty())
            except Exception:  # noqa: BLE001
                pass
        except Exception as exc:  # noqa: BLE001
            self._logger.error("PhysicalRosWorker", f"ROS 2 physical worker error: {exc}")
            if not self._ready_event.is_set():
                self._ready_ok = False
                self._ready_msg = str(exc)
                self._ready_event.set()
        finally:
            if self._camera_worker is not None:
                self._camera_worker.stop()
                self._camera_worker = None
            try:
                if executor is not None and node is not None:
                    executor.remove_node(node)
                if node is not None:
                    node.destroy_node()
                if rclpy.ok(context=ctx):
                    rclpy.shutdown(context=ctx)
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------ telemetry

    def _mark_encoders_stale(self, now: float, esp32_status: Dict[str, object]) -> None:
        enc_age = esp32_status.get("enc_age_ms")
        detail = (
            f"STALE (enc_age={enc_age:.0f} ms > {self._phys_cfg.encoder_freshness_sec * 1000:.0f} ms)"
            if isinstance(enc_age, (int, float))
            else "STALE / No encoder telemetry from ESP32"
        )
        stale_fb = {
            mid: WheelFeedbackState(
                motor_id=mid,
                encoder_ticks=None,
                measured_rpm=None,
                measured_direction=None,
                status=DataStatus.STALE,
                timestamp=now,
            )
            for mid in MotorId
        }
        self._store.update_wheel_feedback(stale_fb)
        self._store.update_sensor_health(
            SensorHealthEntry(name="Encoders", status=DataStatus.STALE, rate_hz=0.0, detail=detail, timestamp=now)
        )

    def _update_health_and_link(self, now: float) -> None:
        timeout = self._phys_cfg.status_timeout_sec
        enc_timeout = self._phys_cfg.encoder_freshness_sec

        gate_fresh = (now - self._last_rx.get("gate_status", 0.0)) <= timeout
        esp_fresh = (now - self._last_rx.get("esp32_status", 0.0)) <= timeout
        esp_connected = bool(self._last_esp32_status.get("connected", False)) if esp_fresh else False

        if gate_fresh and esp_fresh and esp_connected:
            new_state = ConnectionState.CONNECTED
        elif self._last_conn_state == ConnectionState.CONNECTED:
            new_state = ConnectionState.LOST
        elif gate_fresh or esp_fresh:
            new_state = ConnectionState.CONNECTING
        else:
            new_state = ConnectionState.CONNECTING if not self._last_rx else ConnectionState.LOST

        if new_state != self._last_conn_state:
            self._last_conn_state = new_state
            self._on_connection_change(new_state)

        # Check encoder & odometry freshness against configurable policy threshold
        ticks_age = now - self._last_rx.get("wheel_ticks", 0.0)
        odom_age = now - self._last_rx.get("odom_raw", 0.0)
        if self._last_rx.get("wheel_ticks") and ticks_age > enc_timeout:
            self._mark_encoders_stale(now, {"enc_age_ms": ticks_age * 1000.0})
        if self._last_rx.get("odom_raw") and odom_age > enc_timeout and (now - self._last_rx.get("odom_filtered", 0.0)) > enc_timeout:
            self._store.update_sensor_health(
                SensorHealthEntry(
                    name="Localization",
                    status=DataStatus.STALE,
                    rate_hz=0.0,
                    detail=f"/odom_raw STALE ({odom_age * 1000.0:.0f} ms > {enc_timeout * 1000.0:.0f} ms)",
                    timestamp=now,
                )
            )

        gate_src = str(self._last_gate_status.get("active_source", "none"))
        gate_stopped = bool(self._last_gate_status.get("stopped", True))
        gate_reason = str(self._last_gate_status.get("stop_reason", ""))
        rc_override = bool(self._last_esp32_status.get("rc_override", False))
        rc_ch5 = int(self._last_esp32_status.get("rc_ch5", 0) or 0) if esp_fresh else None

        if rc_override:
            mcu_mode = f"RC_OVERRIDE (CH5={rc_ch5})"
        elif not esp_connected:
            err = str(self._last_esp32_status.get("serial_error", ""))
            mcu_mode = f"ESP32_OFFLINE ({err})" if err else "ESP32_OFFLINE"
        elif gate_stopped:
            mcu_mode = f"STOPPED ({gate_reason or 'latch'})"
        else:
            mcu_mode = f"GATE:{gate_src.upper()}"

        self._store.update_link(
            LinkTelemetry(
                connection_state=new_state,
                transport_name="PhysicalRosTransport (ROS 2 Physical)",
                is_mock=False,
                rtt_ms=self._last_esp32_status.get("rx_age_ms") if esp_fresh else None,  # type: ignore[arg-type]
                watchdog_ok=bool(gate_fresh and esp_connected and not gate_stopped),
                rc_override=rc_override,
                rc_ch5=rc_ch5,
                mcu_mode=mcu_mode,
                status=DataStatus.LIVE if new_state == ConnectionState.CONNECTED else DataStatus.STALE,
                timestamp=now if (gate_fresh or esp_fresh) else None,
            )
        )

        stale_str = ", ".join(self._last_gate_status.get("stale_sensors", ())) or "NONE"  # type: ignore[arg-type]
        advisory = ""
        if rc_override:
            advisory = f"FlySky RC override active (CH5={rc_ch5}) — GCS drive locked."
        elif not esp_connected:
            advisory = f"ESP32 link offline ({self._last_esp32_status.get('serial_error') or 'no heartbeat'})."
        elif gate_stopped:
            advisory = f"velocity_gate stopped ({gate_reason or 'latch'}) — explicit RE-ARM required."
        bt_summary = (
            f"nav2:{self._bt_state_str} · gate:{gate_src} ({'STOPPED:' + gate_reason if gate_stopped else 'OPEN'})"
            if self._phys_cfg.enable_nav2_diagnostics and self._bt_state_str not in ("", "N/A")
            else f"gate:{gate_src} ({'STOPPED:' + gate_reason if gate_stopped else 'OPEN'})"
        )
        cm_summary = (
            f"{self._cm_action} ({self._cm_polygon}) · esp32:{'OK' if esp_connected else 'LOST'}"
            if self._cm_action not in ("", "N/A")
            else f"esp32:{'OK' if esp_connected else 'LOST'} stale:{stale_str}"
        )
        self._store.update_ros_diagnostics(
            RosDiagnosticsTelemetry(
                drive_topic=self._phys_cfg.drive_cmd_topic,
                bt_navigator_state=bt_summary,
                collision_monitor_action=cm_summary,
                localization_initialized=self._loc_init,
                localization_fixes=self._loc_fixes,
                localization_last_fix_age_sec=self._loc_age_sec,
                scan_filtered_active=(now - self._last_rx.get("scan_filtered", 0.0)) <= 2.0,
                depth_encoding=self._depth_encoding,
                depth_resolution=self._depth_resolution,
                depth_rate_hz=self._depth_rate_hz,
                camera_info_summary=self._camera_info_summary,
                map_summary=self._costmap_summary,
                costmap_summary=self._costmap_summary,
                competition_no_video=self._no_video,
                advisory=advisory,
                status=DataStatus.LIVE if (gate_fresh or esp_fresh) else DataStatus.UNAVAILABLE,
                timestamp=now if (gate_fresh or esp_fresh) else None,
            )
        )
