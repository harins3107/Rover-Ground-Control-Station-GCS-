"""Dedicated QThread ROS 2 Jazzy worker managing isolated rclpy context, TF thread, and callbacks.

This module is imported lazily ONLY by RosTransport so the Qt GUI thread and Milestone 1
offline sessions never import `rclpy`.

Safety invariants:
- When `ros_simulation.read_only_mode` is True (e.g., CAC 2026 Phase 2A), ZERO drive,
  actuator, or stop publishers/clients are created on the ROS 2 graph.
- `nav2_msgs` and `lifecycle_msgs` are imported lazily ONLY when `enable_nav2_diagnostics`
  is True, so CAC 2026 starts cleanly even when Nav2 packages are not installed.
- Never subscribes to `/ground_truth/pose`.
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
    build_wheel_joint_map,
    decode_depth_image_stats,
    decode_image_to_rgb8,
    decode_occupancy_grid,
    get_subscription_qos_spec,
    parse_arm_measured_from_joint_state,
    parse_camera_info,
    parse_json_safe,
    parse_pointcloud2_xy,
    parse_wheel_feedback_from_joint_state,
    quat_to_euler,
    scan_to_world_xy,
)
from movis_gcs.core.config_schema import (
    GcsConfig,
    SimFiveActuatorArmConfig,
    SimThreeActuatorLoaderConfig,
)
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    ArmTelemetry,
    CameraFrameData,
    ConnectionState,
    DataStatus,
    ImuTelemetry,
    LinkTelemetry,
    MissionTelemetry,
    OdometryTelemetry,
    PowerTelemetry,
    RosDiagnosticsTelemetry,
    SensorHealthEntry,
)
from movis_gcs.core.telemetry_store import TelemetryStore


class _RateTracker:
    """Sliding 2-second window rate estimator."""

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


def _stamp_to_sec(stamp: object) -> Optional[float]:
    sec = getattr(stamp, "sec", None)
    nanosec = getattr(stamp, "nanosec", None)
    if sec is None or nanosec is None:
        return None
    val = float(sec) + float(nanosec) * 1e-9
    return round(val, 3) if math.isfinite(val) else None


class RosWorkerThread(QThread):
    """Owns an isolated ROS 2 Context, Node, TF listener thread, and outbound command queue."""

    def __init__(
        self,
        config: GcsConfig,
        store: TelemetryStore,
        logger: EventLogger,
        on_connection_change: Optional[Callable[[ConnectionState], None]] = None,
        on_mission_state: Optional[Callable[[str], None]] = None,
        on_arbiter_status: Optional[Callable[[object], None]] = None,
        on_gz_watchdog_status: Optional[Callable[[object], None]] = None,
        on_mission_status_json: Optional[Callable[[object], None]] = None,
    ) -> None:
        super().__init__()
        self._cfg = config
        self._ros_cfg = config.ros_simulation
        assert self._ros_cfg is not None, "RosWorkerThread requires ros_simulation config"
        self._read_only = bool(self._ros_cfg.read_only_mode)
        self._arbiter_mode = bool(self._ros_cfg.arbiter_mode) and not self._read_only
        self._allow_actuators = bool(self._ros_cfg.allow_actuator_commands) and not self._read_only
        self._mission_ctrl = bool(self._ros_cfg.mission_control_enabled) and not self._read_only
        self._store = store
        self._logger = logger
        self._on_connection_change = on_connection_change
        self._on_mission_state = on_mission_state
        self._on_arbiter_status = on_arbiter_status
        self._on_gz_watchdog_status = on_gz_watchdog_status
        self._on_mission_status_json = on_mission_status_json

        self._stop_event = threading.Event()
        self._ready_event = threading.Event()
        self._startup_error: Optional[str] = None
        self._outbound: "queue.Queue[Tuple[str, object]]" = queue.Queue(maxsize=200)

        # Runtime state owned by worker thread
        self._last_any_msg_ts: Optional[float] = None
        self._last_primary_odom_ts: Optional[float] = None
        self._last_scan_raw_ts: Optional[float] = None
        self._last_scan_filt_ts: Optional[float] = None
        self._last_cam_publish_ts: float = 0.0
        self._last_depth_ts: float = 0.0
        self._sim_time_sec: Optional[float] = None
        self._bt_state_str = "UNKNOWN" if self._ros_cfg.enable_nav2_diagnostics else "N/A"
        self._cm_action = "N/A"
        self._cm_polygon = "N/A"
        self._loc_init: Optional[bool] = None
        self._loc_fixes: Optional[int] = None
        self._mission_state = (
            "WAITING (VOLATILE)"
            if "mission_state" in self._ros_cfg.subscriptions
            else "UNAVAILABLE"
        )
        self._latest_pose_map: Optional[Tuple[float, float, float]] = None
        self._latest_pose_odom: Optional[Tuple[float, float, float]] = None
        self._latest_scan_xy: Tuple[Tuple[float, float], ...] = ()
        self._latest_crater_xy: Tuple[Tuple[float, float], ...] = ()

        # CAC 2026 observation diagnostics (3D LiDAR cloud, depth, camera_info, /map)
        self._lidar_cloud_points: Optional[int] = None
        self._lidar_cloud_frame_id: str = ""
        self._lidar_cloud_stamp_sec: Optional[float] = None
        self._lidar_cloud_rate_hz: Optional[float] = None
        self._depth_encoding: str = ""
        self._depth_resolution: str = ""
        self._depth_rate_hz: Optional[float] = None
        self._camera_info_summary: str = ""
        self._map_summary: str = ""

        # CAC 2026 Phase 3 drive_arbiter & Gazebo CmdVelWatchdog status
        self._arbiter_active_source: str = "N/A"
        self._arbiter_watchdog_tripped: bool = False
        self._arbiter_command_age_ms: Optional[float] = None
        self._last_arbiter_status_ts: Optional[float] = None
        self._gz_watchdog_tripped: bool = False
        self._gz_watchdog_require_zero: bool = False
        self._last_gz_status_ts: Optional[float] = None

        self._arm_cmd_cache: Dict[str, float] = {}
        if isinstance(config.arm, SimFiveActuatorArmConfig):
            self._arm_cmd_cache = {k: spec.home_val for k, spec in config.arm.actuators.items()}
            self._arm_meas_cache: Dict[str, Optional[float]] = {k: None for k in self._arm_cmd_cache}
        elif isinstance(config.arm, SimThreeActuatorLoaderConfig):
            self._arm_meas_cache = {k: None for k in config.arm.actuators.keys()}
        else:
            self._arm_meas_cache = {}

        self._wheel_joint_map = build_wheel_joint_map(self._ros_cfg.wheel_joint_map)
        self._rates: Dict[str, _RateTracker] = {
            k: _RateTracker()
            for k in (
                "clock",
                "odom",
                "imu",
                "scan_raw",
                "scan_filt",
                "lidar_cloud",
                "camera",
                "depth",
                "joints",
                "loc",
            )
        }
        self._link_live = False

    # ------------------------------------------------- thread-safe enqueue API

    def wait_until_ready(self, timeout_sec: float = 5.0) -> Tuple[bool, str]:
        if not self._ready_event.wait(timeout=timeout_sec):
            return False, "Timed out initializing ROS 2 worker thread"
        if self._startup_error is not None:
            return False, self._startup_error
        return True, "ROS 2 worker initialized"

    def request_shutdown(self) -> None:
        self._stop_event.set()
        self._enqueue(("SHUTDOWN", None))

    def enqueue_drive(self, linear_mps: float, angular_rps: float) -> None:
        if self._read_only:
            return
        self._enqueue(("DRIVE", (float(linear_mps), float(angular_rps))))

    def enqueue_stop(self, reason: str) -> None:
        if self._read_only:
            return
        self._enqueue(("STOP", reason))

    def enqueue_arm(self, targets: Dict[str, float]) -> None:
        if self._read_only or not self._allow_actuators:
            return
        self._enqueue(("ARM", dict(targets)))

    def enqueue_select_teleop(self, on_done: Optional[Callable[[bool, str], None]] = None) -> None:
        if self._read_only or not self._arbiter_mode:
            if on_done is not None:
                on_done(False, "Arbiter teleop selection not available in this profile")
            return
        self._enqueue(("SELECT_TELEOP", on_done))

    def enqueue_select_none(self) -> None:
        if self._read_only or not self._arbiter_mode:
            return
        self._enqueue(("SELECT_NONE", None))

    def enqueue_select_mission(self, on_done: Optional[Callable[[bool, str], None]] = None) -> None:
        if self._read_only or not self._arbiter_mode or not self._mission_ctrl:
            if on_done is not None:
                on_done(False, "Arbiter mission selection not available in this profile")
            return
        self._enqueue(("SELECT_MISSION", on_done))

    def enqueue_mission_action(self, action: str) -> None:
        if self._read_only or not self._mission_ctrl:
            return
        self._enqueue(("MISSION_ACTION", str(action).strip().lower()))

    def _enqueue(self, item: Tuple[str, object]) -> None:
        try:
            self._outbound.put_nowait(item)
        except queue.Full:
            try:
                self._outbound.get_nowait()
                self._outbound.put_nowait(item)
            except queue.Empty:
                pass

    # ------------------------------------------------------------ QThread body

    def run(self) -> None:  # noqa: C901
        ctx = None
        executor = None
        tf_executor = None
        node = None
        tf_node = None
        tf_thread = None

        try:
            import rclpy
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import OccupancyGrid, Odometry
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.parameter import Parameter
            from rclpy.qos import (
                DurabilityPolicy,
                HistoryPolicy,
                QoSProfile,
                ReliabilityPolicy,
            )
            from rosgraph_msgs.msg import Clock
            from sensor_msgs.msg import (
                CameraInfo,
                Image,
                Imu,
                JointState,
                LaserScan,
                PointCloud2,
            )
            from std_msgs.msg import Empty, Float64, String
            from std_srvs.srv import Trigger
            from tf2_ros import Buffer, TransformException, TransformListener
        except Exception as exc:  # noqa: BLE001
            self._startup_error = f"ROS 2 Jazzy core imports failed: {exc}"
            self._logger.error("RosWorker", self._startup_error)
            self._ready_event.set()
            return

        rs = self._ros_cfg
        subs_cfg = rs.subscriptions
        srvs_cfg = rs.services

        # Optional Nav2 imports — strictly gated by enable_nav2_diagnostics
        GetState = None
        CollisionMonitorState = None
        if rs.enable_nav2_diagnostics:
            try:
                from lifecycle_msgs.srv import GetState as _GetState
                from nav2_msgs.msg import CollisionMonitorState as _CollisionMonitorState

                GetState = _GetState
                CollisionMonitorState = _CollisionMonitorState
            except ImportError as exc:
                self._logger.warn(
                    "RosWorker",
                    f"Nav2 diagnostics requested but optional packages unavailable ({exc}); continuing without Nav2 diagnostics.",
                )

        def _build_qos(spec: QosPolicySpec) -> QoSProfile:
            rel = (
                ReliabilityPolicy.BEST_EFFORT
                if spec.reliability == "best_effort"
                else ReliabilityPolicy.RELIABLE
            )
            dur = (
                DurabilityPolicy.TRANSIENT_LOCAL
                if spec.durability == "transient_local"
                else DurabilityPolicy.VOLATILE
            )
            return QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=spec.depth,
                reliability=rel,
                durability=dur,
            )

        def _qos_for(key: str) -> QoSProfile:
            return _build_qos(get_subscription_qos_spec(self._cfg.profile_name, key))

        try:
            ctx = Context()
            rclpy.init(args=[], context=ctx)

            # Configure use_sim_time=True for CAC 2026 profiles while keeping M2 behavior unchanged
            node_params = (
                [Parameter("use_sim_time", value=True)]
                if (self._cfg.profile_name in ("cac2026", "cac2026_manual", "cac2026_ops") and self._cfg.use_sim_time)
                else []
            )
            node = Node("movis_gcs_sim_node", context=ctx, parameter_overrides=node_params)

            # Separate TF node + executor thread prevents camera callbacks from delaying TF lookups
            tf_node = Node("movis_gcs_tf_node", context=ctx, parameter_overrides=node_params)
            tf_buffer = Buffer()
            _tf_listener = TransformListener(tf_buffer, tf_node)
            tf_executor = SingleThreadedExecutor(context=ctx)
            tf_executor.add_node(tf_node)

            def _spin_tf() -> None:
                while not self._stop_event.is_set() and ctx.ok():
                    try:
                        tf_executor.spin_once(timeout_sec=0.05)
                    except Exception:  # noqa: BLE001
                        break

            tf_thread = threading.Thread(target=_spin_tf, name="movis_gcs_tf", daemon=True)
            tf_thread.start()

            # Publishers & service clients:
            # - read_only_mode (cac2026): strictly ZERO command publishers / clients
            # - arbiter_mode (cac2026_manual): ONLY /teleop/cmd_vel publisher + drive_arbiter Trigger clients
            #   (ZERO actuator publishers, ZERO /mission/stop publisher, ZERO /cmd_vel publisher)
            # - M2 simulation: preserved unchanged
            drive_pub = None
            arm_pubs: Dict[str, object] = {}
            stop_pub = None
            stop_client = None
            select_teleop_client = None
            select_mission_client = None
            select_none_client = None
            arbiter_stop_client = None
            mission_clients: Dict[str, object] = {}
            if not self._read_only:
                drive_pub = node.create_publisher(Twist, rs.drive_cmd_topic, 10)
                if self._allow_actuators:
                    arm_pubs = {
                        j_name: node.create_publisher(Float64, topic, 10)
                        for j_name, topic in rs.arm_cmd_topics.items()
                    }
                if self._arbiter_mode:
                    select_teleop_client = node.create_client(
                        Trigger, srvs_cfg.get("select_teleop_service", "/drive_arbiter/select_teleop")
                    )
                    select_none_client = node.create_client(
                        Trigger, srvs_cfg.get("select_none_service", "/drive_arbiter/select_none")
                    )
                    arbiter_stop_client = node.create_client(
                        Trigger, srvs_cfg.get("arbiter_stop_service", "/drive_arbiter/stop")
                    )
                    if self._mission_ctrl:
                        select_mission_client = node.create_client(
                            Trigger, srvs_cfg.get("select_mission_service", "/drive_arbiter/select_mission")
                        )
                        for act_key, srv_key, default_srv in (
                            ("start", "mission_start_service", "/mission/start"),
                            ("pause", "mission_pause_service", "/mission/pause"),
                            ("resume", "mission_resume_service", "/mission/resume"),
                            ("abort", "mission_abort_service", "/mission/abort"),
                            ("stop", "mission_stop_service", "/mission/stop"),
                            ("reset", "mission_reset_service", "/mission/reset"),
                        ):
                            mission_clients[act_key] = node.create_client(
                                Trigger, srvs_cfg.get(srv_key, default_srv)
                            )
                else:
                    stop_pub = node.create_publisher(
                        Empty, srvs_cfg.get("mission_stop_topic", "/mission/stop"), 10
                    )
                    stop_client = node.create_client(
                        Trigger, srvs_cfg.get("mission_stop_service", "/mission/stop")
                    )

            bt_client = (
                node.create_client(
                    GetState, srvs_cfg.get("bt_navigator_state_service", "/bt_navigator/get_state")
                )
                if (rs.enable_nav2_diagnostics and GetState is not None)
                else None
            )
            bt_future = [None]

            # Power/Battery is absent in Gazebo simulations — explicitly mark UNAVAILABLE
            self._store.update_power(PowerTelemetry(status=DataStatus.UNAVAILABLE))
            self._store.update_sensor_health(
                SensorHealthEntry(
                    name="Power ADC",
                    status=DataStatus.UNAVAILABLE,
                    detail="Not published by Gazebo simulation",
                )
            )
            if "mission_state" in subs_cfg or "mission_status" in subs_cfg:
                self._store.update_mission(
                    MissionTelemetry(
                        state="WAITING (VOLATILE)",
                        note="Subscribed to /mission_state & /mission_status (event-only volatile topics)",
                        status=DataStatus.UNAVAILABLE,
                    )
                )
            else:
                self._store.update_mission(
                    MissionTelemetry(
                        state="UNAVAILABLE",
                        note="Not published by this simulator profile",
                        status=DataStatus.UNAVAILABLE,
                    )
                )

            cam_topic_label = subs_cfg.get("camera_image", "/camera/image")

            # ---- Callbacks ----
            def _touch(now: float) -> None:
                self._last_any_msg_ts = now
                if not self._link_live:
                    self._link_live = True
                    self._logger.info("RosWorker", "Live ROS 2 simulation telemetry detected.")
                    if self._on_connection_change:
                        self._on_connection_change(ConnectionState.CONNECTED)

            def on_clock(msg: Clock) -> None:
                now = time.monotonic()
                _touch(now)
                self._rates["clock"].mark(now)
                self._sim_time_sec = msg.clock.sec + msg.clock.nanosec * 1e-9

            def _handle_odom_msg(msg: Odometry, *, is_primary: bool) -> None:
                now = time.monotonic()
                _touch(now)
                if is_primary:
                    self._last_primary_odom_ts = now
                elif self._last_primary_odom_ts is not None and (now - self._last_primary_odom_ts) <= 1.5:
                    # Prefer primary /odometry/filtered when actively streaming
                    return

                self._rates["odom"].mark(now)
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                _, _, odom_yaw = quat_to_euler(q.x, q.y, q.z, q.w)
                self._latest_pose_odom = (p.x, p.y, odom_yaw)

                frame_used = msg.header.frame_id or rs.tf_odom_frame
                rx, ry, ryaw = p.x, p.y, odom_yaw
                try:
                    tf = tf_buffer.lookup_transform(
                        rs.tf_map_frame, rs.tf_base_frame, rclpy.time.Time()
                    )
                    t = tf.transform.translation
                    tq = tf.transform.rotation
                    _, _, map_yaw = quat_to_euler(tq.x, tq.y, tq.z, tq.w)
                    rx, ry, ryaw = t.x, t.y, map_yaw
                    self._latest_pose_map = (rx, ry, ryaw)
                    frame_used = rs.tf_map_frame
                except TransformException:
                    pass

                self._store.update_odometry(
                    OdometryTelemetry(
                        x_m=round(rx, 3),
                        y_m=round(ry, 3),
                        yaw_rad=round(ryaw, 4),
                        vx_mps=round(float(msg.twist.twist.linear.x), 3),
                        wz_rps=round(float(msg.twist.twist.angular.z), 3),
                        frame_id=frame_used,
                        stamp_sec=_stamp_to_sec(msg.header.stamp),
                        status=DataStatus.SIMULATION_LIVE,
                        timestamp=now,
                    )
                )

            def on_odom_primary(msg: Odometry) -> None:
                _handle_odom_msg(msg, is_primary=True)

            def on_odom_fallback(msg: Odometry) -> None:
                _handle_odom_msg(msg, is_primary=False)

            def on_imu(msg: Imu) -> None:
                now = time.monotonic()
                _touch(now)
                rate = self._rates["imu"].mark(now)
                q = msg.orientation
                roll_deg = pitch_deg = None
                if not (q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0):
                    r_rad, p_rad, _ = quat_to_euler(q.x, q.y, q.z, q.w)
                    roll_deg = round(math.degrees(r_rad), 2)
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
                        yaw_deg=None,  # Deliberately excluded per CAC no-compass rule
                        rate_hz=rate,
                        status=DataStatus.SIMULATION_LIVE,
                        timestamp=now,
                    )
                )
                self._store.update_sensor_health(
                    SensorHealthEntry(
                        name="IMU",
                        status=DataStatus.SIMULATION_LIVE,
                        rate_hz=rate,
                        detail="/imu live (6-DOF, yaw excluded per CAC rule)",
                        timestamp=now,
                    )
                )

            def on_scan_raw(_msg: LaserScan) -> None:
                now = time.monotonic()
                _touch(now)
                self._last_scan_raw_ts = now
                rate = self._rates["scan_raw"].mark(now)
                if rs.lidar_mode == "scan_2d":
                    if self._last_scan_filt_ts is None or (now - self._last_scan_filt_ts) > 1.5:
                        self._store.update_sensor_health(
                            SensorHealthEntry(
                                name="LiDAR",
                                status=DataStatus.SIMULATION_LIVE,
                                rate_hz=rate,
                                detail="/scan live; /scan_filtered awaiting localization",
                                timestamp=now,
                            )
                        )
                elif self._lidar_cloud_points is None:
                    self._store.update_sensor_health(
                        SensorHealthEntry(
                            name="LiDAR",
                            status=DataStatus.SIMULATION_LIVE,
                            rate_hz=rate,
                            detail="/scan live (tilted 2D — not projected onto flat 2D map)",
                            timestamp=now,
                        )
                    )

            def on_scan_filtered(msg: LaserScan) -> None:
                now = time.monotonic()
                _touch(now)
                self._last_scan_filt_ts = now
                rate = self._rates["scan_filt"].mark(now)
                pose = self._latest_pose_map or self._latest_pose_odom
                if pose is not None:
                    self._latest_scan_xy = scan_to_world_xy(
                        msg.ranges,
                        msg.angle_min,
                        msg.angle_increment,
                        msg.range_min,
                        msg.range_max,
                        pose[0],
                        pose[1],
                        pose[2],
                        stride=2,
                    )
                    self._store.update_map_overlays(self._latest_scan_xy, self._latest_crater_xy)
                self._store.update_sensor_health(
                    SensorHealthEntry(
                        name="LiDAR",
                        status=DataStatus.SIMULATION_LIVE,
                        rate_hz=rate,
                        detail="/scan_filtered active (walls & ground stripped)",
                        timestamp=now,
                    )
                )

            def on_lidar_points_3d(msg: PointCloud2) -> None:
                """Observe tilted 3D LiDAR diagnostics ONLY — NEVER project into flat 2D obstacle map."""
                now = time.monotonic()
                _touch(now)
                rate = self._rates["lidar_cloud"].mark(now)
                n_pts = int(msg.width) * int(msg.height)
                frame_id = str(msg.header.frame_id or "lidar_link")
                self._lidar_cloud_points = n_pts
                self._lidar_cloud_frame_id = frame_id
                self._lidar_cloud_stamp_sec = _stamp_to_sec(msg.header.stamp)
                self._lidar_cloud_rate_hz = rate
                self._store.update_sensor_health(
                    SensorHealthEntry(
                        name="LiDAR",
                        status=DataStatus.SIMULATION_LIVE,
                        rate_hz=rate,
                        detail=f"3D cloud: {n_pts} pts ({frame_id}) — 3D view pending",
                        timestamp=now,
                    )
                )

            def on_craters(msg: PointCloud2) -> None:
                now = time.monotonic()
                _touch(now)
                offsets = {f.name: f.offset for f in msg.fields}
                if "x" in offsets and "y" in offsets:
                    self._latest_crater_xy = parse_pointcloud2_xy(
                        bytes(msg.data),
                        msg.point_step,
                        msg.width,
                        msg.height,
                        offsets["x"],
                        offsets["y"],
                    )
                    self._store.update_map_overlays(self._latest_scan_xy, self._latest_crater_xy)

            def on_map(msg: OccupancyGrid) -> None:
                now = time.monotonic()
                _touch(now)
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
                    frame_id=str(msg.header.frame_id or rs.tf_map_frame),
                    stamp_sec=_stamp_to_sec(msg.header.stamp),
                    timestamp=now,
                    status=DataStatus.SIMULATION_LIVE,
                )
                if grid is not None:
                    self._store.update_occupancy_grid(grid)
                    self._map_summary = f"{grid.width}x{grid.height} @ {grid.resolution:.2f}m ({grid.frame_id})"

            def on_camera(msg: Image) -> None:
                now = time.monotonic()
                _touch(now)
                rate = self._rates["camera"].mark(now)
                min_period = 1.0 / max(1.0, rs.camera_max_fps)
                if (now - self._last_cam_publish_ts) >= min_period:
                    rgb = decode_image_to_rgb8(
                        bytes(msg.data), msg.width, msg.height, msg.encoding, msg.step
                    )
                    if rgb is not None:
                        self._last_cam_publish_ts = now
                        self._store.update_camera_frame(
                            CameraFrameData(
                                rgb_bytes=rgb,
                                width=msg.width,
                                height=msg.height,
                                encoding="rgb8",
                                fps=rate,
                                frame_id=msg.header.frame_id,
                                topic=cam_topic_label,
                                stamp_sec=_stamp_to_sec(msg.header.stamp),
                                status=DataStatus.SIMULATION_LIVE,
                                timestamp=now,
                            )
                        )
                self._store.update_sensor_health(
                    SensorHealthEntry(
                        name="Camera",
                        status=DataStatus.SIMULATION_LIVE,
                        rate_hz=rate,
                        detail=f"{cam_topic_label} ({msg.width}x{msg.height} {msg.encoding})",
                        timestamp=now,
                    )
                )

            def on_depth(msg: Image) -> None:
                now = time.monotonic()
                _touch(now)
                rate = self._rates["depth"].mark(now)
                min_period = 1.0 / max(1.0, rs.camera_max_fps)
                if (now - self._last_depth_ts) >= min_period:
                    stats = decode_depth_image_stats(
                        bytes(msg.data), msg.width, msg.height, msg.encoding, msg.step
                    )
                    if stats is not None:
                        self._last_depth_ts = now
                        self._depth_encoding = str(stats["encoding"])
                        self._depth_resolution = f"{stats['width']}x{stats['height']}"
                        self._depth_rate_hz = rate

            def on_camera_info(msg: CameraInfo) -> None:
                now = time.monotonic()
                _touch(now)
                parsed = parse_camera_info(
                    msg.width, msg.height, msg.k, msg.header.frame_id
                )
                self._camera_info_summary = str(parsed["summary"])

            def on_joints(msg: JointState) -> None:
                now = time.monotonic()
                _touch(now)
                rate = self._rates["joints"].mark(now)
                wheels = parse_wheel_feedback_from_joint_state(
                    msg.name,
                    msg.position,
                    msg.velocity,
                    now,
                    status=DataStatus.SIMULATION_LIVE,
                    joint_to_motor=self._wheel_joint_map,
                )
                if wheels:
                    self._store.update_wheel_feedback(wheels)
                    self._store.update_sensor_health(
                        SensorHealthEntry(
                            name="Encoders",
                            status=DataStatus.SIMULATION_LIVE,
                            rate_hz=rate,
                            detail="Wheel RPM from /joint_states (no raw encoder ticks in sim)",
                            timestamp=now,
                        )
                    )
                if isinstance(self._cfg.arm, SimFiveActuatorArmConfig):
                    self._arm_meas_cache = parse_arm_measured_from_joint_state(
                        msg.name, msg.position, self._cfg.arm.actuators.keys()
                    )
                    self._store.update_arm(
                        ArmTelemetry(
                            kind="sim_5dof",
                            commanded=dict(self._arm_cmd_cache),
                            measured=dict(self._arm_meas_cache),
                            has_feedback=True,
                            calibrated=True,
                            mechanisms_enabled=False,
                            interlock_status="Live /joint_states feedback (interlocks active)",
                            status=DataStatus.SIMULATION_LIVE,
                            timestamp=now,
                        )
                    )
                elif isinstance(self._cfg.arm, SimThreeActuatorLoaderConfig):
                    self._arm_meas_cache = parse_arm_measured_from_joint_state(
                        msg.name, msg.position, self._cfg.arm.actuators.keys()
                    )
                    self._store.update_arm(
                        ArmTelemetry(
                            kind="sim_3dof_loader",
                            commanded=dict(self._arm_cmd_cache) if self._allow_actuators else {},
                            measured=dict(self._arm_meas_cache),
                            has_feedback=True,
                            calibrated=True,
                            mechanisms_enabled=False,
                            interlock_status=(
                                "Live /joint_states feedback (ramped URDF position control)"
                                if self._allow_actuators
                                else "Read-only /joint_states feedback (actuators locked)"
                            ),
                            status=DataStatus.SIMULATION_LIVE,
                            timestamp=now,
                        )
                    )

            def on_loc_status(msg: String) -> None:
                now = time.monotonic()
                _touch(now)
                rate = self._rates["loc"].mark(now)
                d = parse_json_safe(msg.data)
                self._loc_init = bool(d.get("initialized", False))
                self._loc_fixes = int(d.get("fixes", 0) or 0)
                age = d.get("last_fix_age_sec")
                detail = (
                    f"FIXED ({self._loc_fixes} fixes, age {age}s)"
                    if self._loc_init
                    else "SEARCHING (0 fixes — move/face start markers)"
                )
                self._store.update_sensor_health(
                    SensorHealthEntry(
                        name="Localization",
                        status=DataStatus.SIMULATION_LIVE,
                        rate_hz=rate,
                        detail=detail,
                        timestamp=now,
                    )
                )

            def on_mission_state(msg: String) -> None:
                now = time.monotonic()
                _touch(now)
                self._mission_state = msg.data.strip() or "UNKNOWN"
                if self._on_mission_state:
                    self._on_mission_state(self._mission_state)

            def on_mission_status(msg: String) -> None:
                now = time.monotonic()
                _touch(now)
                d = parse_json_safe(msg.data)
                state = str(d.get("state", self._mission_state))
                self._mission_state = state
                if self._on_mission_state:
                    self._on_mission_state(state)
                summary = d.get("summary") if isinstance(d.get("summary"), dict) else {}
                mat = summary.get("material") if isinstance(summary.get("material"), dict) else {}
                self._store.update_mission(
                    MissionTelemetry(
                        state=state,
                        cycles_ok=summary.get("cycles_ok"),
                        cycles_started=summary.get("cycles_started"),
                        elapsed_sec=summary.get("run_time_sec"),
                        budget_sec=float(summary.get("time_budget_sec", 600.0)),
                        bucket_l=mat.get("in_bucket_l"),
                        container_l=mat.get("in_container_l"),
                        berm_target_l=mat.get("deposited_in_target_l"),
                        note=str(d.get("note", "Simulated accounting estimate")),
                        status=DataStatus.SIMULATION_LIVE,
                        timestamp=now,
                    )
                )

            def on_cm_state(msg: object) -> None:
                now = time.monotonic()
                _touch(now)
                action_type = int(getattr(msg, "action_type", 0))
                polygon_name = getattr(msg, "polygon_name", "none") or "none"
                self._cm_action = COLLISION_MONITOR_ACTIONS.get(action_type, f"CODE {action_type}")
                self._cm_polygon = str(polygon_name)

            def on_arbiter_status(msg: String) -> None:
                now = time.monotonic()
                _touch(now)
                d = parse_json_safe(msg.data)
                if not d:
                    if self._on_arbiter_status:
                        self._on_arbiter_status(msg.data)
                    return
                self._last_arbiter_status_ts = now
                self._arbiter_active_source = str(d.get("active_source", "unknown")).strip().lower()
                self._arbiter_watchdog_tripped = bool(d.get("watchdog_tripped", False))
                age = d.get("command_age_ms")
                self._arbiter_command_age_ms = (
                    round(float(age), 1)
                    if isinstance(age, (int, float)) and not isinstance(age, bool) and math.isfinite(age)
                    else None
                )
                if self._on_arbiter_status:
                    self._on_arbiter_status(d)

            def on_gz_watchdog_status(msg: String) -> None:
                now = time.monotonic()
                _touch(now)
                d = parse_json_safe(msg.data)
                if not d:
                    if self._on_gz_watchdog_status:
                        self._on_gz_watchdog_status(msg.data)
                    return
                self._last_gz_status_ts = now
                self._gz_watchdog_tripped = bool(d.get("watchdog_tripped", False))
                self._gz_watchdog_require_zero = bool(d.get("require_zero_reset", False))
                if self._on_gz_watchdog_status:
                    self._on_gz_watchdog_status(d)

            def on_mission_status_v4(msg: String) -> None:
                now = time.monotonic()
                _touch(now)
                d = parse_json_safe(msg.data)
                if not d:
                    return
                if self._on_mission_status_json:
                    self._on_mission_status_json(d)

            # ---- Subscriptions (strictly profile-driven; NEVER subscribes to /ground_truth/pose) ----
            if "clock" in subs_cfg:
                node.create_subscription(Clock, subs_cfg["clock"], on_clock, _qos_for("clock"))
            if "odom_filtered" in subs_cfg:
                node.create_subscription(
                    Odometry, subs_cfg["odom_filtered"], on_odom_primary, _qos_for("odom_filtered")
                )
            if rs.odom_fallback_topic:
                node.create_subscription(
                    Odometry, rs.odom_fallback_topic, on_odom_fallback, _qos_for("odom_fallback")
                )
            if "imu" in subs_cfg:
                node.create_subscription(Imu, subs_cfg["imu"], on_imu, _qos_for("imu"))
            if "scan_raw" in subs_cfg:
                node.create_subscription(LaserScan, subs_cfg["scan_raw"], on_scan_raw, _qos_for("scan_raw"))
            if rs.lidar_mode == "scan_2d" and "scan_filtered" in subs_cfg:
                node.create_subscription(
                    LaserScan, subs_cfg["scan_filtered"], on_scan_filtered, _qos_for("scan_filtered")
                )
            if rs.lidar_mode == "cloud_3d" and "lidar_points" in subs_cfg:
                node.create_subscription(
                    PointCloud2, subs_cfg["lidar_points"], on_lidar_points_3d, _qos_for("lidar_points")
                )
            if "crater_cells" in subs_cfg:
                node.create_subscription(
                    PointCloud2, subs_cfg["crater_cells"], on_craters, _qos_for("crater_cells")
                )
            if rs.map_topic:
                node.create_subscription(OccupancyGrid, rs.map_topic, on_map, _qos_for("map"))
            if "camera_image" in subs_cfg:
                node.create_subscription(
                    Image, subs_cfg["camera_image"], on_camera, _qos_for("camera_image")
                )
            if rs.depth_image_topic:
                node.create_subscription(
                    Image, rs.depth_image_topic, on_depth, _qos_for("depth_image")
                )
            if rs.camera_info_topic:
                node.create_subscription(
                    CameraInfo, rs.camera_info_topic, on_camera_info, _qos_for("camera_info")
                )
            if "joint_states" in subs_cfg:
                node.create_subscription(
                    JointState, subs_cfg["joint_states"], on_joints, _qos_for("joint_states")
                )
            if "localization_status" in subs_cfg:
                node.create_subscription(
                    String, subs_cfg["localization_status"], on_loc_status, _qos_for("localization_status")
                )
            if "mission_state" in subs_cfg:
                node.create_subscription(
                    String, subs_cfg["mission_state"], on_mission_state, _qos_for("mission_state")
                )
            if "mission_status" in subs_cfg:
                node.create_subscription(
                    String, subs_cfg["mission_status"], on_mission_status, _qos_for("mission_status")
                )
            if (
                rs.enable_nav2_diagnostics
                and CollisionMonitorState is not None
                and "collision_monitor_state" in subs_cfg
            ):
                node.create_subscription(
                    CollisionMonitorState,
                    subs_cfg["collision_monitor_state"],
                    on_cm_state,
                    _qos_for("collision_monitor_state"),
                )
            if rs.arbiter_status_topic:
                node.create_subscription(
                    String,
                    rs.arbiter_status_topic,
                    on_arbiter_status,
                    _qos_for("arbiter_status"),
                )
            if rs.gz_watchdog_status_topic:
                node.create_subscription(
                    String,
                    rs.gz_watchdog_status_topic,
                    on_gz_watchdog_status,
                    _qos_for("gz_watchdog_status"),
                )
            if rs.mission_status_topic:
                node.create_subscription(
                    String,
                    rs.mission_status_topic,
                    on_mission_status_v4,
                    _qos_for("mission_status"),
                )

            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            self._ready_event.set()
            if self._read_only:
                self._logger.info(
                    "RosWorker",
                    f"ROS 2 read-only worker started for profile '{self._cfg.profile_name}' "
                    f"(use_sim_time={bool(node_params)}, publishers=0).",
                )
            elif self._arbiter_mode:
                self._logger.info(
                    "RosWorker",
                    f"ROS 2 CAC manual worker started (drive topic: {rs.drive_cmd_topic} -> drive_arbiter -> gz_watchdog; actuators=0).",
                )
            else:
                self._logger.info(
                    "RosWorker",
                    f"ROS 2 worker started (drive topic: {rs.drive_cmd_topic} -> velocity_smoother -> collision_monitor).",
                )

            last_diag_ts = 0.0
            last_bt_poll_ts = 0.0
            pending_select_future = [None]
            pending_select_cb: list[Optional[Callable[[bool, str], None]]] = [None]
            pending_select_deadline = [0.0]
            pending_select_is_teleop = [True]

            def _publish_zero_burst(count: int = 5) -> None:
                if drive_pub is None:
                    return
                z = Twist()
                for _ in range(count):
                    try:
                        drive_pub.publish(z)
                    except Exception:  # noqa: BLE001
                        break

            # ---- Main Worker Loop ----
            while not self._stop_event.is_set() and ctx.ok():
                executor.spin_once(timeout_sec=0.02)

                # Resolve pending /drive_arbiter/select_teleop future
                if pending_select_future[0] is not None:
                    fut = pending_select_future[0]
                    if fut.done():
                        cb = pending_select_cb[0]
                        pending_select_future[0] = None
                        pending_select_cb[0] = None
                        try:
                            res = fut.result()
                            ok_sel = bool(getattr(res, "success", False))
                            msg_sel = str(getattr(res, "message", ""))
                        except Exception as exc:  # noqa: BLE001
                            ok_sel = False
                            msg_sel = f"Service error: {exc}"
                        if ok_sel and pending_select_is_teleop[0] and drive_pub is not None:
                            try:
                                drive_pub.publish(Twist())
                            except Exception:  # noqa: BLE001
                                pass
                        if cb is not None:
                            cb(ok_sel, msg_sel)
                    elif time.monotonic() > pending_select_deadline[0]:
                        cb = pending_select_cb[0]
                        pending_select_future[0] = None
                        pending_select_cb[0] = None
                        if cb is not None:
                            cb(False, "Timed out waiting for drive_arbiter selection service")

                # Drain outbound commands cleanly inside ROS thread (no-op in read-only mode except SHUTDOWN)
                while True:
                    try:
                        kind, payload = self._outbound.get_nowait()
                    except queue.Empty:
                        break
                    if kind == "SHUTDOWN":
                        if drive_pub is not None:
                            _publish_zero_burst(5 if self._arbiter_mode else 1)
                        if self._mission_ctrl and "stop" in mission_clients:
                            mc_stop = mission_clients["stop"]
                            if mc_stop.service_is_ready():
                                mc_stop.call_async(Trigger.Request())
                        if self._arbiter_mode and arbiter_stop_client is not None and arbiter_stop_client.service_is_ready():
                            stop_fut = arbiter_stop_client.call_async(Trigger.Request())
                            deadline = time.monotonic() + 0.3
                            while not stop_fut.done() and time.monotonic() < deadline and ctx.ok():
                                executor.spin_once(timeout_sec=0.02)
                        break
                    if self._read_only:
                        continue
                    if kind == "DRIVE" and drive_pub is not None:
                        lin, ang = payload  # type: ignore[misc]
                        tw = Twist()
                        tw.linear.x = float(lin)
                        tw.angular.z = float(ang)
                        drive_pub.publish(tw)
                    elif kind == "STOP":
                        if drive_pub is not None:
                            _publish_zero_burst(5 if self._arbiter_mode else 1)
                        if self._arbiter_mode:
                            if self._mission_ctrl and "stop" in mission_clients:
                                mc_stop = mission_clients["stop"]
                                if mc_stop.service_is_ready():
                                    mc_stop.call_async(Trigger.Request())
                            if arbiter_stop_client is not None and arbiter_stop_client.service_is_ready():
                                arbiter_stop_client.call_async(Trigger.Request())
                        else:
                            if stop_pub is not None:
                                stop_pub.publish(Empty())
                            if stop_client is not None and stop_client.service_is_ready():
                                stop_client.call_async(Trigger.Request())
                    elif kind == "SELECT_TELEOP" and self._arbiter_mode:
                        cb = payload if callable(payload) else None
                        if select_teleop_client is not None and select_teleop_client.service_is_ready():
                            _publish_zero_burst(2)
                            pending_select_is_teleop[0] = True
                            pending_select_future[0] = select_teleop_client.call_async(Trigger.Request())
                            pending_select_cb[0] = cb
                            pending_select_deadline[0] = time.monotonic() + 2.0
                        else:
                            if cb is not None:
                                cb(False, "/drive_arbiter/select_teleop service unavailable")
                    elif kind == "SELECT_MISSION" and self._arbiter_mode and self._mission_ctrl:
                        cb = payload if callable(payload) else None
                        if select_mission_client is not None and select_mission_client.service_is_ready():
                            pending_select_is_teleop[0] = False
                            pending_select_future[0] = select_mission_client.call_async(Trigger.Request())
                            pending_select_cb[0] = cb
                            pending_select_deadline[0] = time.monotonic() + 2.0
                        else:
                            if cb is not None:
                                cb(False, "/drive_arbiter/select_mission service unavailable")
                    elif kind == "SELECT_NONE" and self._arbiter_mode:
                        _publish_zero_burst(5)
                        if select_none_client is not None and select_none_client.service_is_ready():
                            select_none_client.call_async(Trigger.Request())
                    elif kind == "MISSION_ACTION" and self._mission_ctrl:
                        act = str(payload)
                        cli = mission_clients.get(act)
                        if cli is not None and cli.service_is_ready():
                            cli.call_async(Trigger.Request())
                    elif kind == "ARM" and self._allow_actuators:
                        for j_name, val in payload.items():  # type: ignore[union-attr]
                            if j_name in arm_pubs:
                                arm_pubs[j_name].publish(Float64(data=float(val)))
                                self._arm_cmd_cache[j_name] = float(val)

                now = time.monotonic()

                # Poll bt_navigator lifecycle state every 2 s ONLY when Nav2 diagnostics enabled
                if bt_client is not None:
                    if bt_future[0] is not None and bt_future[0].done():
                        try:
                            res = bt_future[0].result()
                            self._bt_state_str = LIFECYCLE_STATES.get(
                                res.current_state.id, f"ID {res.current_state.id}"
                            )
                        except Exception:  # noqa: BLE001
                            self._bt_state_str = "UNAVAILABLE"
                        bt_future[0] = None
                    elif (now - last_bt_poll_ts) >= 2.0:
                        last_bt_poll_ts = now
                        if bt_client.service_is_ready():
                            bt_future[0] = bt_client.call_async(GetState.Request())
                        else:
                            self._bt_state_str = "UNAVAILABLE"

                # Periodic liveness & ROS diagnostics refresh (2 Hz)
                if (now - last_diag_ts) >= 0.5:
                    last_diag_ts = now
                    timeout = max(2.0, self._cfg.safety.link_timeout_sec)
                    if (
                        self._link_live
                        and self._last_any_msg_ts is not None
                        and (now - self._last_any_msg_ts) > timeout
                    ):
                        self._link_live = False
                        if drive_pub is not None:
                            drive_pub.publish(Twist())
                        self._logger.error(
                            "RosWorker", "ROS 2 simulation telemetry timed out — CONNECTION LOST."
                        )
                        if self._on_connection_change:
                            self._on_connection_change(ConnectionState.LOST)

                    scan_filt_ok = (
                        self._last_scan_filt_ts is not None
                        and (now - self._last_scan_filt_ts) <= 2.0
                    )
                    scan_raw_ok = (
                        self._last_scan_raw_ts is not None
                        and (now - self._last_scan_raw_ts) <= 2.0
                    )
                    advisory = ""
                    if rs.enable_nav2_diagnostics and "scan_filtered" in subs_cfg:
                        if self._link_live and scan_raw_ok and not scan_filt_ok:
                            advisory = (
                                "Collision Monitor awaiting /scan_filtered (localization not yet initialized; "
                                "drive commands via /cmd_vel_nav will be held until markers localize)."
                            )
                        elif self._mission_state == "FAILED":
                            advisory = (
                                "mission_state_machine is in FAILED state (publishes zero /cmd_vel at 10 Hz in cac_sim)."
                            )
                    elif self._read_only:
                        advisory = "Phase 2A read-only observation mode: drive and actuator publishing disabled."
                    elif self._arbiter_mode:
                        if self._gz_watchdog_tripped or self._gz_watchdog_require_zero:
                            advisory = "Gazebo 400 ms CmdVelWatchdog tripped — motion inhibited until zero reset."
                        elif self._arbiter_watchdog_tripped:
                            advisory = "Drive arbiter 300 ms watchdog tripped — explicit MANUAL re-selection required."
                        else:
                            advisory = "Phase 3 safe manual mode: /teleop/cmd_vel -> drive_arbiter -> Gazebo watchdog (actuators & autonomy disabled)."

                    arbiter_fresh = (
                        self._last_arbiter_status_ts is not None
                        and (now - self._last_arbiter_status_ts) <= 2.0
                    )
                    gz_fresh = (
                        self._last_gz_status_ts is not None
                        and (now - self._last_gz_status_ts) <= 2.0
                    )
                    arbiter_ok = arbiter_fresh and not self._arbiter_watchdog_tripped
                    gz_ok = (not gz_fresh) or (
                        not self._gz_watchdog_tripped and not self._gz_watchdog_require_zero
                    )

                    self._store.update_ros_diagnostics(
                        RosDiagnosticsTelemetry(
                            sim_time_sec=None
                            if self._sim_time_sec is None
                            else round(self._sim_time_sec, 1),
                            bt_navigator_state=self._bt_state_str,
                            collision_monitor_action=self._cm_action,
                            collision_monitor_polygon=self._cm_polygon,
                            localization_initialized=self._loc_init,
                            localization_fixes=self._loc_fixes,
                            scan_filtered_active=scan_filt_ok,
                            drive_topic="DISABLED (READ-ONLY)" if self._read_only else rs.drive_cmd_topic,
                            advisory=advisory,
                            read_only_mode=self._read_only,
                            lidar_mode=rs.lidar_mode,
                            lidar_cloud_points=self._lidar_cloud_points,
                            lidar_cloud_frame_id=self._lidar_cloud_frame_id,
                            lidar_cloud_stamp_sec=self._lidar_cloud_stamp_sec,
                            lidar_cloud_rate_hz=self._lidar_cloud_rate_hz,
                            depth_encoding=self._depth_encoding,
                            depth_resolution=self._depth_resolution,
                            depth_rate_hz=self._depth_rate_hz,
                            camera_info_summary=self._camera_info_summary,
                            map_summary=self._map_summary,
                            arbiter_mode=self._arbiter_mode,
                            arbiter_active_source=(
                                self._arbiter_active_source if arbiter_fresh else "OFFLINE"
                            )
                            if self._arbiter_mode
                            else "N/A",
                            arbiter_watchdog_tripped=self._arbiter_watchdog_tripped,
                            arbiter_command_age_ms=self._arbiter_command_age_ms if arbiter_fresh else None,
                            arbiter_status_ok=arbiter_ok,
                            gz_watchdog_tripped=self._gz_watchdog_tripped,
                            gz_watchdog_require_zero=self._gz_watchdog_require_zero,
                            gz_watchdog_ok=gz_ok,
                            status=DataStatus.SIMULATION_LIVE if self._link_live else DataStatus.UNAVAILABLE,
                            timestamp=now if self._link_live else None,
                        )
                    )
                    self._store.update_link(
                        LinkTelemetry(
                            connection_state=ConnectionState.CONNECTED
                            if self._link_live
                            else ConnectionState.CONNECTING,
                            transport_name="RosTransport (ROS 2 Jazzy Sim)",
                            is_mock=False,
                            rtt_ms=None,
                            watchdog_ok=(
                                self._link_live and arbiter_ok and gz_ok
                                if self._arbiter_mode
                                else self._link_live
                            ),
                            rc_override=False,
                            rc_ch5=None,
                            mcu_mode=(
                                "READ-ONLY"
                                if self._read_only
                                else f"ARBITER:{self._arbiter_active_source.upper()}"
                                if self._arbiter_mode
                                else f"NAV2:{self._bt_state_str}"
                            ),
                            status=DataStatus.SIMULATION_LIVE if self._link_live else DataStatus.UNAVAILABLE,
                            timestamp=now if self._link_live else None,
                        )
                    )

            # Final safety zero + arbiter STOP before teardown (ONLY if drive publisher exists)
            if drive_pub is not None:
                try:
                    _publish_zero_burst(5 if self._arbiter_mode else 1)
                    if (
                        self._arbiter_mode
                        and arbiter_stop_client is not None
                        and arbiter_stop_client.service_is_ready()
                        and ctx.ok()
                    ):
                        stop_fut = arbiter_stop_client.call_async(Trigger.Request())
                        deadline = time.monotonic() + 0.25
                        while not stop_fut.done() and time.monotonic() < deadline and ctx.ok():
                            executor.spin_once(timeout_sec=0.02)
                except Exception:  # noqa: BLE001
                    pass

        except Exception as exc:  # noqa: BLE001
            self._startup_error = f"ROS 2 worker error: {exc}"
            self._logger.error("RosWorker", self._startup_error)
            self._ready_event.set()
        finally:
            self._stop_event.set()
            if tf_thread is not None and tf_thread.is_alive():
                tf_thread.join(timeout=1.0)
            if executor is not None:
                try:
                    executor.shutdown(timeout_sec=0.5)
                except Exception:  # noqa: BLE001
                    pass
            if tf_executor is not None:
                try:
                    tf_executor.shutdown(timeout_sec=0.5)
                except Exception:  # noqa: BLE001
                    pass
            for n in (node, tf_node):
                if n is not None:
                    try:
                        n.destroy_node()
                    except Exception:  # noqa: BLE001
                        pass
            if ctx is not None:
                try:
                    ctx.try_shutdown()
                except Exception:  # noqa: BLE001
                    pass
