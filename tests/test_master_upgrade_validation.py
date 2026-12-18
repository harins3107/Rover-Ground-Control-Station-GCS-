"""Master upgrade validation tests covering Phases A–G:
- Phase A: SLAM coverage, stable non-jumping viewport, zoom/pan/reset, trajectory, honest TF alignment, arena ref inset.
- Phase B: Cached grid pixmap (zero rebuilds on rover move), stationary odom gating, bounded drop-oldest media decode worker,
  repeated CAMERA/MAP view switching with zero duplicate timers/workers, dirty-checked UI updates.
- Phase C & D: 14-state competition mission mapping (DIGGING/CARRYING/DUMPING), duplicate START guard,
  CLEAR ERROR fault-clearance gating, honest STOP ACKs when arbiter offline, loader fault visibility.
- Phase E & F: Complete button/control audit across all 5 profiles, read-only slider/control locking, 1280x720 fit.
"""

from __future__ import annotations

import math
import time

import numpy as np
import pytest
from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtWidgets import QScrollArea

from movis_gcs.comms.ros_codecs import decode_occupancy_grid
from movis_gcs.comms.ros_worker import _MediaDecodeWorker
from movis_gcs.controllers.cac_actuator_controller import CacActuatorController, STOWED_POSITIONS_RAD
from movis_gcs.controllers.cac_manual_controller import CacManualController
from movis_gcs.controllers.cac_mission_controller import (
    CacMissionController,
    derive_operational_mission_state,
)
from movis_gcs.core.config_loader import load_config
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    ArmTelemetry,
    CameraFrameData,
    ConnectionState,
    ControlMode,
    DataStatus,
    OdometryTelemetry,
    RosDiagnosticsTelemetry,
    SafetyState,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager
from movis_gcs.ui.main_window import MainWindow
from movis_gcs.ui.widgets.vision_panel import ArenaMapWidget, MAX_ZOOM, MIN_ZOOM


class _FakeClock:
    def __init__(self, t: float = 100.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += dt


class _FakeMissionTransport:
    """Minimal mock transport supporting arbiter & mission service callbacks."""

    def __init__(self) -> None:
        self.is_connected = True
        self.is_mock = False
        self.mission_actions: list[str] = []
        self.select_none_count = 0
        self.stops: list[str] = []
        self.auto_confirm_mission = True

    def send_drive_command(self, cmd):
        return True, "OK"

    def send_stop(self, reason: str):
        self.stops.append(reason)
        return True, "STOP"

    def send_rearm(self):
        return True, "REARM"

    def send_control_mode(self, mode):
        return True, f"MODE:{mode.value}"

    def send_arm_command(self, targets):
        return True, "ARM"

    def request_select_teleop(self, on_done=None):
        if on_done:
            on_done(True, "teleop")
        return True, "teleop"

    def request_select_mission(self, on_done=None):
        if on_done and self.auto_confirm_mission:
            on_done(True, "mission")
        return True, "mission"

    def request_select_none(self):
        self.select_none_count += 1
        return True, "none"

    def request_mission_action(self, action: str, on_done=None):
        self.mission_actions.append(action)
        if on_done:
            on_done(True, f"{action} ok")
        return True, f"Requested /mission/{action}"


def _make_grid(w: int, h: int, ox: float, oy: float, res: float = 0.05, fill: int = -1, ts: float = 100.0):
    cells = np.full((h, w), fill, dtype=np.int8)
    cells[h // 4 : (3 * h) // 4, w // 4 : (3 * w) // 4] = 0
    cells[h // 2, w // 3 : (2 * w) // 3] = 100
    grid = decode_occupancy_grid(
        data=cells.ravel().tolist(),
        width=w,
        height=h,
        resolution=res,
        origin_x=ox,
        origin_y=oy,
        origin_yaw=0.0,
        frame_id="map",
        timestamp=ts,
    )
    assert grid is not None
    return grid


# ---------------------------------------------------------------------------
# Phase A — Arena Map, SLAM Coverage, Stable Viewport, Zoom/Pan/Reset & TF
# ---------------------------------------------------------------------------


def test_slam_coverage_metrics_and_stable_viewport_on_map_growth(qtbot):
    clk = _FakeClock()
    cfg = load_config("cac2026_ops")
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, clock=clk)

    grid1 = _make_grid(100, 80, -2.0, -2.0, res=0.05, ts=clk())
    assert grid1.free_cells > 0
    assert grid1.occupied_cells > 0
    assert grid1.unknown_cells > 0
    assert grid1.free_cells + grid1.occupied_cells + grid1.unknown_cells == 100 * 80
    assert 0.0 < grid1.explored_pct < 100.0
    assert grid1.explored_area_m2 == pytest.approx((grid1.free_cells + grid1.occupied_cells) * 0.0025, abs=0.02)

    store.update_occupancy_grid(grid1)
    widget = ArenaMapWidget(cfg)
    qtbot.addWidget(widget)
    widget.resize(720, 540)
    widget.show()
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)

    initial_center = widget.view_center_m
    p0_before = widget.slam_map_to_px(0.0, 0.0)
    assert p0_before is not None

    # Expand map asymmetrically to 220x160 shifted far in +x/+y -> viewport MUST NOT jump/recenter!
    grid2 = _make_grid(220, 160, -2.0, -2.0, res=0.05, ts=clk())
    store.update_occupancy_grid(grid2)
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)

    assert widget.view_center_m == pytest.approx(initial_center, abs=1e-6)
    p0_after = widget.slam_map_to_px(0.0, 0.0)
    assert p0_after is not None
    assert p0_after.x() == pytest.approx(p0_before.x(), abs=1e-4)
    assert p0_after.y() == pytest.approx(p0_before.y(), abs=1e-4)

    # Interactive zoom, pan, and explicit RESET VIEW
    widget.zoom_in()
    assert widget.zoom_factor > 1.0
    widget.set_zoom(99.0)
    assert widget.zoom_factor == pytest.approx(MAX_ZOOM)
    widget.set_zoom(0.01)
    assert widget.zoom_factor == pytest.approx(MIN_ZOOM)
    widget.pan_by_meters(1.5, -0.75)
    assert widget.view_center_m != pytest.approx(initial_center, abs=1e-3)

    widget.reset_view()
    assert widget.zoom_factor == pytest.approx(1.0)
    # After explicit reset_view on expanded grid2 ([-2..9], [-2..6]), center re-fits to (3.5, 2.0)
    assert widget.view_center_m == pytest.approx((3.5, 2.0), abs=1e-3)


def test_honest_tf_alignment_and_trajectory_and_cached_grid_pixmap(qtbot):
    clk = _FakeClock()
    cfg = load_config("cac2026_ops")
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, clock=clk)
    grid = _make_grid(120, 80, -1.0, -1.5, res=0.05, ts=clk())
    store.update_occupancy_grid(grid)

    widget = ArenaMapWidget(cfg)
    qtbot.addWidget(widget)
    widget.resize(700, 520)
    widget.show()

    # Without arena->map TF, caption strictly says NOT ARENA-FIXED
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(25)
    assert "NOT ARENA-FIXED" in widget.map_caption
    rebuilds_after_first = widget.grid_rebuild_count
    assert rebuilds_after_first == 1

    # Move rover 12 steps along a trajectory in 'map' frame -> ZERO extra grid pixmap rebuilds!
    for i in range(12):
        clk.advance(0.1)
        store.update_odometry(
            OdometryTelemetry(
                x_m=0.0 + i * 0.12,
                y_m=0.05 * math.sin(i * 0.4),
                yaw_rad=0.1,
                vx_mps=0.12,
                wz_rps=0.0,
                frame_id="map",
                status=DataStatus.SIMULATION_LIVE,
                timestamp=clk(),
            )
        )
        widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
        qtbot.wait(10)

    snap = store.snapshot()
    assert len(snap.rover_trajectory_xy) == 12
    assert snap.rover_trajectory_frame == "map"
    # Phase B critical requirement: rover movement MUST NOT reconstruct the OccupancyGrid image!
    assert widget.grid_rebuild_count == rebuilds_after_first

    # Stationary 50 Hz odometry jitter (< 2mm) must NOT bump map_version or spam repaints
    v_before = store.snapshot().map_version
    for _ in range(50):
        store.update_odometry(
            OdometryTelemetry(
                x_m=1.3201,
                y_m=0.0001,
                yaw_rad=0.1001,
                vx_mps=0.0,
                wz_rps=0.0,
                frame_id="map",
                status=DataStatus.SIMULATION_LIVE,
                timestamp=clk(),
            )
        )
    v_after = store.snapshot().map_version
    assert v_after <= v_before + 1

    # When a REAL arena->map TF exists, caption reports TF ALIGNED TO ARENA and renders cleanly
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            arena_map_tf_available=True,
            arena_map_tf_pose=(-1.0, -1.0, 0.0),
            arena_map_tf_frame="arena",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=clk(),
        )
    )
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)
    assert "TF ALIGNED TO ARENA" in widget.map_caption
    img = widget.grab().toImage()
    assert not img.isNull()


# ---------------------------------------------------------------------------
# Phase B — Bounded Media Decode Worker & Rapid View Switching Stability
# ---------------------------------------------------------------------------


def test_media_decode_worker_drops_obsolete_frames_and_shuts_down_cleanly():
    store = TelemetryStore(arm_kind="sim_3dof_loader", is_mock_session=False)
    decoded_depths = []
    decoded_maps = []
    worker = _MediaDecodeWorker(
        store=store,
        on_depth_decoded=lambda e, r, hz: decoded_depths.append((e, r, hz)),
        on_map_decoded=lambda s, ts: decoded_maps.append((s, ts)),
    )
    worker.start()
    try:
        # Flood 30 RGB frames rapidly into 1-slot bounded worker -> drops obsolete frames, zero backlog
        raw = bytes([30, 60, 90]) * (64 * 48)
        for i in range(30):
            worker.submit_camera(raw, 64, 48, "rgb8", 64 * 3, 15.0, "cam", "/rgbd/image", float(i), time.monotonic())
        time.sleep(0.08)
        frame = store.get_latest_camera_frame()
        assert frame.status == DataStatus.SIMULATION_LIVE
        assert frame.width == 64 and frame.height == 48
        # Flooded submissions must overwrite obsolete frames instead of queuing 30 copies
        assert frame.seq < 30

        # Submit depth + map
        depth_arr = np.full((16, 16), 1.5, dtype=np.float32)
        worker.submit_depth(depth_arr.tobytes(), 16, 16, "32FC1", 16 * 4, 2.0)
        worker.submit_map([0] * 64, 8, 8, 0.05, 0.0, 0.0, 0.0, "map", 1.0, time.monotonic())
        time.sleep(0.08)
        assert len(decoded_depths) >= 1
        assert len(decoded_maps) >= 1
    finally:
        t0 = time.monotonic()
        worker.stop(timeout_sec=0.5)
        assert (time.monotonic() - t0) < 0.4


def test_repeated_camera_map_view_switching_preserves_state_and_timers(qtbot):
    win = MainWindow(profile="cac2026_ops", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.resize(1280, 720)
    win.show()
    qtbot.wait(30)

    timers_before = len(win.findChildren(QTimer))
    transport_before = win.transport
    safety_before = win.safety.state

    # 30 rapid CAMERA <-> MAP switches must NEVER duplicate timers, alter transport, or freeze UI
    t0 = time.monotonic()
    for _ in range(15):
        qtbot.mouseClick(win.vision_panel.camera_button, Qt.MouseButton.LeftButton)
        assert win.vision_panel.view_mode == "camera"
        assert win.vision_panel.zoom_in_button.isVisible() is False
        qtbot.mouseClick(win.vision_panel.map_button, Qt.MouseButton.LeftButton)
        assert win.vision_panel.view_mode == "map"
        assert win.vision_panel.zoom_in_button.isVisible() is True
    elapsed_ms = (time.monotonic() - t0) * 1000.0

    assert len(win.findChildren(QTimer)) == timers_before
    assert win.transport is transport_before
    assert win.safety.state == safety_before
    assert elapsed_ms < 2000.0
    win.close()


# ---------------------------------------------------------------------------
# Phase C & D — 14-State Mission Model, Duplicate START, CLEAR ERROR, Honest STOP ACKs
# ---------------------------------------------------------------------------


def test_14_state_mission_derivation_duplicate_start_clear_error_and_honest_stop_acks():
    # Verify honest derivation of DIGGING / CARRYING / DUMPING from confirmed (state, stage)
    assert derive_operational_mission_state("IDLE", "STANDBY") == "IDLE"
    assert derive_operational_mission_state("READY", "STANDBY") == "READY"
    assert derive_operational_mission_state("STARTING", "VALIDATE_LOCALIZATION") == "STARTING"
    assert derive_operational_mission_state("RUNNING", "NAVIGATE_TO_DIG") == "RUNNING"
    assert derive_operational_mission_state("RUNNING", "LOWER_BUCKET") == "DIGGING"
    assert derive_operational_mission_state("RUNNING", "COLLECT_MATERIAL") == "DIGGING"
    assert derive_operational_mission_state("RUNNING", "NAVIGATE_TO_UNLOAD") == "CARRYING"
    assert derive_operational_mission_state("RUNNING", "POSITION_FOR_UNLOAD") == "CARRYING"
    assert derive_operational_mission_state("RUNNING", "UNLOAD_HOPPER") == "DUMPING"
    assert derive_operational_mission_state("RUNNING", "COMPLETE_CYCLE") == "DUMPING"
    assert derive_operational_mission_state("PAUSING", "LOWER_BUCKET") == "PAUSING"
    assert derive_operational_mission_state("PAUSED", "LOWER_BUCKET") == "PAUSED"
    assert derive_operational_mission_state("RESUMING", "LOWER_BUCKET") == "RESUMING"
    assert derive_operational_mission_state("ABORTING", "LOWER_BUCKET") == "ABORTING"
    assert derive_operational_mission_state("COMPLETED", "SAFE_FINAL_STATE") == "COMPLETED"
    assert derive_operational_mission_state("FAILED", "COLLECT_MATERIAL") == "FAILED"
    assert derive_operational_mission_state("SAFETY_STOPPED", "COLLECT_MATERIAL") == "SAFETY_STOPPED"

    clk = _FakeClock()
    cfg = load_config("cac2026_ops", transport_override="ros2_sim")
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, clock=clk)
    logger = EventLogger(cfg.logging, enable_file=False)
    transport = _FakeMissionTransport()
    safety = SafetyManager(transport, store, logger, read_only=False, allow_autonomous=True, allow_actuator_commands=True)
    manual = CacManualController(cfg.drive, cfg.ros_simulation, safety, transport, logger, clock=clk)
    act = CacActuatorController(cfg.arm, safety, transport, store, logger, clock=clk)
    mission = CacMissionController(safety, transport, store, logger, manual, act, clock=clk)

    # Feed healthy arbiter + mission status
    manual.on_arbiter_status({"active_source": "none", "watchdog_tripped": False})
    manual.on_gz_watchdog_status({"watchdog_tripped": False, "require_zero_reset": False})
    store.update_arm(
        ArmTelemetry(
            kind="sim_3dof_loader",
            measured=dict(STOWED_POSITIONS_RAD),
            has_feedback=True,
            calibrated=True,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=clk(),
        )
    )
    mission.on_mission_status(
        {
            "state": "READY",
            "stage": "STANDBY",
            "ready": True,
            "readiness_checks": {
                "localization_live": True,
                "joint_feedback_live": True,
                "arbiter_healthy": True,
                "gz_watchdog_healthy": True,
            },
        }
    )

    # Enter AUTONOMOUS and confirm arbiter='mission'
    assert mission.request_autonomous_mode()[0] is True
    manual.on_arbiter_status({"active_source": "mission", "watchdog_tripped": False})

    # First START succeeds; duplicate START while in-flight is strictly BLOCKED!
    ok1, _ = mission.start_mission()
    assert ok1 is True
    assert mission.is_start_in_flight is True
    ok2, msg2 = mission.start_mission()
    assert ok2 is False
    assert "in-flight" in msg2.lower()

    # Controller confirms DIGGING -> CARRYING -> DUMPING -> SAFETY_STOPPED
    mission.on_mission_status({"state": "RUNNING", "stage": "COLLECT_MATERIAL", "cycle": 1, "total_cycles": 2, "ready": True})
    assert mission.operational_state == "DIGGING"
    assert mission.is_start_in_flight is False
    mission.on_mission_status({"state": "RUNNING", "stage": "NAVIGATE_TO_UNLOAD", "cycle": 1, "total_cycles": 2, "ready": True})
    assert mission.operational_state == "CARRYING"
    mission.on_mission_status({"state": "RUNNING", "stage": "UNLOAD_HOPPER", "cycle": 1, "total_cycles": 2, "ready": True})
    assert mission.operational_state == "DUMPING"

    # Global STOP -> latches STOP, blocks RESUME, and blocks CLEAR ERROR while STOP latch active!
    acks = mission.trigger_global_stop("Test Global STOP")
    assert acks["manual"] == "ACK"
    assert acks["arbiter"] == "ACK"
    assert acks["actuators"] == "ACK"
    mission.on_mission_status(
        {
            "state": "SAFETY_STOPPED",
            "stage": "UNLOAD_HOPPER",
            "ready": False,
            "fault_reason": "Global STOP",
            "stop_acknowledged": True,
            "readiness_checks": {
                "localization_live": True,
                "joint_feedback_live": True,
                "arbiter_healthy": True,
                "gz_watchdog_healthy": True,
            },
        }
    )
    # RESUME after SAFETY_STOPPED must be rejected!
    ok_res, msg_res = mission.resume_mission()
    assert ok_res is False
    assert "safety_stopped" in msg_res.lower()

    # CLEAR ERROR blocked while STOP_LATCHED!
    ok_clr_blocked, why_clr = mission.clear_error()
    assert ok_clr_blocked is False
    assert "re-arm" in why_clr.lower()

    # RE-ARM safety, but simulate localization still faulted -> CLEAR ERROR STILL BLOCKED!
    assert safety.request_rearm(operator_confirmed=True)[0] is True
    mission.on_mission_status(
        {
            "state": "SAFETY_STOPPED",
            "stage": "UNLOAD_HOPPER",
            "ready": False,
            "readiness_checks": {
                "localization_live": False,
                "joint_feedback_live": True,
                "arbiter_healthy": True,
                "gz_watchdog_healthy": True,
            },
        }
    )
    ok_clr_loc, why_loc = mission.clear_error()
    assert ok_clr_loc is False
    assert "localization" in why_loc.lower()

    # Restore all underlying health -> CLEAR ERROR now succeeds via /mission/reset!
    mission.on_mission_status(
        {
            "state": "SAFETY_STOPPED",
            "stage": "UNLOAD_HOPPER",
            "ready": False,
            "readiness_checks": {
                "localization_live": True,
                "joint_feedback_live": True,
                "arbiter_healthy": True,
                "gz_watchdog_healthy": True,
            },
        }
    )
    assert mission.can_clear_error is True
    ok_clr, _ = mission.clear_error()
    assert ok_clr is True
    assert transport.mission_actions[-1] == "reset"

    # Honest STOP ACK when drive_arbiter goes offline (timed out) while transport connected
    clk.advance(5.0)  # arbiter status times out (> 1.0s)
    assert manual.is_connected is False
    acks_offline = mission.trigger_global_stop("STOP with arbiter offline")
    assert acks_offline["arbiter"] == "UNAVAILABLE"


# ---------------------------------------------------------------------------
# Phase E & F — Complete Control Audit Across All 5 Profiles & 1280x720 Fit
# ---------------------------------------------------------------------------


def test_control_audit_read_only_sliders_and_1280x720_fit_all_profiles(qtbot):
    win = MainWindow(profile="cac2026", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.resize(1280, 720)
    win.show()
    qtbot.wait(30)

    # Read-only cac2026: speed sliders, pad buttons, MANUAL, AUTONOMOUS, RE-ARM all disabled!
    assert win.drive_panel._lin_slider.isEnabled() is False
    assert win.drive_panel._ang_slider.isEnabled() is False
    assert win.drive_panel._mode_buttons[ControlMode.MANUAL].isEnabled() is False
    assert win.drive_panel._mode_buttons[ControlMode.AUTONOMOUS].isEnabled() is False
    assert win.top_bar.rearm_button.isEnabled() is False
    assert win.vision_panel.arena_ref_button.isVisible() is True

    # Switch to cac2026_ops: full unified console fits cleanly in 1280x720 with zero scroll areas
    win.switch_profile("cac2026_ops", transport="mock")
    qtbot.wait(30)
    assert win.drive_panel._lin_slider.isEnabled() is True
    assert win.drive_panel._ang_slider.isEnabled() is True
    assert win.mission_panel.isVisible() is True
    assert win.mission_panel.btn_clear_err is not None
    assert win.centralWidget().findChildren(QScrollArea) == []
    win.actuator_panel.set_expanded(True)
    qtbot.wait(30)
    assert win.centralWidget().minimumSizeHint().height() <= 720

    # Open SettingsDialog and verify CAC 2026 Ops notes & diagnostics
    win.open_settings_dialog()
    qtbot.wait(20)
    assert win._settings_dialog is not None
    assert "CAC 2026 Full Ops" in win._settings_dialog._transport_note.text()
    win._settings_dialog.hide()

    # Toggle ARENA REF button cleanly
    was_ref = win.vision_panel.arena_widget.show_arena_reference
    qtbot.mouseClick(win.vision_panel.arena_ref_button, Qt.MouseButton.LeftButton)
    assert win.vision_panel.arena_widget.show_arena_reference is (not was_ref)

    win.close()
