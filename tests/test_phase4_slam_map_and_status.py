"""Phase 4 regression tests: Live SLAM /map primary layer, 6 overlay toggles,
honest localization/stale reporting, mission status heartbeat/stale/missing states,
Nav2 lifecycle reporting, and camera/map switching stability.
"""

from __future__ import annotations

import json
import math
import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtGui import QImage

from movis_gcs.comms.ros_codecs import (
    COSTMAP_OVERLAY_LETHAL,
    LOCAL_OVERLAY_LETHAL,
    OCC_COLOR_FREE,
    OCC_COLOR_OCCUPIED,
    OCC_COLOR_UNKNOWN,
    decode_occupancy_grid,
    parse_cac2027_mission_status_json,
    parse_localization_status_json,
)
from movis_gcs.core.config_loader import load_config
from movis_gcs.core.telemetry_models import (
    ConnectionState,
    DataStatus,
    LinkTelemetry,
    MissionTelemetry,
    OdometryTelemetry,
    RosDiagnosticsTelemetry,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.ui.main_window import MainWindow
from movis_gcs.ui.widgets.mission_panel import MissionPanel
from movis_gcs.ui.widgets.vision_panel import VisionPanel


def _render_widget(widget) -> QImage:
    return widget.grab().toImage().convertToFormat(QImage.Format.Format_RGBA8888)


def test_overlay_palettes_keep_free_and_unknown_fully_transparent():
    # Cells: -1 (unknown), 0 (free), 50 (inflation), 99 (inscribed), 100 (lethal)
    cells = [-1, 0, 50, 99, 100]
    g_cm = decode_occupancy_grid(cells, 5, 1, 0.05, 0.0, 0.0, 0.0, "map", palette_mode="costmap_overlay")
    l_cm = decode_occupancy_grid(cells, 5, 1, 0.05, 0.0, 0.0, 0.0, "odom", palette_mode="local_costmap_overlay")
    assert g_cm is not None and g_cm.rgba_bytes is not None
    assert l_cm is not None and l_cm.rgba_bytes is not None

    g_px = [tuple(g_cm.rgba_bytes[i * 4 : i * 4 + 4]) for i in range(5)]
    l_px = [tuple(l_cm.rgba_bytes[i * 4 : i * 4 + 4]) for i in range(5)]
    # Unknown & free MUST be transparent (alpha == 0) so raw SLAM /map stays visible underneath
    assert g_px[0][3] == 0 and g_px[1][3] == 0
    assert l_px[0][3] == 0 and l_px[1][3] == 0
    # Inflation translucent (0 < alpha < 120), lethal clearly visible
    assert 0 < g_px[2][3] < 120
    assert 0 < l_px[2][3] < 120
    assert g_px[4] == COSTMAP_OVERLAY_LETHAL
    assert l_px[4] == LOCAL_OVERLAY_LETHAL


def test_parse_cac2027_mission_status_autonomy_flag_and_localization_detected_ids():
    raw_m = json.dumps({
        "state": "START",
        "note": "idling",
        "autonomy_enabled": False,
        "stamp_sec": 12.5,
        "cycles_left": 1,
        "stop_requests": 0,
        "summary": {
            "run_time_sec": 0.0,
            "time_budget_sec": 600.0,
            "cycles_ok": 0,
            "cycles_started": 0,
            "material": {"in_bucket_l": 0.0, "in_container_l": 0.0, "deposited_in_target_l": 0.0},
        },
    })
    parsed_m = parse_cac2027_mission_status_json(raw_m)
    assert parsed_m["state"] == "START"
    assert parsed_m["autonomy_enabled"] is False
    assert parsed_m["stamp_sec"] == 12.5

    raw_loc = json.dumps({
        "initialized": True,
        "fixes": 12,
        "last_fix_age_sec": 0.4,
        "map_to_odom": [-3.5, 1.5, 0.0],
        "last_detection": {"ids": [2, 0, 1], "base": [-3.5, 1.5, 180.0], "edge_px": [30.0, 31.0, 29.0]},
    })
    parsed_loc = parse_localization_status_json(raw_loc)
    assert parsed_loc["initialized"] is True
    assert parsed_loc["detected_ids"] == (0, 1, 2)


def test_raw_slam_map_visible_with_costmaps_off_and_layer_toggles_work(qtbot):
    cfg = load_config("cac2027_sim", enforce_offline_milestone1=False)
    vp = VisionPanel(cfg)
    qtbot.addWidget(vp)
    vp.resize(900, 560)
    vp.show()
    qtbot.wait(20)

    # Verify all 6 layer toggles exist and have exact defaults (SLAM ON, costmaps OFF)
    assert set(vp.layer_buttons.keys()) == {
        "slam_map",
        "global_costmap",
        "local_costmap",
        "arena_boundary",
        "craters_tags",
        "trajectory",
    }
    assert vp.arena_widget.is_layer_enabled("slam_map") is True
    assert vp.arena_widget.is_layer_enabled("global_costmap") is False
    assert vp.arena_widget.is_layer_enabled("local_costmap") is False
    assert vp.arena_widget.is_layer_enabled("arena_boundary") is True
    assert vp.arena_widget.is_layer_enabled("craters_tags") is True
    assert vp.arena_widget.is_layer_enabled("trajectory") is True

    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    # Build a 40x20 SLAM /map in odom frame (res=0.2m -> 8m x 4m): left half unknown, right half free, center occupied
    w_cells, h_cells = 40, 20
    slam_cells = [-1] * (w_cells * h_cells)
    for r in range(h_cells):
        for c in range(w_cells // 2, w_cells):
            slam_cells[r * w_cells + c] = 0
    for r in range(8, 12):
        for c in range(28, 32):
            slam_cells[r * w_cells + c] = 100
    # Place odom origin at (-4.0, -2.0) via map->odom TF so SLAM grid spans map [-4..+4, -2..+2]
    slam_grid = decode_occupancy_grid(
        slam_cells, w_cells, h_cells, 0.20, 0.0, 0.0, 0.0, "odom", timestamp=100.0, palette_mode="slam"
    )
    assert slam_grid is not None
    store.update_occupancy_grid(slam_grid)

    # Also load a global costmap with a lethal patch at x=-2.0, y=0.0 (where SLAM is unknown!)
    cm_cells = [0] * (w_cells * h_cells)
    for r in range(8, 12):
        for c in range(8, 12):
            cm_cells[r * w_cells + c] = 100
    g_cm = decode_occupancy_grid(
        cm_cells, w_cells, h_cells, 0.20, -4.0, -2.0, 0.0, "map", timestamp=100.0, palette_mode="costmap_overlay"
    )
    assert g_cm is not None
    store.update_global_costmap(g_cm)

    store.update_odometry(
        OdometryTelemetry(
            x_m=-3.5, y_m=1.5, yaw_rad=0.0, vx_mps=0.0, wz_rps=0.0,
            frame_id="map", status=DataStatus.SIMULATION_LIVE, timestamp=store._clock(),
        )
    )
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            localization_initialized=True,
            localization_fixes=15,
            map_to_odom_tf_available=True,
            map_to_odom_tf=(-4.0, -2.0, 0.0),
            detected_apriltag_ids=(0, 1),
            bt_navigator_state="ACTIVE",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=store._clock(),
        )
    )

    snap = store.snapshot()
    vp.update_map(
        snap,
        store.get_latest_occupancy_grid(),
        global_costmap=store.get_latest_global_costmap(),
        local_costmap=store.get_latest_local_costmap(),
        arena_boundary=store.get_latest_arena_boundary(),
    )
    qtbot.wait(20)

    # Render with GLOBAL COSTMAP OFF: SLAM occupied patch at map (+2.0, 0.0) MUST be OCC_COLOR_OCCUPIED,
    # and map (-2.0, 0.0) MUST remain OCC_COLOR_UNKNOWN (costmap lethal NOT obscuring raw SLAM map!)
    aw = vp.arena_widget
    img_raw = _render_widget(aw)
    assert "SLAM /map 40x20 @ 0.20m (odom)" in aw.map_caption

    # Compute pixel positions matching _paint_fixed_arena projection (2027 map frame: 9.5 x 5.5 m span)
    clip_w = max(60.0, aw.width() - 16.0)
    clip_h = max(60.0, aw.height() - 32.0)
    scale = min(clip_w / (cfg.arena.length_m + 0.5), clip_h / (cfg.arena.width_m + 0.5))
    cx_px = 8.0 + clip_w / 2.0
    cy_px = 24.0 + clip_h / 2.0

    def w2p(wx: float, wy: float) -> tuple[int, int]:
        return (
            int(round(cx_px + wx * scale)),
            int(round(cy_px - wy * scale)),
        )

    px_occ = img_raw.pixelColor(*w2p(1.85, 0.15))
    px_free = img_raw.pixelColor(*w2p(0.65, 0.35))
    px_unk = img_raw.pixelColor(*w2p(-2.15, 0.15))
    assert (px_occ.red(), px_occ.green(), px_occ.blue()) == OCC_COLOR_OCCUPIED[:3]
    assert (px_free.red(), px_free.green(), px_free.blue()) == OCC_COLOR_FREE[:3]
    assert (px_unk.red(), px_unk.green(), px_unk.blue()) == OCC_COLOR_UNKNOWN[:3]

    # Now enable GLOBAL COSTMAP overlay -> (-2.15, 0.15) blends translucent orange while free (+0.65, 0.35) stays untouched!
    vp.set_layer_enabled("global_costmap", True)
    qtbot.wait(20)
    img_cm = _render_widget(aw)
    px_cm_lethal = img_cm.pixelColor(*w2p(-2.15, 0.15))
    px_cm_free = img_cm.pixelColor(*w2p(0.65, 0.35))
    assert px_cm_lethal.red() > 150 and px_cm_lethal.red() > px_cm_lethal.blue() + 60
    assert (px_cm_free.red(), px_cm_free.green(), px_cm_free.blue()) == OCC_COLOR_FREE[:3]

    # Verify zoom & pan preserve isotropic scale and reset cleanly
    s0 = aw._current_px_per_m()
    aw.zoom_in(1.5)
    assert math.isclose(aw._current_px_per_m(), s0 * 1.5, rel_tol=1e-4)
    aw.pan_by_meters(0.5, -0.25)
    aw.reset_view()
    assert math.isclose(aw._current_px_per_m(), s0, rel_tol=1e-4)
    vp.close()


def test_mission_status_distinguishes_missing_wait_idle_live_stale_and_stopped(qtbot):
    now = [100.0]
    store = TelemetryStore(
        arm_kind="sim_3dof_loader",
        is_mock_session=False,
        stale_timeout_sec=1.5,
        mission_stale_timeout_sec=4.5,
        clock=lambda: now[0],
    )
    store.update_link(
        LinkTelemetry(
            connection_state=ConnectionState.CONNECTED,
            transport_name="RosTransport",
            is_mock=False,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=100.0,
        )
    )
    panel = MissionPanel()
    qtbot.addWidget(panel)
    panel.set_stop_only_mode(True)

    # 1) Missing controller (0 publishers on /mission_status)
    store.update_mission(
        MissionTelemetry(
            state="UNAVAILABLE",
            operational_state="UNAVAILABLE",
            mission_control_mode="stop_only",
            controller_present=False,
            status=DataStatus.UNAVAILABLE,
            timestamp=None,
        )
    )
    panel.update_from_snapshot(store.snapshot())
    assert panel._ctrl_badge.text() == "CTRL: MISSING"
    assert "missing" in panel._fault_lbl.text().lower()

    # 2) Controller present on graph, awaiting first publish (late-join before first heartbeat)
    store.update_mission(
        MissionTelemetry(
            state="UNAVAILABLE",
            operational_state="UNAVAILABLE",
            mission_control_mode="stop_only",
            controller_present=True,
            status=DataStatus.UNAVAILABLE,
            timestamp=None,
        )
    )
    panel.update_from_snapshot(store.snapshot())
    assert panel._ctrl_badge.text() == "CTRL: WAIT"

    # 3) Transition-only controller (no heartbeat yet): stays LIVE even 10s later (NO false CTRL: STALE!)
    store.update_mission(
        MissionTelemetry(
            state="TRAVEL_TO_EXCAVATION",
            operational_state="TRAVEL_TO_EXCAVATION",
            stage="TRAVEL_TO_EXCAVATION",
            mission_control_mode="stop_only",
            controller_present=True,
            status_has_heartbeat=False,
            autonomy_enabled=True,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=100.0,
        )
    )
    now[0] = 110.0
    snap = store.snapshot()
    assert snap.mission.status == DataStatus.SIMULATION_LIVE
    assert snap.mission.last_update_age_sec == 10.0
    panel.update_from_snapshot(snap)
    assert panel._ctrl_badge.text() == "CTRL: LIVE"
    assert panel._state_badge.text() == "TRAVEL_TO_EXCAVATION"
    assert "upd 10.0s ago" in panel._fault_lbl.text()

    # 4) Heartbeat-enabled controller with autonomy:=false -> CTRL: IDLE & START (IDLE)
    store.update_mission(
        MissionTelemetry(
            state="START",
            operational_state="START",
            stage="START",
            mission_control_mode="stop_only",
            controller_present=True,
            status_has_heartbeat=True,
            autonomy_enabled=False,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=110.0,
        )
    )
    now[0] = 111.0
    panel.update_from_snapshot(store.snapshot())
    assert panel._ctrl_badge.text() == "CTRL: IDLE"
    assert panel._state_badge.text() == "START (IDLE)"
    assert "autonomy:=false" in panel._fault_lbl.text()

    # 5) Genuine stale heartbeat (> 4.5 s silence while heartbeat expected) -> CTRL: STALE
    now[0] = 116.0
    snap_stale = store.snapshot()
    assert snap_stale.mission.status == DataStatus.STALE
    panel.update_from_snapshot(snap_stale)
    assert panel._ctrl_badge.text() == "CTRL: STALE"
    assert "upd 6.0s ago" in panel._fault_lbl.text()

    # 6) STOPPED mission with active heartbeat -> STOPPED state + CTRL: LIVE (not missing!)
    store.update_mission(
        MissionTelemetry(
            state="STOPPED",
            operational_state="STOPPED",
            stage="STOPPED",
            mission_control_mode="stop_only",
            controller_present=True,
            status_has_heartbeat=True,
            autonomy_enabled=True,
            stop_requests=1,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=116.0,
        )
    )
    now[0] = 116.5
    panel.update_from_snapshot(store.snapshot())
    assert panel._ctrl_badge.text() == "CTRL: LIVE"
    assert panel._state_badge.text() == "STOPPED"
    assert "STOPPED (latched)" in panel._fault_lbl.text()

    # 7) Nav2 lifecycle INACTIVE -> ACTIVE reporting
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            localization_initialized=False,
            bt_navigator_state="INACTIVE",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=116.5,
        )
    )
    panel.update_from_snapshot(store.snapshot())
    assert "INACTIVE" in panel._goal_row._value.text()
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            localization_initialized=True,
            localization_fixes=40,
            bt_navigator_state="ACTIVE",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=116.5,
        )
    )
    panel.update_from_snapshot(store.snapshot())
    assert "ACTIVE" in panel._goal_row._value.text()
    assert "LOC:FIXED(40)" in panel._goal_row._value.text()


def test_localization_loss_recovery_and_camera_map_switching_stability(qtbot):
    win = MainWindow(profile="cac2027_sim", transport="mock")
    qtbot.addWidget(win)
    win.show()
    qtbot.wait(20)
    try:
        win.store._is_mock = False
        # Localization lost (uninitialized, odom frame only)
        win.store.update_odometry(
            OdometryTelemetry(
                x_m=0.0, y_m=0.0, yaw_rad=0.0, frame_id="odom",
                status=DataStatus.SIMULATION_LIVE, timestamp=win.store._clock(),
            )
        )
        win.store.update_ros_diagnostics(
            RosDiagnosticsTelemetry(
                localization_initialized=False,
                map_to_odom_tf_available=False,
                bt_navigator_state="INACTIVE",
                status=DataStatus.SIMULATION_LIVE,
                timestamp=win.store._clock(),
            )
        )
        win._refresh_all()
        assert "LOC: UNINITIALIZED" in win.vision_panel.arena_widget.map_caption

        # Localization recovered (map->odom TF active, fixed)
        win.store.update_odometry(
            OdometryTelemetry(
                x_m=-3.5, y_m=1.5, yaw_rad=0.0, frame_id="map",
                status=DataStatus.SIMULATION_LIVE, timestamp=win.store._clock(),
            )
        )
        win.store.update_ros_diagnostics(
            RosDiagnosticsTelemetry(
                localization_initialized=True,
                localization_fixes=20,
                map_to_odom_tf_available=True,
                map_to_odom_tf=(-3.5, 1.5, 0.0),
                bt_navigator_state="ACTIVE",
                status=DataStatus.SIMULATION_LIVE,
                timestamp=win.store._clock(),
            )
        )
        win._refresh_all()
        assert "LOC: FIXED (20)" in win.vision_panel.arena_widget.map_caption

        # Camera <-> Map switching never disconnects transport or disrupts mission state
        transport_before = win.transport
        win.vision_panel.set_view_mode("camera")
        win._on_vision_tick()
        assert win.vision_panel.view_mode == "camera"
        assert win.transport is transport_before
        win.vision_panel.set_view_mode("map")
        win._on_vision_tick()
        assert win.vision_panel.view_mode == "map"
        assert win.transport is transport_before
    finally:
        win.close()


def test_all_existing_physical_and_cac2026_profiles_remain_intact():
    expected = {
        "physical": "physical",
        "physical_manual": "physical_manual",
        "cac2026": "cac2026",
        "cac2026_manual": "cac2026_manual",
        "cac2026_ops": "cac2026_ops",
        "cac2027_ops": "cac2027_ops",
        "cac2027_sim": "cac2027_sim",
        "sim": "simulation",
    }
    for prof, expected_name in expected.items():
        cfg = load_config(prof, enforce_offline_milestone1=False)
        assert cfg.profile_name == expected_name


def test_raw_lidar_count_reported_honestly_and_odom_view_centers_without_clipping(qtbot):
    from movis_gcs.core.telemetry_models import SensorHealthEntry
    from movis_gcs.ui.widgets.telemetry_panel import TelemetryPanel

    cfg = load_config("cac2027_sim", enforce_offline_milestone1=False)
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
    now = store._clock()
    store.update_sensor_health(
        SensorHealthEntry(name="LiDAR", status=DataStatus.SIMULATION_LIVE, rate_hz=8.5, detail="/scan live", timestamp=now)
    )
    store.update_odometry(
        OdometryTelemetry(x_m=0.0, y_m=0.0, yaw_rad=0.0, frame_id="odom", status=DataStatus.SIMULATION_LIVE, timestamp=now)
    )
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            localization_initialized=False,
            scan_filtered_active=False,
            scan_raw_valid_points=374,
            scan_raw_total_beams=800,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now,
        )
    )
    tp = TelemetryPanel()
    vp = VisionPanel(cfg)
    qtbot.addWidget(tp)
    qtbot.addWidget(vp)
    snap = store.snapshot()
    tp.update_from_snapshot(snap)
    vp.update_status_bar(snap)
    assert "374 raw (loc wait)" in tp.lidar_row._value.text()
    assert "374 raw (loc wait)" in vp._loc_label.text()

    # After localization & /scan_filtered active with 12 obstacle points:
    store.update_map_overlays([(1.0, 0.2)] * 12, ())
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            localization_initialized=True,
            localization_fixes=10,
            scan_filtered_active=True,
            scan_raw_valid_points=374,
            scan_filtered_valid_points=12,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now,
        )
    )
    snap2 = store.snapshot()
    tp.update_from_snapshot(snap2)
    vp.update_status_bar(snap2)
    assert "374 raw / 12 obst" in tp.lidar_row._value.text()
    assert "374 raw (12 obst)" in vp._loc_label.text()

    # Odom view box must cover full SLAM map extending to y=-4.0 without clipping
    slam = decode_occupancy_grid([0] * (60 * 100), 60, 100, 0.05, 0.6, -4.0, 0.0, "odom", timestamp=now)
    assert slam is not None
    vp.arena_widget._grid = slam
    vcx, vcy, span_x, span_y = vp.arena_widget._compute_2027_view_box("odom", snap, None)
    assert vcy < -1.0  # centered on [-4.0 .. +1.0], NOT hardcoded at 0.0!
    assert span_y >= 5.5
