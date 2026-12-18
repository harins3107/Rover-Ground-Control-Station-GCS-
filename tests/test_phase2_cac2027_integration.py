"""Phase 2 tests: CAC 2027 physical ops (`cac_rover`) & navigation simulation (`cac_sim`) integration."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QScrollArea

from movis_gcs.comms.ros_codecs import (
    BOUNDARY_COLOR_KEEPOUT,
    CAC2027_MISSION_STATES,
    COSTMAP_COLOR_FREE,
    COSTMAP_COLOR_INSCRIBED,
    COSTMAP_COLOR_LETHAL,
    COSTMAP_COLOR_UNKNOWN,
    decode_occupancy_grid,
    get_subscription_qos_spec,
    parse_cac2027_mission_status_json,
    parse_localization_status_json,
    scan_to_world_xy_3d,
)
from movis_gcs.core.config_loader import ConfigValidationError, load_config
from movis_gcs.core.telemetry_models import (
    CameraFrameData,
    ConnectionState,
    DataStatus,
    LinkTelemetry,
    MissionTelemetry,
    OdometryTelemetry,
    RosDiagnosticsTelemetry,
)
from movis_gcs.ui.main_window import MainWindow

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_cac2027_profiles_isolated_and_preserve_existing_profiles():
    # Existing profiles remain strictly intact
    phys_mock = load_config("physical")
    assert phys_mock.allowed_transports == ("mock",)

    phys_man = load_config("physical_manual", enforce_offline_milestone1=False, transport_override="ros2_physical")
    assert phys_man.ros_physical is not None
    assert phys_man.ros_physical.allow_autonomous_mode is False
    assert phys_man.ros_physical.allow_actuator_commands is False

    cac2026 = load_config("cac2026_ops", enforce_offline_milestone1=False, transport_override="ros2_sim")
    assert cac2026.arena.layout_version == "2026_1d"

    # New opt-in 2027 physical ops profile
    ops27 = load_config("cac2027_ops", enforce_offline_milestone1=False, transport_override="ros2_physical")
    assert ops27.use_sim_time is False
    assert ops27.allowed_transports == ("mock", "ros2_physical")
    assert ops27.ros_physical is not None
    assert ops27.ros_physical.drive_cmd_topic == "/teleop/cmd_vel"
    assert "/cmd_vel" in ops27.ros_physical.forbidden_drive_topics
    assert "/cmd_vel_safe" in ops27.ros_physical.forbidden_drive_topics
    assert ops27.ros_physical.mission_control_mode == "stop_only"
    assert ops27.ros_physical.allow_actuator_commands is False
    assert ops27.ros_physical.subscriptions["mission_state"] == "/mission_state"
    assert ops27.ros_physical.subscriptions["mission_status"] == "/mission_status"
    assert ops27.ros_physical.subscriptions["localization_status"] == "/localization/status"
    assert ops27.ros_physical.subscriptions["scan_filtered"] == "/scan_filtered"
    assert ops27.ros_physical.subscriptions["crater_cells"] == "/crater_cells"
    assert ops27.ros_physical.arena_boundary_topic == "/arena_boundary"
    assert ops27.ros_physical.global_costmap_topic == "/global_costmap/costmap"
    assert ops27.arena.layout_version == "2027_2d"
    assert ops27.arena.zones["starting"] == (-4.5, -2.5)
    assert ops27.arena.zones_y["starting"] == (0.5, 2.5)
    assert ops27.arena.zones_y["construction"] == (-2.5, -1.0)
    assert ops27.arena.berm_target_x == pytest.approx(-3.50)
    assert ops27.arena.berm_target_y == pytest.approx(-1.75)
    assert len(ops27.arena.apriltag_markers) == 5

    # New opt-in 2027 navigation simulation profile
    sim27 = load_config("cac2027_sim", enforce_offline_milestone1=False, transport_override="ros2_sim")
    assert sim27.use_sim_time is True
    assert sim27.allowed_transports == ("mock", "ros2_sim")
    assert sim27.ros_simulation is not None
    assert sim27.ros_simulation.drive_cmd_topic == "/cmd_vel_nav"
    assert "/cmd_vel" in sim27.ros_simulation.forbidden_drive_topics
    assert sim27.ros_simulation.mission_control_mode == "start_stop"
    assert sim27.ros_simulation.services["mission_start_service"] == "/mission/start"
    assert sim27.ros_simulation.allow_actuator_commands is False
    assert sim27.ros_simulation.arena_boundary_topic == "/arena_boundary"
    assert sim27.ros_simulation.global_costmap_topic == "/global_costmap/costmap"
    assert sim27.ros_simulation.payload_level_topic == "/payload_level"
    assert sim27.ros_simulation.container_level_topic == "/container_level"
    assert sim27.arena.layout_version == "2027_2d"
    assert len(sim27.arena.apriltag_markers) == 5

    # Reject wrong transport on 2027 profiles
    with pytest.raises(ConfigValidationError):
        load_config("cac2027_ops", enforce_offline_milestone1=False, transport_override="ros2_sim")
    with pytest.raises(ConfigValidationError):
        load_config("cac2027_sim", enforce_offline_milestone1=False, transport_override="ros2_physical")


def test_cac2027_mission_and_localization_codecs_and_qos():
    assert len(CAC2027_MISSION_STATES) == 19
    for st in ("START", "LOCALIZE", "TRAVEL_TO_EXCAVATION", "EXCAVATE", "DISCHARGE", "RETURN", "COMPLETE", "FAILED", "STOPPED"):
        assert st in CAC2027_MISSION_STATES

    payload = json.dumps(
        {
            "state": "EXCAVATE",
            "note": "scooping sand",
            "cycles_left": 2,
            "fail_reason": "",
            "stop_requests": 0,
            "summary": {
                "run_time_sec": 124.5,
                "time_budget_sec": 600.0,
                "cycles_started": 1,
                "cycles_ok": 0,
                "material": {"bucket_l": 0.35, "container_l": 1.05, "berm_target_l": 0.0},
            },
        }
    )
    parsed = parse_cac2027_mission_status_json(payload)
    assert parsed["state"] == "EXCAVATE"
    assert parsed["cycles_left"] == 2
    assert parsed["total_cycles"] == 2
    assert parsed["elapsed_sec"] == pytest.approx(124.5)
    assert parsed["bucket_l"] == pytest.approx(0.35)
    assert parsed["container_l"] == pytest.approx(1.05)
    assert parsed["stage_index"] == 6
    assert parsed["total_stages"] == 17
    assert parsed["progress_pct"] > 0.0

    loc = parse_localization_status_json(
        json.dumps({"initialized": True, "fixes": 4, "last_fix_age_sec": 0.35, "map_to_odom": [0.1, -0.2, 0.05]})
    )
    assert loc["initialized"] is True
    assert loc["fixes"] == 4
    assert loc["last_fix_age_sec"] == pytest.approx(0.35)
    assert loc["map_to_odom"] == (0.1, -0.2, 0.05)

    assert parse_cac2027_mission_status_json("not-json") == {}
    assert parse_localization_status_json("not-json") == {}

    # QoS checks for latched grids and sensor streams
    assert get_subscription_qos_spec("cac2027_ops", "arena_boundary").durability == "transient_local"
    assert get_subscription_qos_spec("cac2027_ops", "global_costmap").durability == "transient_local"
    assert get_subscription_qos_spec("cac2027_sim", "arena_boundary").durability == "transient_local"
    assert get_subscription_qos_spec("cac2027_sim", "scan_filtered").reliability == "best_effort"


@pytest.mark.parametrize("profile_name", ["cac2027_ops", "cac2027_sim"])
def test_cac2027_ui_1280x720_stop_only_mission_and_no_video_toggle(qtbot, profile_name):
    win = MainWindow(profile=profile_name, transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.resize(1280, 720)
    win.show()
    qtbot.wait(50)

    # Zero QScrollArea and strict 1280x720 height fit even with MissionPanel visible + ActuatorPanel expanded
    assert win.centralWidget().findChildren(QScrollArea) == []
    assert win.mission_panel.isVisible() is True
    win.actuator_panel.set_expanded(True)
    qtbot.wait(30)
    assert win.centralWidget().minimumSizeHint().height() <= 720

    # Stop-only mission panel: START/PAUSE/RESUME/RESET/CLR ERR must stay honestly DISABLED!
    win.store.update_mission(
        MissionTelemetry(
            state="TRAVEL_TO_EXCAVATION",
            operational_state="TRAVEL_TO_EXCAVATION",
            stage="TRAVEL_TO_EXCAVATION",
            stage_index=4,
            total_stages=17,
            progress_pct=23.5,
            bucket_l=0.35,
            container_l=0.70,
            elapsed_sec=45.0,
            budget_sec=600.0,
            mission_control_mode="stop_only",
            status=DataStatus.LIVE,
            timestamp=time.monotonic(),
        )
    )
    win.store.update_odometry(
        OdometryTelemetry(x_m=-3.5, y_m=1.5, yaw_rad=0.0, frame_id="map", status=DataStatus.LIVE, timestamp=time.monotonic())
    )
    win.store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            localization_initialized=True,
            localization_fixes=3,
            bt_navigator_state="ACTIVE",
            status=DataStatus.LIVE,
            timestamp=time.monotonic(),
        )
    )
    win._refresh_all()
    qtbot.wait(30)

    assert win.mission_panel.btn_start.isEnabled() is False
    assert win.mission_panel.btn_pause.isEnabled() is False
    assert win.mission_panel.btn_resume.isEnabled() is False
    assert win.mission_panel.btn_reset.isEnabled() is False
    assert win.mission_panel.btn_clear_err.isEnabled() is False
    assert win.mission_panel.btn_abort.text() == "STOP MISSION"
    assert win.mission_panel.btn_abort.isEnabled() is True
    assert "2027 ARENA" in win.vision_panel.arena_widget.map_caption

    # Competition No-Video toggle: clicking NO-VID clears frames & shows scored-run state
    assert win.camera_preview_panel.no_video_button.isVisible() is True
    win.store.update_camera_frame(
        CameraFrameData(
            rgb_bytes=bytes([50, 100, 150]) * (16 * 12),
            width=16,
            height=12,
            status=DataStatus.LIVE,
            timestamp=time.monotonic(),
        )
    )
    win.set_competition_no_video(True)
    qtbot.wait(30)
    assert win.camera_preview_panel.no_video_mode is True
    assert "NO-VIDEO" in win.camera_preview_panel.status_title
    assert win.camera_preview_panel.has_frame is False
    assert win.vision_panel.camera_widget.has_frame is False

    # Settings dialog stays synced with Competition No-Video toggle
    win.open_settings_dialog()
    assert win._settings_dialog is not None
    assert win._settings_dialog.chk_no_video.isChecked() is True
    win._settings_dialog.chk_no_video.setChecked(False)
    qtbot.wait(20)
    assert win.camera_preview_panel.no_video_mode is False
    win._settings_dialog.hide()


def _run_e2e_subprocess(mode: str) -> None:
    """Invoke `_cac2027_e2e_runner.py` with ROS 2 Jazzy + system python3 + venv PySide6."""
    ros_setup = Path("/opt/ros/jazzy/setup.bash")
    if not ros_setup.is_file():
        pytest.skip("ROS 2 Jazzy not installed")
    site_pkgs = next((REPO_ROOT / ".venv" / "lib").glob("python*/site-packages"), None)
    assert site_pkgs is not None
    runner = REPO_ROOT / "tests" / "_cac2027_e2e_runner.py"
    cmd = (
        f"source /opt/ros/jazzy/setup.bash && "
        f"PYTHONPATH={REPO_ROOT}:{site_pkgs}:${{PYTHONPATH:-}} "
        f"/usr/bin/python3 {runner} {mode}"
    )
    res = subprocess.run(
        ["bash", "-c", cmd],
        capture_output=True,
        text=True,
        timeout=45,
        check=False,
    )
    assert res.returncode == 0, f"E2E ({mode}) failed:\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"


def test_phase2_e2e_cac2027_ops_with_real_cac_rover_and_fake_esp32():
    _run_e2e_subprocess("ops")


def test_phase2_e2e_cac2027_sim_with_real_navigation_simulation_nodes():
    _run_e2e_subprocess("sim")


def test_cac2027_costmap_boundary_palettes_3d_scan_and_no_blue_fill_regression(qtbot):
    """Regression guard against the solid #38BDF8 brush-leak fill bug and costmap/3D-scan codecs."""
    import math
    from PySide6.QtGui import QColor

    # 1. Costmap palette separates unknown (-1), free (0), inflation (50), inscribed (99), lethal (100)
    grid_cm = decode_occupancy_grid(
        data=[-1, 0, 50, 99, 100],
        width=5,
        height=1,
        resolution=0.05,
        origin_x=-4.5,
        origin_y=-2.5,
        origin_yaw=0.0,
        frame_id="map",
        palette_mode="costmap",
    )
    assert grid_cm is not None and grid_cm.rgba_bytes is not None
    px = [tuple(grid_cm.rgba_bytes[i * 4 : (i + 1) * 4]) for i in range(5)]
    assert px[0] == COSTMAP_COLOR_UNKNOWN
    assert px[1] == COSTMAP_COLOR_FREE
    assert px[3] == COSTMAP_COLOR_INSCRIBED
    assert px[4] == COSTMAP_COLOR_LETHAL
    # Lethal obstacle must be strongly orange (R >> B) and clearly distinct from free grey
    assert px[4][0] > 220 and px[4][2] < 80
    assert px[1][0] < 60 and px[1][2] < 80

    # 2. Boundary palette keeps free interior transparent (alpha=0) and marks perimeter keepout softly
    grid_bnd = decode_occupancy_grid(
        data=[0, 100],
        width=2,
        height=1,
        resolution=0.05,
        origin_x=-4.5,
        origin_y=-2.5,
        origin_yaw=0.0,
        frame_id="map",
        palette_mode="boundary",
    )
    assert grid_bnd is not None and grid_bnd.rgba_bytes is not None
    assert tuple(grid_bnd.rgba_bytes[0:4]) == (0, 0, 0, 0)
    assert tuple(grid_bnd.rgba_bytes[4:8]) == BOUNDARY_COLOR_KEEPOUT

    # 3. 3D scan projection with 17 deg downward pitch (rover mast LiDAR) foreshortens forward X by cos(17 deg)
    pitch = math.radians(17.0)
    qy = math.sin(pitch / 2.0)
    qw = math.cos(pitch / 2.0)
    pts = scan_to_world_xy_3d(
        ranges=[2.0, float("inf"), float("nan")],
        angle_min=0.0,
        angle_increment=0.1,
        range_min=0.15,
        range_max=10.0,
        tx=1.0,
        ty=-0.5,
        qx=0.0,
        qy=qy,
        qz=0.0,
        qw=qw,
        stride=1,
    )
    assert len(pts) == 1
    assert pts[0][0] == pytest.approx(1.0 + 2.0 * math.cos(pitch), abs=1e-2)
    assert pts[0][1] == pytest.approx(-0.5, abs=1e-2)

    # 4. Alias material keys from origin/navigation_simulation (`in_bucket_l`, `in_container_l`, `deposited_in_target_l`)
    parsed_sim = parse_cac2027_mission_status_json(
        json.dumps(
            {
                "state": "VERIFY_DELIVERY",
                "summary": {
                    "run_time_sec": 198.9,
                    "time_budget_sec": 600.0,
                    "cycles_ok": 1,
                    "material": {"in_bucket_l": 0.0, "in_container_l": 0.0105, "deposited_in_target_l": 0.3395},
                },
            }
        )
    )
    assert parsed_sim["bucket_l"] == pytest.approx(0.0)
    assert parsed_sim["container_l"] == pytest.approx(0.0105)
    assert parsed_sim["berm_target_l"] == pytest.approx(0.3395)

    # 5. Pixel-level UI regression check: ArenaMapWidget center must NOT be solid #38BDF8 sky-blue!
    win = MainWindow(profile="cac2027_sim", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.resize(1280, 720)
    win.show()
    qtbot.wait(40)

    # Push a 9x5m costmap (free interior + lethal obstacle block at center (0, 0))
    w_g, h_g = 36, 20
    cells = [0] * (w_g * h_g)
    for row in range(8, 12):
        for col in range(16, 20):
            cells[row * w_g + col] = 100
    cm_grid = decode_occupancy_grid(
        data=cells,
        width=w_g,
        height=h_g,
        resolution=0.25,
        origin_x=-4.5,
        origin_y=-2.5,
        origin_yaw=0.0,
        frame_id="map",
        status=DataStatus.SIMULATION_LIVE,
        palette_mode="costmap",
    )
    assert cm_grid is not None
    win.store.update_occupancy_grid(cm_grid)
    win.store.update_odometry(
        OdometryTelemetry(x_m=-3.5, y_m=1.5, yaw_rad=0.0, frame_id="map", status=DataStatus.SIMULATION_LIVE, timestamp=time.monotonic())
    )
    win.store.update_map_overlays([(0.8, 0.2)], [(1.5, -0.3)])
    win._refresh_all()
    qtbot.wait(40)

    img = win.vision_panel.arena_widget.grab().toImage()
    cx, cy = img.width() // 2, img.height() // 2
    center_col = QColor(img.pixel(cx, cy))
    # Center has lethal obstacle (100) -> MUST be orange (R > 180, B < 90), NOT #38BDF8 sky-blue!
    assert center_col.red() > 180 and center_col.blue() < 90, f"Unexpected center pixel RGB={center_col.getRgb()}"
    # Free-space pixel to the left of center -> dark slate grey (NOT bright sky-blue #38BDF8!)
    free_col = QColor(img.pixel(cx - 120, cy))
    assert free_col.blue() < 120 and free_col.red() < 90, f"Unexpected free-space pixel RGB={free_col.getRgb()}"
