"""Headless PySide6 tests for the bottom-right live RealSense RGB camera preview panel."""

from __future__ import annotations

import time

import pytest
from PySide6.QtCore import Qt

from movis_gcs.core.config_loader import load_config
from movis_gcs.core.telemetry_models import (
    CameraFrameData,
    ConnectionState,
    ControlMode,
    DataStatus,
    SafetyState,
)
from movis_gcs.ui.main_window import MainWindow
from movis_gcs.ui.widgets.camera_preview_panel import CameraPreviewPanel


def _make_rgb(width: int, height: int, rgb: tuple[int, int, int] = (30, 140, 210)) -> bytes:
    return bytes(rgb) * (width * height)


def test_camera_preview_states_aspect_ratio_and_honest_indicators(qtbot):
    cfg = load_config("cac2026_ops", enforce_offline_milestone1=False, transport_override="ros2_sim")
    panel = CameraPreviewPanel(cfg)
    qtbot.addWidget(panel)
    panel.resize(420, 180)
    panel.show()
    qtbot.wait(30)

    # Initial state: UNAVAILABLE, zero fake frames
    assert panel.has_frame is False
    assert panel.status_title == "REALSENSE RGB · UNAVAILABLE"

    # Mock session must NEVER display live label even if a frame is passed
    frame_live = CameraFrameData(
        rgb_bytes=_make_rgb(848, 480),
        width=848,
        height=480,
        encoding="rgb8",
        fps=5.0,
        topic="/rgbd/image",
        status=DataStatus.SIMULATION_LIVE,
        timestamp=time.monotonic(),
        seq=1,
    )
    panel.update_camera_frame(frame_live, is_mock_session=True)
    assert panel.has_frame is False
    assert panel.status_title == "REALSENSE RGB · OFFLINE MOCK"

    # Live ROS 2 simulation frame: displays RGB image with exact 848:480 aspect ratio (no stretching)
    panel.update_camera_frame(frame_live, is_mock_session=False)
    qtbot.wait(20)
    assert panel.has_frame is True
    assert panel.status_title == "REALSENSE RGB · LIVE"
    assert panel.canvas.image_size == (848, 480)
    assert "848×480" in panel.meta_label.text()

    dst = panel.canvas.target_draw_rect()
    assert not dst.isEmpty()
    expected_aspect = 848.0 / 480.0
    actual_aspect = dst.width() / dst.height()
    assert actual_aspect == pytest.approx(expected_aspect, rel=1e-2)

    # Sequence-gated: identical (seq, status, is_mock) triggers zero redundant repaints
    paints_before = panel.canvas.paint_count
    panel.update_camera_frame(frame_live, is_mock_session=False)
    qtbot.wait(20)
    assert panel.canvas.paint_count == paints_before

    # Changing frame updates cleanly
    frame_live_2 = CameraFrameData(
        rgb_bytes=_make_rgb(848, 480, (200, 90, 40)),
        width=848,
        height=480,
        encoding="rgb8",
        fps=4.2,
        topic="/rgbd/image",
        status=DataStatus.SIMULATION_LIVE,
        timestamp=time.monotonic(),
        seq=2,
    )
    panel.update_camera_frame(frame_live_2, is_mock_session=False)
    assert panel.has_frame is True
    assert panel.status_title == "REALSENSE RGB · LIVE"

    # Stale stream: honestly labeled STALE (never LIVE)
    frame_stale = CameraFrameData(
        rgb_bytes=frame_live_2.rgb_bytes,
        width=848,
        height=480,
        encoding="rgb8",
        fps=0.0,
        topic="/rgbd/image",
        status=DataStatus.STALE,
        timestamp=time.monotonic() - 5.0,
        seq=2,
    )
    panel.update_camera_frame(frame_stale, is_mock_session=False)
    assert panel.status_title == "REALSENSE RGB · STALE"

    # Unavailable / disconnected: clears frame and honestly reports UNAVAILABLE
    frame_unavail = CameraFrameData(
        rgb_bytes=None,
        width=0,
        height=0,
        topic="/rgbd/image",
        status=DataStatus.UNAVAILABLE,
        seq=3,
    )
    panel.update_camera_frame(frame_unavail, is_mock_session=False)
    assert panel.has_frame is False
    assert panel.status_title == "REALSENSE RGB · UNAVAILABLE"


def test_main_window_bottom_right_camera_preview_layout_and_toggling(qtbot):
    win = MainWindow(profile="cac2026_ops", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.resize(1280, 720)
    win.show()
    qtbot.wait(50)

    # Main viewport stays on SLAM MAP, while compact preview sits in bottom-right corner
    assert win.vision_panel.view_mode == "map"
    assert win.vision_panel.arena_widget.isVisible()
    assert win.camera_preview_panel.isVisible()
    assert win.top_bar.stop_button.isVisible()
    assert win.drive_panel.isVisible()

    # Verify physical placement: preview is to the right of vision_panel and below telemetry/actuator panels
    vis_geo = win.vision_panel.geometry()
    cam_geo = win.camera_preview_panel.geometry()
    drive_geo = win.drive_panel.geometry()
    assert cam_geo.left() >= vis_geo.right()
    assert cam_geo.top() > drive_geo.bottom()

    # Main SLAM map retains >= 55% of dashboard width
    assert vis_geo.width() >= int(win.width() * 0.55)

    # Preview button toggles main viewport CAMERA <-> MAP without disconnecting or disrupting safety/mission
    assert win.camera_preview_panel.expand_button.text() == "FULL CAM"
    qtbot.mouseClick(win.camera_preview_panel.expand_button, Qt.MouseButton.LeftButton)
    qtbot.wait(30)
    assert win.vision_panel.view_mode == "camera"
    assert win.camera_preview_panel.expand_button.text() == "SHOW MAP"

    qtbot.mouseClick(win.camera_preview_panel.expand_button, Qt.MouseButton.LeftButton)
    qtbot.wait(30)
    assert win.vision_panel.view_mode == "map"
    assert win.camera_preview_panel.expand_button.text() == "FULL CAM"
    assert win.store.snapshot().link.connection_state == ConnectionState.CONNECTED
    assert win.safety.state == SafetyState.DISARMED
    assert win.safety.control_mode == ControlMode.MONITOR

    # SOFTWARE STOP remains completely unobstructed and functional
    qtbot.mouseClick(win.top_bar.stop_button, Qt.MouseButton.LeftButton)
    qtbot.wait(20)
    assert win.safety.state == SafetyState.STOP_LATCHED

    # Expanding ActuatorPanel still keeps window within 1280x720 minimum height budget
    win.actuator_panel.set_expanded(True)
    qtbot.wait(30)
    assert win.centralWidget().minimumSizeHint().height() <= 720
