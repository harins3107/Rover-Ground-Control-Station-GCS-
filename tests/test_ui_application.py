"""Headless PySide6 application tests for the single-viewport Jetson-optimized MOVIS GCS."""

from __future__ import annotations

import time

from PySide6.QtCore import QEvent, Qt
from PySide6.QtWidgets import QScrollArea

from movis_gcs.core.telemetry_models import (
    CameraFrameData,
    ConnectionState,
    ControlMode,
    DataStatus,
    SafetyState,
)
from movis_gcs.ui.main_window import MainWindow


def test_single_viewport_default_map_toggling_and_1280x720_fit(qtbot):
    win = MainWindow(profile="simulation", enable_file_logging=False)
    qtbot.addWidget(win)
    win.resize(1280, 720)
    win.show()
    qtbot.wait(60)

    # Starts in safe DISARMED / MONITOR with explicit MOCK DATA badge and prominent SOFTWARE STOP
    assert win.safety.state == SafetyState.DISARMED
    assert win.safety.control_mode == ControlMode.MONITOR
    assert "MOCK DATA" in win.top_bar.conn_badge._label.text()
    assert win.top_bar.stop_button.isVisible()
    assert win.top_bar.stop_button.text() == "SOFTWARE STOP"

    # Zero QScrollArea inside the main single-page dashboard
    assert win.centralWidget().findChildren(QScrollArea) == []

    # Default selection is ARENA MAP; only ONE view is visible at a time
    assert win.vision_panel.view_mode == "map"
    assert win.vision_panel.arena_widget.isVisible()
    assert not win.vision_panel.camera_widget.isVisible()
    assert win.vision_panel.camera_button.text() == "CAMERA"
    assert win.vision_panel.map_button.text() == "ARENA MAP"

    # Push a live camera frame while on ARENA MAP -> hidden camera widget must NOT unpack it yet
    rgb = bytes([40, 120, 180]) * (32 * 24)
    win.store.update_camera_frame(
        CameraFrameData(
            rgb_bytes=rgb,
            width=32,
            height=24,
            encoding="rgb8",
            fps=15.0,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=time.monotonic(),
        )
    )
    win._on_vision_tick()
    assert win.vision_panel.camera_widget.has_frame is False

    # Switch to CAMERA via toggle button -> instantly displays live frame, hides Arena Map
    qtbot.mouseClick(win.vision_panel.camera_button, Qt.MouseButton.LeftButton)
    qtbot.wait(30)
    assert win.vision_panel.view_mode == "camera"
    assert win.vision_panel.camera_widget.isVisible()
    assert not win.vision_panel.arena_widget.isVisible()
    assert win.vision_panel.camera_widget.has_frame is True

    # Repeated toggling works cleanly without errors or transport disconnect
    for _ in range(6):
        qtbot.mouseClick(win.vision_panel.map_button, Qt.MouseButton.LeftButton)
        assert win.vision_panel.view_mode == "map"
        assert win.vision_panel.arena_widget.isVisible()
        assert not win.vision_panel.camera_widget.isVisible()

        qtbot.mouseClick(win.vision_panel.camera_button, Qt.MouseButton.LeftButton)
        assert win.vision_panel.view_mode == "camera"
        assert win.vision_panel.camera_widget.isVisible()
        assert not win.vision_panel.arena_widget.isVisible()

    assert win.store.snapshot().link.connection_state == ConnectionState.CONNECTED

    # Collapsible ActuatorPanel starts collapsed, expands cleanly within 720px height
    assert win.actuator_panel.is_expanded is False
    win.actuator_panel.set_expanded(True)
    qtbot.wait(40)
    assert win.actuator_panel.is_expanded is True
    assert len(win.actuator_panel._sliders) == 5
    assert win.centralWidget().minimumSizeHint().height() <= 720

    # Lazy SettingsDialog is not instantiated until opened
    assert win._settings_dialog is None
    win.open_settings_dialog()
    qtbot.wait(30)
    assert win._settings_dialog is not None
    assert win._settings_dialog.isVisible()
    win._settings_dialog.hide()

    win.close()


def test_ui_software_stop_rearm_actuators_and_profile_switching(qtbot):
    win = MainWindow(profile="physical", enable_file_logging=False)
    qtbot.addWidget(win)
    win.show()
    qtbot.wait(50)

    # Physical profile loads 2 open-loop servos independently
    win.actuator_panel.set_expanded(True)
    qtbot.wait(30)
    assert win.arm.kind == "physical_2servo"
    assert len(win.actuator_panel._sliders) == 2

    # Re-arm via top bar, enter MANUAL, command actuator, then press SOFTWARE STOP
    qtbot.mouseClick(win.top_bar.rearm_button, Qt.MouseButton.LeftButton)
    qtbot.wait(40)
    assert win.safety.state == SafetyState.ARMED

    win._on_mode_requested(ControlMode.MANUAL)
    assert win.safety.control_mode == ControlMode.MANUAL

    ok, _ = win.arm.command_neutral_or_home()
    assert ok is True

    qtbot.mouseClick(win.top_bar.stop_button, Qt.MouseButton.LeftButton)
    qtbot.wait(40)
    assert win.safety.state == SafetyState.STOP_LATCHED
    assert win.safety.control_mode == ControlMode.MONITOR

    # Switch to simulation profile -> loads 5-actuator sim model safely in DISARMED
    win.switch_profile("simulation")
    qtbot.wait(60)
    assert win.config.profile_name == "simulation"
    assert win.arm.kind == "sim_5dof"
    assert len(win.actuator_panel._sliders) == 5
    assert win.safety.state == SafetyState.DISARMED
    assert win.safety.control_mode == ControlMode.MONITOR

    # Switch to CAC 2026 profile -> loads 3-actuator loader safely in DISARMED, Phase 1 read-only
    win.switch_profile("cac2026")
    qtbot.wait(60)
    assert win.config.profile_name == "cac2026"
    assert win.top_bar.profile_combo.currentText() == "CAC 2026 (3-DOF)"
    assert win.arm.kind == "sim_3dof_loader"
    assert len(win.actuator_panel._sliders) == 3
    assert win.safety.state == SafetyState.DISARMED
    assert win.safety.control_mode == ControlMode.MONITOR
    # Phase 1: actuator commands must not be transmitted for cac2026
    ok_cmd, msg = win.arm.command_actuator("loader_lift_joint", -1.0)
    assert ok_cmd is False
    assert "Phase 2" in msg
    assert win.centralWidget().minimumSizeHint().height() <= 720

    win.close()


def test_ui_view_switching_does_not_interrupt_driving_or_safety(qtbot):
    win = MainWindow(profile="simulation", enable_file_logging=False)
    qtbot.addWidget(win)
    win.show()
    qtbot.wait(50)

    # Re-arm and enter MANUAL
    qtbot.mouseClick(win.top_bar.rearm_button, Qt.MouseButton.LeftButton)
    win._on_mode_requested(ControlMode.MANUAL)

    # Hold W key -> deadman active
    qtbot.keyPress(win, Qt.Key.Key_W)
    qtbot.wait(50)
    assert win.drive.deadman_active is True

    # Toggle ARENA MAP <-> CAMERA while actively holding W -> must NOT drop deadman or safety
    qtbot.mouseClick(win.vision_panel.camera_button, Qt.MouseButton.LeftButton)
    qtbot.wait(30)
    assert win.vision_panel.view_mode == "camera"
    assert win.drive.deadman_active is True
    assert win.safety.state == SafetyState.ARMED
    assert win.safety.control_mode == ControlMode.MANUAL

    qtbot.mouseClick(win.vision_panel.map_button, Qt.MouseButton.LeftButton)
    qtbot.wait(30)
    assert win.vision_panel.view_mode == "map"
    assert win.drive.deadman_active is True

    # Simulate window focus loss -> motion must immediately zero
    win.eventFilter(win, QEvent(QEvent.Type.WindowDeactivate))
    assert win.drive.deadman_active is False
    last_drive = [c for c in win.transport.command_log if c.kind == "DRIVE"][-1]
    assert last_drive.payload["linear_mps"] == 0.0

    # Spacebar immediately latches SOFTWARE STOP
    qtbot.keyPress(win, Qt.Key.Key_Space)
    qtbot.wait(40)
    assert win.safety.state == SafetyState.STOP_LATCHED

    win.close()
