"""Phase 5 regression tests: CAC 2027 GCS START button gating, preconditions,
duplicate/STOP-latch/reconnect guards, physical profile preservation, and real ROS 2 E2E.
"""

from __future__ import annotations

import os
import subprocess
import time
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from movis_gcs.core.config_loader import load_config
from movis_gcs.core.telemetry_models import (
    ArmTelemetry,
    ConnectionState,
    ControlMode,
    DataStatus,
    LinkTelemetry,
    MissionTelemetry,
    OdometryTelemetry,
    RosDiagnosticsTelemetry,
    SafetyState,
    SensorHealthEntry,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.ui.main_window import MainWindow
from movis_gcs.ui.widgets.mission_panel import (
    MissionPanel,
    evaluate_cac2027_start_preconditions,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


def _seed_ready_store(store: TelemetryStore, now: float) -> None:
    store.set_system_states(
        control_mode=ControlMode.MONITOR,
        safety_state=SafetyState.DISARMED,
        deadman_active=False,
    )
    store.update_link(
        LinkTelemetry(
            connection_state=ConnectionState.CONNECTED,
            transport_name="RosTransport (ROS 2 Jazzy Sim)",
            is_mock=False,
            watchdog_ok=True,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now,
        )
    )
    store.update_odometry(
        OdometryTelemetry(
            x_m=-3.5,
            y_m=1.5,
            yaw_rad=0.0,
            vx_mps=0.0,
            wz_rps=0.0,
            frame_id="map",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now,
        )
    )
    store.update_arm(
        ArmTelemetry(
            kind="sim_3dof_loader",
            measured={"loader_lift_joint": -1.45, "loader_bucket_joint": 0.90, "hopper_gate_joint": 0.0},
            has_feedback=True,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now,
        )
    )
    for name in ("IMU", "LiDAR", "Encoders", "Camera", "Localization"):
        store.update_sensor_health(
            SensorHealthEntry(
                name=name,
                status=DataStatus.SIMULATION_LIVE,
                rate_hz=10.0,
                detail="live",
                timestamp=now,
            )
        )
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            bt_navigator_state="ACTIVE",
            localization_initialized=True,
            localization_fixes=9,
            map_to_odom_tf_available=True,
            map_to_odom_tf=(-3.5, 1.5, 0.0),
            scan_filtered_active=True,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now,
        )
    )
    store.update_mission(
        MissionTelemetry(
            state="START",
            operational_state="START",
            stage="START",
            autonomy_enabled=False,
            controller_present=True,
            status_has_heartbeat=True,
            start_service_available=True,
            startable=True,
            start_blockers=(),
            mission_control_mode="start_stop",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now,
        )
    )


def test_start_precondition_gating_all_blockers_and_ready_state(qtbot):
    now = [200.0]
    store = TelemetryStore(
        arm_kind="sim_3dof_loader",
        is_mock_session=False,
        stale_timeout_sec=2.0,
        mission_stale_timeout_sec=4.5,
        clock=lambda: now[0],
    )
    panel = MissionPanel()
    qtbot.addWidget(panel)
    panel.set_mission_control_mode("start_stop")

    # 1. All preconditions met -> START ENABLED, PAUSE/RESUME/RESET/CLR ERR DISABLED, STOP ENABLED
    _seed_ready_store(store, now[0])
    snap = store.snapshot()
    can_start, blockers = evaluate_cac2027_start_preconditions(snap)
    assert can_start is True and blockers == ()
    panel.update_from_snapshot(snap)
    assert panel.btn_start.isEnabled() is True
    assert panel.btn_pause.isEnabled() is False
    assert panel.btn_resume.isEnabled() is False
    assert panel.btn_reset.isEnabled() is False
    assert panel.btn_clear_err.isEnabled() is False
    assert panel.btn_abort.isEnabled() is True
    assert "READY TO START" in panel._fault_lbl.text()

    # 2. Uninitialized localization blocks START and displays reason
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            bt_navigator_state="ACTIVE",
            localization_initialized=False,
            map_to_odom_tf_available=False,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now[0],
        )
    )
    panel.update_from_snapshot(store.snapshot())
    assert panel.btn_start.isEnabled() is False
    assert "Localization" in panel._fault_lbl.text()
    assert "Localization" in panel.btn_start.toolTip()

    # 3. Nav2 INACTIVE blocks START
    _seed_ready_store(store, now[0])
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            bt_navigator_state="INACTIVE",
            localization_initialized=True,
            map_to_odom_tf_available=True,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now[0],
        )
    )
    panel.update_from_snapshot(store.snapshot())
    assert panel.btn_start.isEnabled() is False
    assert "Nav2" in panel._fault_lbl.text()

    # 4. Missing required sensor blocks START (LiDAR, IMU, Encoders, Camera)
    for sensor_key in ("IMU", "LiDAR", "Encoders", "Camera"):
        _seed_ready_store(store, now[0])
        store.update_sensor_health(
            SensorHealthEntry(name=sensor_key, status=DataStatus.UNAVAILABLE, detail="offline")
        )
        ok_s, reasons_s = evaluate_cac2027_start_preconditions(store.snapshot())
        assert ok_s is False, f"{sensor_key} unavailable should block START"
        assert reasons_s

    # 5. Camera NOT required when competition_no_video=True
    _seed_ready_store(store, now[0])
    store.update_sensor_health(SensorHealthEntry(name="Camera", status=DataStatus.UNAVAILABLE))
    store.update_ros_diagnostics(
        RosDiagnosticsTelemetry(
            bt_navigator_state="ACTIVE",
            localization_initialized=True,
            map_to_odom_tf_available=True,
            competition_no_video=True,
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now[0],
        )
    )
    assert evaluate_cac2027_start_preconditions(store.snapshot())[0] is True

    # 6. Server-side blocker (e.g. costmap unavailable) blocks START
    _seed_ready_store(store, now[0])
    store.update_mission(
        MissionTelemetry(
            state="START",
            operational_state="START",
            stage="START",
            autonomy_enabled=False,
            controller_present=True,
            status_has_heartbeat=True,
            start_service_available=True,
            startable=False,
            start_blockers=("Nav2 global costmap unavailable",),
            mission_control_mode="start_stop",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now[0],
        )
    )
    panel.update_from_snapshot(store.snapshot())
    assert panel.btn_start.isEnabled() is False
    assert "costmap" in panel._fault_lbl.text().lower()

    # 7. Software STOP latched or manual deadman held blocks START
    _seed_ready_store(store, now[0])
    store.set_system_states(safety_state=SafetyState.STOP_LATCHED)
    assert evaluate_cac2027_start_preconditions(store.snapshot())[0] is False
    _seed_ready_store(store, now[0])
    store.set_system_states(deadman_active=True)
    assert evaluate_cac2027_start_preconditions(store.snapshot())[0] is False

    # 8. Mission STOPPED latched blocks START
    _seed_ready_store(store, now[0])
    store.update_mission(
        MissionTelemetry(
            state="STOPPED",
            operational_state="STOPPED",
            stage="STOPPED",
            autonomy_enabled=True,
            controller_present=True,
            status_has_heartbeat=True,
            start_service_available=True,
            startable=False,
            mission_control_mode="start_stop",
            status=DataStatus.SIMULATION_LIVE,
            timestamp=now[0],
        )
    )
    panel.update_from_snapshot(store.snapshot())
    assert panel.btn_start.isEnabled() is False
    assert "STOPPED (latched)" in panel._fault_lbl.text()


def test_duplicate_start_stopped_latch_and_no_auto_restart_on_reconnect(qtbot):
    win = MainWindow(profile="cac2027_sim", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.show()
    qtbot.wait(20)
    try:
        win.store._is_mock = False
        now = win.store._clock()
        _seed_ready_store(win.store, now)

        start_calls = []
        stop_calls = []

        def _fake_start(on_done=None):
            start_calls.append(on_done)
            return True, "Requested /mission/start"

        def _fake_stop(on_done=None):
            stop_calls.append(on_done)
            if callable(on_done):
                on_done(True, "stop latched")
            return True, "Requested /mission/stop"

        win.transport.request_mission_start = _fake_start  # type: ignore[attr-defined]
        win.transport.request_mission_stop = _fake_stop  # type: ignore[attr-defined]
        win._refresh_fast()
        assert win.mission_panel.btn_start.isEnabled() is True

        # First click sends /mission/start and disables START while in-flight
        win._on_mission_start()
        assert len(start_calls) == 1
        assert win._cac2027_start_in_flight is True
        assert win.mission_panel.btn_start.isEnabled() is False

        # Second click while in-flight is blocked (no duplicate service call!)
        win._on_mission_start()
        assert len(start_calls) == 1

        # Simulate ACK + live mission state advancing to TRAVEL_TO_EXCAVATION
        start_calls[0](True, "Mission started")
        win.store.update_mission(
            MissionTelemetry(
                state="TRAVEL_TO_EXCAVATION",
                operational_state="TRAVEL_TO_EXCAVATION",
                stage="TRAVEL_TO_EXCAVATION",
                autonomy_enabled=True,
                controller_present=True,
                status_has_heartbeat=True,
                start_service_available=True,
                startable=False,
                mission_control_mode="start_stop",
                status=DataStatus.SIMULATION_LIVE,
                timestamp=win.store._clock(),
            )
        )
        win._refresh_fast()
        assert win._cac2027_start_in_flight is False
        assert win.mission_panel.btn_start.isEnabled() is False

        # Clicking STOP MISSION invokes /mission/stop immediately
        win._on_mission_abort()
        assert len(stop_calls) == 1

        # Disconnect + reconnect to an IDLE mission MUST NOT auto-call /mission/start
        win.safety.on_connection_state_changed(ConnectionState.LOST)
        win._cac2027_start_in_flight = False
        _seed_ready_store(win.store, win.store._clock())
        win.safety.on_connection_state_changed(ConnectionState.CONNECTED)
        win._refresh_fast()
        assert len(start_calls) == 1  # still 1 — zero automatic restart on reconnect!
        assert win.mission_panel.btn_start.isEnabled() is True
    finally:
        win.close()


def test_cac2027_ops_physical_profile_keeps_start_strictly_disabled(qtbot):
    win = MainWindow(profile="cac2027_ops", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    try:
        assert win._mission_control_mode == "stop_only"
        win.store._is_mock = False
        _seed_ready_store(win.store, win.store._clock())
        win._refresh_fast()
        assert win.mission_panel.btn_start.isEnabled() is False
        assert win.mission_panel.btn_pause.isEnabled() is False
        assert win.mission_panel.btn_resume.isEnabled() is False
    finally:
        win.close()


def test_phase5_e2e_real_ros2_idle_start_autonomous_stop_zero_vel():
    ros_setup = Path("/opt/ros/jazzy/setup.bash")
    if not ros_setup.is_file():
        pytest.skip("ROS 2 Jazzy not installed")
    site_pkgs = next((REPO_ROOT / ".venv" / "lib").glob("python*/site-packages"), None)
    assert site_pkgs is not None
    runner = REPO_ROOT / "tests" / "_phase5_mission_start_e2e.py"
    cmd = (
        f"source /opt/ros/jazzy/setup.bash && "
        f"PYTHONPATH={REPO_ROOT}:{site_pkgs}:${{PYTHONPATH:-}} "
        f"/usr/bin/python3 {runner}"
    )
    res = subprocess.run(
        ["bash", "-c", cmd],
        capture_output=True,
        text=True,
        timeout=50,
        check=False,
    )
    assert res.returncode == 0, f"Phase 5 E2E failed:\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
    assert "PHASE5_MISSION_START_E2E_OK" in res.stdout
