"""Subprocess runner for the Phase 1D end-to-end ROS 2 + PTY fake-ESP32 integration test.

Running in an isolated subprocess keeps `rclpy` out of the parent offline pytest process
and isolates ROS_DOMAIN_ID cleanly.
"""

from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Callable, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
FINAL_REPO = Path(os.environ.get("MOVIS_ROVER_REPO", str(Path.home() / "Caterpillar_2027_Final")))
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


def _load_fake_esp32_class():
    mod_path = FINAL_REPO / "src" / "cac_sim" / "test" / "test_manual_drive_loopback.py"
    spec = importlib.util.spec_from_file_location("cac_sim_fake_esp32_test", str(mod_path))
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.FakeMotorControllerEnc


def _wait_for(
    predicate: Callable[[], bool],
    *,
    tick_fn: Optional[Callable[[], None]] = None,
    timeout_s: float = 6.0,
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


def main() -> int:
    import rclpy  # noqa: F401  (verified available in subprocess)
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    from movis_gcs.comms.physical_ros_transport import PhysicalRosTransport
    from movis_gcs.controllers.physical_manual_controller import (
        STOP_UNCONFIRMED_WARNING,
        PhysicalManualController,
    )
    from movis_gcs.core.config_loader import load_config
    from movis_gcs.core.event_logger import EventLogger
    from movis_gcs.core.telemetry_models import ConnectionState, ControlMode, DataStatus, MotorId, SafetyState
    from movis_gcs.core.telemetry_store import TelemetryStore
    from movis_gcs.safety.safety_manager import SafetyManager

    _ = QApplication.instance() or QApplication([])
    FakeMotorControllerEnc = _load_fake_esp32_class()

    domain = "92"
    os.environ["ROS_DOMAIN_ID"] = domain
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    ros_env = {
        **os.environ,
        "ROS_DOMAIN_ID": domain,
        "ROS_LOCALHOST_ONLY": "1",
        "PYTHONPATH": f"{FINAL_REPO / 'src' / 'cac_sim'}:{os.environ.get('PYTHONPATH', '')}",
    }

    fake = FakeMotorControllerEnc()
    gate_proc: Optional[subprocess.Popen] = None
    bridge_proc: Optional[subprocess.Popen] = None
    transport: Optional[PhysicalRosTransport] = None

    try:
        gate_proc = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "cac_sim.velocity_gate",
                "--ros-args",
                "-p", "manual_mode:=true",
                "-p", "start_stopped:=true",
                "-p", 'require:=["/odom_raw:0.5"]',
                "-p", "timeout:=0.3",
                "-p", "max_v:=0.30",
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
                "cac_sim.esp32_bridge",
                "--ros-args",
                "-p", f"port:={fake.slave_path}",
                "-p", "cmd_vel_topic:=/cmd_vel_safe",
                "-p", "odom_topic:=/odom_raw",
                "-p", "publish_tf:=false",
                "-p", "wheel_diameter:=0.175",
                "-p", "track_width:=0.45",
                "-p", "max_pwm:=120",
                "-p", "min_pwm:=60",
                "-p", "cmd_timeout_sec:=0.5",
                "-p", "enc_stale_timeout_sec:=0.5",
            ],
            env=ros_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )

        cfg = load_config("physical_manual", enforce_offline_milestone1=False, transport_override="ros2_physical")
        store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False)
        logger = EventLogger(cfg.logging, enable_file=False)
        transport = PhysicalRosTransport(cfg, store, logger)
        safety = SafetyManager(
            transport,
            store,
            logger,
            read_only=False,
            allow_autonomous=False,
            allow_actuator_commands=False,
        )
        assert cfg.ros_physical is not None
        ctrl = PhysicalManualController(cfg.drive, cfg.ros_physical, safety, transport, logger)
        transport.set_safety_callbacks(
            on_connection_change=lambda c: (
                ctrl.on_connection_lost(c.value) if c != ConnectionState.CONNECTED else None,
                safety.on_connection_state_changed(c),
            ),
            on_rc_override_change=safety.on_rc_override_changed,
        )
        transport.set_physical_status_callbacks(
            on_gate_status=ctrl.on_gate_status,
            on_esp32_status=ctrl.on_esp32_status,
            on_stop_ack=ctrl.on_stop_ack,
        )

        assert transport.connect()
        assert _wait_for(
            lambda: transport.is_connected and ctrl.esp32_connected and ctrl.gate_stale_sensors == (),
            timeout_s=8.0,
        ), "Timed out waiting for GCS <-> Jetson velocity_gate + esp32_bridge handshake"

        # 1. Startup invariant: MONITOR / DISARMED, gate stopped & unselected, zero PWM
        assert safety.state == SafetyState.DISARMED
        assert safety.control_mode == ControlMode.MONITOR
        assert ctrl.gate_stopped is True and ctrl.gate_active_source == "none"
        assert fake.applied_left == 0 and fake.applied_right == 0

        # 2. Explicit RE-ARM -> ARMED / MONITOR -> Explicit MANUAL -> normal drive
        assert ctrl.request_rearm()[0]
        assert _wait_for(lambda: safety.state == SafetyState.ARMED and not ctrl.gate_stopped, timeout_s=3.0)
        assert safety.control_mode == ControlMode.MONITOR

        assert ctrl.request_manual_mode()[0]
        assert _wait_for(lambda: ctrl.is_control_enabled, timeout_s=3.0)
        assert safety.control_mode == ControlMode.MANUAL

        ctrl.set_linear_speed(0.20)
        ctrl.set_mouse_direction_held("forward", True)
        assert _wait_for(lambda: fake.applied_left > 0 and fake.applied_right > 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=2.0)
        snap = store.snapshot()
        assert snap.wheel_feedback[MotorId.FL].encoder_ticks is not None
        assert snap.odometry.status == DataStatus.LIVE

        # 3. Deadman release -> immediate zero
        ctrl.set_mouse_direction_held("forward", False)
        assert _wait_for(lambda: fake.applied_left == 0 and fake.applied_right == 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=1.5)

        # 4. Focus loss mid-drive -> immediate zero
        ctrl.set_mouse_direction_held("forward", True)
        assert _wait_for(lambda: fake.applied_left > 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=1.5)
        ctrl.on_focus_lost()
        assert _wait_for(lambda: fake.applied_left == 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=1.5)

        # 5. SOFTWARE STOP mid-drive -> latches STOP on both GCS & Jetson and confirms ACK within 1.0 s
        ctrl.set_mouse_direction_held("forward", True)
        assert _wait_for(lambda: fake.applied_left > 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=1.5)
        safety.trigger_software_stop("E2E test STOP")
        assert _wait_for(
            lambda: (
                fake.applied_left == 0
                and ctrl.gate_stopped
                and safety.state == SafetyState.STOP_LATCHED
                and ctrl.stop_confirmed
            ),
            tick_fn=lambda: ctrl.tick(0.05),
            timeout_s=2.0,
        )
        assert ctrl.stop_unconfirmed is False

        # 6. Reconnect after STOP -> stays DISARMED/STOP_LATCHED in MONITOR with zero motion
        transport.disconnect("Simulated GCS disconnect")
        assert transport.connect()
        assert _wait_for(lambda: transport.is_connected and ctrl.esp32_connected, timeout_s=6.0)
        assert safety.control_mode == ControlMode.MONITOR
        assert safety.state in (SafetyState.STOP_LATCHED, SafetyState.DISARMED)
        assert fake.applied_left == 0 and fake.applied_right == 0

        # 7. Explicit recovery + RC override activation & release
        assert ctrl.request_rearm()[0]
        assert _wait_for(lambda: safety.state == SafetyState.ARMED, timeout_s=3.0)
        assert ctrl.request_manual_mode()[0]
        assert _wait_for(lambda: ctrl.is_control_enabled, timeout_s=3.0)
        ctrl.set_mouse_direction_held("forward", True)
        assert _wait_for(lambda: fake.applied_left > 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=1.5)

        fake.rc_ch5, fake.rc_left, fake.rc_right = 1900, 60, 60
        assert _wait_for(lambda: safety.state == SafetyState.RC_OVERRIDE and safety.control_mode == ControlMode.MONITOR, timeout_s=2.0)
        fake.rc_ch5, fake.rc_left, fake.rc_right = 1000, 0, 0
        assert _wait_for(lambda: safety.state == SafetyState.DISARMED and not ctrl.rc_override_active, timeout_s=2.0)
        assert safety.control_mode == ControlMode.MONITOR and fake.applied_left == 0

        # 8. Stale encoder feedback reported clearly in GCS TelemetryStore
        fake.emit_enc = False
        assert _wait_for(
            lambda: store.snapshot().sensors["Encoders"].status == DataStatus.STALE and ctrl.esp32_enc_stale,
            timeout_s=2.0,
        )
        fake.emit_enc = True
        assert _wait_for(
            lambda: store.snapshot().sensors["Encoders"].status == DataStatus.LIVE and not ctrl.esp32_enc_stale,
            timeout_s=2.0,
        )

        # 9. ESP32 restart mid-drive -> stops, latches, no auto-recovery
        assert ctrl.request_rearm()[0]
        assert _wait_for(lambda: safety.state == SafetyState.ARMED, timeout_s=3.0)
        assert ctrl.request_manual_mode()[0]
        assert _wait_for(lambda: ctrl.is_control_enabled, timeout_s=3.0)
        ctrl.set_mouse_direction_held("forward", True)
        assert _wait_for(lambda: fake.applied_left > 0, tick_fn=lambda: ctrl.tick(0.05), timeout_s=1.5)
        fake.trigger_restart()
        assert _wait_for(
            lambda: fake.applied_left == 0 and ctrl.gate_stopped and safety.control_mode == ControlMode.MONITOR,
            timeout_s=3.0,
        )
        assert _wait_for(lambda: transport.is_connected and ctrl.esp32_connected, timeout_s=4.0)
        assert ctrl.gate_stopped and safety.control_mode == ControlMode.MONITOR and fake.applied_left == 0

        # 10. Explicit re-arm after recovery succeeds
        assert ctrl.request_rearm()[0]
        assert _wait_for(lambda: safety.state == SafetyState.ARMED and not ctrl.gate_stopped, timeout_s=3.0)
        assert ctrl.request_manual_mode()[0]
        assert _wait_for(lambda: ctrl.is_control_enabled, timeout_s=3.0)

        # 11. STOP acknowledgement timeout (> 1.0 s) when velocity_gate is unreachable -> STOP UNCONFIRMED warning
        _stop_proc(gate_proc)
        gate_proc = None
        time.sleep(0.15)
        safety.trigger_software_stop("E2E unconfirmed STOP timeout")
        assert _wait_for(
            lambda: (
                ctrl.stop_unconfirmed
                and ctrl.stop_warning_message == STOP_UNCONFIRMED_WARNING
                and safety.state == SafetyState.STOP_LATCHED
                and safety.control_mode == ControlMode.MONITOR
            ),
            tick_fn=lambda: ctrl.tick(0.05),
            timeout_s=3.0,
        )
        assert ctrl.stop_confirmed is False
        assert ctrl.permission_state == "STOP UNCONFIRMED"
        print("PHASE1_E2E_OK")
        return 0
    finally:
        if transport is not None:
            transport.disconnect("Test cleanup")
        _stop_proc(bridge_proc)
        _stop_proc(gate_proc)
        fake.close()


if __name__ == "__main__":
    raise SystemExit(main())
