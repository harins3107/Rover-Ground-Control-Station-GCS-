"""Tests for TelemetryStore: commanded vs measured isolation, N/A states, staleness, thread safety."""

from __future__ import annotations

import threading

from movis_gcs.core.telemetry_models import DataStatus, ImuTelemetry, MotorId, WheelFeedbackState
from movis_gcs.core.telemetry_store import TelemetryStore


def test_commanded_motor_values_never_fabricate_encoder_feedback(clock):
    store = TelemetryStore(arm_kind="physical_2servo", stale_timeout_sec=1.5, clock=clock)
    store.update_motor_command(
        linear_mps=0.20,
        angular_rps=0.0,
        wheel_pwm={m: 150 for m in MotorId},
        source="MOCK:GCS_HOLD",
        status=DataStatus.MOCK,
        timestamp=clock(),
    )

    snap = store.snapshot()
    assert snap.motor_command.wheel_pwm[MotorId.FL] == 150
    for mid in MotorId:
        wf = snap.wheel_feedback[mid]
        assert wf.status == DataStatus.UNAVAILABLE
        assert wf.encoder_ticks is None
        assert wf.measured_rpm is None
        assert wf.measured_direction is None


def test_stale_telemetry_detected_after_timeout(clock):
    store = TelemetryStore(arm_kind="physical_2servo", stale_timeout_sec=1.0, clock=clock)
    store.update_imu(
        ImuTelemetry(
            accel_x=0.1,
            accel_y=0.0,
            accel_z=9.81,
            gyro_x=0.0,
            gyro_y=0.0,
            gyro_z=0.0,
            status=DataStatus.MOCK,
            timestamp=clock(),
        )
    )
    assert store.snapshot().imu.status == DataStatus.MOCK

    clock.advance(1.2)
    assert store.snapshot().imu.status == DataStatus.STALE


def test_thread_safe_concurrent_updates_and_snapshots(clock):
    store = TelemetryStore(arm_kind="sim_5dof", stale_timeout_sec=5.0, clock=clock)
    errors = []

    def writer():
        try:
            for i in range(100):
                store.update_imu(
                    ImuTelemetry(
                        accel_x=float(i) * 0.01,
                        accel_y=0.0,
                        accel_z=9.81,
                        gyro_x=0.0,
                        gyro_y=0.0,
                        gyro_z=0.01,
                        status=DataStatus.MOCK,
                        timestamp=clock(),
                    )
                )
                store.update_wheel_feedback(
                    {
                        m: WheelFeedbackState(
                            motor_id=m,
                            encoder_ticks=i,
                            measured_rpm=10.0,
                            measured_direction="FWD",
                            status=DataStatus.MOCK,
                            timestamp=clock(),
                        )
                        for m in MotorId
                    }
                )
        except Exception as exc:  # noqa: BLE001
            errors.append(exc)

    def reader():
        try:
            for _ in range(100):
                snap = store.snapshot()
                _ = store.get_imu_history()
                assert snap.is_mock_session is True
        except Exception as exc:  # noqa: BLE001
            errors.append(exc)

    threads = [threading.Thread(target=writer), threading.Thread(target=reader)]
    for th in threads:
        th.start()
    for th in threads:
        th.join()

    assert not errors
    assert len(store.get_imu_history()["t"]) == 100
