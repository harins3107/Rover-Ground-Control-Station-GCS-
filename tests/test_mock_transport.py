"""MockTransport tests: connect/disconnect, MOCK provenance, unavailable sensors, zero hardware imports."""

from __future__ import annotations

import sys

from movis_gcs.core.telemetry_models import ConnectionState, DataStatus, MotorId


def test_mock_transport_connect_disconnect_and_mock_provenance(physical_stack):
    transport = physical_stack["transport"]
    store = physical_stack["store"]

    assert transport.is_mock is True
    assert transport.is_connected is False
    assert store.snapshot().link.connection_state == ConnectionState.DISCONNECTED

    assert transport.connect() is True
    assert transport.is_connected is True
    transport.tick(0.05)

    snap = store.snapshot()
    assert snap.is_mock_session is True
    assert snap.link.connection_state == ConnectionState.CONNECTED
    assert snap.link.status == DataStatus.MOCK
    assert snap.imu.status == DataStatus.MOCK
    assert snap.imu.yaw_deg is None  # No compass yaw
    # Physical profile starts with encoders UNAVAILABLE (honest current ESP32 state)
    for mid in MotorId:
        assert snap.wheel_feedback[mid].status == DataStatus.UNAVAILABLE
        assert snap.wheel_feedback[mid].measured_rpm is None

    # Enable mock encoders -> transitions to MOCK
    transport.set_encoders_available(True)
    transport.tick(0.05)
    snap2 = store.snapshot()
    for mid in MotorId:
        assert snap2.wheel_feedback[mid].status == DataStatus.MOCK
        assert snap2.wheel_feedback[mid].measured_rpm is not None

    # Disconnect clears active state cleanly
    transport.disconnect("Test disconnect")
    assert transport.is_connected is False
    snap3 = store.snapshot()
    assert snap3.link.connection_state == ConnectionState.DISCONNECTED
    assert snap3.imu.status == DataStatus.UNAVAILABLE


def test_milestone1_never_imports_rclpy_or_serial():
    """Milestone 1 must remain strictly offline with zero ROS 2 or serial hardware imports."""
    assert "rclpy" not in sys.modules
    assert "serial" not in sys.modules
