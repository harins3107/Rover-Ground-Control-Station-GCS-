"""Shared pytest fixtures for MOVIS GCS Milestone 1 tests."""

from __future__ import annotations

import pytest

from movis_gcs.comms.mock_transport import MockTransport
from movis_gcs.controllers.control_mode_manager import ControlModeManager
from movis_gcs.controllers.drive_controller import DriveController
from movis_gcs.core.config_loader import load_config
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager


class ManualClock:
    def __init__(self, start: float = 100.0) -> None:
        self.t = start

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> float:
        self.t += dt
        return self.t


@pytest.fixture
def clock() -> ManualClock:
    return ManualClock()


@pytest.fixture
def physical_stack(clock: ManualClock):
    cfg = load_config("physical")
    logger = EventLogger(cfg.logging, enable_file=False)
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=True, stale_timeout_sec=1.5, clock=clock)
    transport = MockTransport(cfg, store, logger, clock=clock)
    safety = SafetyManager(transport, store, logger)
    transport.set_safety_callbacks(
        on_connection_change=safety.on_connection_state_changed,
        on_rc_override_change=safety.on_rc_override_changed,
        on_power_loss_change=safety.on_power_rail_loss_changed,
    )
    modes = ControlModeManager(safety)
    drive = DriveController(cfg.drive, safety, transport, logger, clock=clock)
    return {
        "cfg": cfg,
        "logger": logger,
        "store": store,
        "transport": transport,
        "safety": safety,
        "modes": modes,
        "drive": drive,
        "clock": clock,
    }


@pytest.fixture
def sim_stack(clock: ManualClock):
    cfg = load_config("simulation")
    logger = EventLogger(cfg.logging, enable_file=False)
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=True, stale_timeout_sec=1.5, clock=clock)
    transport = MockTransport(cfg, store, logger, clock=clock)
    safety = SafetyManager(transport, store, logger)
    transport.set_safety_callbacks(
        on_connection_change=safety.on_connection_state_changed,
        on_rc_override_change=safety.on_rc_override_changed,
        on_power_loss_change=safety.on_power_rail_loss_changed,
    )
    modes = ControlModeManager(safety)
    drive = DriveController(cfg.drive, safety, transport, logger, clock=clock)
    return {
        "cfg": cfg,
        "logger": logger,
        "store": store,
        "transport": transport,
        "safety": safety,
        "modes": modes,
        "drive": drive,
        "clock": clock,
    }
