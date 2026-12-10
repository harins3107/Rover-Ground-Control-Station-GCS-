"""GCS-side Autonomous Mission Coordinator & Global STOP Supervisor (Phase 4).

Enforces exclusive drive ownership between MONITOR, MANUAL, and AUTONOMOUS modes:
- Never permits manual (/teleop/cmd_vel) and autonomous (/mission/cmd_vel) overlap.
- Never reports RUNNING unless confirmed by live `/mission/status` from mission_controller.
- Enforces clean handoffs via `/drive_arbiter/select_none` -> confirm `active_source=='none'`
  -> `/drive_arbiter/select_mission` -> confirm `active_source=='mission'`.
- Coordinates Global Software STOP across ALL subsystems independently:
    1. Manual controller (zero burst)
    2. Drive arbiter (`/drive_arbiter/stop`)
    3. Mission controller (`/mission/stop`)
    4. Loader/hopper actuators (`stop_motion` -> hold measured position)
  and exposes per-subsystem STOP acknowledgment status to the UI.
"""

from __future__ import annotations

import threading
import time
from typing import Callable, Dict, Optional, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.controllers.cac_actuator_controller import CacActuatorController
from movis_gcs.controllers.cac_manual_controller import CacManualController
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import (
    ControlMode,
    DataStatus,
    MissionTelemetry,
    SafetyState,
)
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.safety.safety_manager import SafetyManager


ACTIVE_MISSION_STATES = frozenset({"STARTING", "RUNNING", "PAUSING", "RESUMING"})


class CacMissionController:
    """Thread-safe GCS coordinator for autonomous mission control and mode arbitration."""

    def __init__(
        self,
        safety: SafetyManager,
        transport: TransportInterface,
        store: TelemetryStore,
        logger: EventLogger,
        manual: CacManualController,
        actuators: Optional[CacActuatorController] = None,
        *,
        clock: Optional[Callable[[], float]] = None,
        status_timeout_sec: float = 2.0,
    ) -> None:
        self._lock = threading.RLock()
        self._safety = safety
        self._transport = transport
        self._store = store
        self._logger = logger
        self._manual = manual
        self._actuators = actuators
        self._clock = clock or time.monotonic
        self._status_timeout_sec = float(status_timeout_sec)

        # Confirmed status from live /mission/status topic (never fabricated)
        self._mission_state: str = "UNAVAILABLE"
        self._mission_name: str = "CAC 2026 Competition Dig-Carry-Unload"
        self._stage: str = "STANDBY"
        self._stage_index: int = 0
        self._total_stages: int = 11
        self._cycle: int = 0
        self._total_cycles: int = 2
        self._progress_pct: float = 0.0
        self._nav_goal: str = "None"
        self._nav_state: str = "IDLE"
        self._elapsed_sec: float = 0.0
        self._controller_ready: bool = False
        self._readiness_reasons: Tuple[str, ...] = ("Awaiting /mission/status from mission_controller",)
        self._fault_reason: str = ""
        self._stationary_hb: bool = False
        self._last_status_ts: Optional[float] = None
        self._select_mission_pending: bool = False

        # Per-subsystem Global STOP acknowledgment tracking
        self._stop_acks: Dict[str, str] = {
            "manual": "IDLE",
            "arbiter": "IDLE",
            "mission": "IDLE",
            "actuators": "IDLE",
        }

    # ------------------------------------------------------------ properties

    @property
    def mission_state(self) -> str:
        with self._lock:
            if not self.is_controller_connected:
                return "UNAVAILABLE"
            return self._mission_state

    @property
    def is_controller_connected(self) -> bool:
        with self._lock:
            if not self._transport.is_connected or self._last_status_ts is None:
                return False
            return (float(self._clock()) - self._last_status_ts) <= self._status_timeout_sec

    @property
    def is_mission_active(self) -> bool:
        with self._lock:
            return self.is_controller_connected and self._mission_state in ACTIVE_MISSION_STATES

    @property
    def is_mission_paused(self) -> bool:
        with self._lock:
            return self.is_controller_connected and self._mission_state == "PAUSED"

    @property
    def is_autonomous_ready(self) -> bool:
        with self._lock:
            return (
                self._transport.is_connected
                and self.is_controller_connected
                and self._controller_ready
                and self._safety.allow_autonomous
                and self._safety.state != SafetyState.STOP_LATCHED
                and not self._manual.has_watchdog_fault
            )

    @property
    def stop_acknowledgments(self) -> Dict[str, str]:
        with self._lock:
            return dict(self._stop_acks)

    @property
    def select_mission_pending(self) -> bool:
        with self._lock:
            return self._select_mission_pending

    # ------------------------------------------------- live status ingestion

    def on_mission_status(self, status: object) -> None:
        """Ingest parsed JSON from `/mission/status` (called from ROS worker thread)."""
        if not isinstance(status, dict):
            return
        now = float(self._clock())
        with self._lock:
            self._last_status_ts = now
            self._mission_name = str(status.get("mission_name", self._mission_name))
            self._mission_state = str(status.get("state", "UNKNOWN")).strip().upper()
            self._stage = str(status.get("stage", "STANDBY"))
            self._stage_index = int(status.get("stage_index", 0) or 0)
            self._total_stages = int(status.get("total_stages", 11) or 11)
            self._cycle = int(status.get("cycle", 0) or 0)
            self._total_cycles = int(status.get("total_cycles", 2) or 2)
            self._progress_pct = float(status.get("progress_pct", 0.0) or 0.0)
            self._nav_goal = str(status.get("nav_goal", "None"))
            self._nav_state = str(status.get("nav_state", "IDLE"))
            self._elapsed_sec = float(status.get("elapsed_sec", 0.0) or 0.0)
            self._controller_ready = bool(status.get("ready", False))
            reasons = status.get("readiness_reasons")
            self._readiness_reasons = (
                tuple(str(r) for r in reasons) if isinstance(reasons, list) else ()
            )
            self._fault_reason = str(status.get("fault_reason", ""))
            self._stationary_hb = bool(status.get("stationary_heartbeat_active", False))
            if bool(status.get("stop_acknowledged", False)):
                self._stop_acks["mission"] = "ACK"

            self._store.update_mission(
                MissionTelemetry(
                    state=self._mission_state,
                    cycles_ok=max(0, self._cycle - (0 if self._mission_state == "COMPLETED" else 1)),
                    cycles_started=self._cycle,
                    elapsed_sec=self._elapsed_sec,
                    mission_name=self._mission_name,
                    stage=self._stage,
                    stage_index=self._stage_index,
                    total_stages=self._total_stages,
                    cycle=self._cycle,
                    total_cycles=self._total_cycles,
                    progress_pct=self._progress_pct,
                    nav_goal=self._nav_goal,
                    nav_state=self._nav_state,
                    ready=self._controller_ready,
                    readiness_reasons=self._readiness_reasons,
                    fault_reason=self._fault_reason,
                    stationary_heartbeat_active=self._stationary_hb,
                    stop_acknowledged=bool(status.get("stop_acknowledged", False)),
                    note=self._fault_reason or f"{self._stage} ({self._nav_state})",
                    status=DataStatus.SIMULATION_LIVE if not self._transport.is_mock else DataStatus.MOCK,
                    timestamp=now,
                )
            )

    def on_connection_lost(self, reason: str = "ROS disconnected") -> None:
        with self._lock:
            self._select_mission_pending = False
            self._last_status_ts = None
            self._controller_ready = False
            self._mission_state = "UNAVAILABLE"
            self._fault_reason = f"Disconnected ({reason})"
            self._store.update_mission(
                MissionTelemetry(
                    state="UNAVAILABLE",
                    note=f"Mission controller disconnected ({reason})",
                    fault_reason=self._fault_reason,
                    status=DataStatus.UNAVAILABLE,
                    timestamp=None,
                )
            )

    # ------------------------------------------ exclusive mode transitions

    def request_autonomous_mode(self) -> Tuple[bool, str]:
        """Safely transition MONITOR or MANUAL -> AUTONOMOUS with strict zero-overlap handoff."""
        with self._lock:
            if not self._safety.allow_autonomous:
                return False, "Autonomous mode is disabled in this profile"
            if not self._transport.is_connected:
                return False, "Cannot enter AUTONOMOUS: transport disconnected"
            if self._safety.state == SafetyState.STOP_LATCHED:
                return False, "Software STOP is latched — click RE-ARM first"
            if self._manual.has_watchdog_fault:
                return False, "Cannot enter AUTONOMOUS: watchdog fault active"
            if not self.is_controller_connected:
                return False, "Cannot enter AUTONOMOUS: mission_controller not connected (/mission/status absent)"
            if self._manual.deadman_active or bool(self._manual.held_directions):
                return False, "Release manual deadman and stop manual motion before switching to AUTONOMOUS"
            if self._actuators is not None and self._actuators.is_moving:
                return False, "Wait for manual loader actuator move to complete or STOP before entering AUTONOMOUS"
            if self._mission_state in ("SAFETY_STOPPED", "FAILED"):
                return False, f"Mission controller is {self._mission_state} — reset mission first"

        # If coming from MANUAL, explicitly zero & deselect teleop first!
        if self._safety.control_mode == ControlMode.MANUAL or self._manual.arbiter_active_source == "teleop":
            self._manual.request_monitor_mode("Switching MANUAL -> AUTONOMOUS")
            # Confirm arbiter released teleop before selecting mission
            if self._manual.arbiter_active_source == "teleop":
                return False, "Waiting for drive_arbiter to confirm active_source='none' before selecting mission"

        # Ensure SafetyManager is ARMED (into MONITOR first) before requesting mission ownership
        if self._safety.state == SafetyState.DISARMED:
            ok_arm, msg_arm = self._safety.request_rearm(operator_confirmed=True)
            if not ok_arm:
                return False, msg_arm

        with self._lock:
            self._select_mission_pending = True

        select_fn = getattr(self._transport, "request_select_mission", None)
        if callable(select_fn):
            ok_req, msg_req = select_fn(self._on_select_mission_confirmed)
            if not ok_req:
                with self._lock:
                    self._select_mission_pending = False
                return False, msg_req
            self._logger.info("CacMission", "Requested /drive_arbiter/select_mission (awaiting confirmation).")
            return True, "Requested /drive_arbiter/select_mission"

        # Mock / fake transport fallback
        self._on_select_mission_confirmed(True, "Mock arbiter selected mission")
        return True, "AUTONOMOUS mode ready (mock arbiter)"

    def _on_select_mission_confirmed(self, success: bool, message: str = "") -> None:
        with self._lock:
            self._select_mission_pending = False
        if not success:
            self._safety.set_control_mode(ControlMode.MONITOR)
            self._logger.warn("CacMission", f"/drive_arbiter/select_mission rejected: {message}")
            return
        ok_mode, msg_mode = self._safety.set_control_mode(ControlMode.AUTONOMOUS)
        if not ok_mode:
            deselect_fn = getattr(self._transport, "request_select_none", None)
            if callable(deselect_fn):
                deselect_fn()
            self._logger.warn("CacMission", f"Safety rejected AUTONOMOUS: {msg_mode}")
            return
        self._logger.info("CacMission", "Arbiter confirmed active_source='mission' — AUTONOMOUS mode ready (press START to run).")

    def leave_autonomous_mode(self, target: ControlMode) -> Tuple[bool, str]:
        """Safely leave AUTONOMOUS -> MONITOR or prepare for MANUAL (always stops mission & deselects)."""
        if self.is_mission_active:
            if target == ControlMode.MANUAL:
                self.pause_mission()
            else:
                self.abort_mission("Operator switched to MONITOR")
        deselect_fn = getattr(self._transport, "request_select_none", None)
        if callable(deselect_fn):
            deselect_fn()
        self._safety.set_control_mode(ControlMode.MONITOR)
        self._logger.info("CacMission", f"Exited AUTONOMOUS safely (target={target.value}); mission source deselected.")
        return True, f"Exited AUTONOMOUS -> MONITOR (active_source='none')"

    # ---------------------------------------------- mission action commands

    def start_mission(self) -> Tuple[bool, str]:
        with self._lock:
            if self._safety.control_mode != ControlMode.AUTONOMOUS:
                return False, "Select AUTONOMOUS mode before starting mission"
            if self._safety.state != SafetyState.ARMED:
                return False, f"Cannot start mission while safety state is {self._safety.state.value}"
            if self._manual.arbiter_active_source != "mission":
                return False, f"Arbiter active_source is '{self._manual.arbiter_active_source}', expected 'mission'"
            if not self.is_autonomous_ready:
                reasons = "; ".join(self._readiness_reasons) or "Readiness checks incomplete"
                return False, f"Mission not ready: {reasons}"
        return self._call_mission_service("start")

    def pause_mission(self) -> Tuple[bool, str]:
        if not self.is_mission_active:
            return False, f"Cannot pause when mission state is {self.mission_state}"
        return self._call_mission_service("pause")

    def resume_mission(self) -> Tuple[bool, str]:
        with self._lock:
            if self._safety.control_mode != ControlMode.AUTONOMOUS:
                return False, "Select AUTONOMOUS mode before resuming mission"
            if self._manual.arbiter_active_source != "mission":
                return False, "Re-confirm AUTONOMOUS mode (active_source='mission') before resuming"
        return self._call_mission_service("resume")

    def abort_mission(self, reason: str = "Operator ABORT") -> Tuple[bool, str]:
        ok, msg = self._call_mission_service("abort")
        deselect_fn = getattr(self._transport, "request_select_none", None)
        if callable(deselect_fn):
            deselect_fn()
        self._logger.warn("CacMission", f"Mission ABORT requested ({reason}): {msg}")
        return ok, msg

    def reset_mission(self) -> Tuple[bool, str]:
        if self.is_mission_active:
            return False, "Abort or stop active mission before resetting"
        return self._call_mission_service("reset")

    def _call_mission_service(self, action: str) -> Tuple[bool, str]:
        fn = getattr(self._transport, "request_mission_action", None)
        if callable(fn):
            return fn(action)
        return False, f"Transport does not support mission service '{action}'"

    # ---------------------------------------------------- Global STOP path

    def trigger_global_stop(self, reason: str = "Global Software STOP") -> Dict[str, str]:
        """Independent multi-subsystem Software STOP with per-subsystem acknowledgment."""
        with self._lock:
            self._select_mission_pending = False
            self._stop_acks = {
                "manual": "PENDING",
                "arbiter": "PENDING",
                "mission": "PENDING",
                "actuators": "PENDING",
            }

        # 1. Halt actuators independently at current live measured position
        if self._actuators is not None:
            ok_act, _ = self._actuators.stop_motion(reason)
            with self._lock:
                self._stop_acks["actuators"] = "ACK" if ok_act else "ERR"
        else:
            with self._lock:
                self._stop_acks["actuators"] = "N/A"

        # 2. Send independent /mission/stop directly (does NOT rely solely on normal mission state flow)
        ok_m, _ = self._call_mission_service("stop")
        with self._lock:
            self._stop_acks["mission"] = "SENT" if ok_m else ("N/A" if not self.is_controller_connected else "ERR")

        # 3. Latch SafetyManager STOP -> triggers manual force_zero + /drive_arbiter/stop
        self._safety.trigger_software_stop(reason)
        with self._lock:
            self._stop_acks["manual"] = "ACK"
            self._stop_acks["arbiter"] = "ACK" if self._transport.is_connected else "LOCAL"
            return dict(self._stop_acks)

    def tick(self, dt: float) -> None:
        _ = dt
        with self._lock:
            if (
                self._last_status_ts is not None
                and (float(self._clock()) - self._last_status_ts) > self._status_timeout_sec
            ):
                if self._mission_state != "UNAVAILABLE":
                    self._mission_state = "UNAVAILABLE"
                    self._controller_ready = False
                    self._store.update_mission(
                        MissionTelemetry(
                            state="UNAVAILABLE",
                            note="Mission status timed out (STALE)",
                            status=DataStatus.STALE,
                            timestamp=self._last_status_ts,
                        )
                    )
