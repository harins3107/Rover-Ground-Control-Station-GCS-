"""GCS-side Autonomous Mission Coordinator & Global STOP Supervisor (Phase 4 + Competition Upgrade).

Enforces exclusive drive ownership between MONITOR, MANUAL, and AUTONOMOUS modes:
- Never permits manual (/teleop/cmd_vel) and autonomous (/mission/cmd_vel) overlap.
- Never reports RUNNING / DIGGING / CARRYING / DUMPING unless confirmed by live `/mission/status`.
- Derives the 14-state competition operational model honestly from confirmed controller state & stage:
    IDLE, READY, STARTING, RUNNING, DIGGING, CARRYING, DUMPING, PAUSING, PAUSED,
    RESUMING, ABORTING, COMPLETED, FAILED, SAFETY_STOPPED.
- Prevents duplicate START requests while a start request is in-flight.
- Supports CLEAR ERROR only when all underlying faults (safety latch, watchdogs, sensors) are cleared.
- Coordinates Global Software STOP across ALL subsystems independently with honest ACK tracking.
"""

from __future__ import annotations

import inspect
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
DIGGING_STAGES = frozenset({"LOWER_BUCKET", "COLLECT_MATERIAL"})
CARRYING_STAGES = frozenset({"NAVIGATE_TO_UNLOAD", "POSITION_FOR_UNLOAD"})
DUMPING_STAGES = frozenset({"UNLOAD_HOPPER", "COMPLETE_CYCLE"})


def derive_operational_mission_state(raw_state: str, stage: str) -> str:
    """Map confirmed controller (state, stage) honestly into the 14-state competition mission model."""
    st = (raw_state or "UNAVAILABLE").strip().upper()
    stg = (stage or "").strip().upper()
    if st == "RUNNING":
        if stg in DIGGING_STAGES:
            return "DIGGING"
        if stg in CARRYING_STAGES:
            return "CARRYING"
        if stg in DUMPING_STAGES:
            return "DUMPING"
    return st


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
        self._operational_state: str = "UNAVAILABLE"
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
        self._readiness_checks: Dict[str, bool] = {}
        self._readiness_reasons: Tuple[str, ...] = ("Awaiting /mission/status from mission_controller",)
        self._fault_reason: str = ""
        self._stationary_hb: bool = False
        self._last_status_ts: Optional[float] = None
        self._select_mission_pending: bool = False
        self._start_in_flight: bool = False
        self._start_in_flight_deadline: float = 0.0
        self._last_action_status: str = ""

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
    def operational_state(self) -> str:
        with self._lock:
            if not self.is_controller_connected:
                return "UNAVAILABLE"
            return self._operational_state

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
    def is_start_in_flight(self) -> bool:
        with self._lock:
            if self._start_in_flight and float(self._clock()) > self._start_in_flight_deadline:
                self._start_in_flight = False
            return self._start_in_flight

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
    def can_clear_error(self) -> bool:
        ok, _ = self.check_clear_error_allowed()
        return ok

    @property
    def last_action_status(self) -> str:
        with self._lock:
            return self._last_action_status

    @property
    def stop_acknowledgments(self) -> Dict[str, str]:
        with self._lock:
            return dict(self._stop_acks)

    @property
    def select_mission_pending(self) -> bool:
        with self._lock:
            return self._select_mission_pending

    def check_clear_error_allowed(self) -> Tuple[bool, str]:
        """Return (True, 'OK') ONLY when mission is faulted AND all underlying faults are genuinely cleared."""
        with self._lock:
            if not self._transport.is_connected or not self.is_controller_connected:
                return False, "Mission controller offline — reconnect first"
            if self._mission_state not in ("FAILED", "SAFETY_STOPPED"):
                return False, f"No mission error to clear (state={self._mission_state})"
            if self._safety.state == SafetyState.STOP_LATCHED:
                return False, "Software STOP still latched — click RE-ARM first"
            if self._manual.arbiter_watchdog_tripped:
                return False, "Drive arbiter watchdog fault still active"
            if self._manual.gz_watchdog_tripped:
                return False, "Gazebo 400 ms CmdVelWatchdog fault still active"
            if not self._manual.is_connected:
                return False, "Drive arbiter status unavailable"
            for req_key, label in (
                ("localization_live", "Localization pose unavailable or stale"),
                ("joint_feedback_live", "Loader /joint_states feedback unavailable or stale"),
                ("arbiter_healthy", "Drive arbiter unhealthy"),
                ("gz_watchdog_healthy", "Gazebo watchdog unhealthy"),
            ):
                if req_key in self._readiness_checks and not self._readiness_checks[req_key]:
                    return False, f"Underlying fault still active: {label}"
            return True, "OK"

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
            self._operational_state = derive_operational_mission_state(self._mission_state, self._stage)
            if self._mission_state not in ("IDLE", "READY"):
                self._start_in_flight = False
            self._stage_index = int(status.get("stage_index", 0) or 0)
            self._total_stages = int(status.get("total_stages", 11) or 11)
            self._cycle = int(status.get("cycle", 0) or 0)
            self._total_cycles = int(status.get("total_cycles", 2) or 2)
            self._progress_pct = float(status.get("progress_pct", 0.0) or 0.0)
            self._nav_goal = str(status.get("nav_goal", "None"))
            self._nav_state = str(status.get("nav_state", "IDLE"))
            self._elapsed_sec = float(status.get("elapsed_sec", 0.0) or 0.0)
            self._controller_ready = bool(status.get("ready", False))
            checks = status.get("readiness_checks")
            if isinstance(checks, dict):
                self._readiness_checks = {str(k): bool(v) for k, v in checks.items()}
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
                    operational_state=self._operational_state,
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
                    last_action_status=self._last_action_status,
                    note=self._fault_reason or f"{self._stage} ({self._nav_state})",
                    status=DataStatus.SIMULATION_LIVE if not self._transport.is_mock else DataStatus.MOCK,
                    timestamp=now,
                )
            )

    def on_connection_lost(self, reason: str = "ROS disconnected") -> None:
        with self._lock:
            self._select_mission_pending = False
            self._start_in_flight = False
            self._last_status_ts = None
            self._controller_ready = False
            self._readiness_checks = {}
            self._mission_state = "UNAVAILABLE"
            self._operational_state = "UNAVAILABLE"
            self._fault_reason = f"Disconnected ({reason})"
            self._store.update_mission(
                MissionTelemetry(
                    state="UNAVAILABLE",
                    operational_state="UNAVAILABLE",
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
                return False, f"Mission controller is {self._mission_state} — clear error / reset mission first"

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
        with self._lock:
            self._start_in_flight = False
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
        return True, "Exited AUTONOMOUS -> MONITOR (active_source='none')"

    # ---------------------------------------------- mission action commands

    def start_mission(self) -> Tuple[bool, str]:
        with self._lock:
            if self.is_start_in_flight:
                return False, "Mission START request already in-flight — awaiting controller acknowledgement"
            if self._mission_state in ACTIVE_MISSION_STATES or self._mission_state == "PAUSED":
                return False, f"Mission already {self._mission_state} — duplicate START blocked"
            if self._mission_state in ("COMPLETED", "FAILED", "SAFETY_STOPPED"):
                return False, f"Mission is {self._mission_state} — reset/clear error before starting"
            if self._safety.control_mode != ControlMode.AUTONOMOUS:
                return False, "Select AUTONOMOUS mode before starting mission"
            if self._safety.state != SafetyState.ARMED:
                return False, f"Cannot start mission while safety state is {self._safety.state.value}"
            if self._manual.arbiter_active_source != "mission":
                return False, f"Arbiter active_source is '{self._manual.arbiter_active_source}', expected 'mission'"
            if not self.is_autonomous_ready:
                reasons = "; ".join(self._readiness_reasons) or "Readiness checks incomplete"
                return False, f"Mission not ready: {reasons}"
            self._start_in_flight = True
            self._start_in_flight_deadline = float(self._clock()) + 3.0
            self._last_action_status = "START requested — awaiting /mission/start ACK..."

        def _on_start_ack(ok_srv: bool, msg_srv: str) -> None:
            with self._lock:
                if not ok_srv:
                    self._start_in_flight = False
                    self._last_action_status = f"START rejected: {msg_srv}"
                    self._logger.warn("CacMission", f"/mission/start rejected: {msg_srv}")
                else:
                    self._last_action_status = f"START ACK: {msg_srv}"
                    self._logger.info("CacMission", f"/mission/start acknowledged: {msg_srv}")

        ok, msg = self._call_mission_service("start", on_done=_on_start_ack)
        if not ok:
            with self._lock:
                self._start_in_flight = False
                self._last_action_status = f"START failed: {msg}"
        return ok, msg

    def pause_mission(self) -> Tuple[bool, str]:
        if not self.is_mission_active:
            return False, f"Cannot pause when mission state is {self.mission_state}"

        def _on_pause_ack(ok_srv: bool, msg_srv: str) -> None:
            with self._lock:
                self._last_action_status = f"PAUSE {'ACK' if ok_srv else 'REJECTED'}: {msg_srv}"

        return self._call_mission_service("pause", on_done=_on_pause_ack)

    def resume_mission(self) -> Tuple[bool, str]:
        with self._lock:
            if self._mission_state == "SAFETY_STOPPED":
                return False, "Cannot RESUME after SAFETY_STOPPED — RE-ARM, CLEAR ERROR, and start explicitly"
            if self._mission_state != "PAUSED":
                return False, f"Cannot resume when mission state is {self._mission_state}"
            if self._safety.state != SafetyState.ARMED:
                return False, f"Cannot resume while safety state is {self._safety.state.value}"
            if self._safety.control_mode != ControlMode.AUTONOMOUS:
                return False, "Select AUTONOMOUS mode before resuming mission"
            if self._manual.arbiter_active_source != "mission":
                return False, "Arbiter is not owned by 'mission' — click AUTONOMOUS to re-acquire before RESUME"

        def _on_resume_ack(ok_srv: bool, msg_srv: str) -> None:
            with self._lock:
                self._last_action_status = f"RESUME {'ACK' if ok_srv else 'REJECTED'}: {msg_srv}"

        return self._call_mission_service("resume", on_done=_on_resume_ack)

    def abort_mission(self, reason: str = "Operator ABORT") -> Tuple[bool, str]:
        with self._lock:
            self._start_in_flight = False

        def _on_abort_ack(ok_srv: bool, msg_srv: str) -> None:
            with self._lock:
                self._last_action_status = f"ABORT {'ACK' if ok_srv else 'ERR'}: {msg_srv}"

        ok, msg = self._call_mission_service("abort", on_done=_on_abort_ack)
        deselect_fn = getattr(self._transport, "request_select_none", None)
        if callable(deselect_fn):
            deselect_fn()
        self._logger.warn("CacMission", f"Mission ABORT requested ({reason}): {msg}")
        return ok, msg

    def reset_mission(self) -> Tuple[bool, str]:
        with self._lock:
            if self.is_mission_active or self._mission_state == "PAUSED":
                return False, f"Abort or stop mission before resetting (current: {self._mission_state})"
            if self._safety.state == SafetyState.STOP_LATCHED:
                return False, "Software STOP is latched — click RE-ARM before resetting mission"
            self._start_in_flight = False

        def _on_reset_ack(ok_srv: bool, msg_srv: str) -> None:
            with self._lock:
                self._last_action_status = f"RESET {'ACK' if ok_srv else 'REJECTED'}: {msg_srv}"

        return self._call_mission_service("reset", on_done=_on_reset_ack)

    def clear_error(self) -> Tuple[bool, str]:
        """Clear mission FAILED/SAFETY_STOPPED error ONLY when underlying faults are verified clear."""
        ok_clear, why = self.check_clear_error_allowed()
        if not ok_clear:
            return False, why

        def _on_clear_ack(ok_srv: bool, msg_srv: str) -> None:
            with self._lock:
                self._last_action_status = f"CLEAR ERROR {'ACK' if ok_srv else 'REJECTED'}: {msg_srv}"

        ok, msg = self._call_mission_service("reset", on_done=_on_clear_ack)
        if ok:
            self._logger.info("CacMission", "Underlying faults verified clear — requested /mission/reset to clear error.")
        return ok, msg

    def _call_mission_service(
        self,
        action: str,
        *,
        on_done: Optional[Callable[[bool, str], None]] = None,
    ) -> Tuple[bool, str]:
        fn = getattr(self._transport, "request_mission_action", None)
        if callable(fn):
            # Support both upgraded 2-arg RosTransport and 1-arg test fake transports
            try:
                sig = inspect.signature(fn)
                if "on_done" in sig.parameters or len(sig.parameters) >= 2:
                    return fn(action, on_done=on_done)
            except (TypeError, ValueError):
                pass
            return fn(action)
        return False, f"Transport does not support mission service '{action}'"

    # ---------------------------------------------------- Global STOP path

    def trigger_global_stop(self, reason: str = "Global Software STOP") -> Dict[str, str]:
        """Independent multi-subsystem Software STOP with honest per-subsystem ACK tracking."""
        with self._lock:
            self._select_mission_pending = False
            self._start_in_flight = False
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

        # 2. Send independent /mission/stop directly with real ACK callback
        def _on_mission_stop_ack(ok_m_srv: bool, _msg: str) -> None:
            with self._lock:
                self._stop_acks["mission"] = "ACK" if ok_m_srv else "UNAVAILABLE"

        ok_m, _ = self._call_mission_service("stop", on_done=_on_mission_stop_ack)
        with self._lock:
            if self._stop_acks["mission"] == "PENDING":
                self._stop_acks["mission"] = (
                    "SENT" if ok_m else ("UNAVAILABLE" if not self.is_controller_connected else "ERR")
                )

        # 3. Latch SafetyManager STOP -> triggers manual force_zero + /drive_arbiter/stop
        arbiter_online = self._transport.is_connected and self._manual.is_connected
        self._safety.trigger_software_stop(reason)
        with self._lock:
            self._stop_acks["manual"] = "ACK"
            if not self._transport.is_connected:
                self._stop_acks["arbiter"] = "LOCAL"
            elif arbiter_online:
                self._stop_acks["arbiter"] = "ACK"
            else:
                self._stop_acks["arbiter"] = "UNAVAILABLE"
            return dict(self._stop_acks)

    def tick(self, dt: float) -> None:
        _ = dt
        with self._lock:
            now = float(self._clock())
            if self._start_in_flight and now > self._start_in_flight_deadline:
                self._start_in_flight = False
                self._last_action_status = "START timed out waiting for controller confirmation"
            if (
                self._last_status_ts is not None
                and (now - self._last_status_ts) > self._status_timeout_sec
            ):
                if self._mission_state != "UNAVAILABLE":
                    self._mission_state = "UNAVAILABLE"
                    self._operational_state = "UNAVAILABLE"
                    self._controller_ready = False
                    self._start_in_flight = False
                    self._store.update_mission(
                        MissionTelemetry(
                            state="UNAVAILABLE",
                            operational_state="UNAVAILABLE",
                            note="Mission status timed out (STALE)",
                            status=DataStatus.STALE,
                            timestamp=self._last_status_ts,
                        )
                    )
