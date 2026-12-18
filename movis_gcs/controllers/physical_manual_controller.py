"""Self-contained Phase 1 manual drive controller for the physical MOVIS rover.

Strictly isolated from simulation and CAC 2026 (`cac_sim_jazzy`) modules:
- Zero imports from `cac_sim_jazzy`, zero `rclpy`, zero `pyserial`.
- Routes manual commands ONLY via `/teleop/cmd_vel` to Jetson `velocity_gate`.
- Starts in safe DISARMED + MONITOR state (no automatic teleop selection).
- Requires explicit two-step operator action:
    1. RE-ARM -> `/velocity_gate/resume` confirmation -> ARMED + MONITOR (zero velocity)
    2. MANUAL -> `/velocity_gate/select_teleop` confirmation -> ARMED + MANUAL (CONTROL ENABLED)
- Requires active deadman (Shift + WASD/Arrows or hold-to-drive UI button) for non-zero motion.
- Immediately emits zero velocity on deadman release, focus loss, STOP, MONITOR transition,
  RC override, ESP32 disconnect/restart, gate stop/timeout, or application shutdown.
- Never auto-resumes motion after reconnect, STOP, RC override release, or link recovery.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Callable, Dict, Optional, Set, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.core.config_schema import DriveConfig, RosPhysicalConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import ConnectionState, ControlMode, DriveCommand, SafetyState
from movis_gcs.safety.safety_manager import SafetyManager

VALID_DIRECTIONS = frozenset({"forward", "reverse", "left", "right"})
STOP_ACK_TIMEOUT_SEC = 1.0
STOP_UNCONFIRMED_WARNING = "STOP UNCONFIRMED — USE PHYSICAL E-STOP"


class PhysicalManualController:
    """Thread-safe GCS manual controller for Jetson `velocity_gate` + `esp32_bridge`."""

    def __init__(
        self,
        drive_config: DriveConfig,
        ros_config: RosPhysicalConfig,
        safety: SafetyManager,
        transport: TransportInterface,
        logger: EventLogger,
        *,
        clock: Optional[Callable[[], float]] = None,
        stop_ack_timeout_sec: float = STOP_ACK_TIMEOUT_SEC,
    ) -> None:
        self._lock = threading.RLock()
        self._drive_cfg = drive_config
        self._ros_cfg = ros_config
        self._safety = safety
        self._transport = transport
        self._logger = logger
        self._clock = clock or time.monotonic

        self._max_linear = float(drive_config.max_linear_mps)
        self._max_angular = float(drive_config.max_angular_rps)
        self._linear_speed_limit = min(float(drive_config.default_linear_mps), self._max_linear)
        self._angular_speed_limit = min(float(drive_config.default_angular_rps), self._max_angular)
        self._status_timeout_sec = max(0.2, float(ros_config.status_timeout_sec))
        self._stop_ack_timeout_sec = max(0.05, float(stop_ack_timeout_sec))

        # Deadman & motion state (separate keyboard and mouse inputs)
        self._kb_shift_held: bool = False
        self._kb_directions: Set[str] = set()
        self._mouse_direction: Optional[str] = None
        self._current_linear: float = 0.0
        self._current_angular: float = 0.0
        self._last_sent_nonzero: bool = False

        # Confirmed Jetson backend state
        self._gate_status_t: Optional[float] = None
        self._esp32_status_t: Optional[float] = None
        self._gate_active_source: str = "none"
        self._gate_stopped: bool = True
        self._gate_stop_reason: str = "manual_startup"
        self._gate_stale_sensors: Tuple[str, ...] = ()
        self._esp32_connected: bool = False
        self._esp32_enc_stale: bool = True
        self._esp32_rc_override: bool = False
        self._esp32_rc_ch5: int = 0
        self._esp32_serial_error: str = ""
        self._esp32_restarted: bool = False

        self._rearm_pending: bool = False
        self._select_pending: bool = False
        self._stop_ack_pending: bool = False
        self._stop_requested_t: Optional[float] = None
        self._stop_confirmed: bool = False
        self._stop_unconfirmed: bool = False
        self._stop_warning_message: str = ""
        self._last_status_note: str = "DISARMED (MONITOR) — click RE-ARM then MANUAL"

        self._safety.register_stop_hook(self.force_zero)

    # ------------------------------------------------------------ properties

    @property
    def linear_speed(self) -> float:
        with self._lock:
            return self._linear_speed_limit

    @property
    def angular_speed(self) -> float:
        with self._lock:
            return self._angular_speed_limit

    @property
    def max_linear_speed(self) -> float:
        return self._max_linear

    @property
    def max_angular_speed(self) -> float:
        return self._max_angular

    @property
    def shift_held(self) -> bool:
        with self._lock:
            return self._kb_shift_held

    @property
    def deadman_active(self) -> bool:
        with self._lock:
            return bool(self._kb_shift_held or (self._mouse_direction is not None))

    @property
    def held_directions(self) -> Set[str]:
        with self._lock:
            out: Set[str] = set()
            if self._kb_shift_held:
                out.update(self._kb_directions)
            if self._mouse_direction is not None:
                out.add(self._mouse_direction)
            return out

    @property
    def gate_active_source(self) -> str:
        with self._lock:
            return self._gate_active_source

    @property
    def gate_stopped(self) -> bool:
        with self._lock:
            return self._gate_stopped

    @property
    def gate_stop_reason(self) -> str:
        with self._lock:
            return self._gate_stop_reason

    @property
    def gate_stale_sensors(self) -> Tuple[str, ...]:
        with self._lock:
            return self._gate_stale_sensors

    @property
    def esp32_connected(self) -> bool:
        with self._lock:
            return self._esp32_connected

    @property
    def esp32_enc_stale(self) -> bool:
        with self._lock:
            return self._esp32_enc_stale

    @property
    def rc_override_active(self) -> bool:
        with self._lock:
            return self._esp32_rc_override

    @property
    def status_note(self) -> str:
        with self._lock:
            return self._last_status_note

    @property
    def stop_ack_pending(self) -> bool:
        with self._lock:
            return self._stop_ack_pending

    @property
    def stop_confirmed(self) -> bool:
        with self._lock:
            return self._stop_confirmed

    @property
    def stop_unconfirmed(self) -> bool:
        with self._lock:
            return self._stop_unconfirmed

    @property
    def stop_warning_message(self) -> str:
        with self._lock:
            return self._stop_warning_message

    @property
    def is_backend_fresh(self) -> bool:
        with self._lock:
            if not self._transport.is_connected:
                return False
            if self._transport.is_mock:
                return True
            now = self._clock()
            if self._gate_status_t is None or (now - self._gate_status_t) > self._status_timeout_sec:
                return False
            if self._esp32_status_t is None or (now - self._esp32_status_t) > self._status_timeout_sec:
                return False
            return self._esp32_connected

    @property
    def is_control_enabled(self) -> bool:
        with self._lock:
            if not self.is_backend_fresh:
                return False
            if self._safety.state != SafetyState.ARMED or self._safety.control_mode != ControlMode.MANUAL:
                return False
            if self._transport.is_mock:
                return not self._esp32_rc_override
            return (
                not self._gate_stopped
                and self._gate_active_source == "teleop"
                and not self._gate_stale_sensors
                and not self._esp32_rc_override
            )

    @property
    def permission_state(self) -> str:
        with self._lock:
            if self._stop_unconfirmed:
                return "STOP UNCONFIRMED"
            if not self._transport.is_connected or not self.is_backend_fresh:
                return "LINK LOST"
            if self._safety.state == SafetyState.STOP_LATCHED or (
                self._gate_stopped and self._gate_stop_reason not in ("", "manual_startup")
            ):
                return "STOP LATCHED"
            if self._esp32_rc_override or self._safety.state == SafetyState.RC_OVERRIDE:
                return "RC OVERRIDE"
            if not self._transport.is_mock and (self._gate_stale_sensors or self._esp32_enc_stale):
                return "SENSOR HOLD"
            if self.is_control_enabled:
                return "CONTROL ENABLED"
            if (
                self._ros_cfg.allow_autonomous_mode
                and self._safety.state == SafetyState.ARMED
                and self._safety.control_mode == ControlMode.AUTONOMOUS
                and (self._transport.is_mock or self._gate_active_source == "auto")
            ):
                return "MISSION ACTIVE"
            if self._select_pending:
                return "SELECTING..."
            if self._rearm_pending:
                return "RE-ARMING..."
            if self._safety.state == SafetyState.DISARMED or self._gate_stopped:
                return "DISARMED"
            return "STANDBY"

    # ------------------------------------------------------- speed controls

    def set_linear_speed(self, mps: float) -> float:
        with self._lock:
            if isinstance(mps, bool) or not isinstance(mps, (int, float)) or not math.isfinite(mps):
                return self._linear_speed_limit
            self._linear_speed_limit = max(0.0, min(self._max_linear, float(mps)))
            return self._linear_speed_limit

    def set_angular_speed(self, rps: float) -> float:
        with self._lock:
            if isinstance(rps, bool) or not isinstance(rps, (int, float)) or not math.isfinite(rps):
                return self._angular_speed_limit
            self._angular_speed_limit = max(0.0, min(self._max_angular, float(rps)))
            return self._angular_speed_limit

    # ---------------------------------------------------- telemetry callbacks

    def on_gate_status(self, status: Dict[str, object]) -> None:
        """Process `/velocity_gate/status` JSON dict (thread-safe)."""
        if not isinstance(status, dict) or not status:
            return
        now = self._clock()
        drop_to_monitor = False
        latch_stop_reason: Optional[str] = None
        note_log: Optional[str] = None

        with self._lock:
            self._gate_status_t = now
            self._gate_active_source = str(status.get("active_source", "none"))
            self._gate_stopped = bool(status.get("stopped", True))
            self._gate_stop_reason = str(status.get("stop_reason", ""))
            stale = status.get("stale_sensors", ())
            self._gate_stale_sensors = tuple(stale) if isinstance(stale, (list, tuple)) else ()

            in_manual = self._safety.control_mode == ControlMode.MANUAL
            if self._gate_stopped:
                self._clear_local_inputs_locked()
                self._select_pending = False
                if self._gate_stop_reason in (
                    "service",
                    "/estop",
                    "teleop_timeout",
                    "esp32_disconnected",
                    "esp32_restarted",
                    "esp32_status_timeout",
                ):
                    if self._safety.state != SafetyState.STOP_LATCHED:
                        latch_stop_reason = f"Jetson velocity_gate latched STOP ({self._gate_stop_reason})"
                    if not self._stop_unconfirmed:
                        self._last_status_note = f"STOP LATCHED ({self._gate_stop_reason}) — explicit RE-ARM required"
                elif in_manual:
                    drop_to_monitor = True
                    note_log = f"velocity_gate stopped ({self._gate_stop_reason})"
                    self._last_status_note = "DISARMED (MONITOR) — click RE-ARM then MANUAL"
            elif in_manual and self._gate_active_source != "teleop":
                self._clear_local_inputs_locked()
                drop_to_monitor = True
                note_log = f"velocity_gate source changed to '{self._gate_active_source}'"
                self._last_status_note = f"Returned to MONITOR (gate source={self._gate_active_source})"

        if latch_stop_reason is not None:
            self._safety.set_deadman_active(False)
            self._safety.trigger_software_stop(latch_stop_reason)
        elif drop_to_monitor:
            self._safety.set_deadman_active(False)
            self._safety.set_control_mode(ControlMode.MONITOR)
            self._emit_zero(source="PHYS_GATE_DROP_ZERO")
            if note_log:
                self._logger.warn("PhysicalManualController", f"{note_log} — returned to MONITOR.")

    def on_esp32_status(self, status: Dict[str, object]) -> None:
        """Process `/esp32/status` JSON dict (thread-safe)."""
        if not isinstance(status, dict) or not status:
            return
        now = self._clock()
        rc_changed: Optional[Tuple[bool, int]] = None
        lost_link_reason: Optional[str] = None
        recovered_link = False

        with self._lock:
            was_connected = self._esp32_connected
            prev_rc = self._esp32_rc_override

            self._esp32_status_t = now
            self._esp32_connected = bool(status.get("connected", False))
            self._esp32_enc_stale = bool(status.get("enc_stale", True))
            self._esp32_rc_override = bool(status.get("rc_override", False))
            self._esp32_rc_ch5 = int(status.get("rc_ch5", 0) or 0)
            self._esp32_serial_error = str(status.get("serial_error", ""))
            self._esp32_restarted = bool(status.get("restarted", False))

            if self._esp32_rc_override != prev_rc:
                rc_changed = (self._esp32_rc_override, self._esp32_rc_ch5)
                if self._esp32_rc_override:
                    self._clear_local_inputs_locked()
                    self._select_pending = False
                    self._last_status_note = f"RC OVERRIDE active (CH5={self._esp32_rc_ch5}) — GCS locked"
                else:
                    self._last_status_note = "RC override released — remains DISARMED (explicit RE-ARM required)"

            if not self._esp32_connected and (
                was_connected
                or self._safety.control_mode == ControlMode.MANUAL
                or self._safety.state == SafetyState.ARMED
            ):
                self._clear_local_inputs_locked()
                self._select_pending = False
                self._rearm_pending = False
                if self._esp32_restarted:
                    lost_link_reason = "ESP32 restarted"
                elif self._esp32_serial_error:
                    lost_link_reason = f"ESP32 serial error: {self._esp32_serial_error}"
                else:
                    lost_link_reason = "ESP32 link disconnected"
                self._last_status_note = f"LINK LOST ({lost_link_reason}) — explicit recovery required"
            elif self._esp32_connected and not was_connected:
                recovered_link = True
                self._last_status_note = "ESP32 link restored — remains DISARMED/STOPPED (explicit RE-ARM required)"

        if rc_changed is not None:
            active, ch5 = rc_changed
            if active:
                self._emit_zero(source="PHYS_RC_OVERRIDE_ZERO")
                deselect = getattr(self._transport, "request_select_none", None)
                if callable(deselect):
                    deselect()
            self._safety.on_rc_override_changed(active, ch5)

        if lost_link_reason is not None:
            self._safety.set_deadman_active(False)
            self._emit_zero(source="PHYS_ESP32_LOST_ZERO")
            if self._safety.state != SafetyState.STOP_LATCHED:
                self._safety.on_connection_state_changed(ConnectionState.LOST)
            self._logger.error("PhysicalManualController", f"{lost_link_reason} — drive halted.")
        elif recovered_link:
            self._safety.on_connection_state_changed(ConnectionState.CONNECTED)

    def on_connection_lost(self, reason: str = "Transport disconnected") -> None:
        with self._lock:
            self._select_pending = False
            self._rearm_pending = False
            self._clear_local_inputs_locked()
            self._gate_active_source = "none"
            self._esp32_connected = False
            self._last_status_note = f"LINK LOST ({reason}) — explicit RE-ARM + MANUAL required on reconnect"
        self._safety.set_deadman_active(False)

    # ---------------------------------------------- explicit mode & re-arm API

    def request_rearm(self) -> Tuple[bool, str]:
        """Explicit operator RE-ARM: calls `/velocity_gate/resume` and lands in ARMED + MONITOR."""
        with self._lock:
            if not self._transport.is_connected:
                return False, "Cannot re-arm: transport is disconnected"
            if not self._transport.is_mock and not self.is_backend_fresh:
                return False, "Cannot re-arm: Jetson velocity_gate or ESP32 link is unavailable"
            if self._esp32_rc_override:
                return False, "Cannot re-arm: FlySky RC override is active"
            if self._kb_shift_held or self._kb_directions or self._mouse_direction is not None:
                return False, "Cannot re-arm: release all drive keys and buttons first"
            self._rearm_pending = True
            self._last_status_note = "Requesting /velocity_gate/resume..."

        async_rearm = getattr(self._transport, "request_rearm_async", None)
        if callable(async_rearm):
            ok_req, msg_req = async_rearm(self._on_rearm_confirmed)
            if not ok_req:
                with self._lock:
                    self._rearm_pending = False
                    self._last_status_note = f"Re-arm failed: {msg_req}"
                return False, msg_req
            return True, "Requested /velocity_gate/resume (awaiting Jetson confirmation)"

        # Mock transport synchronous path
        ok, msg = self._safety.request_rearm(operator_confirmed=True)
        with self._lock:
            self._rearm_pending = False
            if ok:
                self._clear_stop_ack_state_locked()
                self._gate_stopped = False
                self._gate_stop_reason = ""
                self._gate_active_source = "none"
                self._last_status_note = "ARMED (MONITOR) — click MANUAL to acquire teleop ownership"
            else:
                self._last_status_note = f"Re-arm blocked: {msg}"
        return ok, msg

    def _on_rearm_confirmed(self, success: bool, message: str = "") -> None:
        with self._lock:
            self._rearm_pending = False
            if not success:
                self._last_status_note = f"Re-arm rejected by Jetson: {message or 'velocity_gate denied'}"
                self._logger.warn("PhysicalManualController", self._last_status_note)
                return

        ok, msg = self._safety.request_rearm(operator_confirmed=True)
        with self._lock:
            if ok:
                self._clear_stop_ack_state_locked()
                self._gate_stopped = False
                self._gate_stop_reason = ""
                self._gate_active_source = "none"
                self._last_status_note = "ARMED (MONITOR) — click MANUAL to select teleop"
            else:
                self._last_status_note = f"Re-arm blocked by SafetyManager: {msg}"

    def request_manual_mode(self) -> Tuple[bool, str]:
        """Explicitly request `/velocity_gate/select_teleop` ownership (requires ARMED)."""
        with self._lock:
            if self._safety.state == SafetyState.STOP_LATCHED:
                return False, "STOP is latched — click RE-ARM before selecting MANUAL"
            if self._safety.state != SafetyState.ARMED:
                return False, f"System is {self._safety.state.value} — click RE-ARM before selecting MANUAL"
            if not self.is_backend_fresh:
                return False, "Cannot enter MANUAL: Jetson velocity_gate or ESP32 link is unavailable"
            if self._esp32_rc_override:
                return False, "Cannot enter MANUAL: FlySky RC override is active"
            if not self._transport.is_mock and self._gate_stopped:
                return False, f"Cannot enter MANUAL: velocity_gate is stopped ({self._gate_stop_reason}) — click RE-ARM"
            if not self._transport.is_mock and self._gate_stale_sensors:
                return False, f"Cannot enter MANUAL: stale required sensor(s) {list(self._gate_stale_sensors)}"
            if self._kb_shift_held or self._kb_directions or self._mouse_direction is not None:
                return False, "Release all drive keys and buttons before enabling MANUAL"

            self._select_pending = True
            self._clear_local_inputs_locked()
            self._last_status_note = "Requesting /velocity_gate/select_teleop..."

        select_fn = getattr(self._transport, "request_select_teleop", None)
        if callable(select_fn):
            ok_req, msg_req = select_fn(self._on_select_teleop_confirmed)
            if not ok_req:
                with self._lock:
                    self._select_pending = False
                    self._last_status_note = f"select_teleop failed: {msg_req}"
                return False, msg_req
            return True, "Requested /velocity_gate/select_teleop (awaiting confirmation)"

        # Mock transport fallback
        self._on_select_teleop_confirmed(True, "Mock velocity_gate confirmed teleop")
        return True, "MANUAL enabled (mock)"

    def _on_select_teleop_confirmed(self, success: bool, message: str = "") -> None:
        with self._lock:
            self._select_pending = False
            self._clear_local_inputs_locked()
            if not success:
                self._gate_active_source = "none"
                self._last_status_note = f"MANUAL rejected: {message or 'velocity_gate denied'}"
                self._logger.warn("PhysicalManualController", self._last_status_note)
                return
            self._gate_active_source = "teleop"

        ok_mode, msg_mode = self._safety.set_control_mode(ControlMode.MANUAL)
        if not ok_mode:
            with self._lock:
                self._gate_active_source = "none"
                self._last_status_note = f"Safety interlock held MONITOR: {msg_mode}"
            deselect = getattr(self._transport, "request_select_none", None)
            if callable(deselect):
                deselect()
            return

        with self._lock:
            self._last_status_note = "MANUAL ARMED — Hold Shift + WASD/Arrows or Hold Drive Buttons"
        self._emit_zero(source="PHYS_MANUAL_ARMED_ZERO")
        self._logger.info("PhysicalManualController", "velocity_gate confirmed teleop — MANUAL CONTROL ENABLED (zero velocity).")

    def request_monitor_mode(self, reason: str = "Operator selected MONITOR") -> Tuple[bool, str]:
        with self._lock:
            self._select_pending = False
            self._clear_local_inputs_locked()
            self._gate_active_source = "none"
            self._last_status_note = "Standby (MONITOR) — teleop deselected"
        self._safety.set_deadman_active(False)
        self._emit_zero(source="PHYS_MONITOR_ZERO")
        deselect = getattr(self._transport, "request_select_none", None)
        if callable(deselect):
            deselect()
        self._safety.set_control_mode(ControlMode.MONITOR)
        self._logger.info("PhysicalManualController", f"Returned to MONITOR ({reason}).")
        return True, "Returned to MONITOR mode"

    def request_autonomous_mode(self) -> Tuple[bool, str]:
        """Explicitly select velocity_gate autonomous source ('auto') when allowed by profile."""
        if not self._ros_cfg.allow_autonomous_mode:
            return False, "Autonomous mode is disabled in this physical profile"
        with self._lock:
            self._clear_local_inputs_locked()
            if not self._transport.is_connected:
                return False, "Transport disconnected"
            if self._safety.state != SafetyState.ARMED:
                return False, f"Re-arm first (current state: {self._safety.state.value})"
            if self._esp32_rc_override:
                return False, "Blocked: FlySky RC override is active"
        self._safety.set_deadman_active(False)
        self._emit_zero(source="PHYS_SELECT_AUTO_ZERO")
        if self._transport.is_mock:
            ok, msg = self._safety.set_control_mode(ControlMode.AUTONOMOUS)
            if ok:
                with self._lock:
                    self._gate_active_source = "auto"
                    self._last_status_note = "AUTONOMOUS (gate='auto') — onboard nav owns /cmd_vel"
            return ok, msg
        select_auto = getattr(self._transport, "request_select_auto", None)
        if not callable(select_auto):
            return False, "Transport does not support velocity_gate/select_auto"
        with self._lock:
            self._select_pending = True
            self._last_status_note = "Requesting /velocity_gate/select_auto..."

        def _on_done(ok: bool, message: str) -> None:
            with self._lock:
                self._select_pending = False
                if not ok:
                    self._last_status_note = f"AUTONOMOUS rejected: {message}"
                    self._logger.warn("PhysicalManualController", self._last_status_note)
                    return
                self._gate_active_source = "auto"
            ok_m, msg_m = self._safety.set_control_mode(ControlMode.AUTONOMOUS)
            if not ok_m:
                with self._lock:
                    self._gate_active_source = "none"
                    self._last_status_note = f"Safety interlock held MONITOR: {msg_m}"
                deselect = getattr(self._transport, "request_select_none", None)
                if callable(deselect):
                    deselect()
                return
            with self._lock:
                self._last_status_note = "AUTONOMOUS (gate='auto') — onboard Nav2/mission owns /cmd_vel"
            self._logger.info("PhysicalManualController", "velocity_gate confirmed auto source ownership.")

        ok_req, msg_req = select_auto(_on_done)
        if not ok_req:
            with self._lock:
                self._select_pending = False
                self._last_status_note = f"AUTONOMOUS rejected: {msg_req}"
        return ok_req, msg_req

    # ---------------------------------------------- deadman & direction inputs

    def set_shift_held(self, held: bool) -> Tuple[bool, str]:
        if not isinstance(held, bool):
            with self._lock:
                self._clear_local_inputs_locked()
            self._safety.set_deadman_active(False)
            self._emit_zero(source="PHYS_INVALID_DEADMAN")
            return False, "Invalid deadman value"

        with self._lock:
            self._kb_shift_held = held
            active = self.deadman_active
            can_emit = self.is_control_enabled
            if not held:
                self._current_linear = 0.0
                self._current_angular = 0.0

        self._safety.set_deadman_active(active and can_emit)
        if not held:
            self._emit_zero(source="PHYS_SHIFT_RELEASE_ZERO", force_even_idle=True)
            return True, "Shift deadman released"
        if can_emit:
            return self._emit_ramped(dt=0.05, source="PHYS_KB_HOLD")
        return False, f"Drive locked ({self.permission_state})"

    def set_keyboard_direction(self, direction: object, held: bool) -> Tuple[bool, str]:
        if not isinstance(direction, str) or direction.lower().strip() not in VALID_DIRECTIONS or not isinstance(held, bool):
            with self._lock:
                self._clear_local_inputs_locked()
            self._safety.set_deadman_active(False)
            self._emit_zero(source="PHYS_INVALID_DIRECTION")
            return False, f"Invalid drive direction: {direction!r}"

        d = direction.lower().strip()
        with self._lock:
            if held:
                self._kb_directions.add(d)
            else:
                self._kb_directions.discard(d)
            active = self.deadman_active
            can_emit = self.is_control_enabled
            shift_on = self._kb_shift_held
            if not held and not self.held_directions:
                self._current_linear = 0.0
                self._current_angular = 0.0

        self._safety.set_deadman_active(active and can_emit)
        if can_emit:
            if held and not shift_on:
                self._emit_zero(source="PHYS_NO_SHIFT_ZERO")
                return False, "Hold Shift deadman while pressing direction keys"
            if not self.held_directions:
                self._emit_zero(source="PHYS_KB_RELEASE_ZERO", force_even_idle=True)
                return True, "Stopped on release"
            return self._emit_ramped(dt=0.05, source="PHYS_KB_HOLD")
        if not held and self._last_sent_nonzero:
            self._emit_zero(source="PHYS_KB_RELEASE_ZERO", force_even_idle=True)
        return False, f"Drive locked ({self.permission_state})"

    def set_mouse_direction_held(self, direction: object, held: bool) -> Tuple[bool, str]:
        if not isinstance(direction, str) or direction.lower().strip() not in VALID_DIRECTIONS or not isinstance(held, bool):
            with self._lock:
                self._clear_local_inputs_locked()
            self._safety.set_deadman_active(False)
            self._emit_zero(source="PHYS_INVALID_MOUSE_DIR")
            return False, f"Invalid mouse direction: {direction!r}"

        d = direction.lower().strip()
        with self._lock:
            if held:
                if not self.is_control_enabled:
                    self._mouse_direction = None
                    return False, f"Drive locked ({self.permission_state})"
                self._mouse_direction = d
            else:
                if self._mouse_direction == d:
                    self._mouse_direction = None
                if not self.held_directions:
                    self._current_linear = 0.0
                    self._current_angular = 0.0
            active = self.deadman_active
            can_emit = self.is_control_enabled

        self._safety.set_deadman_active(active and can_emit)
        if not held:
            self._emit_zero(source="PHYS_MOUSE_RELEASE_ZERO", force_even_idle=True)
            return True, "Mouse drive released"
        if can_emit:
            return self._emit_ramped(dt=0.05, source="PHYS_MOUSE_HOLD")
        return False, f"Drive locked ({self.permission_state})"

    def release_all_mouse_directions(self) -> None:
        with self._lock:
            if self._mouse_direction is None:
                return
            self._mouse_direction = None
            if not self.held_directions:
                self._current_linear = 0.0
                self._current_angular = 0.0
            active = self.deadman_active
            can_emit = self.is_control_enabled
        self._safety.set_deadman_active(active and can_emit)
        self._emit_zero(source="PHYS_MOUSE_GLOBAL_RELEASE_ZERO", force_even_idle=True)

    # Compatibility alias for DrivePanel signal
    def set_direction_held(self, direction: str, held: bool) -> Tuple[bool, str]:
        return self.set_mouse_direction_held(direction, held)

    # ---------------------------------------------------- safety halt hooks

    def on_focus_lost(self) -> None:
        with self._lock:
            had_active = bool(
                self._kb_shift_held
                or self._kb_directions
                or self._mouse_direction is not None
                or self._last_sent_nonzero
            )
            self._clear_local_inputs_locked()
        self._safety.set_deadman_active(False)
        if had_active or self.is_control_enabled:
            self._emit_zero(source="PHYS_FOCUS_LOST_ZERO", force_even_idle=True)
            self._logger.warn("PhysicalManualController", "Window focus lost — deadman cleared and zero command sent.")

    def force_zero(self, reason: str = "Safety halt") -> None:
        now = self._clock()
        with self._lock:
            self._select_pending = False
            self._rearm_pending = False
            self._clear_local_inputs_locked()
            if self._safety.state == SafetyState.STOP_LATCHED:
                self._gate_active_source = "none"
                self._gate_stopped = True
                if self._transport.is_mock:
                    self._stop_ack_pending = False
                    self._stop_requested_t = None
                    self._stop_confirmed = True
                    self._stop_unconfirmed = False
                    self._stop_warning_message = ""
                    self._last_status_note = f"STOP LATCHED ({reason}) — click RE-ARM to recover"
                else:
                    self._stop_ack_pending = True
                    self._stop_requested_t = now
                    self._stop_confirmed = False
                    self._stop_unconfirmed = False
                    self._stop_warning_message = ""
                    self._last_status_note = (
                        f"STOP LATCHED ({reason}) — awaiting /velocity_gate/stop acknowledgement"
                    )
            else:
                self._gate_active_source = "none"
        self._safety.set_deadman_active(False)
        if self._transport.is_connected:
            self._emit_zero(source=f"PHYS_SAFETY_ZERO:{reason}", force_even_idle=True)

    def on_stop_ack(self, success: bool, message: str = "") -> None:
        """Process `/velocity_gate/stop` acknowledgement callback (thread-safe)."""
        now = self._clock()
        trigger_unconfirmed_detail: Optional[str] = None
        log_confirmed = False

        with self._lock:
            if self._safety.state != SafetyState.STOP_LATCHED:
                return
            if success:
                timed_out = (
                    self._stop_unconfirmed
                    or (
                        self._stop_requested_t is not None
                        and (now - self._stop_requested_t) > self._stop_ack_timeout_sec
                    )
                )
                if timed_out:
                    # Preserve STOP UNCONFIRMED warning if the 1.0 s SLA was already breached
                    self._stop_ack_pending = False
                    if not self._stop_unconfirmed:
                        trigger_unconfirmed_detail = (
                            f"/velocity_gate/stop acknowledgement exceeded {self._stop_ack_timeout_sec:.1f} s"
                        )
                else:
                    self._stop_ack_pending = False
                    self._stop_confirmed = True
                    self._stop_unconfirmed = False
                    self._stop_warning_message = ""
                    self._last_status_note = "STOP LATCHED (confirmed by /velocity_gate/stop) — explicit RE-ARM required"
                    log_confirmed = True
            else:
                self._stop_ack_pending = False
                if not self._stop_unconfirmed:
                    trigger_unconfirmed_detail = message or "/velocity_gate/stop did not acknowledge"

        if log_confirmed:
            self._logger.info(
                "PhysicalManualController",
                f"/velocity_gate/stop acknowledged ({message or 'stopped'}); STOP remains latched.",
            )
        elif trigger_unconfirmed_detail is not None:
            self._latch_stop_unconfirmed(trigger_unconfirmed_detail)

    def _latch_stop_unconfirmed(self, detail: str) -> None:
        with self._lock:
            self._stop_ack_pending = False
            self._stop_confirmed = False
            self._stop_unconfirmed = True
            self._stop_warning_message = STOP_UNCONFIRMED_WARNING
            self._last_status_note = STOP_UNCONFIRMED_WARNING
        self._safety.mark_stop_unconfirmed(STOP_UNCONFIRMED_WARNING)
        self._logger.error("PhysicalManualController", f"{STOP_UNCONFIRMED_WARNING} ({detail}).")

    def _clear_stop_ack_state_locked(self) -> None:
        self._stop_ack_pending = False
        self._stop_requested_t = None
        self._stop_confirmed = False
        self._stop_unconfirmed = False
        self._stop_warning_message = ""

    def on_app_closing(self) -> None:
        with self._lock:
            self._select_pending = False
            self._rearm_pending = False
            self._clear_local_inputs_locked()
            self._gate_active_source = "none"
        self._safety.set_deadman_active(False)
        self._emit_zero(source="PHYS_APP_CLOSE_ZERO", force_even_idle=True)
        self._transport.send_stop("Application closing")
        self._logger.info("PhysicalManualController", "Application closing — zero velocity and STOP sent.")

    # ----------------------------------------------------- 20 Hz heartbeat

    def tick(self, dt: float) -> None:
        """20 Hz heartbeat keeping `/teleop/cmd_vel` fresh while MANUAL and monitoring Jetson status freshness."""
        stop_ack_timed_out = False
        status_timed_out = False
        emit_heartbeat = False
        emit_zero_cleanup = False

        now = self._clock()
        with self._lock:
            if (
                self._stop_ack_pending
                and not self._stop_unconfirmed
                and self._safety.state == SafetyState.STOP_LATCHED
                and self._stop_requested_t is not None
                and (now - self._stop_requested_t) >= self._stop_ack_timeout_sec
            ):
                self._stop_ack_pending = False
                stop_ack_timed_out = True

            fresh = self.is_backend_fresh
            if not fresh:
                if self._safety.control_mode == ControlMode.MANUAL or self._safety.state == SafetyState.ARMED:
                    self._clear_local_inputs_locked()
                    self._select_pending = False
                    self._rearm_pending = False
                    self._gate_active_source = "none"
                    if not self._stop_unconfirmed:
                        self._last_status_note = "LINK LOST — status timeout; explicit RE-ARM + MANUAL required"
                    status_timed_out = True
                elif self._last_sent_nonzero:
                    self._clear_local_inputs_locked()
                    emit_zero_cleanup = True
            elif self.is_control_enabled:
                emit_heartbeat = True
            elif self._last_sent_nonzero:
                self._clear_local_inputs_locked()
                emit_zero_cleanup = True

        if stop_ack_timed_out:
            self._latch_stop_unconfirmed(
                f"/velocity_gate/stop did not acknowledge within {self._stop_ack_timeout_sec:.1f} s"
            )

        if status_timed_out:
            self._safety.set_deadman_active(False)
            self._emit_zero(source="PHYS_STATUS_TIMEOUT_ZERO", force_even_idle=True)
            if self._safety.state != SafetyState.STOP_LATCHED:
                self._safety.on_connection_state_changed(ConnectionState.LOST)
            self._logger.error("PhysicalManualController", "Jetson status timeout — dropped to LINK_LOST / MONITOR.")
            return

        if emit_heartbeat:
            self._emit_ramped(dt=max(0.01, dt), source="PHYS_HEARTBEAT")
        elif emit_zero_cleanup:
            self._emit_zero(source="PHYS_CLEANUP_ZERO", force_even_idle=True)

    # ------------------------------------------------------------- internals

    def _clear_local_inputs_locked(self) -> None:
        self._kb_shift_held = False
        self._kb_directions.clear()
        self._mouse_direction = None
        self._current_linear = 0.0
        self._current_angular = 0.0

    def _desired_velocity_locked(self) -> Tuple[float, float]:
        dirs = self.held_directions
        lin_dir = (1 if "forward" in dirs else 0) - (1 if "reverse" in dirs else 0)
        ang_dir = (1 if "left" in dirs else 0) - (1 if "right" in dirs else 0)
        return lin_dir * self._linear_speed_limit, ang_dir * self._angular_speed_limit

    @staticmethod
    def _ramp(current: float, target: float, max_delta: float) -> float:
        diff = target - current
        if abs(diff) <= max_delta:
            return target
        return current + math.copysign(max_delta, diff)

    def _emit_ramped(self, dt: float, source: str) -> Tuple[bool, str]:
        with self._lock:
            if not self.is_control_enabled:
                self._current_linear = 0.0
                self._current_angular = 0.0
                return False, f"Drive locked ({self.permission_state})"
            tgt_lin, tgt_ang = self._desired_velocity_locked()
            next_lin = (
                0.0
                if tgt_lin == 0.0
                else self._ramp(self._current_linear, tgt_lin, self._drive_cfg.linear_accel_mps2 * dt)
            )
            next_ang = (
                0.0
                if tgt_ang == 0.0
                else self._ramp(self._current_angular, tgt_ang, self._drive_cfg.angular_accel_rps2 * dt)
            )
            next_lin = max(-self._max_linear, min(self._max_linear, next_lin))
            next_ang = max(-self._max_angular, min(self._max_angular, next_ang))

        cmd = DriveCommand(
            linear_mps=round(next_lin, 4),
            angular_rps=round(next_ang, 4),
            timestamp=self._clock(),
            source=source if (next_lin != 0.0 or next_ang != 0.0) else "PHYS_HEARTBEAT_ZERO",
        )
        ok, msg = self._transport.send_drive_command(cmd)
        if ok:
            with self._lock:
                self._current_linear = cmd.linear_mps
                self._current_angular = cmd.angular_rps
                self._last_sent_nonzero = (cmd.linear_mps != 0.0 or cmd.angular_rps != 0.0)
        return ok, msg

    def _emit_zero(self, source: str, *, force_even_idle: bool = False) -> None:
        with self._lock:
            should_send = self._last_sent_nonzero or force_even_idle or self.is_control_enabled
            self._current_linear = 0.0
            self._current_angular = 0.0
            self._last_sent_nonzero = False
        if should_send and self._transport.is_connected:
            cmd = DriveCommand(linear_mps=0.0, angular_rps=0.0, timestamp=self._clock(), source=source)
            self._transport.send_drive_command(cmd)
