"""Central SafetyManager enforcing GCS software safety invariants.

IMPORTANT DISTINCTION:
The GCS Software STOP is a software command-inhibition mechanism. It is NOT a
safety-rated physical emergency stop. On the physical rover, the hardware E-stop
mushroom switch and relay circuit remain an independent safety mechanism.
"""

from __future__ import annotations

import threading
from typing import Callable, List, Optional, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import ConnectionState, ControlMode, SafetyState
from movis_gcs.core.telemetry_store import TelemetryStore


class SafetyManager:
    """Authoritative GCS-side safety state machine and interlock arbiter."""

    def __init__(
        self,
        transport: TransportInterface,
        store: TelemetryStore,
        logger: EventLogger,
        *,
        read_only: bool = False,
        allow_autonomous: bool = True,
        allow_actuator_commands: bool = True,
    ) -> None:
        self._lock = threading.RLock()
        self._transport = transport
        self._store = store
        self._logger = logger
        self._read_only = bool(read_only)
        self._allow_autonomous = bool(allow_autonomous) and not self._read_only
        self._allow_actuator_commands = bool(allow_actuator_commands) and not self._read_only

        # Safe startup invariant: always start DISARMED in MONITOR mode
        self._state = SafetyState.DISARMED
        self._reason = (
            "Read-only observation mode (MONITOR only — motion & actuators disabled)"
            if self._read_only
            else "System initialized in safe DISARMED state"
        )
        self._control_mode = ControlMode.MONITOR
        self._connected = transport.is_connected
        self._rc_override = False
        self._power_rail_loss = False
        self._deadman_active = False
        self._stop_hook: Optional[Callable[[str], None]] = None

        self._sync_store()

    def register_stop_hook(self, hook: Callable[[str], None]) -> None:
        """Register callback (e.g., DriveController.force_zero) invoked on every safety halt."""
        self._stop_hook = hook

    # ------------------------------------------------------------ properties

    @property
    def state(self) -> SafetyState:
        with self._lock:
            return self._state

    @property
    def reason(self) -> str:
        with self._lock:
            return self._reason

    @property
    def control_mode(self) -> ControlMode:
        with self._lock:
            return self._control_mode

    @property
    def is_armed(self) -> bool:
        with self._lock:
            return self._state == SafetyState.ARMED

    @property
    def is_read_only(self) -> bool:
        return self._read_only

    @property
    def allow_autonomous(self) -> bool:
        return self._allow_autonomous

    @property
    def allow_actuator_commands(self) -> bool:
        return self._allow_actuator_commands

    def set_deadman_active(self, active: bool) -> None:
        with self._lock:
            self._deadman_active = bool(active)
            self._sync_store()

    # ----------------------------------------------------- safety predicates

    def can_drive(self) -> Tuple[bool, str]:
        with self._lock:
            if self._read_only:
                return False, "Read-only observation mode — drive commands disabled"
            if not self._connected:
                return False, "Rover transport is disconnected"
            if self._power_rail_loss or self._state == SafetyState.POWER_RAIL_LOSS:
                return False, "12V power rail loss / suspected hardware E-Stop"
            if self._rc_override or self._state == SafetyState.RC_OVERRIDE:
                return False, "FlySky RC manual override is active"
            if self._state == SafetyState.STOP_LATCHED:
                return False, "Software STOP is latched — explicit Re-Arm required"
            if self._state != SafetyState.ARMED:
                return False, f"System is {self._state.value} — explicit Re-Arm required"
            if self._control_mode != ControlMode.MANUAL:
                return False, f"Drive requires MANUAL control mode (current: {self._control_mode.value})"
            return True, "OK"

    def can_command_arm(self) -> Tuple[bool, str]:
        if self._read_only:
            return False, "Read-only observation mode — actuator commands disabled"
        if not self._allow_actuator_commands:
            return False, "Loader/hopper actuators are strictly read-only in this profile"
        return self.can_drive()

    def can_set_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        with self._lock:
            if mode == ControlMode.MONITOR:
                return True, "OK"
            if self._read_only:
                return False, "Read-only observation mode — only MONITOR mode is permitted"
            if mode == ControlMode.AUTONOMOUS and not self._allow_autonomous:
                return False, "Autonomous missions are disabled in Phase 3 (manual driving only)"
            if not self._connected:
                return False, "Cannot enter active mode while disconnected"
            if self._state != SafetyState.ARMED:
                return False, f"Cannot enter {mode.value} while {self._state.value}"
            return True, "OK"

    def set_control_mode(self, mode: ControlMode) -> Tuple[bool, str]:
        with self._lock:
            ok, why = self.can_set_control_mode(mode)
            if not ok:
                return False, why
            if mode != self._control_mode:
                self._control_mode = mode
                if mode != ControlMode.MANUAL and self._stop_hook:
                    self._stop_hook(f"Mode changed to {mode.value}")
                self._transport.send_control_mode(mode)
                self._logger.info("SafetyManager", f"Control mode set to {mode.value}.")
                self._sync_store()
            return True, f"Control mode: {mode.value}"

    # --------------------------------------------------------- safety events

    def trigger_software_stop(self, reason: str = "Operator Software STOP") -> None:
        """Latch Software STOP, zero all active motion, and force MONITOR mode."""
        with self._lock:
            self._state = SafetyState.STOP_LATCHED
            self._reason = reason
            self._control_mode = ControlMode.MONITOR
            self._deadman_active = False
            self._sync_store()
        if self._stop_hook:
            self._stop_hook(reason)
        self._transport.send_stop(reason)
        self._logger.error("SafetyManager", f"SOFTWARE STOP LATCHED: {reason} (Not a physical E-stop).")

    def mark_stop_unconfirmed(self, warning: str = "STOP UNCONFIRMED — USE PHYSICAL E-STOP") -> None:
        """Record an unconfirmed backend STOP acknowledgement while keeping STOP_LATCHED."""
        with self._lock:
            self._state = SafetyState.STOP_LATCHED
            self._reason = warning
            self._control_mode = ControlMode.MONITOR
            self._deadman_active = False
            self._sync_store()
        self._logger.error("SafetyManager", warning)

    def disarm(self, reason: str = "Operator disarmed") -> None:
        with self._lock:
            if self._state == SafetyState.STOP_LATCHED:
                return
            self._state = SafetyState.DISARMED
            self._reason = reason
            self._control_mode = ControlMode.MONITOR
            self._deadman_active = False
            self._sync_store()
        if self._stop_hook:
            self._stop_hook(reason)
        self._transport.send_control_mode(ControlMode.MONITOR)
        self._logger.info("SafetyManager", f"System DISARMED: {reason}.")

    def request_rearm(self, *, operator_confirmed: bool = True) -> Tuple[bool, str]:
        """Explicit operator re-arm with strict pre-arm interlock checks."""
        with self._lock:
            if self._read_only:
                return False, "Read-only observation mode — arming is disabled"
            if not operator_confirmed:
                return False, "Explicit operator confirmation is required to re-arm"
            if not self._connected:
                return False, "Cannot re-arm: transport is disconnected"
            if self._power_rail_loss:
                return False, "Cannot re-arm: 12V power rail loss is still active"
            if self._rc_override:
                return False, "Cannot re-arm: FlySky RC override is active"
            if self._deadman_active:
                return False, "Cannot re-arm: release all drive controls before re-arming"

        ok, msg = self._transport.send_rearm()
        if not ok:
            self._logger.warn("SafetyManager", f"Re-arm rejected by backend: {msg}")
            return False, msg

        with self._lock:
            self._state = SafetyState.ARMED
            self._reason = "Operator explicitly re-armed (MONITOR mode — zero motion)"
            # Never auto-resume MANUAL or AUTONOMOUS on re-arm
            self._control_mode = ControlMode.MONITOR
            self._sync_store()
        self._transport.send_control_mode(ControlMode.MONITOR)
        self._logger.info("SafetyManager", "System RE-ARMED into safe MONITOR mode.")
        return True, "System armed in MONITOR mode"

    def on_connection_state_changed(self, conn: ConnectionState) -> None:
        with self._lock:
            if conn == ConnectionState.CONNECTED:
                self._connected = True
                # CRITICAL INVARIANT: Reconnection must NEVER auto-arm or auto-resume motion
                if self._state in (SafetyState.LINK_LOST, SafetyState.ARMED):
                    self._state = SafetyState.DISARMED
                    self._reason = "Reconnected — remains DISARMED (explicit Re-Arm required)"
                elif self._state == SafetyState.DISARMED:
                    self._reason = "Connected — DISARMED (explicit Re-Arm required)"
                self._control_mode = ControlMode.MONITOR
                self._sync_store()
                self._logger.info("SafetyManager", "Link connected; system held in DISARMED/MONITOR.")
                return

            # Disconnected or Lost: halt motion immediately
            self._connected = False
            self._control_mode = ControlMode.MONITOR
            self._deadman_active = False
            if self._state != SafetyState.STOP_LATCHED:
                self._state = SafetyState.LINK_LOST if conn == ConnectionState.LOST else SafetyState.DISARMED
                self._reason = "Connection lost — motion stopped" if conn == ConnectionState.LOST else "Disconnected"
            self._sync_store()

        if self._stop_hook:
            self._stop_hook(f"Connection state: {conn.value}")
        self._logger.warn("SafetyManager", f"Connection changed to {conn.value} — active motion halted.")

    def on_rc_override_changed(self, active: bool, ch5: int) -> None:
        with self._lock:
            self._rc_override = bool(active)
            if active:
                self._control_mode = ControlMode.MONITOR
                self._deadman_active = False
                if self._state != SafetyState.STOP_LATCHED:
                    self._state = SafetyState.RC_OVERRIDE
                    self._reason = f"FlySky RC override active (CH5={ch5} > 1500)"
                self._sync_store()
            else:
                if self._state == SafetyState.RC_OVERRIDE:
                    self._state = SafetyState.DISARMED
                    self._reason = "RC override cleared — remains DISARMED (explicit Re-Arm required)"
                self._sync_store()
        if active and self._stop_hook:
            self._stop_hook("RC override engaged")

    def on_power_rail_loss_changed(self, lost: bool) -> None:
        with self._lock:
            self._power_rail_loss = bool(lost)
            if lost:
                self._control_mode = ControlMode.MONITOR
                self._deadman_active = False
                self._state = SafetyState.POWER_RAIL_LOSS
                self._reason = "12V power rail loss detected (E-Stop or power fault)"
                self._sync_store()
            else:
                if self._state == SafetyState.POWER_RAIL_LOSS:
                    # Safe power restoration invariant: stay DISARMED until explicit Re-Arm
                    self._state = SafetyState.DISARMED
                    self._reason = "12V power restored — remains DISARMED (explicit Re-Arm required)"
                self._sync_store()
        if lost and self._stop_hook:
            self._stop_hook("12V power rail loss")

    # -------------------------------------------------------------- internal

    def _active_faults(self) -> List[str]:
        faults: List[str] = []
        if not self._connected:
            faults.append("Transport disconnected")
        if self._power_rail_loss:
            faults.append("12V busbar power loss / suspected physical E-Stop")
        if self._rc_override:
            faults.append("FlySky RC manual override active (GCS drive locked)")
        if self._state == SafetyState.STOP_LATCHED:
            faults.append(f"Software STOP latched: {self._reason}")
        return faults

    def _sync_store(self) -> None:
        self._store.set_system_states(
            control_mode=self._control_mode,
            safety_state=self._state,
            safety_reason=self._reason,
            deadman_active=self._deadman_active,
            active_faults=self._active_faults(),
        )
