"""Safe deadman-gated manual drive controller for CAC 2026 (Phase 3).

Reuses the tested pure-Python `SafeTeleopCore` state machine directly from
`cac_sim_jazzy/scripts/safe_teleop_core.py` (configurable via `CAC_SAFE_TELEOP_CORE_PATH`)
rather than duplicating its safety logic.

Safety invariants:
- Publishes drive commands ONLY to `/teleop/cmd_vel` (NEVER `/cmd_vel`).
- Requires explicit operator MANUAL selection confirmed by `/drive_arbiter/select_teleop`.
- Requires Shift (keyboard) or hold-to-drive button (mouse) deadman for any non-zero output.
- Emits zero velocity immediately on deadman release, focus loss, STOP, MONITOR transition,
  ROS disconnect, arbiter/Gazebo watchdog fault, or application shutdown.
- Strictly clamps linear speed <= 0.35 m/s and angular speed <= 1.50 rad/s.
- Never auto-selects teleop or auto-resumes movement on connect/reconnect.
"""

from __future__ import annotations

import importlib.util
import math
import os
import sys
import threading
import time
from pathlib import Path
from types import ModuleType
from typing import Callable, Dict, Optional, Set, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.core.config_schema import DriveConfig, RosSimulationConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import ControlMode, DriveCommand, SafetyState
from movis_gcs.safety.safety_manager import SafetyManager

DEFAULT_SAFE_TELEOP_CORE_PATH = Path.home() / "cac_sim_jazzy" / "scripts" / "safe_teleop_core.py"
VALID_DIRECTIONS = frozenset({"forward", "reverse", "left", "right"})

_CACHED_CORE_MODULE: Optional[ModuleType] = None
_CORE_LOAD_LOCK = threading.Lock()


def load_safe_teleop_core_module(module_path: Optional[Path] = None) -> ModuleType:
    """Dynamically load the tested reference `safe_teleop_core.py` module."""
    global _CACHED_CORE_MODULE
    with _CORE_LOAD_LOCK:
        if module_path is None and _CACHED_CORE_MODULE is not None:
            return _CACHED_CORE_MODULE

        env_override = os.environ.get("CAC_SAFE_TELEOP_CORE_PATH")
        target = module_path or (Path(env_override) if env_override else DEFAULT_SAFE_TELEOP_CORE_PATH)
        if not target.is_file():
            raise ImportError(
                f"Reference safe_teleop_core.py not found at {target}. "
                "Phase 3 manual driving requires the tested CAC 2026 SafeTeleopCore module."
            )

        spec = importlib.util.spec_from_file_location("cac_sim_safe_teleop_core", str(target))
        if spec is None or spec.loader is None:
            raise ImportError(f"Unable to load SafeTeleopCore module spec from {target}")
        mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = mod
        spec.loader.exec_module(mod)
        if module_path is None:
            _CACHED_CORE_MODULE = mod
        return mod


class CacManualController:
    """Thread-safe GCS manual drive controller wrapping CAC 2026 `SafeTeleopCore`."""

    def __init__(
        self,
        drive_config: DriveConfig,
        ros_config: RosSimulationConfig,
        safety: SafetyManager,
        transport: TransportInterface,
        logger: EventLogger,
        *,
        clock: Optional[Callable[[], float]] = None,
        core_module_path: Optional[Path] = None,
    ) -> None:
        core_mod = load_safe_teleop_core_module(core_module_path)
        self._hard_max_linear = float(core_mod.HARD_MAX_LINEAR_VEL)
        self._hard_max_angular = float(core_mod.HARD_MAX_ANGULAR_VEL)

        self._lock = threading.RLock()
        self._drive_cfg = drive_config
        self._ros_cfg = ros_config
        self._safety = safety
        self._transport = transport
        self._logger = logger
        self._clock = clock or time.monotonic

        teleop_cfg = core_mod.SafeTeleopConfig(
            linear_speed=min(float(drive_config.default_linear_mps), self._hard_max_linear),
            angular_speed=min(float(drive_config.default_angular_rps), self._hard_max_angular),
            max_linear_speed=min(float(drive_config.max_linear_mps), self._hard_max_linear),
            max_angular_speed=min(float(drive_config.max_angular_rps), self._hard_max_angular),
            heartbeat_hz=max(5.0, float(drive_config.command_rate_hz)),
            connection_timeout_ms=1000.0,
            teleop_topic=ros_config.drive_cmd_topic,
        )
        self._core = core_mod.SafeTeleopCore(config=teleop_cfg, clock=self._clock)

        # Separate keyboard and mouse deadman inputs so mouse release never gets stuck
        # and keyboard directions without Shift can NEVER command motion.
        self._kb_shift_held: bool = False
        self._kb_directions: Set[str] = set()
        self._mouse_direction: Optional[str] = None
        self._select_pending: bool = False
        self._last_sent_nonzero: bool = False
        self._last_status_note: str = "Standby (MONITOR) — press MANUAL / T to select teleop"

        self._safety.register_stop_hook(self.force_zero)

    # ------------------------------------------------------------ properties

    @property
    def core(self) -> object:
        """Expose underlying SafeTeleopCore for unit-test verification."""
        return self._core

    @property
    def linear_speed(self) -> float:
        with self._lock:
            return float(self._core.linear_speed)

    @property
    def angular_speed(self) -> float:
        with self._lock:
            return float(self._core.angular_speed)

    @property
    def max_linear_speed(self) -> float:
        return float(self._core.config.effective_max_linear)

    @property
    def max_angular_speed(self) -> float:
        return float(self._core.config.effective_max_angular)

    @property
    def deadman_active(self) -> bool:
        with self._lock:
            return bool(self._core.deadman_held)

    @property
    def shift_held(self) -> bool:
        with self._lock:
            return self._kb_shift_held

    @property
    def mouse_direction(self) -> Optional[str]:
        with self._lock:
            return self._mouse_direction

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
    def is_connected(self) -> bool:
        with self._lock:
            return bool(self._transport.is_connected and self._core.connected)

    @property
    def arbiter_active_source(self) -> str:
        with self._lock:
            return str(self._core.active_source)

    @property
    def arbiter_watchdog_tripped(self) -> bool:
        with self._lock:
            return bool(self._core.arbiter_watchdog_tripped)

    @property
    def gz_watchdog_tripped(self) -> bool:
        with self._lock:
            return bool(self._core.gz_watchdog_tripped)

    @property
    def has_watchdog_fault(self) -> bool:
        with self._lock:
            return bool(self._core.arbiter_watchdog_tripped or self._core.gz_watchdog_tripped)

    @property
    def is_select_pending(self) -> bool:
        with self._lock:
            return self._select_pending

    @property
    def is_control_enabled(self) -> bool:
        with self._lock:
            return (
                self._transport.is_connected
                and self._core.connected
                and self._core.operator_enabled
                and self._core.active_source == "teleop"
                and not self._core.arbiter_watchdog_tripped
                and not self._core.gz_watchdog_tripped
                and self._safety.state == SafetyState.ARMED
                and self._safety.control_mode == ControlMode.MANUAL
            )

    @property
    def permission_state(self) -> str:
        """Unambiguous permission state distinct from operating mode (MONITOR/MANUAL)."""
        with self._lock:
            if not self._transport.is_connected or not self._core.connected:
                return "DISCONNECTED"
            if self._safety.state == SafetyState.STOP_LATCHED:
                return "STOPPED"
            if self._core.arbiter_watchdog_tripped or self._core.gz_watchdog_tripped:
                return "WATCHDOG FAULT"
            if self.is_control_enabled:
                return "CONTROL ENABLED"
            if self._select_pending:
                return "SELECTING..."
            return "STANDBY"

    @property
    def command_rate_hz(self) -> float:
        with self._lock:
            return float(self._core.command_rate_hz())

    @property
    def invalid_input_count(self) -> int:
        with self._lock:
            return int(self._core.invalid_input_count)

    @property
    def status_note(self) -> str:
        with self._lock:
            return self._last_status_note

    # ------------------------------------------------------- speed settings

    def set_linear_speed(self, mps: float) -> float:
        with self._lock:
            if isinstance(mps, bool) or not isinstance(mps, (int, float)) or not math.isfinite(mps) or mps < 0.0:
                self._core.set_speed_limits(mps, self._core.angular_speed)
                return float(self._core.linear_speed)
            self._core.set_speed_limits(float(mps), self._core.angular_speed)
            return float(self._core.linear_speed)

    def set_angular_speed(self, rps: float) -> float:
        with self._lock:
            if isinstance(rps, bool) or not isinstance(rps, (int, float)) or not math.isfinite(rps) or rps < 0.0:
                self._core.set_speed_limits(self._core.linear_speed, rps)
                return float(self._core.angular_speed)
            self._core.set_speed_limits(self._core.linear_speed, float(rps))
            return float(self._core.angular_speed)

    # ----------------------------------------------------- arbiter callbacks

    def on_arbiter_status(self, status: object) -> None:
        """Process /drive_arbiter/status JSON dict (thread-safe)."""
        drop_to_monitor = False
        reason = ""
        with self._lock:
            was_enabled = self._core.operator_enabled
            self._core.on_arbiter_status(status)
            if self._core.arbiter_watchdog_tripped:
                self._clear_local_inputs_locked()
                self._select_pending = False
                self._last_status_note = "Arbiter 300 ms watchdog fault — explicit MANUAL re-selection required"
                if was_enabled or self._safety.control_mode == ControlMode.MANUAL:
                    drop_to_monitor = True
                    reason = "Drive arbiter watchdog tripped"
            elif was_enabled and self._core.active_source != "teleop":
                self._clear_local_inputs_locked()
                self._last_status_note = (
                    f"Arbiter source changed to '{self._core.active_source}' — returned to MONITOR"
                )
                drop_to_monitor = True
                reason = f"Arbiter deselected teleop (active_source={self._core.active_source})"

        if drop_to_monitor:
            self._safety.set_deadman_active(False)
            self._safety.set_control_mode(ControlMode.MONITOR)
            self._emit_zero(source=f"CAC_ARBITER_DROP:{reason}")
            self._logger.warn("CacManualController", f"{reason} — returned to safe MONITOR.")

    def on_gz_watchdog_status(self, status: object) -> None:
        """Process /gz_watchdog/status JSON dict (thread-safe)."""
        drop_to_monitor = False
        with self._lock:
            was_tripped = self._core.gz_watchdog_tripped
            self._core.on_gz_watchdog_status(status)
            if self._core.gz_watchdog_tripped:
                self._clear_local_inputs_locked()
                self._select_pending = False
                self._last_status_note = "Gazebo 400 ms CmdVelWatchdog tripped — motion inhibited"
                if not was_tripped or self._safety.control_mode == ControlMode.MANUAL:
                    drop_to_monitor = True

        if drop_to_monitor:
            self._safety.set_deadman_active(False)
            self._safety.set_control_mode(ControlMode.MONITOR)
            self._emit_zero(source="CAC_GZ_WATCHDOG_FAULT")
            self._logger.error(
                "CacManualController",
                "Gazebo CmdVelWatchdog fault detected — motion halted and returned to MONITOR.",
            )

    def on_connection_lost(self, reason: str = "ROS disconnected") -> None:
        """Immediately clear inputs and drop out of MANUAL on transport loss."""
        with self._lock:
            self._select_pending = False
            self._clear_local_inputs_locked()
            self._core.on_deselect()
            self._last_status_note = f"Disconnected ({reason}) — explicit MANUAL selection required on reconnect"
        self._safety.set_deadman_active(False)

    # ---------------------------------------------- explicit mode transitions

    def request_manual_mode(self) -> Tuple[bool, str]:
        """Explicitly request teleop source ownership via /drive_arbiter/select_teleop.

        Movement remains strictly blocked until the arbiter confirms `success=True`.
        """
        with self._lock:
            if not self._transport.is_connected or not self._core.connected:
                return False, "Cannot enter MANUAL: ROS 2 / drive_arbiter is disconnected"
            if self._safety.state == SafetyState.STOP_LATCHED:
                return False, "Software STOP is latched — click RE-ARM before selecting MANUAL"
            if self._core.gz_watchdog_tripped:
                return False, "Cannot enter MANUAL: Gazebo CmdVelWatchdog fault is active"
            if self._kb_shift_held or self._kb_directions or self._mouse_direction is not None:
                return False, "Release all drive keys and buttons before enabling MANUAL mode"

        # If SafetyManager is DISARMED (e.g. fresh connect / post-reconnect STANDBY),
        # explicit operator MANUAL/T selection arms into MONITOR first; actual MANUAL
        # control is still withheld until `/drive_arbiter/select_teleop` confirms.
        if self._safety.state == SafetyState.DISARMED:
            ok_arm, msg_arm = self._safety.request_rearm(operator_confirmed=True)
            if not ok_arm:
                return False, msg_arm

        with self._lock:
            self._select_pending = True
            self._clear_local_inputs_locked()
            self._last_status_note = "Requesting /drive_arbiter/select_teleop..."

        select_fn = getattr(self._transport, "request_select_teleop", None)
        if callable(select_fn):
            ok_req, msg_req = select_fn(self._on_select_teleop_confirmed)
            if not ok_req:
                with self._lock:
                    self._select_pending = False
                    self._last_status_note = f"select_teleop failed: {msg_req}"
                return False, msg_req
            self._logger.info("CacManualController", "Requested /drive_arbiter/select_teleop (awaiting confirmation).")
            return True, "Requested /drive_arbiter/select_teleop (awaiting arbiter confirmation)"

        # Non-ROS mock transport fallback: requires explicit confirmation callback via on_select_teleop_confirmed
        self._on_select_teleop_confirmed(True, "Mock arbiter confirmed teleop")
        return True, "MANUAL enabled (mock arbiter)"

    def _on_select_teleop_confirmed(self, success: bool, message: str = "") -> None:
        """Handle asynchronous `/drive_arbiter/select_teleop` service completion."""
        with self._lock:
            self._select_pending = False
            self._clear_local_inputs_locked()
            self._core.on_select_teleop_result(bool(success))
            enabled = bool(success and self._core.operator_enabled and self._core.active_source == "teleop")
            if enabled:
                self._last_status_note = "CONTROL ENABLED — Hold Shift + WASD/Arrows or Hold Drive Buttons"
            else:
                self._last_status_note = f"Teleop selection rejected: {message or 'arbiter denied'}"

        if enabled:
            ok_mode, msg_mode = self._safety.set_control_mode(ControlMode.MANUAL)
            if not ok_mode:
                with self._lock:
                    self._core.on_deselect()
                    self._last_status_note = f"Safety interlock held MONITOR: {msg_mode}"
                self._logger.warn("CacManualController", f"Arbiter confirmed but safety rejected MANUAL: {msg_mode}")
                return
            self._emit_zero(source="CAC_MANUAL_ARMED_ZERO")
            self._logger.info("CacManualController", "Arbiter confirmed teleop — CONTROL ENABLED (zero velocity).")
        else:
            self._safety.set_control_mode(ControlMode.MONITOR)
            self._emit_zero(source="CAC_SELECT_REJECTED_ZERO")
            self._logger.warn("CacManualController", f"/drive_arbiter/select_teleop rejected: {message}")

    def request_monitor_mode(self, reason: str = "Operator selected MONITOR") -> Tuple[bool, str]:
        """Immediately zero velocity, deselect teleop in drive_arbiter, and return to MONITOR."""
        with self._lock:
            self._select_pending = False
            self._clear_local_inputs_locked()
            self._core.on_deselect()
            self._last_status_note = "Standby (MONITOR) — teleop deselected"

        self._safety.set_deadman_active(False)
        self._emit_zero(source="CAC_MONITOR_ZERO")
        deselect_fn = getattr(self._transport, "request_select_none", None)
        if callable(deselect_fn):
            deselect_fn()
        self._safety.set_control_mode(ControlMode.MONITOR)
        self._logger.info("CacManualController", f"Returned to MONITOR ({reason}); /drive_arbiter/select_none requested.")
        return True, "Returned to MONITOR mode"

    # ---------------------------------------------- deadman & direction inputs

    def set_shift_held(self, held: bool) -> Tuple[bool, str]:
        """Update keyboard Shift deadman state."""
        if not isinstance(held, bool):
            with self._lock:
                self._core.set_deadman(held)  # records invalid input and clears state
                self._clear_local_inputs_locked()
            self._safety.set_deadman_active(False)
            self._emit_zero(source="CAC_INVALID_DEADMAN")
            return False, "Invalid deadman value"

        with self._lock:
            self._kb_shift_held = held
            vx, wz = self._sync_core_inputs_locked()
            active = bool(self._core.deadman_held)
            can_emit = self.is_control_enabled

        self._safety.set_deadman_active(active and can_emit)
        if not held:
            self._emit_command(vx, wz, source="CAC_SHIFT_RELEASE_ZERO", force_zero_even_idle=True)
            return True, "Shift deadman released"
        if can_emit:
            self._emit_command(vx, wz, source="CAC_SHIFT_HOLD")
            return True, "Shift deadman engaged"
        return False, f"Control not enabled ({self.permission_state})"

    def set_keyboard_direction(self, direction: object, held: bool) -> Tuple[bool, str]:
        """Update keyboard direction state (W/S/A/D or Arrow keys; requires Shift deadman)."""
        if not isinstance(direction, str) or direction.lower().strip() not in VALID_DIRECTIONS or not isinstance(held, bool):
            with self._lock:
                self._core.set_direction(direction, held)  # records invalid input and zeros
                self._clear_local_inputs_locked()
            self._safety.set_deadman_active(False)
            self._emit_zero(source="CAC_INVALID_DIRECTION")
            return False, f"Invalid drive direction input: {direction!r}"

        d = direction.lower().strip()
        with self._lock:
            if held:
                self._kb_directions.add(d)
            else:
                self._kb_directions.discard(d)
            vx, wz = self._sync_core_inputs_locked()
            active = bool(self._core.deadman_held)
            can_emit = self.is_control_enabled
            shift_on = self._kb_shift_held

        self._safety.set_deadman_active(active and can_emit)
        if can_emit:
            src = "CAC_KB_HOLD" if (vx != 0.0 or wz != 0.0) else "CAC_KB_RELEASE_ZERO"
            self._emit_command(vx, wz, source=src)
            if held and not shift_on:
                return False, "Hold Shift deadman while pressing direction keys"
            return True, "OK"
        if not held and self._last_sent_nonzero:
            self._emit_zero(source="CAC_KB_RELEASE_ZERO")
        return False, f"Control not enabled ({self.permission_state})"

    def set_mouse_direction_held(self, direction: object, held: bool) -> Tuple[bool, str]:
        """Press/release a UI hold-to-drive button (acts as mouse deadman while held)."""
        if not isinstance(direction, str) or direction.lower().strip() not in VALID_DIRECTIONS or not isinstance(held, bool):
            with self._lock:
                self._core.set_direction(direction, held)
                self._clear_local_inputs_locked()
            self._safety.set_deadman_active(False)
            self._emit_zero(source="CAC_INVALID_MOUSE_DIR")
            return False, f"Invalid mouse drive direction: {direction!r}"

        d = direction.lower().strip()
        with self._lock:
            if held:
                if not self.is_control_enabled:
                    self._mouse_direction = None
                    self._sync_core_inputs_locked()
                    return False, f"Drive locked ({self.permission_state})"
                self._mouse_direction = d
            else:
                if self._mouse_direction == d:
                    self._mouse_direction = None
            vx, wz = self._sync_core_inputs_locked()
            active = bool(self._core.deadman_held)
            can_emit = self.is_control_enabled

        self._safety.set_deadman_active(active and can_emit)
        if not held:
            self._emit_command(vx, wz, source="CAC_MOUSE_RELEASE_ZERO", force_zero_even_idle=True)
            return True, "Mouse drive released"
        if can_emit:
            self._emit_command(vx, wz, source="CAC_MOUSE_HOLD")
            return True, "Mouse drive held"
        return False, f"Drive locked ({self.permission_state})"

    def release_all_mouse_directions(self) -> None:
        """Called on global MouseButtonRelease so dragging off a button STILL zeroes immediately."""
        with self._lock:
            if self._mouse_direction is None:
                return
            self._mouse_direction = None
            vx, wz = self._sync_core_inputs_locked()
            active = bool(self._core.deadman_held)
            can_emit = self.is_control_enabled
        self._safety.set_deadman_active(active and can_emit)
        self._emit_command(vx, wz, source="CAC_MOUSE_GLOBAL_RELEASE_ZERO", force_zero_even_idle=True)

    # Compatibility alias matching DriveController API for DrivePanel signals
    def set_direction_held(self, direction: str, held: bool) -> Tuple[bool, str]:
        return self.set_mouse_direction_held(direction, held)

    # ---------------------------------------------------- safety halt hooks

    def on_focus_lost(self) -> None:
        """Immediately release all keyboard/mouse deadman inputs and emit zero."""
        with self._lock:
            had_active = bool(
                self._kb_shift_held
                or self._kb_directions
                or self._mouse_direction is not None
                or self._last_sent_nonzero
            )
            self._kb_shift_held = False
            self._kb_directions.clear()
            self._mouse_direction = None
            self._core.on_focus_lost()
        self._safety.set_deadman_active(False)
        if had_active or self.is_control_enabled:
            self._emit_zero(source="CAC_FOCUS_LOST_ZERO")
            self._logger.warn("CacManualController", "Window focus lost — deadman cleared and zero command sent.")

    def on_focus_gained(self) -> None:
        with self._lock:
            self._core.on_focus_gained()

    def force_zero(self, reason: str = "Safety halt") -> None:
        """SafetyManager stop hook invoked on STOP, disconnect, or mode transitions."""
        with self._lock:
            self._select_pending = False
            self._clear_local_inputs_locked()
            if self._safety.state == SafetyState.STOP_LATCHED:
                self._core.on_stop()
                self._last_status_note = f"STOPPED ({reason}) — click RE-ARM to clear STOP"
            else:
                self._core.on_deselect()
        self._safety.set_deadman_active(False)
        if self._transport.is_connected:
            self._emit_zero(source=f"CAC_SAFETY_ZERO:{reason}")

    def on_app_closing(self) -> None:
        """Mandatory shutdown hook: send zero velocity burst and /drive_arbiter/stop."""
        with self._lock:
            self._select_pending = False
            self._clear_local_inputs_locked()
            self._core.on_exit()
        self._safety.set_deadman_active(False)
        self._emit_zero(source="CAC_APP_CLOSE_ZERO")
        self._transport.send_stop("Application closing")
        self._logger.info("CacManualController", "Application closing — zero velocity and /drive_arbiter/stop sent.")

    # ----------------------------------------------------- 20 Hz heartbeat

    def tick(self, dt: float) -> None:
        """20 Hz heartbeat tick keeping /teleop/cmd_vel fresh while in MANUAL mode."""
        _ = dt
        drop_to_monitor = False
        emit_cmd: Optional[Tuple[float, float]] = None

        with self._lock:
            # Refresh SafeTeleopCore monotonic status timeout
            connected_now = self._transport.is_connected and self._core.connected
            if not connected_now and self._safety.control_mode == ControlMode.MANUAL:
                self._clear_local_inputs_locked()
                self._select_pending = False
                drop_to_monitor = True
            elif self.is_control_enabled:
                vx, wz = self._core.tick_heartbeat()
                emit_cmd = (vx, wz)
            elif self._last_sent_nonzero:
                self._clear_local_inputs_locked()
                emit_cmd = (0.0, 0.0)

        if drop_to_monitor:
            self._safety.set_deadman_active(False)
            self._safety.set_control_mode(ControlMode.MONITOR)
            self._emit_zero(source="CAC_ARBITER_TIMEOUT_ZERO")
            self._logger.warn("CacManualController", "Arbiter status timeout — returned to MONITOR.")
            return

        if emit_cmd is not None:
            vx, wz = emit_cmd
            src = "CAC_HEARTBEAT" if (vx != 0.0 or wz != 0.0) else "CAC_HEARTBEAT_ZERO"
            self._emit_command(vx, wz, source=src)

    # ------------------------------------------------------------- internals

    def _clear_local_inputs_locked(self) -> None:
        self._kb_shift_held = False
        self._kb_directions.clear()
        self._mouse_direction = None
        self._core.set_deadman(False)
        for d in VALID_DIRECTIONS:
            self._core.set_direction(d, False)

    def _sync_core_inputs_locked(self) -> Tuple[float, float]:
        """Synchronize effective deadman + directions into SafeTeleopCore and return safe (vx, wz)."""
        effective_deadman = self._kb_shift_held or (self._mouse_direction is not None)
        effective_dirs: Set[str] = set()
        if self._kb_shift_held:
            effective_dirs.update(self._kb_directions)
        if self._mouse_direction is not None:
            effective_dirs.add(self._mouse_direction)

        self._core.set_deadman(effective_deadman)
        for d in VALID_DIRECTIONS:
            self._core.set_direction(d, d in effective_dirs)
        return self._core.compute_command()

    def _emit_command(
        self,
        linear_mps: float,
        angular_rps: float,
        *,
        source: str,
        force_zero_even_idle: bool = False,
    ) -> None:
        if not math.isfinite(linear_mps) or not math.isfinite(angular_rps):
            linear_mps, angular_rps = 0.0, 0.0
        # Enforce strict hard ceiling defensively even on direct emissions
        linear_mps = max(-self._hard_max_linear, min(self._hard_max_linear, float(linear_mps)))
        angular_rps = max(-self._hard_max_angular, min(self._hard_max_angular, float(angular_rps)))

        if not self._transport.is_connected:
            self._last_sent_nonzero = False
            return
        if (linear_mps == 0.0 and angular_rps == 0.0) and not (
            self._last_sent_nonzero or force_zero_even_idle or self.is_control_enabled
        ):
            return

        cmd = DriveCommand(
            linear_mps=round(linear_mps, 4),
            angular_rps=round(angular_rps, 4),
            timestamp=self._clock(),
            source=source,
        )
        ok, _ = self._transport.send_drive_command(cmd)
        if ok:
            self._last_sent_nonzero = (cmd.linear_mps != 0.0 or cmd.angular_rps != 0.0)

    def _emit_zero(self, source: str) -> None:
        self._last_sent_nonzero = False
        if self._transport.is_connected:
            cmd = DriveCommand(linear_mps=0.0, angular_rps=0.0, timestamp=self._clock(), source=source)
            self._transport.send_drive_command(cmd)
