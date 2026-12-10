"""Hold-to-move DriveController with deadman zeroing, focus-loss protection, and speed limits."""

from __future__ import annotations

import math
import time
from typing import Callable, Optional, Set, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.core.config_schema import DriveConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import DriveCommand
from movis_gcs.safety.safety_manager import SafetyManager

VALID_DIRECTIONS = frozenset({"forward", "reverse", "left", "right"})


class DriveController:
    """Translates hold-to-move UI/keyboard inputs into safe, ramped DriveCommands."""

    def __init__(
        self,
        config: DriveConfig,
        safety: SafetyManager,
        transport: TransportInterface,
        logger: EventLogger,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        self._cfg = config
        self._safety = safety
        self._transport = transport
        self._logger = logger
        self._clock = clock or time.monotonic

        self._linear_speed_limit = config.default_linear_mps
        self._angular_speed_limit = config.default_angular_rps

        self._held: Set[str] = set()
        self._current_linear = 0.0
        self._current_angular = 0.0
        self._last_sent_nonzero = False

        self._safety.register_stop_hook(self.force_zero)

    # ------------------------------------------------------------ properties

    @property
    def linear_speed(self) -> float:
        return self._linear_speed_limit

    @property
    def angular_speed(self) -> float:
        return self._angular_speed_limit

    @property
    def held_directions(self) -> Set[str]:
        return set(self._held)

    @property
    def deadman_active(self) -> bool:
        return bool(self._held)

    def set_linear_speed(self, mps: float) -> float:
        if not math.isfinite(mps):
            return self._linear_speed_limit
        self._linear_speed_limit = max(0.0, min(self._cfg.max_linear_mps, float(mps)))
        return self._linear_speed_limit

    def set_angular_speed(self, rps: float) -> float:
        if not math.isfinite(rps):
            return self._angular_speed_limit
        self._angular_speed_limit = max(0.0, min(self._cfg.max_angular_rps, float(rps)))
        return self._angular_speed_limit

    # ------------------------------------------------------- hold-to-move API

    def set_direction_held(self, direction: str, held: bool) -> Tuple[bool, str]:
        """Engage or release a directional deadman control."""
        d = direction.lower().strip()
        if d not in VALID_DIRECTIONS:
            return False, f"Invalid drive direction: {direction!r}"

        if held:
            ok, why = self._safety.can_drive()
            if not ok:
                self._held.clear()
                self._safety.set_deadman_active(False)
                self._logger.warn("DriveController", f"Drive input '{d}' rejected: {why}")
                return False, why
            self._held.add(d)
            self._safety.set_deadman_active(True)
            # Send immediate initial command so hold feels responsive
            return self._emit_target(dt=0.1, source="GCS_HOLD")

        # Release path: ALWAYS clear and emit zero immediately if no direction remains held
        was_held = d in self._held
        self._held.discard(d)
        self._safety.set_deadman_active(bool(self._held))
        if not self._held:
            self._current_linear = 0.0
            self._current_angular = 0.0
            if was_held or self._last_sent_nonzero:
                self._emit_zero(source="GCS_RELEASE_ZERO")
            return True, "Stopped on release"
        return self._emit_target(dt=0.05, source="GCS_HOLD")

    def on_focus_lost(self) -> None:
        """Mandatory safety hook: losing window/keyboard focus immediately stops motion."""
        had_motion = bool(self._held) or self._last_sent_nonzero
        self._held.clear()
        self._current_linear = 0.0
        self._current_angular = 0.0
        self._safety.set_deadman_active(False)
        if had_motion:
            self._emit_zero(source="GCS_FOCUS_LOST_ZERO")
            self._logger.warn("DriveController", "Window focus lost — motion stopped immediately.")

    def on_app_closing(self) -> None:
        """Mandatory safety hook: closing the application immediately stops motion."""
        self._held.clear()
        self._current_linear = 0.0
        self._current_angular = 0.0
        self._safety.set_deadman_active(False)
        self._emit_zero(source="GCS_APP_CLOSE_ZERO")
        self._transport.send_stop("Application closing")
        self._logger.info("DriveController", "Application closing — zero velocity and STOP sent.")

    def force_zero(self, reason: str = "Safety halt") -> None:
        """Invoked by SafetyManager on STOP, disconnect, mode change, RC override, or power loss."""
        had_motion = bool(self._held) or self._last_sent_nonzero or self._current_linear != 0.0 or self._current_angular != 0.0
        self._held.clear()
        self._current_linear = 0.0
        self._current_angular = 0.0
        self._safety.set_deadman_active(False)
        if had_motion and self._transport.is_connected:
            self._emit_zero(source=f"GCS_SAFETY_ZERO:{reason}")

    def send_manual_velocity(self, linear_mps: float, angular_rps: float, source: str = "GCS_DIRECT") -> Tuple[bool, str]:
        """Validated direct velocity submission (for programmatic control & unit testing)."""
        if not math.isfinite(linear_mps) or not math.isfinite(angular_rps):
            return False, "Rejected non-finite velocity command"
        if abs(linear_mps) > self._cfg.max_linear_mps + 1e-9 or abs(angular_rps) > self._cfg.max_angular_rps + 1e-9:
            return False, (
                f"Velocity exceeds profile limits (max linear {self._cfg.max_linear_mps:.2f} m/s, "
                f"max angular {self._cfg.max_angular_rps:.2f} rad/s)"
            )
        if linear_mps != 0.0 or angular_rps != 0.0:
            ok, why = self._safety.can_drive()
            if not ok:
                return False, why
        cmd = DriveCommand(
            linear_mps=float(linear_mps),
            angular_rps=float(angular_rps),
            timestamp=self._clock(),
            source=source,
        )
        ok, msg = self._transport.send_drive_command(cmd)
        if ok:
            self._current_linear = cmd.linear_mps
            self._current_angular = cmd.angular_rps
            self._last_sent_nonzero = (cmd.linear_mps != 0.0 or cmd.angular_rps != 0.0)
        return ok, msg

    def tick(self, dt: float) -> None:
        """Periodic heartbeat tick (15-20 Hz) keeping held commands fresh inside 300 ms watchdog."""
        if not self._held:
            return
        ok, why = self._safety.can_drive()
        if not ok:
            self.force_zero(why)
            return
        self._emit_target(dt=max(0.01, dt), source="GCS_HOLD")

    # --------------------------------------------------------------- helpers

    def _desired_velocity(self) -> Tuple[float, float]:
        lin_dir = (1 if "forward" in self._held else 0) - (1 if "reverse" in self._held else 0)
        ang_dir = (1 if "left" in self._held else 0) - (1 if "right" in self._held else 0)
        return lin_dir * self._linear_speed_limit, ang_dir * self._angular_speed_limit

    @staticmethod
    def _ramp(current: float, target: float, max_delta: float) -> float:
        diff = target - current
        if abs(diff) <= max_delta:
            return target
        return current + math.copysign(max_delta, diff)

    def _emit_target(self, dt: float, source: str) -> Tuple[bool, str]:
        tgt_lin, tgt_ang = self._desired_velocity()
        # Instant drop to zero if target axis returned to 0; smooth ramp on acceleration
        next_lin = (
            0.0
            if tgt_lin == 0.0
            else self._ramp(self._current_linear, tgt_lin, self._cfg.linear_accel_mps2 * dt)
        )
        next_ang = (
            0.0
            if tgt_ang == 0.0
            else self._ramp(self._current_angular, tgt_ang, self._cfg.angular_accel_rps2 * dt)
        )
        cmd = DriveCommand(
            linear_mps=round(next_lin, 4),
            angular_rps=round(next_ang, 4),
            timestamp=self._clock(),
            source=source,
        )
        ok, msg = self._transport.send_drive_command(cmd)
        if ok:
            self._current_linear = cmd.linear_mps
            self._current_angular = cmd.angular_rps
            self._last_sent_nonzero = (cmd.linear_mps != 0.0 or cmd.angular_rps != 0.0)
        return ok, msg

    def _emit_zero(self, source: str) -> None:
        cmd = DriveCommand(linear_mps=0.0, angular_rps=0.0, timestamp=self._clock(), source=source)
        self._last_sent_nonzero = False
        if self._transport.is_connected:
            self._transport.send_drive_command(cmd)
