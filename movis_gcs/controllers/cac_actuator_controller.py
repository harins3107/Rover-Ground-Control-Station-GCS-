"""Safe 3-DOF loader & hopper gate actuator controller for CAC 2026 (Phase 4).

Authoritative URDF / Gazebo Harmonic JointPositionController interfaces
(verified from /home/lenovo/cac_sim_jazzy/urdf/rover.urdf.xacro & launch/sim.launch.py):
- loader_lift_joint:   /arm/lift_cmd    (std_msgs/msg/Float64), [-2.10, +0.50] rad, URDF vmax 1.50 rad/s, stowed -1.45 rad
- loader_bucket_joint: /arm/bucket_cmd  (std_msgs/msg/Float64), [-1.20, +2.00] rad, URDF vmax 2.00 rad/s, stowed +0.90 rad
- hopper_gate_joint:   /hopper/gate_cmd (std_msgs/msg/Float64), [ 0.00, +1.70] rad, URDF vmax 1.50 rad/s, stowed  0.00 rad

Why ramped position control is mandatory (rover.urdf.xacro lines 798-800):
"Big moves are RAMPED by loader_mission.py, not stepped: a 2.5 rad step saturates cmd_max
and swings the whole rover."
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, Optional, Tuple

from movis_gcs.comms.base_transport import TransportInterface
from movis_gcs.core.config_schema import SimThreeActuatorLoaderConfig
from movis_gcs.core.event_logger import EventLogger
from movis_gcs.core.telemetry_models import ControlMode, DataStatus, SafetyState
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.controllers.arm_base import ArmControllerInterface
from movis_gcs.safety.safety_manager import SafetyManager

# Authoritative URDF maximum joint velocities (rad/s) and conservative GCS ramp limits (rad/s)
URDF_MAX_VELOCITY_RPS: Dict[str, float] = {
    "loader_lift_joint": 1.50,
    "loader_bucket_joint": 2.00,
    "hopper_gate_joint": 1.50,
}
SAFE_RAMP_VELOCITY_RPS: Dict[str, float] = {
    "loader_lift_joint": 0.50,
    "loader_bucket_joint": 0.75,
    "hopper_gate_joint": 0.75,
}
AUTHORITATIVE_TOPICS: Dict[str, str] = {
    "loader_lift_joint": "/arm/lift_cmd",
    "loader_bucket_joint": "/arm/bucket_cmd",
    "hopper_gate_joint": "/hopper/gate_cmd",
}
STOWED_POSITIONS_RAD: Dict[str, float] = {
    "loader_lift_joint": -1.45,
    "loader_bucket_joint": 0.90,
    "hopper_gate_joint": 0.00,
}
GATE_OPEN_RAD = 1.40
GATE_CLOSED_RAD = 0.00


@dataclass
class _ActiveRamp:
    """Bounded smooth ramp state for one or more joints (coordinated STOW)."""

    joints: Dict[str, Tuple[float, float]]  # joint -> (start_rad, target_rad)
    start_ts: float
    duration_sec: float
    timeout_sec: float
    is_stow: bool = False


class CacActuatorController(ArmControllerInterface):
    """Ramped, limit-enforced, feedback-gated 3-DOF loader & hopper controller."""

    def __init__(
        self,
        config: SimThreeActuatorLoaderConfig,
        safety: SafetyManager,
        transport: TransportInterface,
        store: TelemetryStore,
        logger: EventLogger,
        *,
        clock: Optional[Callable[[], float]] = None,
        is_drive_moving_fn: Optional[Callable[[], bool]] = None,
        is_mission_active_fn: Optional[Callable[[], bool]] = None,
        feedback_timeout_sec: float = 1.5,
        position_tolerance_rad: float = 0.08,
        tracking_timeout_margin_sec: float = 4.0,
    ) -> None:
        self._lock = threading.RLock()
        self._cfg = config
        self._safety = safety
        self._transport = transport
        self._store = store
        self._logger = logger
        self._clock = clock or time.monotonic
        self._is_drive_moving_fn = is_drive_moving_fn
        self._is_mission_active_fn = is_mission_active_fn
        self._feedback_timeout_sec = float(feedback_timeout_sec)
        self._pos_tol = float(position_tolerance_rad)
        self._timeout_margin = float(tracking_timeout_margin_sec)

        # Startup invariant: zero commands published on startup or reconnect
        self._targets: Dict[str, float] = {
            name: float(spec.home_val) for name, spec in config.actuators.items()
        }
        self._last_cmd_sent: Dict[str, Optional[float]] = {name: None for name in config.actuators}
        self._ramp: Optional[_ActiveRamp] = None
        self._motion_state: str = "IDLE"  # IDLE | MOVING | STOWING | STOPPED | FAULT
        self._fault_reason: str = ""
        self._stop_acknowledged: bool = False
        self._limit_status: Dict[str, str] = {name: "OK" for name in config.actuators}

    # ------------------------------------------------------------ properties

    @property
    def kind(self) -> str:
        return self._cfg.kind

    @property
    def has_position_feedback(self) -> bool:
        return True

    @property
    def mechanisms_enabled(self) -> bool:
        return False

    @property
    def motion_state(self) -> str:
        with self._lock:
            return self._motion_state

    @property
    def fault_reason(self) -> str:
        with self._lock:
            return self._fault_reason

    @property
    def stop_acknowledged(self) -> bool:
        with self._lock:
            return self._stop_acknowledged

    @property
    def is_moving(self) -> bool:
        with self._lock:
            return self._ramp is not None

    @property
    def active_joints(self) -> Tuple[str, ...]:
        with self._lock:
            return tuple(self._ramp.joints.keys()) if self._ramp is not None else ()

    @property
    def limit_status(self) -> Dict[str, str]:
        with self._lock:
            return dict(self._limit_status)

    def current_targets(self) -> Dict[str, float]:
        with self._lock:
            return dict(self._targets)

    # -------------------------------------------------------- safety checks

    def _get_fresh_measured(self) -> Tuple[Optional[Dict[str, float]], str]:
        """Validate that live, finite /joint_states feedback is present and fresh."""
        snap = self._store.snapshot()
        arm = snap.arm
        now = float(self._clock())
        if not arm.status.is_active:
            return None, f"Joint feedback status is {arm.status.value} (live /joint_states required)"
        if arm.timestamp is not None and (now - arm.timestamp) > self._feedback_timeout_sec:
            return None, f"Joint feedback stale ({now - arm.timestamp:.2f}s > {self._feedback_timeout_sec:.1f}s)"
        out: Dict[str, float] = {}
        for j in self._cfg.actuators:
            val = arm.measured.get(j)
            if val is None or isinstance(val, bool) or not math.isfinite(val):
                return None, f"Missing or non-finite measured position for '{j}'"
            out[j] = float(val)
        return out, "OK"

    def _check_interlocks(self, *, allow_override_active: bool = False) -> Tuple[bool, str, Optional[Dict[str, float]]]:
        if not self._transport.is_connected:
            return False, "Blocked: transport/controller is disconnected", None
        if self._safety.is_read_only or not self._safety.allow_actuator_commands:
            return False, "Blocked: loader actuators are read-only in this profile", None
        if self._safety.state == SafetyState.STOP_LATCHED:
            return False, "Blocked: Software STOP is latched — explicit RE-ARM required", None
        if self._safety.state != SafetyState.ARMED:
            return False, f"Blocked: safety state is {self._safety.state.value} — explicit RE-ARM required", None
        if self._safety.control_mode == ControlMode.MONITOR:
            return False, "Blocked: switch to MANUAL mode before commanding loader actuators", None
        if self._safety.control_mode == ControlMode.AUTONOMOUS or (
            self._is_mission_active_fn is not None and self._is_mission_active_fn()
        ):
            return False, "Blocked: autonomous mission owns actuators in AUTONOMOUS mode", None
        if self._is_drive_moving_fn is not None and self._is_drive_moving_fn():
            return False, "Blocked: stop rover driving (zero velocity) before moving loader actuators", None
        if not allow_override_active and self._ramp is not None:
            active_str = ", ".join(sorted(self._ramp.joints.keys()))
            return False, f"Blocked: conflicting command while '{active_str}' is actively moving (STOP first)", None

        measured, why = self._get_fresh_measured()
        if measured is None:
            return False, f"Blocked: {why}", None
        return True, "OK", measured

    # ------------------------------------------------------ operator API

    def command_actuator(self, name: str, value: float) -> Tuple[bool, str]:
        """Request a bounded ramped move of one loader/hopper joint."""
        with self._lock:
            if name not in self._cfg.actuators:
                return False, f"Unknown CAC 2026 actuator '{name}'"
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                self._fault_reason = f"Rejected non-finite target for {name}"
                return False, f"Rejected non-finite setpoint for '{name}'"

            spec = self._cfg.actuators[name]
            fval = float(value)
            if fval < spec.min_val - 1e-6 or fval > spec.max_val + 1e-6:
                self._limit_status[name] = "OUT OF RANGE"
                return False, (
                    f"Target {fval:.3f} {spec.unit} outside authoritative URDF limits "
                    f"[{spec.min_val:.2f}, {spec.max_val:.2f}] for '{name}'"
                )

            ok, why, measured = self._check_interlocks(allow_override_active=False)
            if not ok or measured is None:
                return False, why

            clamped_target = max(spec.min_val, min(spec.max_val, fval))
            start_pos = max(spec.min_val, min(spec.max_val, measured[name]))
            delta = abs(clamped_target - start_pos)
            max_vel = min(
                SAFE_RAMP_VELOCITY_RPS[name],
                URDF_MAX_VELOCITY_RPS[name],
            )
            duration = max(0.25, delta / max(0.05, max_vel))
            now = float(self._clock())

            self._targets[name] = round(clamped_target, 4)
            self._ramp = _ActiveRamp(
                joints={name: (start_pos, clamped_target)},
                start_ts=now,
                duration_sec=duration,
                timeout_sec=duration + self._timeout_margin,
                is_stow=False,
            )
            self._motion_state = "MOVING"
            self._fault_reason = ""
            self._stop_acknowledged = False
            self._limit_status[name] = "AT LIMIT" if (
                abs(clamped_target - spec.min_val) < 1e-3 or abs(clamped_target - spec.max_val) < 1e-3
            ) else "OK"

            # Emit initial ramp point (current measured position) immediately for zero-step startup
            ok_tx, msg_tx = self._publish_clamped({name: start_pos})
            if not ok_tx:
                self._ramp = None
                self._motion_state = "FAULT"
                self._fault_reason = msg_tx
                return False, msg_tx

            self._logger.info(
                "CacActuator",
                f"Ramping {name} from {start_pos:+.3f} to {clamped_target:+.3f} rad over {duration:.2f}s (<= {max_vel:.2f} rad/s).",
            )
            return True, f"Ramping {spec.label} -> {clamped_target:+.2f} rad ({duration:.1f}s)"

    def command_gate_open(self) -> Tuple[bool, str]:
        return self.command_actuator("hopper_gate_joint", GATE_OPEN_RAD)

    def command_gate_close(self) -> Tuple[bool, str]:
        return self.command_actuator("hopper_gate_joint", GATE_CLOSED_RAD)

    def command_neutral_or_home(self) -> Tuple[bool, str]:
        """Safe coordinated return-to-stow: lift=-1.45, bucket=+0.90, gate=0.00 rad."""
        with self._lock:
            ok, why, measured = self._check_interlocks(allow_override_active=False)
            if not ok or measured is None:
                return False, why

            joints_map: Dict[str, Tuple[float, float]] = {}
            max_dur = 0.5
            for name, spec in self._cfg.actuators.items():
                start_pos = max(spec.min_val, min(spec.max_val, measured[name]))
                target_pos = max(spec.min_val, min(spec.max_val, float(spec.home_val)))
                joints_map[name] = (start_pos, target_pos)
                self._targets[name] = round(target_pos, 4)
                max_vel = min(SAFE_RAMP_VELOCITY_RPS[name], URDF_MAX_VELOCITY_RPS[name])
                max_dur = max(max_dur, abs(target_pos - start_pos) / max(0.05, max_vel))

            now = float(self._clock())
            self._ramp = _ActiveRamp(
                joints=joints_map,
                start_ts=now,
                duration_sec=max_dur,
                timeout_sec=max_dur + self._timeout_margin,
                is_stow=True,
            )
            self._motion_state = "STOWING"
            self._fault_reason = ""
            self._stop_acknowledged = False

            ok_tx, msg_tx = self._publish_clamped({j: s for j, (s, _) in joints_map.items()})
            if not ok_tx:
                self._ramp = None
                self._motion_state = "FAULT"
                self._fault_reason = msg_tx
                return False, msg_tx

            self._logger.info(
                "CacActuator",
                f"Coordinated STOW ramp started over {max_dur:.2f}s (lift=-1.45, bucket=+0.90, gate=0.00).",
            )
            return True, f"Ramping loader & gate to STOW ({max_dur:.1f}s)"

    def trigger_mechanism_action(self, action: str) -> Tuple[bool, str]:
        act = action.lower().strip()
        if act == "gate_open":
            return self.command_gate_open()
        if act == "gate_close":
            return self.command_gate_close()
        if act == "stop":
            return self.stop_motion("Operator clicked actuator STOP")
        return False, f"Action '{action}' is not a direct manual actuator action (use Autonomous mission)"

    # ---------------------------------------------------- STOP & disconnect

    def stop_motion(self, reason: str = "Operator actuator STOP", *, joint: Optional[str] = None) -> Tuple[bool, str]:
        """Immediately halt actuator ramp and hold current live measured angle(s)."""
        with self._lock:
            was_moving = self._ramp is not None
            if joint is not None and self._ramp is not None and joint in self._ramp.joints:
                self._ramp.joints.pop(joint, None)
                if not self._ramp.joints:
                    self._ramp = None
            else:
                self._ramp = None

            self._motion_state = "STOPPED"
            self._stop_acknowledged = True
            self._fault_reason = reason

            # Hold current measured position cleanly so Gazebo PID JointPositionController freezes in place
            measured, _ = self._get_fresh_measured()
            if measured is not None and self._transport.is_connected:
                hold_joints = [joint] if (joint in self._cfg.actuators) else list(self._cfg.actuators.keys())
                hold_payload: Dict[str, float] = {}
                for j in hold_joints:
                    spec = self._cfg.actuators[j]
                    pos = max(spec.min_val, min(spec.max_val, measured[j]))
                    self._targets[j] = round(pos, 4)
                    if was_moving or self._last_cmd_sent.get(j) is not None:
                        hold_payload[j] = round(pos, 4)
                if hold_payload:
                    self._publish_clamped(hold_payload)

            self._logger.warn("CacActuator", f"Actuator motion STOPPED ({reason}).")
            return True, f"Actuator motion stopped ({reason})"

    def on_connection_lost(self, reason: str = "Transport disconnected") -> None:
        """Clear active ramps immediately; never send commands on reconnect."""
        with self._lock:
            self._ramp = None
            self._motion_state = "IDLE"
            self._fault_reason = f"Disconnected ({reason})"
            self._last_cmd_sent = {name: None for name in self._cfg.actuators}

    # ------------------------------------------------------- 20 Hz ramp tick

    def tick(self, dt: float) -> None:
        """Advance any active smoothstep ramp at 20 Hz with continuous safety & timeout supervision."""
        _ = dt
        with self._lock:
            if self._ramp is None:
                return

            if not self._transport.is_connected:
                self.on_connection_lost("Disconnected during ramp")
                return

            if self._safety.state != SafetyState.ARMED or self._safety.control_mode != ControlMode.MANUAL:
                self.stop_motion("Safety or mode changed during actuator move")
                return

            if self._is_drive_moving_fn is not None and self._is_drive_moving_fn():
                self.stop_motion("Drive motion detected during actuator ramp")
                return

            measured, why = self._get_fresh_measured()
            if measured is None:
                self._ramp = None
                self._motion_state = "FAULT"
                self._fault_reason = f"Halted: {why}"
                self._logger.error("CacActuator", f"Actuator ramp halted: {why}")
                return

            now = float(self._clock())
            elapsed = max(0.0, now - self._ramp.start_ts)
            if elapsed > self._ramp.timeout_sec:
                self.stop_motion("Actuator command tracking timeout")
                self._motion_state = "FAULT"
                self._fault_reason = "Command tracking timeout exceeded"
                self._logger.error("CacActuator", "Actuator command tracking timeout — halted at measured position.")
                return

            s_lin = min(1.0, elapsed / max(0.05, self._ramp.duration_sec))
            s = s_lin * s_lin * (3.0 - 2.0 * s_lin)  # smoothstep: zero accel at endpoints
            cmd_payload: Dict[str, float] = {}
            all_reached = s_lin >= 1.0
            for j, (v0, v1) in self._ramp.joints.items():
                spec = self._cfg.actuators[j]
                sp = max(spec.min_val, min(spec.max_val, v0 + (v1 - v0) * s))
                cmd_payload[j] = round(sp, 4)
                if abs(measured[j] - v1) > self._pos_tol:
                    all_reached = False

            ok_tx, msg_tx = self._publish_clamped(cmd_payload)
            if not ok_tx:
                self._ramp = None
                self._motion_state = "FAULT"
                self._fault_reason = msg_tx
                return

            if all_reached:
                done_state = "STOWED" if self._ramp.is_stow else "IDLE"
                self._ramp = None
                self._motion_state = done_state
                self._logger.info("CacActuator", f"Actuator target reached ({done_state}).")

    # ------------------------------------------------------------ internals

    def _publish_clamped(self, targets: Dict[str, float]) -> Tuple[bool, str]:
        clamped: Dict[str, float] = {}
        for j, v in targets.items():
            if j not in self._cfg.actuators or not math.isfinite(v):
                return False, f"Invalid actuator command for {j}"
            spec = self._cfg.actuators[j]
            c = max(spec.min_val, min(spec.max_val, float(v)))
            clamped[j] = round(c, 4)
        ok, msg = self._transport.send_arm_command(clamped)
        if ok:
            for j, c in clamped.items():
                self._last_cmd_sent[j] = c
        return ok, msg
