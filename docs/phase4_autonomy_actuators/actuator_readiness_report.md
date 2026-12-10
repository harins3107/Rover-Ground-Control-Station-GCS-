# Phase 4H — Stage 3: Loader & Hopper Actuator Readiness Report

**Status:** **READY FOR OPERATOR APPROVAL (NO LIVE ACTUATOR COMMANDS HAVE BEEN SENT)**
**Target System:** CAC 2026 Gazebo Harmonic competition simulator (`/home/lenovo/cac_sim_jazzy`) via MOVIS GCS (`--profile cac2026_ops --transport ros2_sim`)
**Scope:** Gazebo simulation ONLY — physical rover hardware remains strictly disabled.

---

## 1. Authoritative Joint Limits & Gazebo Command Interfaces

Verified directly from `/home/lenovo/cac_sim_jazzy/urdf/rover.urdf.xacro` (lines 352–502, 795–847) and `/home/lenovo/cac_sim_jazzy/launch/sim.launch.py` (lines 175–184):

| Joint Name | Type / Axis | Authoritative URDF Position Limits | URDF Effort / Velocity Limit | GCS Safe Ramp Limit | ROS 2 Topic & Type | Gazebo Plugin & PID Gains | Safe Stowed Pose |
|---|---|---|---|---|---|---|---|
| `loader_lift_joint` | `revolute`, `+y` | **`-2.10` to `+0.50` rad** | `600 Nm`, `1.50 rad/s` | **`0.50 rad/s`** | `/arm/lift_cmd` (`std_msgs/msg/Float64` -> `gz.msgs.Double`) | `JointPositionController` (`P=700, I=250, D=120, cmd=±450`) | **`-1.45 rad`** |
| `loader_bucket_joint` | `revolute`, `+y` | **`-1.20` to `+2.00` rad** | `300 Nm`, `2.00 rad/s` | **`0.75 rad/s`** | `/arm/bucket_cmd` (`std_msgs/msg/Float64` -> `gz.msgs.Double`) | `JointPositionController` (`P=350, I=150, D=40, cmd=±200`) | **`+0.90 rad`** |
| `hopper_gate_joint` | `revolute`, `+y` | **`0.00` to `+1.70` rad** | `80 Nm`, `1.50 rad/s` | **`0.75 rad/s`** | `/hopper/gate_cmd` (`std_msgs/msg/Float64` -> `gz.msgs.Double`) | `JointPositionController` (`P=200, I=40, D=15, cmd=±80`) | **`0.00 rad`** (shut) |

### Live Passive Feedback Confirmation (Stage 2)
Verified via live `/joint_states` subscription with `0` actuator commands published:
- `loader_lift_joint`: `-1.4500 rad`
- `loader_bucket_joint`: `+0.9000 rad`
- `hopper_gate_joint`: `0.0000 rad`

---

## 2. Controller Implementation & Mandatory Safety Interlocks

Implemented in `/home/lenovo/movis_rover_gui/movis_gcs/controllers/cac_actuator_controller.py` (`CacActuatorController`):
- **Ramped Smoothstep Position Control (Zero Step Jumps):** Per `rover.urdf.xacro` lines 798–800 (*"a 2.5 rad step saturates `cmd_max` and swings the whole rover"*), every command starts from the **live measured `/joint_states` angle** and ramps at `20 Hz` using a smoothstep profile bounded strictly below URDF velocity limits (`<= 0.50 / 0.75 rad/s`).
- **Strict Validation & Clamping:** Rejects unknown joints, booleans, `NaN`/`Inf`, and targets outside URDF bounds; defensively clamps every published `Float64` value to `[min_val, max_val]`.
- **Feedback Freshness Gate:** Requires active, finite `/joint_states` (`age <= 1.5 s`); rejects stale or missing feedback and halts mid-ramp if feedback goes stale.
- **Exclusive Control & Anti-Conflict Interlocks:**
  - Rejected in `MONITOR` mode, when disconnected, when `SafetyState.STOP_LATCHED` is active, when `AUTONOMOUS` mode owns actuators, or while manual rover driving (`deadman_active`) is engaged.
  - Rejects simultaneous conflicting commands to multiple joints while a ramp is active (only coordinated `STOW` ramps all 3 joints together safely).
- **Command Tracking Timeout:** Halts automatically at live measured position and enters `FAULT` if target is not reached within `expected_ramp_duration + 4.0 s`.
- **Zero Auto-Motion:** Emits `0` actuator commands on startup and `0` commands on reconnect.

---

## 3. STOP Behavior & Abort Procedure

- **Per-Joint `STOP`, `STOP ALL`, or Global `SOFTWARE STOP` (`Space` / `Esc`):**
  1. Immediately cancels the active ramp trajectory.
  2. Immediately publishes the joint's **current live measured angle** (clamped to URDF limits) as the PID hold setpoint so Gazebo's `JointPositionController` freezes cleanly without swinging or dropping under gravity.
  3. Sets `motion_state = STOPPED` and `stop_acknowledged = True`.
  4. Global `SOFTWARE STOP` also latches `SafetyState.STOP_LATCHED`, sends `/drive_arbiter/stop` and `/mission/stop`, and requires explicit `RE-ARM`.
- **Abort Procedure During Stage 5:** Press `Space` / `Esc` or click `STOP ALL` / `SOFTWARE STOP` at any time. Verify `M:` joint angle freezes and `/cmd_vel` remains `(0.0, 0.0)`.

---

## 4. Proposed Stage 5 Supervised Live Actuator Test Sequence (Awaiting Approval)

Run **one actuator at a time** at conservative amplitudes with zero rover wheel motion (`vx = 0, wz = 0`):
1. **Hopper Gate (`hopper_gate_joint`):** Command small open `+0.40 rad` -> verify smooth ramp & live `/joint_states` tracking -> test mid-move `STOP` -> return to `0.00 rad` (`GATE CLOSE`).
2. **Loader Bucket (`loader_bucket_joint`):** From `+0.90 rad`, command small conservative move `+0.60 rad` (`-0.30 rad` delta) -> verify smooth ramp & tracking -> test `STOP` -> return to `+0.90 rad`.
3. **Loader Lift (`loader_lift_joint`):** From `-1.45 rad`, command small conservative move `-1.15 rad` (`+0.30 rad` delta, keeping bucket well clear of ground/markers) -> verify smooth ramp & tracking -> test `STOP` -> execute coordinated `STOW` (`-1.45, +0.90, 0.00 rad`).

**Awaiting explicit operator approval before executing Stage 5 live actuator testing.**
