# MOVIS Rover — Combined Simulation Validation Campaign (Stages 3 + 4 + 6)

**Document Type:** Integrated Sequential Simulation Validation Plan (Planning & Inspection Only)
**Execution Status:** **NOT EXECUTED — AWAITING EXPLICIT OPERATOR APPROVAL AT EACH GATE**
**Target GCS:** `/home/lenovo/movis_rover_gui` (ROS 2 Jazzy, PySide6, `--profile cac2026_ops --transport ros2_sim`)
**Target Simulator:** `/home/lenovo/cac_sim_jazzy` (ROS 2 Jazzy + Gazebo Harmonic, `world:=competition`)
**Host Verified On:** Ubuntu 24.04.5 LTS (WSL2, user `lenovo`) — *Jetson Orin Nano hardware performance is NOT verified.*

> **CRITICAL SAFETY BOUNDARY:**
> - **Software STOP is NOT a physical Emergency Stop.** It is a software command-inhibition mechanism only.
> - **Do NOT advance across gates automatically.** Each gate (Gate A → Gate B → Gate C) requires explicit pass verification and explicit operator sign-off.
> - **Immediate Termination Rule:** Any unexpected movement, stale feedback, watchdog fault/trip (outside deliberate fault tests), missing telemetry, or safety discrepancy **immediately terminates the campaign** (`Space` / `Esc` / `SOFTWARE STOP`) and requires root-cause investigation before resuming.

---

## 1. Unified Simulation Stack Launch Commands (Sourced from Project)

In **every terminal** (Ubuntu 24.04 WSL):
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
```

| Terminal | Component | Exact Command | Notes |
|---|---|---|---|
| **T1** | Gazebo Harmonic + `drive_arbiter` + `CmdVelWatchdog` + `ros_gz_bridge` | `ros2 launch cac_sim sim.launch.py world:=competition x:=-3.5 y:=-1.5 yaw:=0 route_markers:=false` | Add `gui:=false` for headless runs. Spawns rover in competition start zone (`world x=-3.5, y=-1.5, yaw=0`). |
| **T2** | RTAB-Map SLAM + Wheel/IMU EKF | `ros2 launch cac_sim rtabmap.launch.py viz:=false` | Publishes TF `map -> odom -> base_footprint`, `/odometry/filtered`, `/map` (`TRANSIENT_LOCAL`). |
| **T3** *(Gate C only)* | Autonomous Mission Supervisor | `ros2 launch cac_sim mission_controller.launch.py short_segment_mode:=true` | Boots safely in `IDLE`/`READY` (zero auto-start). Leave `short_segment_mode:=true` for initial Gate C validation. |
| **T4** | MOVIS Rover GCS (`cac2026_ops`) | `cd /home/lenovo/movis_rover_gui && .venv/bin/python main.py --profile cac2026_ops --transport ros2_sim` | Boots safely in `DISARMED` / `MONITOR` (`active_source='none'`). |

---

## 2. Campaign Architecture & Gate Progression

```text
[Stage 2: Passive Live Verified (DONE)]
                 │
                 ▼
┌────────────────────────────────────────────────────────┐
│ GATE A — STAGE 3: INDIVIDUAL MANUAL DRIVE              │
│ Low-speed FWD/REV/LEFT/RIGHT, Deadman, STOP, Link Loss │
│ (Stage 4 & Stage 6 LOCKED until Gate A passes)         │
└────────────────────────┬───────────────────────────────┘
                         │ Explicit Operator Sign-Off
                         ▼
┌────────────────────────────────────────────────────────┐
│ GATE B — STAGE 4: INDIVIDUAL 3-DOF LOADER ACTUATORS    │
│ Gate, Bucket, Lift (one at a time), STOP, Timeout, STOW│
│ (Stage 6 LOCKED until Gate B passes)                   │
└────────────────────────┬───────────────────────────────┘
                         │ Explicit Operator Sign-Off
                         ▼
┌────────────────────────────────────────────────────────┐
│ GATE C — STAGE 6: SUPERVISED AUTONOMOUS MISSION        │
│ Phase 6A: short_segment_mode:=true (+0.60 m + lifecycle│
│           PAUSE / RESUME / ABORT / Global STOP / RESET)│
│ Phase 6B: Separate approval required for full cycles   │
└────────────────────────────────────────────────────────┘
```

---

## 3. GATE A — Stage 3: Individual Manual Drive Validation

### 3.1 Architecture & Verified Parameters (Sourced from Code)

- **GCS Control Flow:**
  `MainWindow.eventFilter()` (Shift + `WASD`/Arrows, autorepeat filtered) or `DrivePanel` hold buttons (`FWD`/`REV`/`LEFT`/`RIGHT`) → `CacManualController` (`movis_gcs/controllers/cac_manual_controller.py`) wrapping `SafeTeleopCore` (`cac_sim_jazzy/scripts/safe_teleop_core.py`) → `RosTransport.send_drive_command()` → `RosWorkerThread` prioritized outbound queue → `/teleop/cmd_vel` (`geometry_msgs/msg/Twist`).
- **Sole `/cmd_vel` Routing:**
  `/teleop/cmd_vel` → `drive_arbiter` (`cac_sim_jazzy/scripts/drive_arbiter.py`) → `/cmd_vel` (**sole publisher verified live**) → `ros_gz_bridge` → `/cac_rover/arbited_cmd_vel` → Gazebo `cac_sim::CmdVelWatchdog` (`cac_sim_jazzy/src/cmd_vel_watchdog.cc`) → `/cac_rover/diff_drive_cmd_vel` → Gazebo `DiffDrive` (`urdf/rover.urdf.xacro` lines 774–788).
  - GCS forbids publishing to `/cmd_vel`, `/cmd_vel_smoothed`, `/cmd_vel_muxed`, `/arbiter/cmd_vel`, `/cac_rover/arbited_cmd_vel`, `/cac_rover/diff_drive_cmd_vel` (enforced in `ConfigLoader` & `RosTransport`).
- **Deadman & Heartbeat:**
  - Keyboard: requires holding **`Shift` (deadman) + direction key** (`W`/`S`/`A`/`D` or Arrow keys). Diagonal chords (`Shift+W+A`, etc.) are supported; keys without `Shift` output `(0.0, 0.0)`.
  - Mouse: pressing & holding a pad button acts as mouse deadman; global `MouseButtonRelease` filter zeroes immediately even if the cursor drifts outside the button before release.
  - Heartbeat frequency: **`20.0 Hz`** (`50 ms` period via `MainWindow._ui_timer` -> `CacManualController.tick()`), providing a 6× margin inside the `300 ms` arbiter watchdog.
- **Arbiter Source Selection & Watchdogs:**
  - Startup / reconnect always lands in `DISARMED` / `MONITOR` (`active_source = "none"`).
  - Clicking **`MANUAL`** (or pressing `T`) invokes `/drive_arbiter/select_teleop` (`std_srvs/srv/Trigger`). Motion remains blocked until service returns `success=True` and `/drive_arbiter/status` confirms `active_source == "teleop"`.
  - **ROS Drive Arbiter Watchdog:** **`300.0 ms`** monotonic wall-clock (`ClockType.STEADY_TIME` + `time.monotonic()`). On timeout, zeroes `/cmd_vel`, drops `active_source -> "none"`, latches `watchdog_tripped=true`, and requires explicit re-selection.
  - **Gazebo Independent Watchdog (`cac_sim::CmdVelWatchdog`):** **`400.0 ms`** `std::chrono::steady_clock` on a 50 Hz background thread inside `gz sim`. On timeout (e.g., arbiter crash/bridge loss), zeroes DiffDrive directly and latches `require_zero_reset=true` until an explicit zero Twist arrives.
- **Verified Speed Limits & Provenance:**

| Parameter | Value | Source | Classification |
|---|---|---|---|
| Default Linear Speed (Stage 3 Test Speed) | **`0.10 m/s`** | `profile_cac2026_ops.yaml:108`, `safe_teleop_core.py:19` | Configured & previously tested in Phase 3 (`cac2026_manual`) |
| Default Angular Speed (Stage 3 Test Speed) | **`0.30 rad/s`** | `profile_cac2026_ops.yaml:110`, `safe_teleop_core.py:20` | Configured & previously tested in Phase 3 (`cac2026_manual`) |
| Hard Linear Velocity Ceiling | **`0.35 m/s`** | `safe_teleop_core.py:17`, `drive_arbiter_core.py:44`, `cmd_vel_watchdog.cc:311`, `rover.urdf.xacro:769` | Configured & unit-tested across all 3 layers |
| Hard Angular Velocity Ceiling | **`1.50 rad/s`** | `safe_teleop_core.py:18`, `drive_arbiter_core.py:45`, `cmd_vel_watchdog.cc:312`, `rover.urdf.xacro:770` | Configured & unit-tested across all 3 layers |
| DiffDrive Max Linear Accel | `1.0 m/s²` | `rover.urdf.xacro:782` | Configured in Gazebo plugin |
| Wheel Geometry (Sim) | `r = 0.16 m`, `track = 0.74 m` | `profile_cac2026_ops.yaml:103-104`, `rover.urdf.xacro:780-781` | Configured in URDF |

- **STOP & Communication-Loss Response:**
  - `SOFTWARE STOP` (`Space` / `Esc` / Top Bar / Pad `STOP`): emits 5× zero burst on `/teleop/cmd_vel`, calls `/drive_arbiter/stop` and `/mission/stop`, halts actuators, latches `SafetyState.STOP_LATCHED`, forces `MONITOR`. Requires explicit **`RE-ARM`** (which lands in `MONITOR`, never auto-`MANUAL`).
  - Focus loss (`WindowDeactivate` / `ApplicationDeactivate`): immediately clears deadman and sends zero velocity (`CAC_FOCUS_LOST_ZERO`).
  - Communication loss: `SafeTeleopCore` drops connection after `1000 ms` without `/drive_arbiter/status`; `RosWorkerThread` flags `CONNECTION LOST` after `>= 2.0 s` silence; `drive_arbiter` trips at `300 ms` and zeroes `/cmd_vel`. Reconnection lands in `DISARMED` / `MONITOR` with zero auto-motion.

### 3.2 Stage 3 Unresolved Issues / Missing Evidence to Verify Live
1. Live manual driving has **not** yet been re-verified on the upgraded Phase 5 `cac2026_ops` GCS (previous Phase 3 JSON was collected on pre-Phase 5 `cac2026_manual`).
2. Pre-Phase 5 live log recorded `/teleop/cmd_vel` rate at `13.9 Hz`; verify upgraded Phase 5 `RosWorkerThread` sustains `>= 15–20 Hz` during active driving.
3. Live rover trajectory rendering and stable non-jumping SLAM viewport have been verified in unit tests and offline simulated motion, **not** yet on live moving Gazebo + RTAB-Map.
4. Controlled communication-loss **during active motion** (verifying `drive_arbiter` 300 ms trip + clean `DISARMED`/`MONITOR` reconnect) has not yet been verified live on `cac2026_ops`.

### 3.3 Stage 3 Preflight & Step-by-Step Test Procedure

**Preflight (must all pass before enabling MANUAL):**
1. Launch T1 (`sim.launch.py`), T2 (`rtabmap.launch.py`), T4 (`main.py --profile cac2026_ops --transport ros2_sim`).
2. Confirm `ros2 topic info /cmd_vel -v` shows **`Publisher count: 1` (`drive_arbiter`)**.
3. Confirm GCS shows: `ROS 2 · SIM LIVE`, `MONITOR`, `STANDBY`, `Arbiter: NONE | A:OK G:OK`, `POSE [SIM · map]`, live `/map`, `Lift -1.45r / Bucket +0.90r / Gate 0.00r` (stowed).
4. Confirm speed sliders are at conservative defaults: **Linear = `0.10 m/s`**, **Angular = `0.30 rad/s`**.
5. Confirm clear runway ahead/behind in start zone (`x=-3.5, y=-1.5, yaw=0`) via CAMERA view and Gazebo view.

**Test Steps (Execute sequentially; observe 1–2 s settle after each step):**

| Step | Action | Expected Telemetry & Visual Behaviour | Pass / Fail Criteria |
|---|---|---|---|
| **3.1 Mode & No-Motion Gate** | Click **`MANUAL`** (or press `T`). Do NOT hold Shift or pad buttons. | Mode transitions `MONITOR` → `MANUAL`; safety badge `SELECTING...` → `CONTROL ENABLED`; `Arbiter: TELEOP | A:OK G:OK`; `CMD Vel` = `+0.00 / +0.00`. | **PASS:** Arbiter confirms `teleop`; rover remains stationary (`|vx| < 0.01 m/s`, zero wheel drift). |
| **3.2 Unarmed Keyboard Guard** | Press `W` WITHOUT holding `Shift`. | `CMD Vel` remains `+0.00 / +0.00`; `DEADMAN` stays `SHIFT / HOLD TO DRIVE`. | **PASS:** Zero motion commanded without deadman. |
| **3.3 Forward Pulse** | Hold `Shift + W` (or hold `FWD` button) for **1.5 s**, then release. | `CMD Vel` = `+0.10 m/s | +0.00 r/s`; `MEAS Vel` > `+0.05 m/s`; `Encoders` positive RPM; pose `X` increases (`~+0.10–0.18 m`); teal trajectory line draws on SLAM map; viewport does **NOT** jump/recenter. On release: `CMD Vel` immediately `0.00`, rover halts cleanly. | **PASS:** Forward motion in `+X`, immediate zero on release, post-stop drift `< 0.02 m`, `A:OK G:OK`, `trip_count=0`, `command_rate >= 15 Hz`. |
| **3.4 Reverse Pulse** | Hold `Shift + S` (or hold `REV` button) for **1.5 s**, then release. | `CMD Vel` = `-0.10 m/s | +0.00 r/s`; `MEAS Vel` < `-0.05 m/s`; `Encoders` negative RPM; pose `X` returns toward `0.00 m`. On release: immediate zero. | **PASS:** Reverse motion in `-X`, immediate zero on release, post-stop drift `< 0.02 m`. |
| **3.5 Left Rotation** | Hold `Shift + A` (or hold `LEFT` button) for **1.0 s**, then release. | `CMD Vel` = `+0.00 m/s | +0.30 r/s`; `IMU Gyro Z` > `0`; heading `HDG` increases (`+deg`, CCW). On release: immediate zero. | **PASS:** Positive CCW yaw change, immediate zero on release, `A:OK G:OK`. |
| **3.6 Right Rotation & Outside-Release** | Press & hold mouse `RIGHT` button for **1.0 s**, drag cursor **outside** button, then release mouse button. | `CMD Vel` = `+0.00 m/s | -0.30 r/s`; heading returns toward `0°`. Releasing mouse outside button immediately emits `0.00`. | **PASS:** CW yaw change, outside-release zeroes immediately (no stuck button!). |
| **3.7 Live View Switch During Standby/Drive** | Toggle `CAMERA` ↔ `ARENA MAP` 5 times while in `MANUAL`. | Instant switch (`< 30 ms`), ROS worker uninterrupted, `Arbiter` stays `TELEOP`, no safety drop. | **PASS:** Zero stuttering, zero disconnect, mode/safety preserved. |
| **3.8 Software STOP Mid-Motion** | Hold `Shift + W` and press **`Space`** (or click `SOFTWARE STOP`) while moving. | Immediate halt; top bar `STOPPED` / `MONITOR`; `Arbiter: NONE`; `CMD Vel` = `0.00`; subsequent `Shift + W` rejected while latched. | **PASS:** Immediate zero, `STOP_LATCHED`, `active_source='none'`, motion blocked until explicit `RE-ARM`. |
| **3.9 Re-Arm Recovery** | Release all keys, click **`RE-ARM`**. | Safety transitions to `STANDBY` (`ARMED` in `MONITOR`). Rover does **NOT** move. | **PASS:** Lands safely in `MONITOR` with zero motion. |
| **3.10 Controlled Communication Loss** | Click `MANUAL`, confirm `TELEOP`, then click **Settings → Disconnect** (or test focus-loss first via switching OS window, then Disconnect). Wait 2 s, then click **Connect**. | On Disconnect: GCS sends zero, switches to `ROS 2 · DISCONNECTED`, `MONITOR`; `/map` & camera show `UNAVAILABLE`. On Reconnect: recovers live telemetry, remains **`DISARMED` / `MONITOR`**, `Arbiter: NONE`, zero auto-motion. | **PASS:** Clean stop on disconnect, zero auto-arm or auto-resume on reconnect. |

### 3.4 Stage 3 Immediate Termination Conditions & Recovery
- **Abort immediately (`Space` / `Esc`) if:** rover moves in `MONITOR`, moves without deadman, continues moving `> 0.5 s` after deadman release, exceeds `0.35 m/s` or `1.50 rad/s`, `Arbiter` or `Gazebo Watchdog` trips unexpectedly, or `SLAM` pose diverges wildly (`> 0.5 m` jump).
- **Recovery:** Press `Space` → confirm `CMD Vel = 0.00` & `Arbiter = NONE` → inspect `Settings → Event Log` and terminal logs (`drive_arbiter`, `gz sim`) → resolve fault before clicking `RE-ARM`.

---

## 4. GATE B — Stage 4: Individual 3-DOF Loader Actuator Validation

> **Lock Rule:** Gate B remains **strictly locked** until Gate A (Stage 3) passes all steps and receives explicit operator approval.

### 4.1 Authoritative Actuator Specifications (URDF vs. Experimental Status)

Sourced directly from `/home/lenovo/cac_sim_jazzy/urdf/rover.urdf.xacro` (lines 352–502, 795–847), `launch/sim.launch.py` (lines 175–184), `config/profile_cac2026_ops.yaml` (lines 118–146), and `movis_gcs/controllers/cac_actuator_controller.py`:

| Joint | Configured URDF Position Limits | URDF Effort / Max Vel | GCS Safe Ramp Limit | Gazebo PID (`JointPositionController`) | Stowed Position & Source | ROS Command Topic | Feedback Interface | Experimental Verification Status |
|---|---|---|---|---|---|---|---|---|
| **`loader_lift_joint`** (`revolute`, `+y`) | **`-2.10` to `+0.50` rad** | `600 Nm` / `1.50 rad/s` | **`0.50 rad/s`** | `P=700, I=250, D=120, cmd=±450` | **`-1.45 rad`** (`rover.urdf.xacro:812`, `loader_mission.py:61`, passive Stage 2 `-1.4500 rad`) | `/arm/lift_cmd` (`std_msgs/msg/Float64` → `gz.msgs.Double`) | `/joint_states` (`sensor_msgs/msg/JointState`, BEST_EFFORT) | Configured in URDF; rest pose observed live; **live GCS motion UNVERIFIED** |
| **`loader_bucket_joint`** (`revolute`, `+y`) | **`-1.20` to `+2.00` rad** | `300 Nm` / `2.00 rad/s` | **`0.75 rad/s`** | `P=350, I=150, D=40, cmd=±200` | **`+0.90 rad`** (`rover.urdf.xacro:825`, `CARRY_P - TRAVEL_Q`, passive Stage 2 `+0.9001 rad`) | `/arm/bucket_cmd` (`std_msgs/msg/Float64` → `gz.msgs.Double`) | `/joint_states` | Configured in URDF; rest pose observed live; **live GCS motion UNVERIFIED** |
| **`hopper_gate_joint`** (`revolute`, `+y`) | **`0.00` to `+1.70` rad** | `80 Nm` / `1.50 rad/s` | **`0.75 rad/s`** | `P=200, I=40, D=15, cmd=±80` | **`0.00 rad`** shut (`rover.urdf.xacro:834`, `loader_mission.py:99`, passive Stage 2 `0.0000 rad`) | `/hopper/gate_cmd` (`std_msgs/msg/Float64` → `gz.msgs.Double`) | `/joint_states` | Configured in URDF; rest pose observed live; **live GCS motion UNVERIFIED** |

### 4.2 Controller Safety Interlocks, Freshness, Timeout & STOP Behaviour
- **Zero-Step Smoothstep Ramping:** Per `rover.urdf.xacro:798-800` (*"a 2.5 rad step saturates `cmd_max` and swings the whole rover"*), `CacActuatorController` starts every move from live measured `/joint_states` and ramps smoothly at `20 Hz` (`<= 0.50 / 0.75 rad/s`).
- **Feedback Freshness Gate:** Rejects commands if `/joint_states` is missing, non-finite, or older than **`1.5 s`** (`feedback_timeout_sec`); halts active ramp into `FAULT` if feedback goes stale mid-move.
- **Command Tracking Timeout:** Enters `FAULT` and holds live measured position if target is not reached within `position_tolerance_rad = 0.08 rad` by **`expected_ramp_duration + 4.0 s`**.
- **Exclusive Interlocks:**
  - Rejected in `MONITOR` mode, when disconnected, when `STOP_LATCHED`, when `AUTONOMOUS` mode owns actuators, or while manual driving (`deadman_active`) is engaged.
  - Rejects simultaneous conflicting commands to a second joint while a ramp is active (except coordinated **`STOW`**).
- **STOP Behaviour (Per-Joint `STOP`, `STOP ALL`, or Global `Space`/`Esc`):**
  1. Immediately cancels active ramp trajectory.
  2. Publishes current clamped live measured angle(s) as Gazebo PID hold setpoint (freezes joint cleanly against gravity without dropping).
  3. Sets `motion_state = STOPPED`, `stop_acknowledged = True`.
  4. Global `SOFTWARE STOP` additionally latches `STOP_LATCHED` and stops drive/arbiter/mission.

### 4.3 Stage 4 Unresolved Issues / Missing Evidence to Verify Live
1. Zero live actuator commands have been issued from the GCS yet; PID tracking error and chassis pitch stability during GCS-ramped moves remain to be confirmed live.
2. `ActuatorPanel` sliders use `0.01 rad` integer steps (`sliderReleased`); verify comfortable operator precision during Stage 4.
3. **Marker-plate clearance hazard** (`rover.urdf.xacro:807-810`): Lowering `loader_lift_joint` toward `0.0 rad` while close to a start-zone marker plate can lever the rover onto its nose. Stage 4 MUST test `loader_lift_joint` conservatively (`-1.45 → -1.15 rad`, staying upright/clear of ground and markers).

### 4.4 Stage 4 Preflight & Individual Actuator Test Procedure

**Preflight:**
1. Gate A (Stage 3) passed & signed off. Rover completely stationary (`CMD Vel = 0.00`, `MEAS Vel = 0.00`).
2. Confirm `ARMED` + `MANUAL` mode (`Arbiter: TELEOP`), zero drive keys held, no marker plate within `1.5 m` ahead of rover.
3. Expand **`ACTUATOR CONTROL · 3-DOF CAC 2026`**. Verify live `/joint_states`: `Lift M:-1.45r`, `Bucket M:+0.90r`, `Gate M:0.00r`, header `3-DOF · IDLE · SIM`.
4. **Stationary Baseline Check:** Observe for **5 s** with no commands issued → verify zero drift (`|Δangle| < 0.01 rad`) and zero unintended publishes.

**Test Steps (Strictly ONE actuator at a time; zero wheel motion):**

| Step | Joint | Command Sequence | Expected Telemetry & Behaviour | Pass / Fail Criteria |
|---|---|---|---|---|
| **4.1 Hopper Gate Small Open + STOP + Close** | `hopper_gate_joint` | 1. Drag Gate slider to **`+0.40 rad`** and release.<br>2. Once settled (`M:+0.40r`), drag to **`+1.00 rad`** and click per-joint **`STOP`** mid-ramp (~0.5 s in).<br>3. Click **`GATE CLOSE`** (`0.00 rad`). | 1. Header `MOVING` → `IDLE`; `M:` ramps smoothly to `+0.40 ± 0.08 rad` without chassis rocking.<br>2. Per-joint `STOP` freezes gate immediately (`STOPPED`, holds measured angle).<br>3. `GATE CLOSE` ramps cleanly back to `0.00 ± 0.08 rad`. | **PASS:** Smooth ramp, accurate feedback tracking, immediate freeze on `STOP`, returns cleanly to `0.00 rad`, wheels stay `0.00`. |
| **4.2 Loader Bucket Small Move + STOP + Return** | `loader_bucket_joint` | 1. From `+0.90 rad`, drag Bucket slider to **`+0.60 rad`** (`-0.30 rad` delta) and release.<br>2. Click per-joint **`STOP`** mid-move on return to `+0.90 rad`, verify hold, then complete return to **`+0.90 rad`**. | Smooth ramp (`<= 0.75 rad/s`), `M:` tracks `T:` within `0.08 rad`, freezes cleanly on `STOP`, returns to `+0.90 rad`. | **PASS:** Zero step jerk, stable chassis, tracks within `0.08 rad`, clean `STOP` hold. |
| **4.3 Loader Lift Conservative Move + STOP + Coordinated STOW** | `loader_lift_joint` | 1. Confirm area ahead is clear. From `-1.45 rad`, drag Lift slider to **`-1.15 rad`** (`+0.30 rad` delta — well above ground/markers) and release.<br>2. Test **`STOP ALL`** mid-move.<br>3. Click **`STOW`** (`-1.45, +0.90, 0.00 rad`). | Smooth ramp (`<= 0.50 rad/s`), chassis remains stable (no nose pitch), `STOP ALL` freezes all 3 joints, `STOW` shows `STOWING` → `STOWED` and converges to `(-1.45, +0.90, 0.00 ± 0.08 rad)`. | **PASS:** Zero chassis swing, clean `STOP ALL`, coordinated `STOW` reaches stowed rest pose cleanly. |
| **4.4 Safety Interlock & Global STOP Check** | All 3 | 1. Switch to `MONITOR` → confirm sliders, `STOW`, `GATE OPEN`, `GATE CLOSE` are disabled.<br>2. Re-enter `MANUAL`, start small Gate move (`+0.40 rad`), press **`Space`** (`SOFTWARE STOP`).<br>3. Click **`RE-ARM`** → confirm zero auto-resume of actuator motion. | 1. Controls locked in `MONITOR`.<br>2. Global STOP freezes gate immediately, latches `STOP_LATCHED`, forces `MONITOR`.<br>3. After `RE-ARM`, joints hold stationary. | **PASS:** Mode lock verified, Global STOP halts actuators + latches safety, zero auto-motion on `RE-ARM`. |

*(Note: Command timeout fault path `expected_duration + 4.0 s` and stale `/joint_states > 1.5 s` fault path are deterministically verified in `tests/test_phase4_autonomy_actuators.py`; during live simulation, confirm `FAULT` does NOT trigger during normal moves.)*

---

## 5. GATE C — Stage 6: Supervised Autonomous Competition Mission Validation

> **Lock Rule:** Gate C remains **strictly locked** until **both** Gate A (Stage 3) AND Gate B (Stage 4) pass all criteria and receive explicit operator sign-off.

### 5.1 Architecture, Legal Localization & Honest Navigation Scope

- **Supervisor Node:** `/home/lenovo/cac_sim_jazzy/scripts/mission_controller.py` + `mission_controller_core.py` (launched via `launch/mission_controller.launch.py`).
- **Strictly Competition-Legal Localization:** TF `map → base_footprint` (RTAB-Map + EKF) with `/odometry/filtered` & `/odom` fallback. **Zero `/ground_truth/pose` subscription** (verified by AST test and live `ros2 node info /mission_controller`).
- **Exclusive Drive Output:** Publishes ONLY to `/mission/cmd_vel` (never `/cmd_vel`). Requires `drive_arbiter` to own `active_source == "mission"`.
- **Stationary 20 Hz Zero-Velocity Heartbeat:** `mission_controller.py` runs its 20 Hz tick timer on `ClockType.STEADY_TIME` (wall clock). During all stationary loader/hopper stages (`VALIDATE_LOCALIZATION`, `POSITION_FOR_DIG`, `LOWER_BUCKET`, `UNLOAD_HOPPER`, `COMPLETE_CYCLE`, `REPEAT_CYCLE`, `SAFE_FINAL_STATE`, and dump pours), it continuously publishes explicit `(0.0, 0.0)` at `20 Hz` to `/mission/cmd_vel`, keeping `drive_arbiter` (`300 ms`) and Gazebo `CmdVelWatchdog` (`400 ms`) healthy without ever replaying stale motion.
- **Required `READY` Conditions (`MissionControllerCore.check_readiness`):**
  1. `localization_live`: finite pose from TF/`/odometry/filtered` (`age <= 1.5 s`).
  2. `joint_feedback_live`: finite `/joint_states` for all 3 loader joints (`age <= 1.5 s`).
  3. `arbiter_healthy`: fresh `/drive_arbiter/status` (`age <= 1.5 s`) and `watchdog_tripped == False`.
  4. `gz_watchdog_healthy`: `watchdog_tripped == False` and `require_zero_reset == False`.
  5. `arbiter_source_valid`: `active_source == "mission"` required before `/mission/start` or `/mission/resume`.
  6. `no_latched_fault`: state not `SAFETY_STOPPED` or `FAILED`.
- **11-Stage Sequence Mapped to 14-State GCS Operational Model:**
  `VALIDATE_LOCALIZATION` (`RUNNING`) → `NAVIGATE_TO_DIG` (`RUNNING`) → `POSITION_FOR_DIG` (`RUNNING`) → `LOWER_BUCKET` (`DIGGING`) → `COLLECT_MATERIAL` (`DIGGING`) → `NAVIGATE_TO_UNLOAD` (`CARRYING`) → `POSITION_FOR_UNLOAD` (`CARRYING`) → `UNLOAD_HOPPER` (`DUMPING`) → `COMPLETE_CYCLE` (`DUMPING`) → `REPEAT_CYCLE` (`RUNNING`) → `SAFE_FINAL_STATE` → `COMPLETED`.
- **HONEST LIMITATION — Dynamic Obstacle Avoidance NOT Implemented:**
  - `mission_controller_core.py` does **NOT** subscribe to `/map` or `/lidar/points` for obstacle avoidance and does **NOT** implement Nav2/D* path planning around boulders or craters.
  - With `short_segment_mode:=true` (`short_segment_distance_m:=0.60`), `NAVIGATE_TO_DIG` drives a straight `+0.60 m` segment at `<= 0.12 m/s`, then jumps directly to `SAFE_FINAL_STATE` (stows arm, zeroes drive, calls `/drive_arbiter/select_none`, enters `COMPLETED`).
  - With `short_segment_mode:=false`, `mission_controller_core.py` executes straight-line distance/timed segments (`+1.0 m` approach, `0.12 m/s × 1.5 s` dig push + over-the-top dump, `-0.15 m/s × 2.0 s` reverse, hopper gate open `+1.40 rad` for `3 s`, stow, repeat for 2 cycles) without arena-frame obstacle avoidance.
  - **Therefore:** Stage 6 **MUST start with Phase 6A (`short_segment_mode:=true`)**. Full-cycle actuator+drive validation (`short_segment_mode:=false`, Phase 6B) requires separate approval in a verified clear straight corridor (`>= 1.5 m` unobstructed ahead and behind) — and full autonomous obstacle-zone competition navigation remains blocked until a legal obstacle-avoidance planner is added.

### 5.2 Stage 6 Prerequisites (Must Be Satisfied by Stages 3 & 4)
- Gate A (Stage 3) passed: `/cmd_vel` exclusive arbiter ownership, smooth odometry/TF tracking, verified STOP latch & no-auto-resume.
- Gate B (Stage 4) passed: all 3 loader/hopper joints track smoothly under ramped control, `STOW` returns cleanly to `(-1.45, +0.90, 0.00 rad)`, and `STOP` freezes actuators cleanly.
- Rover positioned in clear open starting zone (`x=-3.5, y=-1.5, yaw=0`) with `>= 1.2 m` clear straight space ahead (`+X`) and rover stowed.

### 5.3 Gate C — Phase 6A Test Procedure (`short_segment_mode:=true`)

**Launch Terminal 3:**
```bash
ros2 launch cac_sim mission_controller.launch.py short_segment_mode:=true short_segment_distance_m:=0.60 max_linear_vel:=0.12
```

**Mandatory Telemetry to Monitor Continuously:**
- Top Bar: `ROS 2 · SIM LIVE`, `AUTONOMOUS`, `MISSION READY` / `MISSION ACTIVE`.
- Mission Panel: `CTRL: LIVE`, State badge, `Stage`, `%`, `Arbiter: MISSION`, `Loader: L/B/G`, `Elapsed`, `0-HB` during stationary stages, Fault line.
- Drive Panel: `MEAS Vel`, `Arbiter: MISSION | A:OK G:OK`.
- Vision Panel: Rover trajectory on SLAM map (`map` frame) + `CAMERA` visual clearance ahead.

| Step | Action | Expected Behaviour | Pass / Fail Criteria |
|---|---|---|---|
| **6A.1 Passive Readiness** | Confirm T3 running and T4 connected in `MONITOR`. | `MissionPanel`: `CTRL: LIVE`, `READY`, `Stage: STANDBY`, `0%`, `Arbiter: NONE`. `START` button disabled (requires `AUTONOMOUS`). | **PASS:** Zero auto-start; all 6 readiness checks pass. |
| **6A.2 Exclusive Mode Handoff** | Click **`AUTONOMOUS`** in `DrivePanel`. | GCS calls `/drive_arbiter/select_mission`; `Arbiter` transitions `NONE` → `MISSION`; mode badge `AUTONOMOUS`; **`START`** enables; manual pad & manual actuator sliders stay locked. | **PASS:** Exclusive mission ownership confirmed; zero motion before `START`. |
| **6A.3 Start & Short Segment Execution** | Click **`START`** once (do not double-click). | `STARTING` → `RUNNING`: `VALIDATE_LOCALIZATION` (`0-HB` stationary 20 Hz zero heartbeat + stow hold ~2.0 s) → `NAVIGATE_TO_DIG` (`Short segment +0.60 m` at `<= 0.12 m/s`, rover moves `+0.60 m` smoothly, trajectory draws on map) → `SAFE_FINAL_STATE` (zero drive, stow verify) → **`COMPLETED` (`100%`)**, `Arbiter` automatically drops to **`NONE`**. | **PASS:** Smooth `+0.60 m` travel, `0-HB` keeps `A:OK G:OK` (`trip_count=0`), verified `COMPLETED` feedback, `Arbiter` released to `NONE`, zero post-completion drift. |
| **6A.4 Reset, Pause & Resume Lifecycle** | Click **`RESET`** → confirm `READY`. Click **`AUTONOMOUS`** → **`START`**. During `VALIDATE_LOCALIZATION` or early `NAVIGATE_TO_DIG`, click **`PAUSE`**. Observe 3 s. Click **`AUTONOMOUS`** (re-acquire `mission` ownership) → click **`RESUME`**. | `PAUSE` → `PAUSING` → `PAUSED`, rover stops immediately, `Arbiter` → `NONE`, `MissionPanel` prompts to click `AUTONOMOUS` before `RESUME`. Re-acquiring `AUTONOMOUS` enables `RESUME`; clicking `RESUME` continues cleanly to `COMPLETED`. | **PASS:** Clean halt on `PAUSE`, `Arbiter` drops to `NONE`, explicit `AUTONOMOUS` re-selection required before `RESUME`, resumes cleanly. |
| **6A.5 Abort & Global STOP Verification** | Reset & start a third short segment; mid-motion press **`Space`** (`SOFTWARE STOP`). Verify `RESUME` is disabled and blocked. Click **`RE-ARM`**, confirm underlying health OK, click **`CLR ERR`**. | Global STOP halts wheels & holds actuators immediately, latches `STOP_LATCHED` + `SAFETY_STOPPED`, `Arbiter` → `NONE`, `STOP ACK` displayed. `RESUME` strictly blocked. `RE-ARM` + `CLR ERR` returns cleanly to `READY` in `MONITOR`. | **PASS:** Immediate stop, `SAFETY_STOPPED` latched, `RESUME` blocked after STOP, explicit `RE-ARM` + `CLR ERR` recovers to safe `MONITOR` / `READY`. |

### 5.4 Post-Mission Safety & System-State Verification
1. Confirm `ControlMode == MONITOR`, `Arbiter active_source == "none"`, `CMD Vel == 0.00`, `MEAS Vel == 0.00`.
2. Confirm `gz_watchdog` `trip_count == 0`, `output_is_zero == true`.
3. Confirm all 3 loader joints are stowed (`Lift ≈ -1.45, Bucket ≈ +0.90, Gate ≈ 0.00 rad`).
4. Close GCS cleanly (`win.close()`), confirm shutdown zero burst + `/drive_arbiter/stop` logged, then stop T3, T2, T1 cleanly.
