# MOVIS Physical Manual Control — Phase 1 Implementation Plan

- **Plan Date:** 2026-12-10
- **Technical Basis:** [CROSS_REPOSITORY_INTEGRATION_AUDIT.md](./CROSS_REPOSITORY_INTEGRATION_AUDIT.md)
- **Target Architecture:** Reuse `velocity_gate` → `/cmd_vel_safe` → `esp32_bridge` → `motor_controller_enc.ino` (zero duplicate hardware arbiters, zero duplicate serial bridges, zero duplicate watchdogs).
- **Phase 1 Scope Boundary:** **Manual physical drive control + read-only hardware/sensor telemetry + software-only verification.** No physical actuator commands, no autonomous navigation/mission integration, no firmware flashing, and no physical hardware execution in this planning phase.
- **Isolation Guarantee:** `config/profile_physical.yaml` remains strictly mock-default (`allowed_transports: ["mock"]`). All simulation and CAC profiles (`simulation`, `cac2026`, `cac2026_manual`, `cac2026_ops`) and their transports (`RosTransport`, `RosWorkerThread`, `CacManualController`) remain untouched.

---

## 1. Safety Requirements Traceability Matrix

Every required Phase 1 safety invariant maps to an explicit enforcement mechanism across the GCS and Jetson stack and to dedicated software-only tests (Section 8).

| ID | Required Safety Behavior | GCS Enforcement (`movis_rover_gui`) | Jetson / Firmware Enforcement (`Caterpillar_2027_Final`) | Verification Test IDs |
|---|---|---|---|---|
| **SR-01** | GCS starts in `MONITOR` / `DISARMED` | `SafetyManager.__init__` initializes `DISARMED` + `MONITOR` (`safety_manager.py:42-48`); `PhysicalManualController` starts unselected. | `velocity_gate` starts with `start_stopped:=true`, `active_source='none'` in manual mode; `esp32_bridge` sends `STOP,0` at boot. | `T-U01`, `T-U03`, `T-I01` |
| **SR-02** | No automatic teleop selection at startup | `PhysicalRosTransport.connect()` never calls `select_teleop`; operator must explicitly click `RE-ARM` then `MANUAL`. | `velocity_gate` rejects `/teleop/cmd_vel` while `active_source != 'teleop'` or `stopped != ''`. | `T-U03`, `T-I01`, `T-I02` |
| **SR-03** | No movement after reconnect | `SafetyManager.on_connection_state_changed(CONNECTED)` forces `DISARMED` + `MONITOR` (`safety_manager.py:217-228`); `PhysicalManualController` clears all held inputs. | `velocity_gate` remains `stopped='teleop_timeout'` and `active_source='none'` until explicit `/velocity_gate/resume` + `/velocity_gate/select_teleop`. | `T-U05`, `T-F01`, `T-F02` |
| **SR-04** | No movement after focus loss or deadman release | `on_focus_lost()`, Shift release, mouse release, and global `MouseButtonRelease` immediately clear inputs and publish `(0.0, 0.0)` on `/teleop/cmd_vel`. | `velocity_gate` forwards `(0.0, 0.0)` within `<= 50 ms`; `esp32_bridge` transmits `STOP,<seq>`. | `T-U04`, `T-I03` |
| **SR-05** | STOP takes priority over drive commands | `SafetyManager.trigger_software_stop()` latches `STOP_LATCHED`, forces `MONITOR`, clears deadman, sends `(0.0, 0.0)`, publishes `/estop`, and calls `/velocity_gate/stop`. | `velocity_gate._stop()` clears `_cmd`, revokes `active_source='none'`, latches `stopped`, and immediately publishes `(0.0, 0.0)` on `/cmd_vel_safe`. | `T-U06`, `T-I04`, `T-F04` |
| **SR-06** | Link loss causes safe zero & latched/explicitly recoverable stop | Missing `/velocity_gate/status` or `/esp32/status` `> 1.0 s` drops GCS to `LINK_LOST` + `MONITOR` and zeroes output. | In manual mode, `/teleop/cmd_vel` silence `> 0.30 s` while `active_source=='teleop'` outputs `(0.0, 0.0)`, revokes `active_source='none'`, and latches `stopped='teleop_timeout'`. ESP32 MCU `300 ms` watchdog remains intact. | `T-U05`, `T-F01`, `T-F02`, `T-F03` |
| **SR-07** | RC override blocks GCS drive | `/esp32/status` `rc_override=true` triggers `SafetyManager.on_rc_override_changed(True, ch5)` → `RC_OVERRIDE` + `MONITOR`, revoking GCS drive and requiring explicit re-arm after clear. | `motor_controller_enc.ino:585-588` enforces hardware RC priority; `velocity_gate` revokes `active_source='none'` and zeroes `/cmd_vel_safe` on `/esp32/status` `rc_override=true` so rover cannot lunge when CH5 returns `<= 1500`. | `T-U07`, `T-F05` |
| **SR-08** | Stale encoder feedback is clearly reported | GCS tracks `/wheel_ticks`, `/odom_raw`, and `/esp32/status` (`enc_stale`, `enc_age_ms`) and marks `Encoders` sensor `STALE`/`UNAVAILABLE` in `TelemetryStore` and `TelemetryPanel`. | `esp32_bridge` reports `enc_age_ms` & `enc_stale` in `/esp32/status`; `velocity_gate` requires `/odom_raw:0.5` and publishes `'/odom_raw'` in `/velocity_gate/hold` & `/velocity_gate/status` `stale_sensors`. | `T-U08`, `T-F06` |
| **SR-09** | No actuator commands in Phase 1 | `profile_physical_manual.yaml` sets `allow_actuator_commands: false`, `mechanisms_enabled: false`; `PhysicalRosWorkerThread` creates **zero** actuator publishers/clients; `SafetyManager.can_command_arm()` returns `False`. | `start_rover.sh --manual` does **not** start `mechanism_bridge`; `motor_controller_enc.ino:76` keeps `MECHANISM_ACTIONS_ENABLED = false`. | `T-U02`, `T-U09`, `T-I05` |
| **SR-10** | No autonomous navigation or mission integration in Phase 1 | `allow_autonomous_mode: false`, `mission_control_enabled: false`; `MissionPanel` hidden; `AUTONOMOUS` button disabled; zero mission/Nav2 clients created. | `start_rover.sh --manual` launches with `navigation:=false mission:=false autonomy:=false`. | `T-U02`, `T-U09`, `T-I05` |
| **SR-11** | Preserve existing hardware watchdog | GCS never bypasses `velocity_gate` (`validate_ros_drive_topic` forbids `/cmd_vel` & `/cmd_vel_safe`); GCS emits 20 Hz heartbeat while in `MANUAL`. | `esp32_bridge` keeps `cmd_timeout_sec=0.5` and 20 Hz serial TX; `motor_controller_enc.ino` keeps `HOST_DRIVE_TIMEOUT_MS = 300 ms` unchanged. | `T-U02`, `T-F03`, `T-I03` |

---

## 2. Exact Files to Change in Each Repository

### 2.1 Hardware Stack Repository (`/home/lenovo/Caterpillar_2027_Final`, branch `final-implementation`)

| File | Change Type | Exact Scope & Backward-Compatibility Guarantee |
|---|---|---|
| `src/cac_sim/cac_sim/velocity_gate.py` | **EDIT** | Extend pure-Python `Gate` and ROS node `VelocityGate` with backward-compatible defaults (`manual_mode=False`, `initial_source='auto'`, `latch_teleop_timeout=False`):<br>- Add `/teleop/cmd_vel` (`Twist`) subscriber and `/esp32/status` (`String`) optional subscriber.<br>- Add `source_mode` / `active_source` (`'auto' \| 'teleop' \| 'none'`). Existing `Gate.command(v, w, now)` defaults `source='auto'` so all 385 existing tests remain unchanged.<br>- Add services `~/select_teleop`, `~/select_none`, `~/select_auto` (`std_srvs/srv/Trigger`).<br>- Add 10 Hz `~/status` (`std_msgs/msg/String`, JSON) publisher alongside existing 20 Hz `~/hold` (`String`) and `/cmd_vel_safe` (`Twist`).<br>- Preserve `'preflight'` / `'manual_startup'` non-estop startup latch string (`velocity_gate.py:73-74`) so `mechanism_bridge` semantics are undisturbed. |
| `src/cac_sim/cac_sim/esp32_bridge.py` | **EDIT** | Add read-only health & RC status reporting without changing serial protocol or `DiffDriveOdom`:<br>- Track `hello_ack`, `firmware_id`, `last_rx_t`, `last_enc_t`, `last_rc_t`, `rc_ch5`, `rc_valid`, `rc_override`, `serial_error`, `enc_stale`.<br>- Add 10 Hz `/esp32/status` (`std_msgs/msg/String`, JSON) publisher.<br>- Guard `_poll_serial()` and `_send()` against `serial.SerialException` / `OSError` so link loss immediately publishes `connected: false` before clean shutdown/respawn.<br>- Add pure helper `parse_rc_line(line: str)` and `build_status_dict(...)` for offline unit testing without `rclpy` or real serial ports. |
| `src/cac_sim/cac_sim/bringup.py` | **EDIT** | Add helper `manual_required_sensors(lidar=False, camera=False, imu=False, ekf=False) -> list` (always includes `'/odom_raw:0.5'`) and optional parameters `manual_mode: bool = False` on `velocity_gate_node(...)` (defaults `False`, keeping existing signature backward-compatible). |
| `src/cac_sim/launch/cac_drivers.launch.py` | **EDIT** | Add launch arguments `manual_mode` (default `'false'`) and `start_stopped` (default `'false'`). When `manual_mode:=true`, pass `manual_required_sensors(...)` and `manual_mode=True` to `velocity_gate_node` (leaving default autonomous behavior unchanged). |
| `src/cac_sim/launch/cac_hardware.launch.py` | **EDIT** | Add launch argument `manual_mode` (default `'false'`). When `manual_mode:=true`, pass dynamic required sensors based on enabled drivers (`['/odom_raw:0.5']` minimum) and `manual_mode=True` to `velocity_gate_node`, and refuse `navigation:=true` or `mission:=true` simultaneously with `manual_mode:=true` to guarantee strict separation in Phase 1. |
| `deploy/start_rover.sh` | **EDIT** | Add `--manual` CLI option (mutually exclusive with `--navigation` and `--competition`):<br>- Forces `NAVIGATION=false`, `COMPETITION=false`, `manual_mode:=true`, `start_stopped:=true`, `localization:=none`, does **not** launch `mechanism_bridge`, and runs a drive-only preflight check (`/odom_raw >= 10 Hz`, `/cmd_vel_safe` subscriber `>= 1`, `/esp32/status` `connected=true`) instead of failing on absent LiDAR/RealSense/IMU. |
| `src/cac_sim/test/test_hardware_support.py` | **EDIT** | Add pure unit tests for `Gate` source arbitration (`auto`/`teleop`/`none`), `manual_mode` startup stop, `teleop_timeout` latch, RC override revocation, `parse_rc_line`, `esp32_bridge` status payload, and `manual_required_sensors`. |
| `src/cac_sim/test/test_manual_drive_loopback.py` | **NEW** | Software-only PTY fake-ESP32 integration test running `velocity_gate` + `esp32_bridge` against a simulated `motor_controller_enc.ino` board to test full `/teleop/cmd_vel` → `/cmd_vel_safe` → serial `DRIVE`/`STOP`, timeout latch, RC override, and stale encoder fault injection. |

### 2.2 MOVIS GCS Repository (`/home/lenovo/movis_rover_gui`)

| File | Change Type | Exact Scope & Isolation Guarantee |
|---|---|---|
| `config/profile_physical_manual.yaml` | **NEW** | Opt-in physical manual profile (`profile.name: "physical_manual"`, `transport_mode: "mock"` default, `allowed_transports: ["mock", "ros2_physical"]`, `use_sim_time: false`, `drive_cmd_topic: "/teleop/cmd_vel"`, `allow_autonomous_mode: false`, `allow_actuator_commands: false`). **Leaves `config/profile_physical.yaml` 100% untouched.** |
| `movis_gcs/core/config_schema.py` | **EDIT** | Add frozen dataclass `RosPhysicalConfig` (distinct from `RosSimulationConfig` so simulation configs cannot leak into physical configs) and optional `ros_physical: Optional[RosPhysicalConfig] = None` field on `GcsConfig`. |
| `movis_gcs/core/config_loader.py` | **EDIT** | Register `"physical_manual": "profile_physical_manual.yaml"` in `PROFILE_FILES`; add `PHYSICAL_MANUAL_ALLOWED_TRANSPORT_SET = frozenset({"mock", "ros2_physical"})`; parse & validate `ros_physical` (enforcing forbidden topics `/cmd_vel`, `/cmd_vel_safe`, `use_sim_time == False`, `allow_autonomous_mode == False`, `allow_actuator_commands == False`). Keep `profile_name == "physical"` strictly locked to `("mock",)` (`lines 252-256`). |
| `movis_gcs/comms/ros_codecs.py` | **EDIT** | Add `PHYSICAL_QOS_SPECS` and pure-Python decoders:<br>- `parse_esp32_status_json(raw: str)`<br>- `parse_velocity_gate_status_json(raw: str)`<br>- `parse_wheel_ticks_feedback(ticks: Sequence[int], prev_ticks, dt, counts_per_rev, timestamp)` (computes honest measured ticks + RPM/direction, marks `STALE`/`UNAVAILABLE` on invalid/missing data). |
| `movis_gcs/comms/physical_ros_worker.py` | **NEW** | Dedicated `QThread` ROS 2 Jazzy worker for `ros2_physical` only (lazy-imported like `RosWorkerThread`, never imported on Qt thread or offline mock). Reuses `_RateTracker` and `_MediaDecodeWorker` patterns, creates **zero** actuator or mission publishers/clients, subscribes to physical topics, invokes async `Trigger` services on `velocity_gate`, and publishes `/teleop/cmd_vel` + `/estop`. |
| `movis_gcs/comms/physical_ros_transport.py` | **NEW** | Thin `PhysicalRosTransport(RosTransportContract)` adapter wrapping `PhysicalRosWorkerThread`. Refuses any profile other than `"physical_manual"`, validates forbidden drive topics via `validate_ros_drive_topic()`, maps `/esp32/status` `rc_override` into `on_rc_override_change`, and sets `DataStatus.LIVE` on verified live telemetry. **Leaves `RosTransport` and `RosWorkerThread` 100% untouched.** |
| `movis_gcs/controllers/physical_manual_controller.py` | **NEW** | Self-contained, pure-Python, thread-safe manual drive controller (no dependency on `/home/lenovo/cac_sim_jazzy`). Enforces explicit `RE-ARM` → `MANUAL` (`/velocity_gate/select_teleop` confirmation), Shift/mouse hold-to-drive deadman, 20 Hz `/teleop/cmd_vel` heartbeat while in `MANUAL`, immediate zero on release/focus-loss/STOP/RC-override/gate-hold/link-loss, and hard speed clamping (`<= 0.25 m/s`, `<= 0.50 rad/s`). |
| `movis_gcs/ui/main_window.py` | **EDIT** | Minimal wiring in `_build_backend()`, `_update_window_title()`, `_on_mode_requested()`, `_on_direction_held()`, `_on_rearm()`, `_on_software_stop()`, and keyboard/focus event filter to dispatch `physical_manual` + `ros2_physical` cleanly while keeping `mock` and all simulation/CAC paths identical. |
| `movis_gcs/ui/components/top_status_bar.py` | **EDIT** | Add `"Physical Manual (ROS 2)"` (`"physical_manual"`) to `profile_combo` and show `LIVE · PHYSICAL` badge state for `ros2_physical` transport (distinct from `SIM` and `MOCK`). |
| `movis_gcs/ui/widgets/settings_dialog.py` | **EDIT** | Show `ROS 2 Physical Live` transport toggle button **only** when `"ros2_physical" in config.allowed_transports`, keeping `ROS 2 Sim Live` unchanged for sim/CAC profiles and disabled for mock-only `physical`. |
| `main.py` | **EDIT** | Add `"physical_manual"` to `--profile` choices and `"ros2_physical"` to `--transport` choices. |
| `tests/test_physical_manual_phase1.py` | **NEW** | Comprehensive offline unit & fault-injection test suite covering all 11 safety requirements (`SR-01`..`SR-11`) and profile isolation invariants. |

### 2.3 Embedded Reference Repository (`/home/lenovo/Caterpillar_2027_Embedded-Codes`)

- **ZERO changes in Phase 1.** `motor_controller_enc.ino` already implements the exact serial protocol (`HELLO,1`, `ZERO_ENC`, `DRIVE,seq,L,R`, `STOP,seq`, 20 Hz `ENC` + `RC`, 300 ms host watchdog). No firmware edits or flashing occur in Phase 1.

---

## 3. Proposed ROS 2 Topics, Services & Message Types

All interfaces use standard ROS 2 Jazzy message/service packages (`geometry_msgs`, `std_msgs`, `std_srvs`, `nav_msgs`, `sensor_msgs`) — **zero custom `.msg`/`.srv` packages required**.

### 3.1 Command & Control Endpoints (GCS → Jetson)

| Endpoint | Kind | ROS 2 Type | QoS (Rel / Dur / Depth) | Rate / Trigger | Ownership & Safety Rules |
|---|---|---|---|---|---|
| `/teleop/cmd_vel` | Topic (Pub by GCS, Sub by `velocity_gate`) | `geometry_msgs/msg/Twist` | Reliable / Volatile / 10 | **20 Hz** while GCS is in `MANUAL`; immediate zero on release/focus-loss/STOP | **Only** drive topic GCS may publish. Ignored by `velocity_gate` unless `active_source == 'teleop'` and `stopped == ''`. |
| `/estop` | Topic (Pub by GCS, Sub by `velocity_gate`) | `std_msgs/msg/Empty` | Reliable / Volatile / 10 | On SOFTWARE STOP & app close | Redundant fire-and-forget stop trigger alongside service call; latches `velocity_gate` stopped immediately (`stopped='/estop'`). |
| `/velocity_gate/stop` | Service (Client: GCS, Server: `velocity_gate`) | `std_srvs/srv/Trigger` | Default Services QoS | On SOFTWARE STOP & app close | Latches `velocity_gate` stopped, revokes `active_source='none'`, publishes immediate `(0.0, 0.0)` on `/cmd_vel_safe`, returns acknowledgment. |
| `/velocity_gate/resume` | Service (Client: GCS, Server: `velocity_gate`) | `std_srvs/srv/Trigger` | Default Services QoS | Explicit operator `RE-ARM` click | Clears `stopped` latch **only if** ESP32 is connected and RC override is inactive; leaves `active_source='none'` so rover stays stationary until explicit `select_teleop`. |
| `/velocity_gate/select_teleop` | Service (Client: GCS, Server: `velocity_gate`) | `std_srvs/srv/Trigger` | Default Services QoS | Explicit operator `MANUAL` click | Succeeds **only if** `stopped == ''`, required sensors are fresh (`stale == []`), ESP32 `connected == true`, and `rc_override == false`. Sets `active_source='teleop'` and clears buffered `_cmd` (requires fresh `/teleop/cmd_vel`). |
| `/velocity_gate/select_none` | Service (Client: GCS, Server: `velocity_gate`) | `std_srvs/srv/Trigger` | Default Services QoS | Operator `MONITOR` click, RC override, disconnect, mode exit | Immediately sets `active_source='none'`, clears `_cmd`, publishes `(0.0, 0.0)` on `/cmd_vel_safe`. |
| `/velocity_gate/select_auto` | Service (Server: `velocity_gate`, **NOT called by GCS in Phase 1**) | `std_srvs/srv/Trigger` | Default Services QoS | Navigation team only (not used in Phase 1) | Allows future autonomous handoff without changing `velocity_gate` API; rejected if `manual_mode:=true`. |

**Forbidden Topics Enforced by GCS (`validate_ros_drive_topic`):**
`/cmd_vel`, `/cmd_vel_safe`, `/cmd_vel_smoothed`, `/cmd_vel_muxed`, `/arbiter/cmd_vel`, `/arbiter/arm_cmd`.

### 3.2 Internal Jetson Drive Link (Unchanged)

| Endpoint | Kind | ROS 2 Type | QoS | Rate | Owner |
|---|---|---|---|---|---|
| `/cmd_vel_safe` | Topic | `geometry_msgs/msg/Twist` | Reliable / Volatile / 10 | 20 Hz | **Sole publisher:** `velocity_gate` → **Subscriber:** `esp32_bridge` |

### 3.3 Telemetry & Health Endpoints (Jetson → GCS)

| Endpoint | Kind | ROS 2 Type | QoS (Rel / Dur / Depth) | Rate | Mandatory in Phase 1 Manual? |
|---|---|---|---|---|---|
| `/velocity_gate/status` | Topic (**NEW**) | `std_msgs/msg/String` (JSON) | Reliable / Volatile / 10 | 10 Hz | **YES** (GCS gate state & ownership source of truth) |
| `/velocity_gate/hold` | Topic (existing) | `std_msgs/msg/String` | Reliable / Volatile / 10 | 20 Hz | **YES** (backward-compatible hold string) |
| `/esp32/status` | Topic (**NEW**) | `std_msgs/msg/String` (JSON) | Reliable / Volatile / 10 | 10 Hz | **YES** (ESP32 link health, RC override, encoder freshness) |
| `/odom_raw` | Topic (existing) | `nav_msgs/msg/Odometry` | Best Effort / Volatile / 10 (sub matches Reliable pub) | 20 Hz | **YES** (required sensor for `velocity_gate` & GCS pose/speed) |
| `/wheel_ticks` | Topic (existing) | `std_msgs/msg/Int32MultiArray` | Best Effort / Volatile / 10 | 20 Hz | **YES** (4-wheel encoder counts `[c0, c1, c2, c3]`) |
| `/odometry/filtered` | Topic (existing) | `nav_msgs/msg/Odometry` | Reliable / Volatile / 10 | 30 Hz | Optional (used if EKF is running; falls back to `/odom_raw`) |
| `/imu` | Topic (existing) | `sensor_msgs/msg/Imu` | Best Effort / Volatile / 5 | 50–100 Hz | Optional (read-only display if `imu:=true`) |
| `/scan` | Topic (existing) | `sensor_msgs/msg/LaserScan` | Best Effort / Volatile / 5 | 10–15 Hz | Optional (read-only map overlay if `lidar:=true`) |
| `/camera/image` | Topic (existing) | `sensor_msgs/msg/Image` | Best Effort / Volatile / 2 | <= 10 FPS (GCS throttled) | Optional (read-only camera view if `camera:=true`) |

### 3.4 Exact JSON Payload Schemas

#### `/velocity_gate/status` (`std_msgs/msg/String`, 10 Hz)
```json
{
  "schema": 1,
  "manual_mode": true,
  "active_source": "none",
  "stopped": true,
  "stop_reason": "manual_startup",
  "paused": false,
  "stale_sensors": [],
  "teleop_cmd_age_ms": null,
  "output_linear_mps": 0.0,
  "output_angular_rps": 0.0,
  "max_v": 0.30,
  "max_w": 0.60,
  "timeout_ms": 300,
  "rc_override_blocked": false,
  "esp32_connected": true
}
```

#### `/esp32/status` (`std_msgs/msg/String`, 10 Hz)
```json
{
  "schema": 1,
  "connected": true,
  "port": "/dev/cac_esp32",
  "hello_ack": true,
  "firmware_id": "HELLO_ACK,1,ESP32_ROVER,1",
  "rx_age_ms": 22.4,
  "enc_age_ms": 22.4,
  "enc_stale": false,
  "rc_valid": false,
  "rc_override": false,
  "rc_ch5": 0,
  "cmd_age_ms": 18.1,
  "applied_pwm_left": 0,
  "applied_pwm_right": 0,
  "serial_error": ""
}
```

---

## 4. State Transitions

### 4.1 `velocity_gate` State Machine (When `manual_mode:=true`)

```text
                       [LAUNCH: start_stopped:=true]
                                     |
                                     v
                     +-------------------------------+
                     |    STOPPED_LATCHED            |
                     |  active_source = "none"       |
                     |  stopped = "manual_startup"   |
                     |  output = (0.0, 0.0)          |
                     +-------------------------------+
                        |                         ^
   ~/resume (only if    |                         |  /estop OR ~/stop OR
   esp32_connected &&   |                         |  teleop_cmd_age > 300 ms (while TELEOP) OR
   !rc_override)        v                         |  esp32_connected -> false (while TELEOP)
                     +-------------------------------+
                     |    ARMED_IDLE (MONITOR)       |
                     |  active_source = "none"       |
                     |  stopped = ""                 |
                     |  output = (0.0, 0.0)          |
                     +-------------------------------+
                        |                         ^
   ~/select_teleop      |                         |  ~/select_none OR
   (only if stopped=='' |                         |  rc_override -> true (revokes teleop,
    && stale==[] &&     |                         |  zeros output)
    esp32_connected &&  v                         |
    !rc_override)    +-------------------------------+
                     |    TELEOP_ACTIVE (MANUAL)     |
                     |  active_source = "teleop"     |
                     |  forwards /teleop/cmd_vel     |
                     |  (holds 0.0 if stale != [])   |
                     +-------------------------------+
```

> **Backward Compatibility (`manual_mode:=false`, Navigation Team Default):** Starts with `active_source = 'auto'`, `stopped = ''` (unless `start_stopped:=true`), `latch_teleop_timeout = False`, and forwards `/cmd_vel` identically to the existing `velocity_gate.py`.

### 4.2 GCS End-to-End State Transitions (`SafetyManager` + `PhysicalManualController`)

| Current GCS State | Event / Operator Action | Preconditions Checked | Backend Calls | Resulting GCS State | Output on `/teleop/cmd_vel` |
|---|---|---|---|---|---|
| `DISCONNECTED` | App startup (`physical_manual`, `ros2_physical`) | None | Starts `PhysicalRosWorkerThread`; subscribes only | `CONNECTING` → `DISARMED` / `MONITOR` (once `/velocity_gate/status` & `/esp32/status` arrive) | None (silent) |
| `DISARMED` / `MONITOR` | Operator clicks `MANUAL` directly | Rejected (`SafetyState != ARMED`) | None | `DISARMED` / `MONITOR` | None |
| `DISARMED` / `MONITOR` | Operator clicks `RE-ARM` | Connected, `!rc_override`, `esp32_connected`, no held keys/buttons | Calls `/velocity_gate/resume` (waits for `success=True`) | `ARMED` / `MONITOR` | None (still zero) |
| `ARMED` / `MONITOR` | Operator clicks `MANUAL` | `ARMED`, `!rc_override`, `esp32_connected`, gate `stopped==False`, `stale_sensors==[]`, no held keys | Calls `/velocity_gate/select_teleop` (waits for `success=True`) | `ARMED` / `MANUAL` (`CONTROL ENABLED`) | Starts **20 Hz** `(0.0, 0.0)` heartbeat |
| `ARMED` / `MANUAL` | Hold Shift + WASD/Arrows OR Hold UI Drive Button | `is_control_enabled == True` | Publishes ramped, clamped `(v, w)` at 20 Hz | `ARMED` / `MANUAL` (`DEADMAN HELD`) | 20 Hz clamped `(v, w)` |
| `ARMED` / `MANUAL` | Release deadman / release button / focus lost | Always active | Immediately clears inputs and publishes `(0.0, 0.0)` | `ARMED` / `MANUAL` (idle) | 20 Hz `(0.0, 0.0)` |
| `ARMED` / `MANUAL` | Operator clicks `MONITOR` | Always active | Publishes `(0.0, 0.0)`, calls `/velocity_gate/select_none` | `ARMED` / `MONITOR` | Zero then silent |
| **ANY** | Operator clicks `SOFTWARE STOP` or presses `Space`/`Esc` | Unconditional | Zeroes drive, publishes `/estop`, calls `/velocity_gate/stop` | `STOP_LATCHED` / `MONITOR` | Immediate `(0.0, 0.0)` then silent |
| **ANY** | `/esp32/status` reports `rc_override == true` | Unconditional | Zeroes drive, calls `/velocity_gate/select_none` | `RC_OVERRIDE` / `MONITOR` | Immediate `(0.0, 0.0)` then silent |
| `RC_OVERRIDE` / `MONITOR` | `/esp32/status` reports `rc_override == false` | Automatic transition to safe `DISARMED` | None (no auto-rearm!) | `DISARMED` / `MONITOR` | Silent |
| **ANY** | `/velocity_gate/status` or `/esp32/status` silent `> 1.0 s`, or `esp32_connected == false` | Unconditional | Zeroes local drive, drops `MANUAL` | `LINK_LOST` / `MONITOR` | Silent (Jetson 300 ms latch fires) |
| `LINK_LOST` / `MONITOR` | Telemetry resumes | Automatic transition to safe `DISARMED` | None (never auto-resumes!) | `DISARMED` / `MONITOR` | Silent (explicit `RE-ARM` + `MANUAL` required) |

---

## 5. Watchdog & Timeout Behavior

The architecture preserves a **strictly nested, non-duplicative timing hierarchy** where each layer protects the link directly upstream of it:

| Layer | Owner | Rate / Timeout | Scope & Failure Mode Protected | Action on Expiry |
|---|---|---|---|---|
| **L1 — GCS Deadman & Heartbeat** | `PhysicalManualController` (`movis_gcs`) | **20 Hz** (`50 ms`) TX while in `MANUAL`; **1.0 s** RX status timeout | Protects against stuck UI keys, focus loss, or Jetson/Wi-Fi telemetry drop | Immediate `(0.0, 0.0)` on release/focus-loss; `LINK_LOST` + `MONITOR` if `/velocity_gate/status` or `/esp32/status` stale `> 1.0 s`. |
| **L2 — Jetson Velocity Gate** | `velocity_gate.py` (`Caterpillar_2027_Final`) | **20 Hz** `/cmd_vel_safe` TX; **`0.30 s` (`300 ms`)** command timeout | Protects against GCS crash, Wi-Fi drop, or DDS stall | Immediately outputs `(0.0, 0.0)` on `/cmd_vel_safe`. In `manual_mode:=true`, if `active_source == 'teleop'` times out, revokes `active_source='none'` and latches `stopped='teleop_timeout'`. |
| **L3 — Jetson Serial Bridge** | `esp32_bridge.py` (`Caterpillar_2027_Final`) | **20 Hz** serial TX; **`0.50 s`** `/cmd_vel_safe` timeout; **`0.50 s`** ESP32 RX/ENC staleness check | Protects against `velocity_gate` crash or USB serial hang | Zeroes PWM and sends `STOP,<seq>` if `/cmd_vel_safe` is silent `> 0.50 s`; publishes `connected: false` / `enc_stale: true` on `/esp32/status` if ESP32 RX/ENC silent `> 0.50 s`. |
| **L4 — Hardware MCU Watchdog (Preserved Unchanged)** | `motor_controller_enc.ino` (ESP32-WROOM-32) | **`300 ms`** `HOST_DRIVE_TIMEOUT_MS`; **`300 ms`** `IBUS_TIMEOUT_MS` | Protects against Jetson freeze, `esp32_bridge` crash, or unplugged USB cable | Immediately calls `stopMotors()` (`PWM = 0`, `DIR = LOW` on all 4 Cytron MDD10A channels). |
| **L5 — Physical E-Stop (Independent)** | Hardware mushroom switch / power relay | Hardware electrical cut | Independent of all software, Jetson, and ESP32 | Physically cuts motor power bus. Software STOP never replaces or claims to replace L5. |

**Why there is NO duplicate watchdog:**
- GCS does **not** run a second Jetson watchdog node; it simply feeds the existing `velocity_gate` 300 ms timeout at 20 Hz and monitors incoming `/velocity_gate/status` and `/esp32/status` freshness (standard client liveness check).
- `esp32_bridge`'s 500 ms `/cmd_vel_safe` timeout (`> 300 ms` `velocity_gate` timeout) only fires if `velocity_gate` itself dies, and `motor_controller_enc.ino`'s 300 ms hardware watchdog only fires if `esp32_bridge`/Jetson/USB dies.

---

## 6. Sensor-Health Policy (Manual Mode vs. Autonomy)

| Mode | Required Sensors in `velocity_gate` (`require` param) | Rationale | Behavior When Sensor Goes Silent |
|---|---|---|---|
| **Phase 1 Manual Drive (`manual_mode:=true`, `start_rover.sh --manual`)** | **`['/odom_raw:0.5']`** (plus `/imu:0.5`, `/scan:0.6`, `/camera/camera_info:1.5` **only** if explicitly enabled via `manual_require_optional_sensors:=true` — **off by default** in Phase 1). | `/odom_raw` is published at 20 Hz by `esp32_bridge` directly from ESP32 `ENC` packets. Requiring `/odom_raw:0.5` proves both the ESP32 serial link and quadrature encoder stream are alive without blocking manual bench/floor bringup when LiDAR, RealSense, IMU, or EKF are disconnected. | `velocity_gate` holds `(0.0, 0.0)`, publishes `'/odom_raw'` on `/velocity_gate/hold` and `stale_sensors: ['/odom_raw']` on `/velocity_gate/status`. `esp32_bridge` sets `enc_stale: true` on `/esp32/status`. GCS displays `Encoders: STALE` and `GATE HOLD: /odom_raw` and blocks `MANUAL` entry until encoder feedback is fresh. |
| **Autonomous / Navigation (`manual_mode:=false`, unchanged)** | Full `bringup.REQUIRED_SENSORS`: `['/odom_raw:0.5', '/odometry/filtered:0.5', '/scan:0.6', '/imu:0.5', '/camera/camera_info:1.5']` | Preserves 100% of existing navigation-team safety requirements. | Identical to existing `final-implementation` behavior. |

**Stale Encoder Reporting in GCS:**
- `PhysicalRosWorkerThread` tracks the timestamp of `/wheel_ticks` and `/odom_raw` AND reads `enc_stale` / `enc_age_ms` from `/esp32/status`.
- If `/wheel_ticks` is unseen or older than `0.5 s` (or `enc_stale == true`), GCS updates `TelemetryStore.mark_encoders_unavailable()` / sets each wheel's `WheelFeedbackState.status = DataStatus.STALE`, updates `SensorHealthEntry("Encoders", status=STALE/UNAVAILABLE, detail=...)`, and surfaces the fault in `TelemetryPanel` and `SettingsDialog`. Commanded velocity/PWM and measured encoder ticks remain strictly separated.

---

## 7. RC Override Handling

1. **Hardware Priority (`motor_controller_enc.ino:499, 509, 585-588`):** Whenever FlySky iBUS frames are valid (`receiverValid == true`) and `CH5 > 1500`, the ESP32 unconditionally executes FlySky stick commands (`receiverLeft`, `receiverRight`) and ignores serial `DRIVE` and `STOP` frames.
2. **Bridge Publication (`esp32_bridge.py`):** On every 20 Hz `RC,<ch5>,<L>,<R>` serial line, `esp32_bridge` parses `ch5`, sets `rc_valid = (ch5 > 0)` and `rc_override = (ch5 > 1500)`, and publishes both in 10 Hz `/esp32/status` (with immediate publish on any `rc_override` edge transition so latency is `< 25 ms`, not waiting for the next 100 ms tick!).
3. **Jetson Gate Revocation (`velocity_gate.py`, when `manual_mode:=true`):** Subscribing to `/esp32/status`, the moment `rc_override` becomes `true`, `velocity_gate` immediately revokes `active_source = 'none'`, clears `_cmd = None`, sets `rc_override_blocked = true`, and outputs `(0.0, 0.0)` on `/cmd_vel_safe`. While `rc_override_blocked == true`, `~/select_teleop` and `~/resume` both return `success=False, message="Blocked: FlySky RC override active"`. This prevents a stale GCS command from lunging the rover when the RC operator later flips CH5 back `<= 1500`.
4. **GCS Lockout & Explicit Recovery (`PhysicalRosTransport` + `SafetyManager`):**
   - On `rc_override == true`: invokes `SafetyManager.on_rc_override_changed(True, ch5)` (`safety_manager.py:243-259`), transitioning GCS to `SafetyState.RC_OVERRIDE` + `ControlMode.MONITOR`, clearing all held drive inputs, stopping `/teleop/cmd_vel`, and displaying the prominent `RC OVERRIDE` badge.
   - On `rc_override == false`: invokes `SafetyManager.on_rc_override_changed(False, ch5)`, transitioning GCS to **`SafetyState.DISARMED` + `ControlMode.MONITOR`** (never auto-arming, never auto-selecting `MANUAL`). Operator must explicitly click `RE-ARM` and then `MANUAL` to regain GCS control.

---

## 8. STOP & Re-Arm Sequence

### 8.1 SOFTWARE STOP Sequence (Operator Click / `Space` / `Esc` / App Close)

1. Operator clicks `SOFTWARE STOP` or presses `Space` / `Esc` (handled globally by `MainWindow.eventFilter` even when another widget has focus).
2. `SafetyManager.trigger_software_stop(reason)` immediately:
   - Latches `SafetyState.STOP_LATCHED`, forces `ControlMode.MONITOR`, clears `_deadman_active`.
   - Calls registered stop hook `PhysicalManualController.force_zero()` → clears Shift, keyboard, and mouse held sets; stops 20 Hz heartbeat; enqueues immediate `(0.0, 0.0)` on `/teleop/cmd_vel`.
   - Calls `PhysicalRosTransport.send_stop(reason)` → worker thread **immediately** publishes `(0.0, 0.0)` on `/teleop/cmd_vel`, publishes `Empty()` on `/estop`, and invokes async `/velocity_gate/stop` (`Trigger`).
3. `velocity_gate` receives `/estop` and/or `/velocity_gate/stop`, sets `stopped = '/estop'` (or `'service'`), revokes `active_source = 'none'`, clears `_cmd = None`, and immediately calls `_tick()` to publish `(0.0, 0.0)` on `/cmd_vel_safe`.
4. `esp32_bridge` receives `(0.0, 0.0)` on `/cmd_vel_safe` and transmits `STOP,<seq>\n` to the ESP32.
5. `motor_controller_enc.ino` immediately zeroes `hostLeft/hostRight` and calls `stopMotors()` (`PWM = 0, DIR = LOW`).
6. If `/velocity_gate/stop` service does not acknowledge within `1.0 s`, GCS logs an error and displays `"STOP UNCONFIRMED — USE PHYSICAL E-STOP"` in the safety banner while keeping `STOP_LATCHED` locally.

### 8.2 Explicit Re-Arm & Manual Enable Sequence (Two-Step Intentional Action)

> **Never auto-rearm on startup, reconnect, power restoration, or RC override release.**

1. **Step 1 — Explicit `RE-ARM` (Stays in `MONITOR`, Zero Motion):**
   - Operator confirms area clear, physical E-stop released, all drive keys/buttons released, and clicks `RE-ARM`.
   - `SafetyManager.request_rearm(operator_confirmed=True)` checks: connected, `!power_rail_loss`, `!rc_override`, `!deadman_active`.
   - `PhysicalRosTransport.send_rearm()` checks `esp32_connected == true` and invokes `/velocity_gate/resume` asynchronously (non-blocking on Qt thread; UI shows `RE-ARMING...` until callback completes!).
   - `velocity_gate._resume()` rejects if `esp32_connected == false` or `rc_override == true`; otherwise clears `stopped = ''`, keeps `active_source = 'none'`, and returns `success=True`.
   - Only after `success=True` does GCS transition to `SafetyState.ARMED` + `ControlMode.MONITOR`. Rover remains stationary (`output == (0.0, 0.0)`).
2. **Step 2 — Explicit `MANUAL` Selection (Acquires Teleop Ownership):**
   - Operator clicks `MANUAL`.
   - `PhysicalManualController.request_manual_mode()` checks: `SafetyState.ARMED`, connected, `esp32_connected`, `!rc_override`, `gate.stopped == False`, `gate.stale_sensors == []`, and zero held drive inputs.
   - Calls `/velocity_gate/select_teleop` asynchronously.
   - Only after `success=True` and `/velocity_gate/status` confirms `active_source == 'teleop'` does GCS transition to `ControlMode.MANUAL` (`CONTROL ENABLED`) and start the 20 Hz `(0.0, 0.0)` heartbeat.
   - Motion still requires actively holding **Shift + WASD/Arrows** or holding a **UI Drive Button**.

---

## 9. Software-Only Test Cases & Acceptance Criteria

All tests below run **100% in software** (offline pytest + PTY fake-ESP32 ROS 2 loopback) with zero physical hardware, zero firmware flashing, and zero motor power.

### 9.1 Unit Tests (`movis_rover_gui/tests/test_physical_manual_phase1.py` & `Caterpillar_2027_Final/src/cac_sim/test/test_hardware_support.py`)

| Test ID | Target | Scenario | Pass / Acceptance Criteria |
|---|---|---|---|
| **T-U01** | GCS Config & Startup | Load `profile_physical_manual.yaml` with `mock` and `ros2_physical` | Starts `DISARMED` + `MONITOR`; `use_sim_time == False`; `allow_autonomous_mode == False`; `allow_actuator_commands == False`. |
| **T-U02** | Profile Isolation & Forbidden Topics | Load all 6 profiles (`physical`, `physical_manual`, `simulation`, `cac2026`, `cac2026_manual`, `cac2026_ops`) | `physical` rejects `ros2_physical` & `ros2_sim`; `physical_manual` rejects `ros2_sim`, `/cmd_vel`, `/cmd_vel_safe`, and `serial_port`; existing 108 GCS tests & 385 `cac_sim` tests pass with 0 regressions. |
| **T-U03** | Explicit Startup Sequence | Connect `PhysicalRosTransport` (fake backend); attempt drive & `MANUAL` before `RE-ARM` | Drive rejected; `MANUAL` rejected before `RE-ARM`; `select_teleop` not called on connect; `RE-ARM` moves only to `ARMED/MONITOR`; `MANUAL` enabled only after `select_teleop` ack. |
| **T-U04** | Deadman, Release & Focus Loss | In `MANUAL`: press W without Shift; hold Shift+W; release Shift; hold UI button then release; hold Shift+W then `on_focus_lost()` | W without Shift outputs `(0.0, 0.0)`; Shift+W outputs clamped `(v, 0.0)`; release and focus-loss immediately emit `(0.0, 0.0)` and clear held directions. |
| **T-U05** | Reconnect & Link-Loss Invariant | Drop status telemetry `> 1.0 s`, then restore | Drops to `LINK_LOST` + `MONITOR`, zeroes output; on restore transitions to `DISARMED` + `MONITOR` (never `ARMED` or `MANUAL`), emits zero motion. |
| **T-U06** | STOP Priority & Latch | Hold Shift+W, trigger `SOFTWARE STOP`, attempt drive & `MANUAL`, then `RE-ARM` | Immediate `(0.0, 0.0)` + `/estop` + `/velocity_gate/stop`; drive & `MANUAL` blocked while `STOP_LATCHED`; `RE-ARM` calls `/velocity_gate/resume` and lands in `ARMED/MONITOR`. |
| **T-U07** | RC Override Handling | Inject `/esp32/status` `rc_override=true, ch5=1900`, attempt drive & `RE-ARM`, then clear `rc_override=false, ch5=1000` | Immediately enters `RC_OVERRIDE` + `MONITOR`, sends `(0.0, 0.0)` + `select_none`; `RE-ARM` rejected while active; on clear enters `DISARMED` + `MONITOR` (explicit `RE-ARM` + `MANUAL` required). |
| **T-U08** | Stale Encoder Codec & UI Health | Feed `/wheel_ticks` & `/esp32/status` `enc_stale=false`, then `enc_stale=true` / silence `> 0.5 s` | Measured ticks/RPM displayed when live; transitions cleanly to `STALE` with explicit detail string when stale; never conflated with commanded PWM. |
| **T-U09** | Zero Actuators & Zero Autonomy | Attempt `arm.command_actuator(...)`, `arm.command_neutral_or_home()`, and `mode_manager.request_mode(AUTONOMOUS)` | All return `(False, ...)`; `PhysicalRosWorkerThread` creates zero actuator/mission publishers or service clients. |
| **T-U10** | `velocity_gate` Arbitration (`cac_sim`) | Unit test `Gate` in default `auto` mode AND `manual_mode=True` | In `auto`: existing behavior unchanged. In `manual`: starts `stopped='manual_startup'`, `active_source='none'`; ignores `/cmd_vel` in `teleop`; ignores `/teleop/cmd_vel` in `none`; `stop()` revokes `teleop`; `teleop` silence `> 0.30 s` latches `stopped='teleop_timeout'` and revokes `teleop`. |
| **T-U11** | `esp32_bridge` Status & RC Parsing (`cac_sim`) | Unit test `parse_rc_line` and `build_status_dict` | Accurately distinguishes `RC,0,0,0` (RC off, `rc_override=False`), `RC,1000,0,0` (RC host mode), `RC,1900,100,100` (`rc_override=True`), and `enc_stale` when `enc_age > 0.5 s`. |

### 9.2 Software-Only Integration & Fault-Injection Tests (PTY Fake-ESP32 + Live ROS 2 Graph)

Run `velocity_gate` (`manual_mode:=true start_stopped:=true`) + `esp32_bridge` connected to a Python `pty.openpty()` simulated ESP32 implementing `motor_controller_enc.ino` (20 Hz `ENC` + `RC`, 300 ms watchdog) + MOVIS GCS `PhysicalRosTransport` headless:

| Test ID | Scenario | Fault / Input Injected | Pass / Acceptance Criteria |
|---|---|---|---|
| **T-I01** | Cold Startup Verification | Start stack + connect GCS | Fake ESP32 receives `HELLO,1`, `ZERO_ENC`, `STOP,0`; zero `DRIVE` frames sent; `velocity_gate` reports `stopped=true, active_source='none'`; GCS stays `DISARMED/MONITOR`. |
| **T-I02** | Controlled Manual Drive Loop | `RE-ARM` → `MANUAL` → hold Forward (`0.15 m/s`) 1.0 s → release → hold Left (`0.30 rad/s`) 0.5 s → `MONITOR` | Fake ESP32 receives 20 Hz `DRIVE,seq,L,R` within `max_pwm`, updates simulated encoder counts → `/odom_raw` & `/wheel_ticks` advance in GCS; release sends `STOP,<seq>` within `<= 100 ms`. |
| **T-I03** | Non-Finite & Overspeed Clamping | Inject `v=5.0`, `w=-9.0`, and `NaN` on `/teleop/cmd_vel` | `velocity_gate` clamps to `0.30 m/s` / `-0.60 rad/s` and converts `NaN` to `(0.0, 0.0)`. |
| **T-I04** | Mid-Motion SOFTWARE STOP | Hold Forward, trigger GCS `SOFTWARE STOP` | Fake ESP32 receives `STOP,<seq>` within `<= 100 ms`; `velocity_gate` latches `stopped=true, active_source='none'`; subsequent `/teleop/cmd_vel` produces zero `DRIVE` frames until explicit `RE-ARM` + `MANUAL`. |
| **T-I05** | ROS Graph Audit | Inspect `ros2 node info` / `ros2 topic info` during active session | GCS publishes **only** `/teleop/cmd_vel` and `/estop`; sole publisher to `/cmd_vel_safe` is `velocity_gate`; zero `/cmd_vel`, actuator, or mission publishers exist. |
| **T-F01** | GCS Silence / Wi-Fi Drop Fault | Freeze GCS `/teleop/cmd_vel` publisher mid-motion | Within `<= 350 ms`, `velocity_gate` outputs `(0.0, 0.0)`, revokes `active_source='none'`, latches `stopped='teleop_timeout'`, and fake ESP32 receives `STOP`. Resuming `/teleop/cmd_vel` without `RE-ARM` + `MANUAL` causes **zero** motion. |
| **T-F02** | GCS Kill & Reconnect Fault | Terminate GCS worker mid-motion, then reconnect a fresh `PhysicalRosTransport` | Rover stops within `<= 350 ms`; reconnected GCS enters `DISARMED/MONITOR`; zero `DRIVE` frames after reconnect. |
| **T-F03** | Bridge / Serial Hang Fault (MCU Watchdog) | Pause `esp32_bridge` TX mid-motion | Fake ESP32's 300 ms `HOST_DRIVE_TIMEOUT_MS` trips and zeroes motor outputs; closing PTY causes `esp32_bridge` to publish `/esp32/status` `connected=false`. |
| **T-F04** | Competing `/cmd_vel` Publisher Fault | Publish non-zero Twist on `/cmd_vel` while `active_source=='teleop'` (and while `'none'`) | `velocity_gate` completely ignores `/cmd_vel`; zero interference on `/cmd_vel_safe`. |
| **T-F05** | FlySky RC Override Fault | Fake ESP32 emits `RC,1900,80,80` mid-drive, then returns `RC,1000,0,0` after 1 s | `velocity_gate` immediately revokes `teleop` and zeroes `/cmd_vel_safe`; GCS transitions to `RC_OVERRIDE/MONITOR`; when `RC,1000,0,0` returns, **zero** motion occurs until explicit `RE-ARM` + `MANUAL`. |
| **T-F06** | Stale Encoder Dropout Fault | Fake ESP32 stops sending `ENC,...` while continuing `RC,...` | Within `<= 600 ms`, `esp32_bridge` sets `enc_stale=true`, `velocity_gate` holds `/cmd_vel_safe=(0.0, 0.0)` with `stale_sensors=['/odom_raw']`, and GCS displays `Encoders: STALE`. |

---

## 10. Migration & Rollback Strategy

### 10.1 Safe Phased Migration
1. **Isolated Feature Branches:**
   - In `/home/lenovo/movis_rover_gui`: create branch `feat/physical-manual-phase1` from a verified clean checkpoint tag (e.g., `checkpoint-pre-physical-phase1`).
   - In `/home/lenovo/Caterpillar_2027_Final`: create branch `feat/manual-teleop-gate` from `final-implementation` (`34f7816`) so the navigation team's `final-implementation` branch is never disrupted until reviewed and merged.
2. **Additive, Backward-Compatible Defaults:**
   - All new `velocity_gate` parameters default to existing behavior (`manual_mode:=false`, `start_stopped:=false`, `initial_source:='auto'`). Existing launch files and tests continue working identically with zero flag changes.
   - `profile_physical_manual.yaml` is strictly opt-in (`--profile physical_manual --transport ros2_physical`). Default GCS launch remains `--profile physical --transport mock`.
3. **Verification Gate Before Merge:**
   - Full `pytest` pass in `movis_rover_gui` (all 108 existing tests + all new `T-U01..T-U09`).
   - Full `pytest` pass in `Caterpillar_2027_Final` (all 385 existing tests + `T-U10..T-U11` + `T-I01..T-I05` + `T-F01..T-F06`).
   - Only after software-only sign-off and resolution of Hardware Blockers `H-1`..`H-5` from [CROSS_REPOSITORY_INTEGRATION_AUDIT.md](./CROSS_REPOSITORY_INTEGRATION_AUDIT.md) does Stage 2 (bench without motor power) begin.

### 10.2 Instant Rollback Plan
- **MOVIS GCS rollback:** Switching back to `--profile physical --transport mock` (or `git checkout checkpoint-pre-physical-phase1`) immediately removes all Phase 1 physical ROS code with zero impact on `simulation`, `cac2026`, `cac2026_manual`, or `cac2026_ops`.
- **`Caterpillar_2027_Final` rollback:** Launching `deploy/start_rover.sh` without `--manual` (or reverting `feat/manual-teleop-gate` back to `34f7816`) restores the exact prior navigation/autonomy behavior with zero schema or firmware changes to unwind.
- **Firmware rollback:** Not required — Phase 1 makes zero firmware changes.
