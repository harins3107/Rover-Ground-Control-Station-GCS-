# Phase 1 GCS Integration Report — Physical Manual Control

- **Date:** 2026-12-10
- **Repository:** `/home/lenovo/movis_rover_gui`
- **Baseline Branch / Commit:** `master` @ `4ba81bc` (preserving all existing Phase 5 uncommitted working-tree changes)
- **Implementation Branch:** `feat/physical-manual-phase1` (uncommitted working tree for review; zero commits/pushes made)
- **Hardware Stack Paired With:** `/home/lenovo/Caterpillar_2027_Final` (`feat/manual-teleop-gate`)
- **Embedded Reference Repository:** `/home/lenovo/Caterpillar_2027_Embedded-Codes` (`Embedded-Codes` @ `6bf9085`) — **UNTOUCHED**
- **Validation Scope:** **Software-only (unit tests, headless Qt UI checks, and full end-to-end ROS 2 + PTY fake-ESP32 integration).** Passing software tests do **NOT** authorize physical hardware operation, firmware flashing, or motor energization.

---

## 1. Architecture Implemented

MOVIS GCS integrates with the physical rover strictly through **opt-in ROS 2 Jazzy DDS** to the Jetson's existing `velocity_gate` → `esp32_bridge` chain — with **zero** `pyserial`, **zero** direct serial ports, **zero** dependency on `/home/lenovo/cac_sim_jazzy`, **zero** actuator publishers, and **zero** autonomous navigation or mission clients:

```text
MOVIS GCS (--profile physical_manual --transport ros2_physical)
  [MainWindow | TopStatusBar | DrivePanel | TelemetryPanel | VisionPanel | SettingsDialog]
       |  Shift+WASD/Arrows or Hold Drive Buttons | Space/Esc SOFTWARE STOP | Explicit RE-ARM
       v
  [SafetyManager] <---> [PhysicalManualController] (pure Python, zero cac_sim_jazzy imports)
       |
       v
  [PhysicalRosTransport] ---> [PhysicalRosWorkerThread (QThread, off Qt main thread)]
       |  PUB ONLY: /teleop/cmd_vel (20 Hz), /estop (Empty)
       |  SRV ONLY: /velocity_gate/{stop, resume, select_teleop, select_none} (async Trigger)
       |  SUB     : /velocity_gate/{status, hold}, /esp32/status, /odom_raw, /wheel_ticks,
       |            [optional: /odometry/filtered, /imu, /scan, /camera/image]
       v  (ROS 2 DDS)
Jetson: velocity_gate (manual_mode:=true) -> /cmd_vel_safe -> esp32_bridge -> ESP32 (300 ms WD)
```

### Strict Repository & Profile Isolation Verified
- `config/profile_physical.yaml` was **not modified** and remains strictly locked to `allowed_transports: ["mock"]`.
- `config/profile_sim.yaml`, `config/profile_cac2026.yaml`, `config/profile_cac2026_manual.yaml`, `config/profile_cac2026_ops.yaml`, `RosTransport`, `RosWorkerThread`, and `CacManualController` were **not modified**.
- `PhysicalRosTransport` and `PhysicalRosWorkerThread` are isolated modules restricted exclusively to `profile_name == "physical_manual"`.

---

## 2. Exact Files Changed (Phase 1C & 1D)

| File | Status | Summary of Changes |
|---|---|---|
| `config/profile_physical_manual.yaml` | **New** | Opt-in physical manual profile (`transport_mode: "mock"` default, `allowed_transports: ["mock", "ros2_physical"]`, `use_sim_time: false`, `drive_cmd_topic: "/teleop/cmd_vel"`, `forbidden_drive_topics` blocking `/cmd_vel` & `/cmd_vel_safe`, `allow_autonomous_mode: false`, `allow_actuator_commands: false`, configurable `encoder_freshness_sec: 0.5`). |
| `movis_gcs/core/config_schema.py` | Modified | Added frozen `RosPhysicalConfig` dataclass and `GcsConfig.ros_physical` field. |
| `movis_gcs/core/config_loader.py` | Modified | Registered `"physical_manual"` in `PROFILE_FILES`; enforced `physical` strictly `("mock",)`, `physical_manual` strictly `("mock", "ros2_physical")`, `use_sim_time == False`, forbidden drive topics, zero `serial_port`, and Phase 1 disabled autonomy/actuators. |
| `movis_gcs/comms/ros_codecs.py` | Modified | Added `PHYSICAL_MANUAL_QOS_SPECS`, `parse_esp32_status_json`, `parse_velocity_gate_status_json`, and `parse_wheel_ticks_feedback` (strict commanded vs. measured separation). |
| `movis_gcs/controllers/physical_manual_controller.py` | **New** | Self-contained, thread-safe manual controller enforcing `DISARMED/MONITOR` startup, explicit `RE-ARM` → `MANUAL` confirmation, Shift/mouse deadman, 20 Hz heartbeat, focus-loss/release zeroing, STOP latch sync, RC override lockout, and status timeout (`LINK LOST`). |
| `movis_gcs/comms/physical_ros_worker.py` | **New** | Dedicated `QThread` ROS 2 worker publishing ONLY `/teleop/cmd_vel` and `/estop`, calling async `velocity_gate` services, decoding camera frames off-thread in a bounded drop-oldest worker, and updating `TelemetryStore` with `DataStatus.LIVE` / `STALE` / `UNAVAILABLE`. |
| `movis_gcs/comms/physical_ros_transport.py` | **New** | Thin `RosTransportContract` implementation for `physical_manual` only; blocks all actuator commands and autonomous mode; enforces `validate_ros_drive_topic`. |
| `movis_gcs/ui/main_window.py` | Modified | Wired `PhysicalRosTransport` & `PhysicalManualController` into `_build_backend()`, `_on_rearm()`, `_on_mode_requested()`, `_on_direction_held()`, `_refresh_fast()`, and keyboard/Shift/mouse/focus-loss `eventFilter`. |
| `movis_gcs/ui/components/top_status_bar.py` | Modified | Added `"Physical Manual (ROS 2)"` profile selector item, `ROS 2 · PHYSICAL LIVE` connection badge, and explicit visual tones for `DISARMED`, `CONTROL ENABLED`, `STOP LATCHED`, `RC OVERRIDE`, `SENSOR HOLD`, and `LINK LOST`. |
| `movis_gcs/ui/widgets/settings_dialog.py` | Modified | Enabled `"ROS 2 Physical Live"` toggle strictly on `physical_manual` while keeping `"physical"` locked to offline mock. |
| `main.py` | Modified | Added `physical_manual` to `--profile` choices and `ros2_physical` to `--transport` choices. |
| `tests/test_physical_manual_phase1.py` | **New** | Unit, static-isolation, safety-invariant, headless Qt UI, and isolated-subprocess E2E test suite. |
| `tests/_physical_e2e_runner.py` | **New** | Isolated subprocess harness running real MOVIS GCS ↔ ROS 2 ↔ real `velocity_gate` ↔ real `esp32_bridge` ↔ PTY fake `motor_controller_enc.ino` (keeping `rclpy` out of offline pytest `sys.modules`). |
| `docs/physical_integration/PHASE1_GCS_INTEGRATION_REPORT.md` | **New** | This completion report. |

---

## 3. ROS 2 Topics, Services & QoS Contract

| Direction | Endpoint | ROS 2 Type | QoS | Notes |
|---|---|---|---|---|
| **GCS → Jetson** | `/teleop/cmd_vel` | `geometry_msgs/msg/Twist` | Reliable / Volatile / 10 | Only drive topic published; 20 Hz while in `MANUAL`, immediate `(0, 0)` on release/focus-loss/STOP |
| **GCS → Jetson** | `/estop` | `std_msgs/msg/Empty` | Reliable / Volatile / 10 | Published alongside `/velocity_gate/stop` on SOFTWARE STOP and app close |
| **GCS ↔ Jetson** | `/velocity_gate/{stop,resume,select_teleop,select_none}` | `std_srvs/srv/Trigger` | Services Default | Non-blocking async calls inside `PhysicalRosWorkerThread` (never blocks Qt main thread) |
| **Jetson → GCS** | `/velocity_gate/status`, `/velocity_gate/hold`, `/esp32/status` | `std_msgs/msg/String` | Reliable / Volatile / 10 | 10 Hz / 20 Hz authoritative gate, link, encoder freshness, and RC override status |
| **Jetson → GCS** | `/odom_raw`, `/wheel_ticks` | `nav_msgs/msg/Odometry`, `std_msgs/msg/Int32MultiArray` | Best Effort / Volatile / 10 | Mandatory live wheel feedback & odometry |
| **Jetson → GCS** | `/odometry/filtered`, `/imu`, `/scan`, `/camera/image` | Standard ROS 2 sensor msgs | Reliable (EKF) / Best Effort (sensors) | Optional read-only display when those Jetson drivers are running |

**Forbidden Topics Rejected at Config Load & Transport Init:** `/cmd_vel`, `/cmd_vel_safe`, `/cmd_vel_smoothed`, `/cmd_vel_muxed`, `/arbiter/cmd_vel`, `/arbiter/arm_cmd`.

---

## 4. Safety State Machine, STOP/Re-Arm, RC Override & Freshness

- **Startup & Mode Ownership:** Always initializes in `DISARMED` + `MONITOR`. Clicking `MANUAL` before `RE-ARM` is rejected. `RE-ARM` calls `/velocity_gate/resume` asynchronously and only transitions to `ARMED` + `MONITOR` (zero velocity) after Jetson confirmation. `MANUAL` calls `/velocity_gate/select_teleop` and only enables deadman driving (`CONTROL ENABLED`) after confirmation.
- **Deadman & Focus Loss:** Keyboard requires holding `Shift` + `WASD`/Arrows (`W` without `Shift` produces zero output); UI drive buttons act as hold-to-drive with global `MouseButtonRelease` zeroing. `ApplicationDeactivate` / `WindowDeactivate` triggers `on_focus_lost()`, emitting immediate `(0.0, 0.0)`.
- **STOP Priority & Latch:** `SOFTWARE STOP` button or `Space`/`Esc` immediately zeroes drive, publishes `/estop`, calls `/velocity_gate/stop`, and latches `STOP LATCHED` + `MONITOR` until explicit `RE-ARM`.
- **RC Override & Link Loss:** `/esp32/status` `rc_override=true` immediately transitions GCS to `RC OVERRIDE` + `MONITOR`, sends zero + `select_none`, and blocks `RE-ARM` until `rc_override=false`, after which GCS lands in `DISARMED` + `MONITOR` (never auto-restoring `MANUAL`). Missing `/velocity_gate/status` or `/esp32/status` `> 1.0 s` or `esp32_connected=false` transitions GCS to `LINK LOST` + `MONITOR`; link recovery restores connectivity while preserving any `STOP LATCHED` / `DISARMED` state (verified in E2E after ESP32 restart).
- **Watchdog Preservation:** GCS feeds `velocity_gate`'s 300 ms timeout at 20 Hz while in `MANUAL`; Jetson `esp32_bridge` (500 ms `/cmd_vel_safe` timeout) and ESP32 `motor_controller_enc.ino` (independent 300 ms `HOST_DRIVE_TIMEOUT_MS`) remain completely intact.
- **Telemetry & Freshness Policy:** `encoder_freshness_sec` defaults to `0.5 s` in `config/profile_physical_manual.yaml` and is configurable. **This `0.5 s` threshold is an initial software policy, NOT a validated physical hardware limit.** Stale encoder telemetry updates `TelemetryStore` to `DataStatus.STALE` on `Encoders` and wheel feedback, displays `SENSOR HOLD`, and blocks `MANUAL` entry.

---

## 5. Test Commands & Complete Results (All 15 Required Scenarios Verified)

### Test Command
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/Caterpillar_2027_Final/install/setup.bash
cd /home/lenovo/movis_rover_gui
QT_QPA_PLATFORM=offscreen .venv/bin/pytest tests/ -rs
```

### Results Summary
- **Phase 1D Suite (`tests/test_physical_manual_phase1.py`):** **`7 passed`** (including full E2E subprocess `tests/_physical_e2e_runner.py` confirming `PHASE1_E2E_OK` and verifying `"rclpy" not in sys.modules` for offline tests).
- **Full MOVIS GCS Regression Suite (`tests/` — all 14 test files):** **`75 passed in 5.99s` (0 failed, 0 skipped)**.
- **Full Jetson Hardware Stack Regression Suite (`/home/lenovo/Caterpillar_2027_Final/src/cac_sim/test`):** **`353 passed in 92.75s` (0 failed, 0 skipped)**.

### Coverage of the 15 Mandatory Phase 1D Scenarios

| # | Required Scenario | Verified In | Status |
|---|---|---|---|
| 1 | Normal manual command flow | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py`, `test_manual_drive_loopback.py` | **PASS** |
| 2 | Startup `MONITOR` / `DISARMED` | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py`, `test_manual_drive_loopback.py` | **PASS** |
| 3 | Explicit re-arm and manual selection | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py`, `test_manual_drive_loopback.py` | **PASS** |
| 4 | Deadman release | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py` | **PASS** |
| 5 | Focus loss | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py` | **PASS** |
| 6 | STOP during driving | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py`, `test_manual_drive_loopback.py` | **PASS** |
| 7 | Teleop timeout | `test_hardware_support.py`, `test_manual_drive_loopback.py`, `test_physical_manual_phase1.py` | **PASS** |
| 8 | Serial disconnect | `test_hardware_support.py`, `test_manual_drive_loopback.py` | **PASS** |
| 9 | ESP32 restart | `test_hardware_support.py`, `test_manual_drive_loopback.py`, `_physical_e2e_runner.py` | **PASS** |
| 10 | Jetson process failure | `test_manual_drive_loopback.py` (kills `esp32_bridge` mid-drive; verifies MCU 300 ms watchdog & gate latch) | **PASS** |
| 11 | RC override activation and release | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py`, `test_manual_drive_loopback.py` | **PASS** |
| 12 | Stale encoder feedback | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py`, `test_manual_drive_loopback.py` | **PASS** |
| 13 | Reconnection after STOP | `test_physical_manual_phase1.py`, `_physical_e2e_runner.py` | **PASS** |
| 14 | Re-arm after communication recovery | `_physical_e2e_runner.py`, `test_manual_drive_loopback.py` | **PASS** |
| 15 | Prevention of automatic motion recovery | Verified across STOP, timeout, RC release, restart, disconnect, and reconnect in all E2E & unit tests | **PASS** |

---

## 6. Known Limitations & Remaining Hardware Blockers

- **Software-only validation:** No physical rover, Jetson hardware, real ESP32, or real motors were tested.
- **Unresolved hardware blockers (separate authorization required after hardware-team confirmation):**
  - GPIO 12 (`RL DIR`) and GPIO 5 (`FL PWM`) boot-strapping behavior.
  - OE-775 encoder signal voltage (`<= 3.3 V`) and external pull-ups on GPIOs `34, 35, 36, 39`.
  - Physical E-stop relay verification (cuts motor & servo power independently of Jetson/ESP32).
  - USB isolator and ground-loop audit (Jetson 40-pin GND vs common bus GND).
  - Motor polarity (`MOTOR_INVERT[4]`) and FR pin assignment verification on blocks.
  - Physical wheel diameter and track width measurement (`null` in `profile_physical_manual.yaml` until measured).
  - Physical IMU model & mounting confirmation (BNO085 vs LSM6DSO) and mechanism controller architecture (strictly disabled in Phase 1).
- **Power monitoring:** Battery voltage/current and auxiliary E-stop contact remain honestly `UNAVAILABLE` until calibrated hardware telemetry exists.

---

## 7. Git Branch, Diff Summary & Rollback Instructions

- **Branch:** `feat/physical-manual-phase1` (branched from `master` @ `4ba81bc`, preserving all pre-existing Phase 5 uncommitted changes; zero commits/pushes performed).
- **Phase 1C/1D additions:** 6 new code/config/test files (`config/profile_physical_manual.yaml`, `physical_manual_controller.py`, `physical_ros_worker.py`, `physical_ros_transport.py`, `test_physical_manual_phase1.py`, `_physical_e2e_runner.py`) + targeted edits to 7 files (`main.py`, `config_schema.py`, `config_loader.py`, `ros_codecs.py`, `main_window.py`, `top_status_bar.py`, `settings_dialog.py`) + this report.
- **Rollback Instructions:**
  - Runtime rollback: launch MOVIS GCS with default `--profile physical --transport mock` (or any simulation/CAC profile), which executes completely isolated code paths untouched by Phase 1.
  - Repository rollback (when desired by operator): revert the Phase 1C/1D edits on `feat/physical-manual-phase1` or delete the new files and switch back to `master` without affecting any prior Phase 5 or simulation/CAC work.
