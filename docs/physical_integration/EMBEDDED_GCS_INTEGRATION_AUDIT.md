# MOVIS Physical Rover — Embedded Firmware & GCS Integration Audit

**Audit Date:** 2026-12-10  
**Audit Mode:** Strictly Read-Only Code & Architecture Audit (No firmware flashed, no hardware powered, no serial/ROS motion commands issued, no source code modified)  
**Repositories Inspected:**
- Embedded Firmware: `/home/lenovo/Caterpillar_2027_Embedded-Codes` (branch `Embedded-Codes`, HEAD `6bf9085`)
- MOVIS GCS: `/home/lenovo/movis_rover_gui`
- Reference Context: `/home/lenovo/movis_rover_gui/docs/combined_validation_campaign/PHYSICAL_ROVER_READINESS.md`

---

## 1. Executive Summary

An exhaustive line-by-line audit of the team's embedded repository (`/home/lenovo/Caterpillar_2027_Embedded-Codes`) and the MOVIS Ground Control Station (`/home/lenovo/movis_rover_gui`) confirms that **basic 4WD motor control, USB serial framing, and experimental 4-wheel quadrature encoder reading exist in source**, but **the embedded codebase is currently split across three incompatible ESP32 firmware variants, has active protocol mismatches against its own Jetson scripts, lacks a unified ROS 2 hardware bridge/arbiter, and has multiple unresolved hardware safety blockers**.

### Key Audit Verdicts

| Area | Status | Summary Finding |
|---|---|---|
| **ESP32 Motor Control** | **Implemented (Fragmented)** | All 4 sketches drive 4× motors via Cytron MDD10A (PWM + DIR, 20 kHz, 8-bit LEDC) on identical GPIOs (`PWM: 5,4,18,21`, `DIR: 17,16,12,22`), with `MOTOR_INVERT` all `false` (uncalibrated). |
| **Firmware Consolidation** | **Diverged (3 Variants)** | No single firmware combines Jetson `STATE` telemetry, FlySky RC override (if fitted), and 4× quadrature encoders. |
| **Jetson ↔ ESP32 Protocol Agreement** | **MISMATCHED** | `rover_keyboard_bridge.py` requires `STATE,left,right,mech` (only in `Rover_Serial_Controller.ino`, v2) and stalls in `NO_TELEMETRY` on `Motor_controller.ino` / `motor_controller_enc.ino` (v1). `esp32_rover_bridge.py` requires `ENC,...` (only in `motor_controller_enc.ino`) and has severe watchdog/PWM safety bugs. |
| **Encoder Feedback** | **Experimental Only** | Absent from main `Motor_controller.ino` and `Rover_Serial_Controller.ino`. Present in `to_test_encoders/motor_controller_enc.ino` (4× ISR quadrature decoding) and `esp32_rover_bridge.py` (`/odom`, `/wheel_ticks`, TF). Not consumed by MOVIS GCS yet. |
| **IMU Integration** | **Bench Scripts Only + Rule Risk** | `Rover_Jetson/read_imu.py` and `plot_imu.py` read a **BNO085** over I2C with magnetometer + 9-DOF rotation vector enabled. This conflicts with `profile_physical.yaml` (which cites **LSM6DSO**) and violates the CAC **no-compass / 6-DOF** rule unless switched to `BNO_REPORT_GAME_ROTATION_VECTOR` without magnetometer. |
| **Actuators / Servos** | **Unimplemented & Mismatched** | Zero servo code exists in any ESP32 sketch (`MECHANISM_ACTIONS_ENABLED = false` stubs only). GCS `profile_physical.yaml` assumes `physical_2servo` open-loop RC servos; CAC sim uses a 3-DOF closed-loop loader. |
| **GCS Physical Architecture** | **Offline-Locked, Ready to Extend** | `profile_physical.yaml` is intentionally locked to `MockTransport`. `SafetyManager`, `DriveController`, `CacManualController`, `TelemetryStore`, and UI panels are cleanly structured and largely reusable once a Jetson ROS 2 hardware bridge + arbiter is built. |
| **Hardware Safety Readiness** | **BLOCKED (Critical Gaps)** | ESP32 boot-strapping pins (`GPIO 12` RL DIR and `GPIO 5` FL PWM), unverified OE-775 encoder logic voltage (3.3 V vs 5 V), unverified ADS1115/I2C voltage, missing power/E-stop feedback node, 1.2 s stale command latch in `esp32_rover_bridge.py`, and missing reversal dead-time must be resolved before energizing motors. |

**Recommended Architecture:** **Option A — GCS → ROS 2 Jazzy (DDS) → Jetson Control Arbiter & Hardened ESP32 Hardware Bridge → USB Serial → Unified ESP32 Firmware v2 → Cytron MDD10A**, preserving strict isolation from all simulation/CAC profiles and never introducing a direct serial port or competing `/cmd_vel` publisher in the GCS.

---

## 2. Repository File Inventory

### 2.1 Embedded Repository (`/home/lenovo/Caterpillar_2027_Embedded-Codes`)

Every file in the repository (13 non-`.git` files total) was inspected in full:

| File Path | Lines | Target | Classification | Summary |
|---|---:|---|---|---|
| `README.md` | 1 | Docs | Empty | Blank file (no repository overview or build instructions). |
| `.vscode/settings.json` | 3 | IDE | Local config | Hardcodes Windows path `C:/Users/dutta/projects/Caterpillar_2027/ros2_ws/src/slam`. |
| `Rover_Esp32/Motor_controller.ino` | 1,193 | ESP32-WROOM-32 | Main (v1, RC-gated) | 4-motor Cytron MDD10A controller, FlySky FS-iA10B iBUS RX (GPIO 13), mandatory RC failsafe even for host drive, USB serial v1 (`HELLO_ACK,1,ESP32_ROVER,1`), `RC` telemetry @ 20 Hz, disabled `EXCAVATE`/`DUMP` hooks, no encoders, no IMU. |
| `Rover_Esp32/to_test_encoders/README.md` | 145 | Docs | Experimental | Bench/floor test guide for 4× OE-775 encoders, `esp32_rover_bridge.py`, and 2D SLAM with RPLIDAR + `slam_toolbox`. |
| `Rover_Esp32/to_test_encoders/motor_controller_enc.ino` | 635 | ESP32-WROOM-32 | Experimental | Extends `Motor_controller.ino` with 4× ISR quadrature decoding, `ZERO_ENC`, `ENC,...` + `RC,...` @ 20 Hz. Allows host drive without RC receiver while retaining `CH5 > 1500` override. |
| `Rover_Esp32/to_test_encoders/esp32_rover_bridge.py` | 363 | Jetson / Laptop | Experimental | Standalone ROS 2 node (`esp32_rover_bridge`) bridging `/cmd_vel` → `DRIVE`/`STOP` and `ENC,...` → `/odom`, `/wheel_ticks`, `odom -> base_link` TF. |
| `Rover_Esp32/to_test_encoders/rover_2d_slam.launch.py` | 79 | Jetson / Laptop | Experimental | Launches `esp32_rover_bridge.py`, `base_link -> lidar_link` static TF, and external `slam` package launches (`lidar.launch.py`, `slam_toolbox.launch.py`). |
| `Rover_Jetson/README.md` | 118 | Docs | Main (Jetson-only) | Guide for `Motor_test.ino`, `Rover_Serial_Controller.ino`, and `rover_keyboard_bridge.py`. Explicitly states: *"There's no RC transmitter: the physical E-stop is the emergency stop."* |
| `Rover_Jetson/Motor_test/Motor_test.ino` | 442 | ESP32-WROOM-32 | Bench Tool | Interactive single-char Serial Monitor motor test (115200 baud, 5 s manual timeout, 200 ms reverse dead-time pause, automatic per-wheel test sequence). |
| `Rover_Jetson/Rover_Serial_Controller/Rover_Serial_Controller.ino` | 496 | ESP32-WROOM-32 | Main (v2, Jetson-only) | Jetson-serial-only controller (no iBUS, no encoders, no IMU). Protocol v2 (`HELLO_ACK,1,ESP32_ROVER,2`), `STATE,left,right,mech` @ 10 Hz, `[SAFETY] HOST_TIMEOUT` once after 300 ms. |
| `Rover_Jetson/rover_keyboard_bridge.py` | 468 | Jetson | Bench Tool | Curses keyboard teleop bridge for `Rover_Serial_Controller.ino` (latched keys, 20 Hz `DRIVE`, 600 PWM/s ramp, requires `STATE,...` telemetry). |
| `Rover_Jetson/read_imu.py` | 44 | Jetson | Bench Tool | Standalone Blinka/CircuitPython BNO085 I2C reader printing accel, gyro, mag, quaternion at 10 Hz. |
| `Rover_Jetson/plot_imu.py` | 201 | Jetson | Bench Tool | Standalone matplotlib live plotter for BNO085 I2C accel, gyro, mag, quaternion at 10 Hz. |

### 2.2 MOVIS GCS Files Audited (`/home/lenovo/movis_rover_gui`)

| File Path | Role in Physical Architecture Audit |
|---|---|
| `config/default.yaml` | Shared safety defaults (`drive_watchdog_ms: 300`, `telemetry_stale_sec: 1.5`, `protected_bridge_topics`). |
| `config/profile_physical.yaml` | Offline-locked physical rover profile (`transport_mode: "mock"`, `physical_2servo`, null kinematics, electrical hazard notes). |
| `config/profile_cac2026_manual.yaml`, `profile_cac2026_ops.yaml` | Reference proven arbiter-gated ROS 2 profiles (must remain unmodified). |
| `main.py` | CLI `--profile` / `--transport` entry point. |
| `movis_gcs/core/config_schema.py`, `config_loader.py` | Strict profile validation, physical mock-only lock, `serial_port` prohibition, arbiter bypass topic checks. |
| `movis_gcs/core/telemetry_models.py`, `telemetry_store.py` | Thread-safe commanded vs. measured separation, `DataStatus` staleness, IMU ring buffer, power/wheel/link models. |
| `movis_gcs/comms/base_transport.py`, `mock_transport.py` | Abstract `TransportInterface` and offline `MockTransport` with fault injection. |
| `movis_gcs/comms/hardware_interface.py`, `ros_interface.py` | Future-ready Milestone 2+ `Esp32ProtocolSpec`, `HardwareBridgeHealth`, `RosTopicContract`, `RosTransportContract`. |
| `movis_gcs/comms/ros_transport.py`, `ros_worker.py`, `ros_codecs.py` | Dedicated QThread ROS 2 transport/worker/codecs (currently restricted to simulation profiles). |
| `movis_gcs/controllers/drive_controller.py`, `cac_manual_controller.py`, `control_mode_manager.py`, `arm_physical_2servo.py` | Hold-to-move drive, deadman, ramping, mode management, and physical 2-servo open-loop controller. |
| `movis_gcs/safety/safety_manager.py` | Authoritative GCS safety state machine (`DISARMED`, `ARMED`, `STOP_LATCHED`, `RC_OVERRIDE`, `POWER_RAIL_LOSS`, `LINK_LOST`). |
| `movis_gcs/ui/main_window.py`, `widgets/{drive_panel,telemetry_panel,settings_dialog}.py` | Main UI wiring, 20 Hz tick loop, Space/Esc STOP, focus-loss event filter, diagnostics dialog. |
| `tests/test_{config_and_profiles,safety_manager,drive_controller,arm_controllers,ros_transport}.py` | Existing automated unit test coverage of physical invariants and safety locks. |
| `docs/combined_validation_campaign/PHYSICAL_ROVER_READINESS.md` | Prior GCS-side readiness roadmap and commissioning stages P1–P9. |

---

## 3. Embedded Hardware Map

Every specification below is classified strictly as:
- **[VERIFIED IN SOURCE]** — Explicitly implemented in main firmware/scripts.
- **[EXPERIMENTAL]** — Implemented only in `Rover_Esp32/to_test_encoders/` or bench test scripts.
- **[REFERENCED / NOT IMPLEMENTED]** — Mentioned in comments, stubs, or GCS configs but absent from working embedded code.
- **[UNKNOWN]** — Missing from source and requires confirmation from the hardware team.

### 3.1 Compute, MCU, and Communication Interfaces

| Subsystem | Specification | Status | Source Evidence |
|---|---|---|---|
| **MCU Board** | ESP32 DevKit V1 (`ESP32-WROOM-32`), Arduino core 2.x & 3.x LEDC compatibility | **[VERIFIED IN SOURCE]** | `Motor_controller.ino:4,39-41,157-221`; `Rover_Serial_Controller.ino:4,30-32,102-133`; `motor_controller_enc.ino:11,186-218` |
| **USB-UART Bridge** | Silicon Labs CP2102 (`usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`) | **[EXPERIMENTAL]** | `rover_2d_slam.launch.py:13-16`; `to_test_encoders/README.md:70` |
| **Host Serial Link** | USB `Serial`, `115200` baud, 8N1 (default), newline-delimited ASCII | **[VERIFIED IN SOURCE]** | `Motor_controller.ino:49,1120`; `Rover_Serial_Controller.ino:38,472`; `motor_controller_enc.ino:37,611` |
| **Onboard Computer** | NVIDIA Jetson (Orin Nano referenced in GCS config; generic "Jetson" in embedded repo) | **[VERIFIED IN SOURCE]** / **[REFERENCED]** | `Rover_Jetson/README.md:3`; `profile_physical.yaml:1` |
| **RC Receiver** | FlySky FS-iA10B via iBUS on `Serial2` RX `GPIO 13` (TX disabled `-1`), `115200` baud, 14 channels (`CH1` steering idx 0, `CH2` throttle idx 1, `CH5` override idx 4, threshold `> 1500`) | **[VERIFIED IN SOURCE]** (conflicted with `Rover_Jetson` claiming no RC!) | `Motor_controller.ino:7,31,50-60,1123-1128`; `motor_controller_enc.ino:13,41-48,612`; contradicted by `Rover_Jetson/README.md:3` & `Rover_Serial_Controller.ino:7` |

### 3.2 Motor Drivers, Motors, and GPIO Pin Map

| Subsystem | Specification | Status | Source Evidence |
|---|---|---|---|
| **Motor Count & Topology** | 4 DC drive motors (`FL`, `FR`, `RL`, `RR`), 4WD skid-steer (`FL+RL` share left command, `FR+RR` share right command) | **[VERIFIED IN SOURCE]** | `Motor_controller.ino:68-87,277-292`; `Rover_Serial_Controller.ino:45-56,170-182` |
| **Motor Driver Model** | Cytron MDD10A (dual-channel, PWM + DIR interface; 2× MDD10A boards implied for 4 motors) | **[VERIFIED IN SOURCE]** | `Motor_controller.ino:8`; `Rover_Serial_Controller.ino:5`; `Motor_test.ino:5`; `to_test_encoders/README.md:21` |
| **PWM Config** | `20,000 Hz` (`20 kHz`), `8-bit` resolution (`0..255` duty), ESP32 LEDC channels `0..3` (core 2.x) or pin-attached (core 3.x) | **[VERIFIED IN SOURCE]** | `Motor_controller.ino:63-65,157-221`; `Rover_Serial_Controller.ino:41-43,102-133` |
| **Direction Polarity** | `command > 0` → `DIR = HIGH`, `command < 0` → `DIR = LOW`, `command == 0` → `PWM = 0` & `DIR = LOW`. `MOTOR_INVERT[4] = {false, false, false, false}` in all 4 sketches | **[VERIFIED IN SOURCE]** (inversion uncalibrated) | `Motor_controller.ino:79-81,228-263`; `Rover_Serial_Controller.ino:51,140-160`; `Motor_test.ino:51,124-141` |

#### Exact ESP32 GPIO Allocation Table

| Wheel / Function | Motor Array Index | PWM Pin | DIR Pin | Encoder Channel | Enc A Pin | Enc B Pin | `ENC_SIGN` | Electrical / Boot Notes |
|---|---:|---:|---:|---|---:|---:|---:|---|
| **Front Left (FL)** | `0` | `GPIO 5` | `GPIO 17` | `c0` | `GPIO 25` | `GPIO 26` | `-1` | **`GPIO 5` is a boot-strapping pin (internal pull-up, boot glitch risk!).** Enc A/B use `INPUT_PULLUP`. |
| **Front Right (FR)** | `1` | `GPIO 4` | `GPIO 16` | `c2` | `GPIO 39` (SN) | `GPIO 36` (SP) | `-1` | **`Motor_controller.ino:1143` prints swapped `PWM16_DIR4` in boot banner (actual code uses `PWM4_DIR16`).** Enc A/B are input-only, NO internal pull-ups. |
| **Rear Left (RL)** | `2` | `GPIO 18` | `GPIO 12` | `c1` | `GPIO 32` | `GPIO 33` | `-1` | **`GPIO 12` (MTDI) is a critical flash-voltage strapping pin (HIGH at boot breaks ESP32 boot!).** Enc A/B use `INPUT_PULLUP`. |
| **Rear Right (RR)** | `3` | `GPIO 21` | `GPIO 22` | `c3` | `GPIO 34` | `GPIO 35` | `+1` | Enc A/B are input-only, NO internal pull-ups. Note: `GPIO 21/22` are default ESP32 I2C pins (unused for I2C since `IMU_TYPE = 0`). |
| **FlySky iBUS RX** | — | — | `GPIO 13` (RX2) | — | — | — | — | Used in `Motor_controller.ino` & `motor_controller_enc.ino`; unused in `Rover_Serial_Controller.ino`. |

> **Index Ordering Warning:** Motor arrays use order `[0]=FL, [1]=FR, [2]=RL, [3]=RR` (`motor_controller_enc.ino:55-63`), whereas encoder telemetry `ENC,ts_ms,c0,c1,c2,c3` uses order `c0=FL, c1=RL, c2=FR, c3=RR` (`to_test_encoders/README.md:26-31`, `esp32_rover_bridge.py:148-151`).

### 3.3 Encoders, IMU, LiDAR, Power, and Actuators

| Subsystem | Specification | Status | Source Evidence |
|---|---|---|---|
| **Wheel Encoders** | 4× **OE-775** quadrature encoders, `7 CPR` at motor shaft × `4` quadrature edges × `100:1` gearbox ≈ `2,800` counts/wheel rev; wheel diameter `0.175 m` (`5092.96 ticks/m`); default `track_width = 0.66 m` | **[EXPERIMENTAL]** | `to_test_encoders/README.md:22`; `motor_controller_enc.ino:5-9,65-144`; `esp32_rover_bridge.py:141-155` |
| **IMU Sensor** | **BNO085** on Jetson I2C (`board.SCL, board.SDA`, Adafruit Blinka `adafruit_bno08x.i2c.BNO08X_I2C`), enabling accel, gyro, mag, and rotation vector | **[EXPERIMENTAL]** (conflicts with `LSM6DSO` in `profile_physical.yaml:20`) | `Rover_Jetson/read_imu.py:6-26`; `Rover_Jetson/plot_imu.py:10-30`; `Motor_controller.ino:5,33,47` (`IMU_TYPE 0` on ESP32) |
| **2D LiDAR** | RPLIDAR over CP2102 USB-UART (`256000` baud, `Standard` mode, `lidar_link` frame) via external `slam` package (not in this repo) | **[EXPERIMENTAL]** / **[REFERENCED]** | `to_test_encoders/README.md:23,40`; `rover_2d_slam.launch.py:17-20,57-60` |
| **Excavation / Dump Actuators** | Protocol stubs `ACTION,n,EXCAVATE` & `ACTION,n,DUMP`, `MECHANISM_TIMEOUT_MS = 120000`, `MECHANISM_ACTIONS_ENABLED = false`. **Zero servo pins or PWM code.** | **[REFERENCED / NOT IMPLEMENTED]** | `Motor_controller.ino:99-102,518-557`; `Rover_Serial_Controller.ino:65-68,189-208`; `motor_controller_enc.ino:75-76,361-375` |
| **Battery / Power Monitoring** | `ADS1115` 12 V bus & current monitoring referenced in GCS `profile_physical.yaml:20,75-81`, but **ZERO code exists in embedded repo** | **[REFERENCED / NOT IMPLEMENTED]** | `profile_physical.yaml:20,75-81`; absent from `/home/lenovo/Caterpillar_2027_Embedded-Codes` |
| **Hardware E-Stop & Power Electronics** | Physical E-stop switch cuts motor power; exact relay wiring, aux contact, battery chemistry, fuse ratings, USB isolator, and logic-level shifters | **[UNKNOWN]** | Mentioned conceptually in `Rover_Jetson/README.md:3,105` & `profile_physical.yaml:20-21,81`; no schematic/BOM in repo |

---

## 4. Serial Protocol Specification & Mismatch Analysis

### 4.1 Current End-to-End Command Paths in Source

There is currently **no GCS → Jetson → ESP32 path**. Instead, two separate Jetson scripts talk directly to different ESP32 sketches over USB serial (`115200` baud, 8N1, ASCII `\n`-terminated, `\r` stripped, max line length 120 chars):

1. **Path 1 (Jetson Keyboard Bench Stack):**
   `rover_keyboard_bridge.py` → USB Serial (115200) → `Rover_Serial_Controller.ino` → Cytron MDD10A
2. **Path 2 (Experimental ROS 2 Encoder/SLAM Stack):**
   `/cmd_vel` (`geometry_msgs/Twist`) → `esp32_rover_bridge.py` → USB Serial (115200) → `motor_controller_enc.ino` → Cytron MDD10A

### 4.2 Wire Protocol Command & Response Reference

#### Host (Jetson) → ESP32 Commands

| Command | Syntax | Field Order & Units | Supported By | ESP32 Response | Notes |
|---|---|---|---|---|---|
| **Handshake** | `HELLO,1\n` | Protocol request `1` | All 3 controller sketches | `HELLO_ACK,1,ESP32_ROVER,1` (`Motor_controller.ino:805`, `motor_controller_enc.ino:467`) or `HELLO_ACK,1,ESP32_ROVER,2` (`Rover_Serial_Controller.ino:321`) | Version suffix `1` = RC-capable, `2` = Jetson-serial-only (`STATE` telemetry). |
| **Legacy ID** | `IDENT?\n` | None | All 3 controller sketches | `ID:MOTOR` | Backward compatibility (`Motor_controller.ino:811-816`). |
| **Ping** | `PING,n\n` | `n`: arbitrary non-empty string | All 3 controller sketches | `PONG,n` | Used for RTT check (`rover_keyboard_bridge.py:130-139,363-368`). |
| **Drive** | `DRIVE,n,left,right\n` | `n`: integer seq (parsed, **unused**); `left`, `right`: signed PWM integers `[-255, +255]` (`+` = DIR HIGH, `-` = DIR LOW, `0` = stop) | All 3 controller sketches | **None** | Continuous stream required (resets 300 ms `HOST_DRIVE_TIMEOUT_MS` watchdog). Ignored if `mechanismBusy`, out of range `[-255, 255]`, or RC override active. |
| **Stop** | `STOP,n\n` | `n`: **not parsed** (`startsWith("STOP,")`) | All 3 controller sketches | **None** | Sets `hostLeft = hostRight = 0`, calls `stopMotors()`, refreshes `lastHostDriveTime`. Ignored if RC `CH5 > 1500` in v1 firmwares. |
| **Mechanism Action** | `ACTION,n,EXCAVATE\n` or `ACTION,n,DUMP\n` | `n`: non-negative integer seq; action string | All 3 controller sketches (stubs disabled) | `ACK,n,ACT`, `DONE,n,ACT`, or `NACK,n,<reason>` | Currently always returns `NACK,n,ACTUATOR_NOT_CONFIGURED` (or `RC_FAILSAFE`/`MANUAL_OVERRIDE_ACTIVE` in v1). |
| **Zero Encoders** | `ZERO_ENC\n` | None | **`motor_controller_enc.ino:474-478` ONLY** | `ENC_ZEROED` | Silently ignored by `Motor_controller.ino` and `Rover_Serial_Controller.ino`. |

#### ESP32 → Host (Jetson) Telemetry & Diagnostics

| Message | Format | Rate | Emitted By | Meaning |
|---|---|---|---|---|
| **RC Telemetry** | `RC,ch5,left,right\n` | `20 Hz` (50 ms) | `Motor_controller.ino:999-1023`, `motor_controller_enc.ino:555-566` | `RC,0,0,0` when `!receiverValid`; otherwise raw `CH5` (1000–2000) and mixed RC PWM `[-255, 255]`. |
| **Encoder Telemetry** | `ENC,ts_ms,c0,c1,c2,c3\n` | `20 Hz` (50 ms) | `motor_controller_enc.ino:568-573` ONLY | ESP32 `millis()` timestamp + signed 32-bit cumulative ticks (`c0=FL, c1=RL, c2=FR, c3=RR`). |
| **State Telemetry** | `STATE,left,right,mech\n` | `10 Hz` (100 ms) | `Rover_Serial_Controller.ino:448-455` ONLY | Applied motor PWM (`currentLeft`, `currentRight`) and `mechanismBusy` (`0` or `1`). |
| **Safety Logs** | `[SAFETY] IBUS_FAILSAFE` / `[SAFETY] HOST_TIMEOUT` | On event | `IBUS_FAILSAFE`: v1 sketches; `HOST_TIMEOUT`: `Rover_Serial_Controller.ino:433-436` | Unstructured ASCII diagnostic lines mixed into the same serial stream. |
| **Boot Banner** | Multi-line ASCII (`MOTOR_CONTROLLER_READY`, pin summary) | On reset | All 4 sketches | Contains swapped `MOTOR_FR=PWM16_DIR4` bug in `Motor_controller.ino:1143`. |

### 4.3 Protocol Timing, Heartbeat, Error Handling, and Disconnection Behavior

- **Continuous vs. One-Shot Commands:** `DRIVE` is **continuous** — ESP32 enforces `HOST_DRIVE_TIMEOUT_MS = 300` ms (`Motor_controller.ino:93,1075-1086`; `motor_controller_enc.ino:73,589-594`; `Rover_Serial_Controller.ino:59,428-438`). Both Python bridges target `20 Hz` (50 ms period), giving a 6× margin inside 300 ms while moving.
- **No Dedicated Heartbeat Frame:** `DRIVE` and `STOP` double as the watchdog feed. `PING,n` does **not** reset `lastHostDriveTime`.
- **Malformed Input Handling (ESP32):**
  - Unknown commands, missing commas, non-integer fields (`parseInteger`), or out-of-range PWM (`<-255` or `>255`) are **silently discarded** with no `NACK` or error counter.
  - **Line-Overflow Bug:** When `serialInput.length() >= 120`, all 3 sketches reset `serialInput = ""` (`Motor_controller.ino:983-989`, `motor_controller_enc.ino:542-546`, `Rover_Serial_Controller.ino:406-411`) instead of discarding bytes until `\n`. The trailing fragment of an oversized/corrupted line can therefore be parsed as a valid command.
- **Serial Disconnection Handling:**
  - **ESP32 side:** Stops all 4 motors within `300 ms` of the last `DRIVE`/`STOP` (safe hardware-side timeout).
  - **`rover_keyboard_bridge.py`:** Reader thread catches `SerialException`/`OSError`, sets `state.port_error`, aborts UI loop, attempts 3× `STOP` in `finally`, and exits cleanly (`lines 198-201,370-371,454-460`). Also clears latched motion if `STATE` telemetry goes stale (`> 0.5 s`, lines 148-152,377-381).
  - **`esp32_rover_bridge.py`:** **No `try/except` around `self._ser.read()` or `self._ser.write()`** (`lines 225,271-274`). Unplugging USB raises an unhandled exception inside the ROS timer callback and crashes the node.

### 4.4 Exact Protocol Mismatches Found Between Host and ESP32 Sides

| # | Mismatch | Host Side | ESP32 Side | Operational Consequence |
|---|---|---|---|---|
| **M1** | **`STATE` vs `RC`/`ENC` Telemetry Split** | `rover_keyboard_bridge.py:111-128,144-152` only checks `line.startswith("HELLO_ACK")` (ignoring version `1` vs `2`) and requires `STATE,left,right,mech` every `< 0.5 s`. | `Motor_controller.ino` and `motor_controller_enc.ino` send `HELLO_ACK,...,1` and `RC,...` (never `STATE,...`). | Bridge falsely completes handshake, stays permanently in `NO_TELEMETRY`, clears all user motion, and transmits `DRIVE,seq,0,0` forever. |
| **M2** | **Unchecked Handshake & Missing `ENC`** | `esp32_rover_bridge.py:209` blindly writes `HELLO,1\nZERO_ENC\nSTOP,0\n` without waiting for `HELLO_ACK`, and relies on `ENC,...` for `/odom`. | `Motor_controller.ino` and `Rover_Serial_Controller.ino` ignore `ZERO_ENC` and never emit `ENC,...`. | Silent failure: bridge reports "Connected" even on wrong firmware/port; zero `/odom` or `/wheel_ticks` published. |
| **M3** | **RC Failsafe Gate Conflict** | `esp32_rover_bridge.py` and `Rover_Jetson/README.md` assume driving works without an RC transmitter. | `Motor_controller.ino:1041-1046` calls `stopMotors()` whenever `!receiverValid`. `motor_controller_enc.ino:397` still blocks `ACTION` with `RC_FAILSAFE` if `!receiverValid`. | On `Motor_controller.ino`, Jetson drive commands silently do nothing unless FlySky TX+RX are powered and bound with `CH5 <= 1500`. |
| **M4** | **One-Shot `STOP` Starves Watchdog** | `esp32_rover_bridge.py:330-334` sends `STOP,{seq}` **once** (`_stopped_sent = True`) and then stops sending while idle. | `Rover_Serial_Controller.ino:428-436` triggers `[SAFETY] HOST_TIMEOUT` after 300 ms of silence; all firmwares drop watchdog. | Idle link appears timed-out; cannot distinguish healthy idle bridge from crashed bridge/disconnected cable. |
| **M5** | **1.2 s Stale `/cmd_vel` Latch vs 300 ms Watchdog** | `esp32_rover_bridge.py:161,308-338` keeps re-transmitting the last non-zero `DRIVE` at 20 Hz for `cmd_timeout_sec = 1.2 s` after `/cmd_vel` stops! | ESP32 expects fresh upstream intent within `300 ms`. | Defeats the 300 ms safety budget: if upstream teleop/GCS dies mid-command, rover keeps driving for **1.2 s + 0.3 s = 1.5 s**! |
| **M6** | **Minimum PWM Jump & Saturation Distortion** | `esp32_rover_bridge.py:39-45,159-160` maps `raw = (v / 0.42) * 255`, clamps to `max_pwm = 160`, and boosts any `|v| >= 1e-4` to `min_pwm = 80` (31% duty). | ESP32 applies exact PWM `[-255, 255]` directly. | Any tiny velocity command (`0.001 m/s`) lurches immediately to 31% PWM; velocities `0.26–0.42 m/s` all saturate flat at PWM 160. |
| **M7** | **Steering Sign & Default Index Trap** | `esp32_rover_bridge.py:77-80` `DiffDriveOdom` defaults `fr=(1,1), rl=(2,1)`, while node params override `fr_idx=2, rl_idx=1` (`lines 148-151`). | `motor_controller_enc.ino:65` maps `c0=FL, c1=RL, c2=FR, c3=RR` (different from motor order `FL, FR, RL, RR`). | Calling `DiffDriveOdom` with defaults swaps FR and RL odometry channels. |
| **M8** | **Boot Banner Pin Swap Bug** | Operators / scripts inspecting boot diagnostics. | `Motor_controller.ino:1143` prints `MOTOR_FR=PWM16_DIR4`, whereas lines `70,74` actually drive `PWM=4, DIR=16`. | Misleads bench wiring verification if `Motor_controller.ino` is flashed. |

---

## 5. Main vs. Experimental Firmware Comparison

| Feature / Behavior | `Rover_Esp32/Motor_controller.ino` (Main v1) | `Rover_Jetson/Rover_Serial_Controller.ino` (Main v2) | `Rover_Esp32/to_test_encoders/motor_controller_enc.ino` (Experimental) | `Rover_Jetson/Motor_test.ino` (Bench Only) |
|---|---|---|---|---|
| **Protocol Version (`HELLO_ACK`)** | `1` (`HELLO_ACK,1,ESP32_ROVER,1`) | `2` (`HELLO_ACK,1,ESP32_ROVER,2`) | `1` (`HELLO_ACK,1,ESP32_ROVER,1`) | None (single-char CLI) |
| **Motor Pins (`PWM` / `DIR`)** | `5,4,18,21` / `17,16,12,22` (banner bug on FR) | `5,4,18,21` / `17,16,12,22` | `5,4,18,21` / `17,16,12,22` | `5,4,18,21` / `17,16,12,22` |
| **PWM Frequency / Res** | `20 kHz` / `8-bit` | `20 kHz` / `8-bit` | `20 kHz` / `8-bit` | `20 kHz` / `8-bit` |
| **FlySky iBUS (GPIO 13)** | Yes (`CH5 > 1500` override) | **Removed** | Yes (`CH5 > 1500` override) | No |
| **Drive Without RC Receiver?** | **NO** (`!receiverValid` stops motors) | **YES** (Jetson-only) | **YES** (drive allowed; `ACTION` still blocked!) | N/A |
| **Host Drive Watchdog** | `300 ms` (silent stop) | `300 ms` (stops + prints `[SAFETY] HOST_TIMEOUT`) | `300 ms` (silent stop) | `5000 ms` manual run timeout |
| **Reverse Dead-Time Protection** | **None** | **None** | **None** | **Yes (`200 ms` pause)** |
| **Quadrature Encoders** | **None** | **None** | **Yes (4× ISR, 4x decoding)** | **None** |
| **Telemetry Stream** | `RC,ch5,left,right` @ 20 Hz | `STATE,left,right,mech` @ 10 Hz | `RC,...` + `ENC,ts_ms,c0,c1,c2,c3` @ 20 Hz | Print on demand (`p`) |
| **Mechanism Hooks** | Stubs (`false`), RC-gated | Stubs (`false`), no RC gate | Stubs (`false`), RC-gated | None |
| **Compatible Jetson Script** | None in this repo! | `rover_keyboard_bridge.py` | `esp32_rover_bridge.py` | Arduino Serial Monitor |

**Critical Observation:** Neither "main" firmware has encoders, and the experimental encoder firmware was forked from `Motor_controller.ino` rather than `Rover_Serial_Controller.ino`, missing `STATE` telemetry and `[SAFETY] HOST_TIMEOUT`. A **single unified ESP32 firmware** must be consolidated before physical GCS integration.

---

## 6. Encoder and IMU Readiness

### 6.1 Quadrature Encoder Readiness

- **Main Firmware:** **NOT present** in `Motor_controller.ino` or `Rover_Serial_Controller.ino`.
- **Experimental Firmware (`motor_controller_enc.ino:65-144`):**
  - **Pins:** `c0 (FL) = GPIO 25, 26`; `c1 (RL) = GPIO 32, 33`; `c2 (FR) = GPIO 39 (SN), 36 (SP)`; `c3 (RR) = GPIO 34, 35`.
  - **Decoding Method:** Hardware GPIO `CHANGE` interrupts on both A and B channels (8 ISRs / 4 wheel handlers in `IRAM_ATTR`), direct register reads (`GPIO.in` / `GPIO.in1.val`), 4× quadrature state-transition lookup table (`QEM_LUT[16]`), protected by FreeRTOS spinlock `portMUX_TYPE encMux`.
  - **Direction Handling:** Per-channel `ENC_SIGN[4] = {-1, -1, -1, +1}` normalizes all 4 wheels so forward travel produces positive ticks.
  - **Counts Per Revolution (CPR):** Not computed on ESP32 (ESP32 outputs raw cumulative signed 32-bit ticks). In `esp32_rover_bridge.py:141-145,167-171`, `motor_cpr = 7.0` × `4` edges × `gear_ratio = 100.0` = `2,800 ticks/wheel rev`; with `wheel_diameter = 0.175 m`, `ticks_per_meter = 5092.96`.
  - **Velocity & Odometry Calculation:** Computed on Jetson in `DiffDriveOdom.update()` (`esp32_rover_bridge.py:94-124`) using ESP32 `ts_ms` delta (`dt`), averaging FL+RL for `dl` and FR+RR for `dr`, midpoint Euler integration for `(x, y, yaw)` and `(vx = d_center/dt, wz = d_theta/dt)`. Rejects `dt <= 0` or `dt > 1.0 s` (handles `uint32_t` `millis()` rollover gracefully by skipping one frame, though does not explicitly unwrap `int32_t` tick overflow after ~421 km).
  - **Message Format:** `ENC,ts_ms,c0,c1,c2,c3\n` at `20 Hz` (50 ms).
  - **Reaches Jetson?** Yes, only when `motor_controller_enc.ino` + `esp32_rover_bridge.py` are running, publishing `/odom` (`nav_msgs/Odometry`), `/wheel_ticks` (`std_msgs/Int32MultiArray`), and `odom -> base_link` TF.
  - **Consumed by MOVIS GCS?** **NO.** MOVIS GCS `TelemetryStore` and `RosWorkerThread` (`ros_worker.py:991-1018`) read wheel velocity from `sensor_msgs/JointState` (`/joint_states`) and odometry from `/odometry/filtered` (fallback `/odom`), and `profile_physical.yaml` is locked offline with `encoder_feedback_expected: false`. `esp32_rover_bridge.py` does **not** publish `/joint_states`!
  - **Hardware / Firmware Risks in Experimental Encoders:**
    1. GPIOs `34, 35, 36, 39` lack internal pull-ups (`motor_controller_enc.ino:119-121`); open-drain or disconnected encoders drift from 50/60 Hz noise (`to_test_encoders/README.md:35`).
    2. **ESP32-WROOM-32 has a hardware PCNT (Pulse Counter) peripheral** (8 units), whereas `motor_controller_enc.ino` uses software GPIO ISRs. At full speed (~0.42 m/s ≈ 2,140 edges/sec/wheel ≈ 8,560 ISRs/sec across 4 wheels), software ISRs are feasible on 240 MHz ESP32 if signals are clean, **but noisy floating inputs on GPIOs 34–39 can flood the ISR and starve serial/watchdog processing!** Hardware filtering/pull-ups (or PCNT peripheral migration) must be verified on bench.
    3. OE-775 encoder supply and output voltage (3.3 V vs 5 V) is unconfirmed; 5 V encoder signals will damage ESP32 GPIOs.

### 6.2 IMU Readiness

- **Embedded Scripts (`Rover_Jetson/read_imu.py`, `Rover_Jetson/plot_imu.py`):**
  - Target sensor: **Adafruit BNO085** over Jetson I2C (`board.SCL, board.SDA`, `adafruit_bno08x.i2c.BNO08X_I2C`).
  - Enabled reports: `BNO_REPORT_ACCELEROMETER`, `BNO_REPORT_GYROSCOPE`, `BNO_REPORT_MAGNETOMETER`, `BNO_REPORT_ROTATION_VECTOR` polled at `10 Hz` (`time.sleep(0.1)`).
  - **Not ROS-integrated:** Stdout / matplotlib only; no `sensor_msgs/Imu` publisher, no covariance matrices, no `frame_id` (`imu_link`), no I2C error recovery.
- **Integration Blockers & Required Changes for Physical GCS:**
  1. **Hardware Model Reconciliation:** Confirm whether the rover physically carries a **BNO085** (`read_imu.py`) or **LSM6DSO** (`profile_physical.yaml:20`) or RealSense D435i IMU.
  2. **CAC Competition No-Compass Rule Compliance:** MOVIS GCS explicitly excludes compass yaw (`ros_worker.py:783`, `telemetry_models.py:118`). If BNO085 is used, the ROS 2 IMU driver node **MUST disable `BNO_REPORT_MAGNETOMETER` and use `BNO_REPORT_GAME_ROTATION_VECTOR` (6-DOF accel+gyro only)** instead of `BNO_REPORT_ROTATION_VECTOR` (which fuses magnetometer north).
  3. **Jetson I2C Clock-Stretching Stability:** BNO085 requires I2C clock stretching; on Jetson Orin Nano, verify I2C bus speed (typically 100 kHz or UART-RVC mode) and wrap reads in reconnect/reset exception handling so an I2C glitch cannot crash the IMU node.
  4. **GCS Compatibility:** Once a Jetson ROS 2 node publishes standard `sensor_msgs/msg/Imu` on `/imu` (with `BEST_EFFORT` or `RELIABLE` QoS), MOVIS GCS `RosWorkerThread.on_imu()` (`ros_worker.py:761-799`) and `TelemetryPanel` can consume it directly with zero UI changes.

---

## 7. MOVIS GCS Physical Architecture Audit

| GCS Aspect | Current Implementation (Verified in Source) | Assessment for Physical Integration |
|---|---|---|
| **Physical Profile (`config/profile_physical.yaml`)** | `transport_mode: "mock"`, `allowed_transports: ["mock"]`, `use_sim_time: false`, `as_built_verified: false`, `firmware_verified: false`. Kinematics (`wheel_radius_m`, `track_width_m`, `effective_track_width_m`, `encoder_cpr`) are `null`. `encoder_feedback_expected: false`. | Intentionally locked offline. Must remain offline-default until Jetson hardware bridge is bench-verified; add opt-in `ros2_physical` transport cleanly without loosening safety invariants. |
| **Config Enforcement (`config_loader.py:252-283`)** | Hard-rejects any non-`mock` transport for `physical` profile; hard-rejects any `serial_port` key in config; rejects arbiter bypass topics (`protected_bridge_topics`: `/cmd_vel_muxed`, `/arbiter/cmd_vel`, `/arbiter/arm_cmd` in `default.yaml:16-19`). | **Excellent defense-in-depth.** Preserve `serial_port` ban; extend `allowed_transports` only for verified `ros2_physical` when ready, keeping `mock` default. |
| **Transport Abstraction (`base_transport.py`, `ros_interface.py`, `hardware_interface.py`)** | `TransportInterface` decouples controllers/safety from backend. `hardware_interface.py` defines `Esp32ProtocolSpec` (v1/v2, 115200 baud, 300 ms watchdogs) and `HardwareBridgeHealth`. `ros_interface.py` defines `RosTopicContract` (`/teleop/cmd_vel`, `/hw/software_stop`, `/hw/battery_state`, etc.). | **Reusable.** `RosTransport` (`ros_transport.py:50-54`) currently hard-rejects `physical` profile (`"Physical rover profile remains offline-only."`). A dedicated physical ROS transport (or profile-gated extension of `RosTransport`/`RosWorkerThread`) is needed. |
| **Drive Model & Controller (`drive_controller.py`, `cac_manual_controller.py`)** | `profile_physical.yaml:32-48`: `4wd_skid_steer`, `max_linear_mps: 0.25`, `default_linear_mps: 0.15`, `max_angular_rps: 0.35`, `default_angular_rps: 0.25`, `command_rate_hz: 15.0`, `deadman_timeout_ms: 300`. `DriveController` provides hold-to-move, accel ramping, immediate zero on release/focus-loss/app-close, and 20 Hz UI timer tick (`main_window.py:184-188`). `CacManualController` adds Shift+key / mouse deadman + explicit arbiter source selection (`select_teleop` / `select_none`) + arbiter/watchdog health monitoring. | **Directly Reusable!** Recommend using the **arbiter-gated `CacManualController` pattern** (re-parameterized with conservative physical limits and decoupled from `/home/lenovo/cac_sim_jazzy` file path dependency!) so physical driving requires explicit arbiter handshake + deadman + zero-on-loss. Note: `DriveController.tick()` (`drive_controller.py:164-172`) only transmits while `self._held` is non-empty — when stationary in MANUAL, an arbiter-based controller (`CacManualController.tick()` at `cac_manual_controller.py:582-584`) is superior because it sends a continuous zero heartbeat while MANUAL is active! |
| **Servo / Arm Assumptions (`arm_physical_2servo.py`)** | Models 2 independent open-loop RC servos (`servo_1`, `servo_2`, `1000–2000 us`, neutral `1500 us`), `has_position_feedback: false`, `calibrated: false`, `mechanisms_enabled: false`. Locks presets until calibrated and blocks `EXCAVATE`/`DUMP`. | **Unmatched to embedded firmware** (no servo support in ESP32). Keep locked (`mechanisms_enabled: false`) until physical hardware team confirms actual actuator design (2 servos vs. linear actuators vs. 3-DOF loader). |
| **STOP Behavior (`safety_manager.py:157-169`, `main_window.py:458-469,682-684`)** | Space / Esc / TopStatusBar STOP / DrivePad STOP → latches `SafetyState.STOP_LATCHED`, forces `ControlMode.MONITOR`, clears deadman, calls `stop_hook` (`force_zero`), invokes `transport.send_stop(reason)` (publishes 5× zero `Twist` burst + calls arbiter stop service), requires explicit operator `RE-ARM` into `MONITOR` (never auto-MANUAL). Explicitly disclaims that Software STOP is NOT a physical E-stop (`safety_manager.py:3-6`). | **Directly Reusable without modification.** Must be wired on the Jetson side to `/hw/software_stop` (or `/drive_arbiter/stop`) which immediately sends `STOP,seq` to ESP32 and latches disarmed/none on the arbiter. |
| **Deadman, Heartbeat & Connection Loss (`safety_manager.py:215-278`, `ros_worker.py:1492-1505`)** | `SafetyManager` already implements full interlocks for `LINK_LOST`, `RC_OVERRIDE`, `POWER_RAIL_LOSS`, `DISARMED`, `STOP_LATCHED`, and zero auto-resume on reconnect/recovery. `RosWorkerThread` monitors link timeout (`>= 2.0 s`), publishes zero `Twist`, and transitions to `ConnectionState.LOST`. | **Directly Reusable.** Needs physical bridge status subscriptions in `RosWorkerThread` to feed `on_rc_override_changed`, `on_power_rail_loss_changed`, and `LinkTelemetry` (`rtt_ms`, `mcu_mode`, `rc_ch5`, `watchdog_ok`). |
| **Feedback & Telemetry (`telemetry_models.py`, `telemetry_store.py`, `telemetry_panel.py`)** | Strictly separates `MotorCommandState` (commanded) from `WheelFeedbackState` (measured RPM, encoder ticks, direction). Supports `ImuTelemetry`, `PowerTelemetry` (voltage, currents, rail loss, aux E-stop), `OdometryTelemetry`, `OccupancyGridData`, `CameraFrameData`, and automatic `DataStatus.STALE` after `1.5 s`. Note: `TelemetryPanel:57` currently displays `"MOCK DATA" if is_mock_session else "SIMULATION LIVE"` — minor label adjustment needed later to show `"PHYSICAL LIVE"` when `DataStatus.LIVE` is active. | **95% Reusable.** Only minor `DataStatus.LIVE` tagging and `/hw/battery_state` + `/hw/bridge_status` + `/wheel_ticks` (or `/joint_states`) subscription wiring needed in physical transport. |

---

## 8. Proposed Physical Integration Architecture

### 8.1 Architecture Options Evaluation

| Option | Description | Verdict | Engineering Justification |
|---|---|---|---|
| **Option A (RECOMMENDED)** | **GCS → ROS 2 Jazzy (DDS) → Jetson Control Arbiter & ESP32 Hardware Bridge → USB Serial → Unified ESP32 Firmware → Cytron MDD10A** | **RECOMMENDED** | Enforces strict single ownership of USB serial and motor output on Jetson; works identically whether GCS runs on an operator laptop over Wi-Fi/LAN or locally on Jetson; reuses MOVIS GCS `SafetyManager`, `RosWorkerThread` patterns, and `RosTopicContract`; keeps `serial_port` banned in GCS; supports future onboard Nav2/autonomy via the same Jetson arbiter without competing `/cmd_vel` publishers. |
| **Option B** | **GCS → Direct USB Serial (`pyserial`) → ESP32** | **REJECTED** | Explicitly forbidden by `config_loader.py:281-282`; impossible when GCS runs on a remote laptop; locks `/dev/ttyUSB*` exclusively to the GUI process (blocking Jetson SLAM/odometry/autonomy nodes); couples safety watchdog to GUI process lifecycle; violates separation of concerns. |
| **Option C** | **GCS → `/cmd_vel` directly → Unmodified `esp32_rover_bridge.py` → `motor_controller_enc.ino`** | **REJECTED (as-is)** | Directly publishes to `/cmd_vel` (violates forbidden-topic invariant and creates competing publisher conflicts with Nav2/autonomy); `esp32_rover_bridge.py` has a dangerous `1.2 s` stale latch, `min_pwm = 80` jump, no arbiter/STOP service, no disconnect handling, and no `/joint_states` or bridge health telemetry. However, its `DiffDriveOdom` and `parse_enc_line` logic can be **reused inside** Option A's hardened Jetson bridge. |

### 8.2 Recommended Architecture Diagram (Option A)

```text
┌────────────────────────────────────────────────────────────────────────────┐
│ Operator Laptop OR Jetson Desktop — MOVIS GCS (PySide6)                    │
│  Profile: physical (default: mock | opt-in after bench sign-off:           │
│           ros2_physical) — ZERO serial ports, ZERO /cmd_vel publishers     │
│                                                                            │
│  SafetyManager + PhysicalManualController (deadman + 20 Hz heartbeat)      │
│    Publishes:  /teleop/cmd_vel (geometry_msgs/Twist)                       │
│    Services:   /hw/software_stop, /hw/select_teleop, /hw/select_none       │
│    Subscribes: /odometry/filtered, /odom, /joint_states, /imu, /scan,      │
│                /map, /camera/image, /hw/bridge_status, /hw/battery_state   │
└───────────────────────────────────┬────────────────────────────────────────┘
                                    │ ROS 2 Jazzy (DDS — LAN/Wi-Fi or Local)
                                    ▼
┌────────────────────────────────────────────────────────────────────────────┐
│ Jetson Orin Nano — `movis_hw_bridge` ROS 2 Package (NEW, SOLE HW OWNER)    │
│                                                                            │
│  1. `hw_control_arbiter` (sole owner of drive source selection)            │
│     - Inputs:  /teleop/cmd_vel, (future) /mission/cmd_vel                  │
│     - Services: /hw/select_teleop, /hw/select_none, /hw/software_stop      │
│     - 300 ms wall-clock input watchdog + zero-reset latch on fault/STOP    │
│     - Publishes: /hw/arbiter_cmd_vel (internal) + /hw/arbiter_status (10Hz)│
│                                                                            │
│  2. `esp32_serial_bridge` (SOLE owner of ESP32 USB serial port @ 115200)   │
│     - Subscribes: /hw/arbiter_cmd_vel + /hw/software_stop                  │
│     - Strict HELLO,1 -> HELLO_ACK version check + periodic PING RTT (1 Hz) │
│     - Continuous 20 Hz DRIVE (or STOP/DRIVE 0,0) — ALWAYS feeds watchdog   │
│     - Input timeout <= 250 ms (NEVER 1.2 s!), safe slew-rate & PWM caps    │
│     - Parses ENC -> publishes /odom, /joint_states (4 wheels), /wheel_ticks│
│     - Parses STATE / RC -> publishes /hw/bridge_status (JSON @ 10 Hz)      │
│     - Clean serial disconnect recovery -> zeroes cmd + marks link LOST     │
│                                                                            │
│  3. `jetson_imu_node` (BNO085 or LSM6DSO -> /imu, 6-DOF ONLY, no compass)  │
│  4. `jetson_power_node` (when ADC fitted -> /hw/battery_state)             │
└───────────────────────────────────┬────────────────────────────────────────┘
                                    │ USB Serial (CP2102 udev symlink, 115200)
                                    ▼
┌────────────────────────────────────────────────────────────────────────────┐
│ ESP32-WROOM-32 — Unified Firmware (`rover_controller_v2.ino`)              │
│  - Consolidates Motor_controller + Rover_Serial_Controller + Encoders      │
│  - Strict 300 ms HOST_DRIVE_TIMEOUT_MS watchdog -> stopMotors()            │
│  - Optional compile/config FlySky iBUS CH5 > 1500 override (if RC fitted)  │
│  - Direction-reversal dead-time pause (150–200 ms) to protect MDD10A       │
│  - Emits STATE (applied L/R PWM, mode, fault flags, RC CH5) + ENC @ 20 Hz  │
│  - Safe boot: relocate GPIO 12 (RL DIR) & GPIO 5 (FL PWM) or add pull-downs│
└───────────┬────────────────────────────────────────────┬───────────────────┘
            │ 20 kHz PWM + DIR                           ▲
            ▼                                            │ Hardwired 12V Cut
  [2× Cytron MDD10A Motor Drivers] ◄──── [PHYSICAL HARDWARE E-STOP RELAY]
            │                               (Independent of GCS/Jetson/ESP32)
            ▼
  [4× Drive Motors + 4× OE-775 Quadrature Encoders]
```

### 8.3 Interface Contract, Ownership, and Safety Responsibilities

#### ROS 2 Topics & Services (Physical Profile)

| Endpoint | Direction (GCS) | ROS 2 Type | QoS | Owner / Purpose |
|---|---|---|---|---|
| `/teleop/cmd_vel` | **GCS → Jetson** | `geometry_msgs/msg/Twist` | `RELIABLE`, `VOLATILE` | GCS manual teleop input (20 Hz while MANUAL active, zero when idle/released). **GCS NEVER publishes `/cmd_vel`.** |
| `/hw/software_stop` | **GCS → Jetson** | `std_srvs/srv/Trigger` | Service | Immediate latched software stop in `hw_control_arbiter` + `STOP,seq` burst to ESP32. |
| `/hw/select_teleop` | **GCS → Jetson** | `std_srvs/srv/Trigger` | Service | Explicit operator request to grant drive ownership to `/teleop/cmd_vel` (rejected if RC override, rail loss, or ESP32 offline). |
| `/hw/select_none` | **GCS → Jetson** | `std_srvs/srv/Trigger` | Service | Returns arbiter to `NONE` (MONITOR) and forces zero output. |
| `/hw/bridge_status` | **Jetson → GCS** | `std_msgs/msg/String` (JSON) | `RELIABLE`, `VOLATILE` (10 Hz) | Authoritative health: `esp32_connected`, `protocol_version`, `rtt_ms`, `active_source`, `arbiter_watchdog_tripped`, `esp32_host_timeout`, `rc_enabled`, `rc_valid`, `rc_ch5`, `rc_override`, `applied_left_pwm`, `applied_right_pwm`, `mech_busy`. |
| `/odom` & `/odometry/filtered` | **Jetson → GCS** | `nav_msgs/msg/Odometry` | `RELIABLE`/`BEST_EFFORT` | Wheel odometry from `esp32_serial_bridge` (and EKF fusion when IMU + encoders active). |
| `/joint_states` | **Jetson → GCS** | `sensor_msgs/msg/JointState` | `BEST_EFFORT`, `VOLATILE` | 4-wheel angular position (rad) & velocity (rad/s) computed from `ENC` deltas so GCS displays real wheel RPM with zero UI changes. |
| `/wheel_ticks` | **Jetson → GCS** | `std_msgs/msg/Int32MultiArray` | `BEST_EFFORT`, `VOLATILE` | Raw `[FL, FR, RL, RR]` cumulative ticks (or documented order) for bench calibration & diagnostics. |
| `/imu` | **Jetson → GCS** | `sensor_msgs/msg/Imu` | `BEST_EFFORT`, `VOLATILE` | 6-DOF accel + gyro + gravity/game-rotation orientation (NO magnetometer yaw). |
| `/hw/battery_state` | **Jetson → GCS** | `sensor_msgs/msg/BatteryState` | `RELIABLE`, `VOLATILE` | Published only when calibrated ADS1115 hardware is verified; omitted/UNAVAILABLE otherwise. |
| `/scan`, `/map`, `/camera/image` | **Jetson → GCS** | `LaserScan`, `OccupancyGrid`, `Image` | Match sensor drivers (`map`: `TRANSIENT_LOCAL`) | Standard perception & SLAM feeds already supported by `RosWorkerThread`. |

#### Layered Safety & Watchdog Ownership

| Failure / Stop Event | GCS Behavior | Jetson Arbiter & Bridge Behavior | ESP32 Behavior |
|---|---|---|---|
| **Operator Software STOP (Space / Esc / UI button)** | Latches `STOP_LATCHED`, forces `MONITOR`, clears deadman, sends 5× zero `/teleop/cmd_vel` + calls `/hw/software_stop`. | Arbiter immediately latches `active_source='none'`, zeroes output; `esp32_serial_bridge` sends `STOP,seq` immediately (3× burst) and holds `DRIVE,seq,0,0` (or `STOP`). | `stopMotors()` immediately (`PWM=0, DIR=LOW`). |
| **Deadman Released / Focus Lost / App Closed** | Immediately emits zero `/teleop/cmd_vel` (and `/hw/software_stop` on app close). | Arbiter forwards zero immediately (`<= 50 ms`). | Motors zeroed within 1 serial cycle (`<= 50 ms`). |
| **Wi-Fi / LAN Drop (GCS ↔ Jetson)** | `RosWorkerThread` sees `/hw/bridge_status` timeout (`> 1.5–2.0 s`) → `ConnectionState.LOST` → `SafetyManager` enters `LINK_LOST` + `MONITOR`. No auto-resume on reconnect. | `hw_control_arbiter` 300 ms wall-clock watchdog trips (`teleop` stops arriving) → drops to `active_source='none'`, commands zero/STOP to ESP32, requires explicit `/hw/select_teleop` after reconnect. | Receives `STOP` / zero `DRIVE` within `<= 300 ms` of link loss. |
| **Jetson Freeze / Bridge Crash / USB Unplug** | GCS sees `/hw/bridge_status` drop → `LINK_LOST`. | Bridge stops transmitting (or exits cleanly sending `STOP`). | ESP32 `HOST_DRIVE_TIMEOUT_MS = 300 ms` expires → `stopMotors()` unconditionally! |
| **FlySky RC Override (`CH5 > 1500`, if RC fitted)** | Receives `rc_override=true` in `/hw/bridge_status` → `SafetyManager.on_rc_override_changed(True, ch5)` → `RC_OVERRIDE` + `MONITOR`; stays `DISARMED` after RC release. | Arbiter drops `active_source='none'` and stops forwarding teleop; bridge logs override. | ESP32 immediately prioritizes FlySky sticks and ignores host `DRIVE`/`STOP`. |
| **Physical Hardware E-Stop Pressed** | If `battery_state` drops `< 5.0 V` (once ADC exists) → `POWER_RAIL_LOSS`, stays `DISARMED` on restore. | Arbiter drops to `none` on rail loss / aux contact. | **Hardware relay directly cuts 12 V motor power regardless of ESP32/Jetson/GCS state.** |

#### Physical vs. Simulation Profile Isolation

- **Zero edits** to `profile_sim.yaml`, `profile_cac2026.yaml`, `profile_cac2026_manual.yaml`, `profile_cac2026_ops.yaml`, or `/home/lenovo/cac_sim_jazzy`.
- Keep `profile_physical.yaml` defaulting to `transport_mode: "mock"` until commissioning Stage P2. Add a separate explicit `ros2_physical` transport class (`PhysicalRosTransport`) rather than overloading simulation-specific Gazebo watchdog/Nav2 code paths, while sharing pure-Python codecs (`ros_codecs.py`), `SafetyManager`, `TelemetryStore`, and UI panels.
- Extract a shared, repo-local `SafeTeleopCore` (or keep `DriveController` enhanced with arbiter gating) inside `movis_rover_gui` so physical driving does **not** dynamically import `/home/lenovo/cac_sim_jazzy/scripts/safe_teleop_core.py` (which may not exist on the Jetson!).

---

## 9. Safety Gap Register

> **CRITICAL DISCLAIMER:** Software STOP in MOVIS GCS, Jetson arbiter timeouts, and ESP32 serial watchdogs are **software command-inhibition mechanisms only**. **NONE of them constitutes a safety-rated physical Emergency Stop.** A hardwired physical E-stop mushroom switch/relay that directly interrupts motor and actuator power independently of all software and microcontrollers is mandatory at all times.

| ID | Severity | Domain | Gap / Hazard Identified | Source Evidence | Required Mitigation Before Energizing Motors |
|---|---|---|---|---|---|
| **SG-01** | **CRITICAL (Blocker)** | **ESP32 Boot Strapping (`GPIO 12`)** | `MOTOR_DIR_PINS[2] = 12` (`RL DIR`). `GPIO 12` (MTDI) selects ESP32 flash voltage (`VDD_SDIO`) at boot. If Cytron MDD10A pulls `GPIO 12` HIGH at power-on, ESP32 fails to boot or enters bootloop. | `Motor_controller.ino:74`; `Rover_Serial_Controller.ino:47`; `motor_controller_enc.ino:57`; `Rover_Jetson/README.md:118`; `to_test_encoders/README.md:36` | Bench-measure `GPIO 12` voltage at power-on with MDD10A powered. **Strongly recommended:** relocate `RL DIR` to a non-strapping pin (e.g., `GPIO 27`, or `GPIO 23`/`19` if free), or burn `VDD_SDIO=3.3V` eFuse only if relocation is impossible. |
| **SG-02** | **CRITICAL (Blocker)** | **ESP32 Boot Glitch (`GPIO 5`) & Motor Outputs at Reset** | `MOTOR_PWM_PINS[0] = 5` (`FL PWM`). `GPIO 5` is a strapping pin with internal pull-up enabled during ROM boot/reset, and outputs a HIGH pulse before `setup()` calls `ledcWrite(..., 0)`. With 12 V motor power live, **FL wheel can twitch/lunge on ESP32 boot, brownout, or USB serial open**. | `Motor_controller.ino:70`; `Rover_Serial_Controller.ino:46`; `motor_controller_enc.ino:56` | Measure `GPIO 5` (and `4, 18, 21`) on oscilloscope/DMM during ESP32 reset with motor power OFF. Relocate `FL PWM` off `GPIO 5` (e.g., to `GPIO 19`/`23`/`27`), add external `10 kΩ` pull-down resistors on all 4 PWM lines, and verify motor power is disabled by hardware E-stop during ESP32 boot. |
| **SG-03** | **CRITICAL (Blocker)** | **Stale Command Latch Defeating Watchdog** | `esp32_rover_bridge.py:161,308-338` keeps sending the last non-zero `DRIVE` command at 20 Hz for **`cmd_timeout_sec = 1.2 s`** after `/cmd_vel` stops, extending runaway time to **`1.5 s`** (5× the 300 ms safety spec). | `esp32_rover_bridge.py:161,308-338` | Never deploy `esp32_rover_bridge.py` as-is. Enforce `<= 250–300 ms` input timeout in Jetson arbiter and bridge, and keep sending `DRIVE,seq,0,0` / `STOP` when idle so link liveness stays verifiable. |
| **SG-04** | **CRITICAL (Blocker)** | **Unverified Encoder & I2C Logic Voltages (5 V vs 3.3 V)** | (a) OE-775 encoder pull-up/output voltage into ESP32 GPIOs `25,26,32,33,34,35,36,39` is undocumented — ESP32 pins are **3.3 V max (NOT 5 V tolerant)**. (b) `profile_physical.yaml:20` flags **ADS1115 (5 V) vs Jetson/IMU (3.3 V) I2C bus voltage**; 5 V I2C pull-ups can permanently damage Jetson Orin Nano pins. | `motor_controller_enc.ino:66-67`; `profile_physical.yaml:20` | Measure all encoder A/B high voltages and Jetson I2C SDA/SCL voltages with a multimeter before connecting to ESP32/Jetson; install bidirectional 3.3 V/5 V level shifters or power encoders/ADC from 3.3 V as verified by datasheets. |
| **SG-05** | **CRITICAL (Blocker)** | **Unverified Physical E-Stop & Missing Power Feedback** | Physical E-stop relay wiring is undocumented (`aux_estop_contact_installed: false`). Zero ADS1115 / battery voltage code exists in embedded repo despite `profile_physical.yaml:76` claiming `battery_monitoring_available: true`. | `profile_physical.yaml:76-81`; `Rover_Jetson/README.md:3,105` | Physically verify mushroom E-stop breaks 12 V motor/actuator rail cleanly under load with logic staying alive (or cleanly isolated). Until calibrated power node exists, GCS physical profile must honestly report Power ADC as `UNAVAILABLE`. |
| **SG-06** | **HIGH** | **USB Isolator Ground Loop & Common GND** | `profile_physical.yaml:21` flags a potential ground loop between Jetson 40-pin GND and Common Bus GND bypassing the USB isolator, while `Rover_Jetson/README.md:36` requires ESP32 and MDD10A to share logic GND. | `profile_physical.yaml:21`; `Rover_Jetson/README.md:36` | Perform power-off continuity audit across Jetson GND, USB isolator input/output GND, ESP32 GND, MDD10A logic GND, and 12 V battery negative before powering up. |
| **SG-07** | **HIGH** | **Firmware Fragmentation & Protocol Mismatch** | Three incompatible ESP32 sketches (`Motor_controller.ino`, `Rover_Serial_Controller.ino`, `motor_controller_enc.ino`) exist with no verification of which build is flashed on the rover. `rover_keyboard_bridge.py` fails silently into `NO_TELEMETRY` on v1 sketches; `esp32_rover_bridge.py` skips `HELLO_ACK` verification. | `Motor_controller.ino:805`; `Rover_Serial_Controller.ino:321`; `motor_controller_enc.ino:467`; `rover_keyboard_bridge.py:123`; `esp32_rover_bridge.py:209` | Consolidate into one versioned firmware (`HELLO_ACK,2,...`), require strict protocol/version handshake in the Jetson bridge, and refuse to arm if firmware ID/version does not match. |
| **SG-08** | **HIGH** | **Uncalibrated Motor Directions & Aggressive `min_pwm=80` Jump** | `MOTOR_INVERT[4]` is `{false,false,false,false}` in all 4 sketches. `esp32_rover_bridge.py:42-45,160` jumps immediately to `PWM = 80` (~31% duty) for any `|v| >= 1e-4 m/s`. | `Motor_controller.ino:79-81`; `Rover_Serial_Controller.ino:51`; `esp32_rover_bridge.py:42-45,160` | Put rover on jack stands (wheels off ground), verify each wheel direction with low PWM (`<= 40–60`), record `MOTOR_INVERT`, and remove/reduce the `min_pwm = 80` jump in favor of smooth velocity ramping or closed-loop PI wheel speed control. |
| **SG-09** | **HIGH** | **No Direction-Reversal Dead-Time in Controller Firmware** | `Motor_test.ino:67,159-169` pauses `200 ms` on direction reversal to protect Cytron MDD10A drivers and gearboxes, but none of the three operational controller firmwares enforce reversal dead-time or PWM slew-rate limiting. | `Motor_test.ino:67,159-169` vs `Motor_controller.ino:239-263`, `Rover_Serial_Controller.ino:145-160` | Add non-blocking per-motor reversal dead-time (e.g., 100–200 ms zero PWM dwell before toggling `DIR`) and/or slew-rate limiting in unified ESP32 firmware. |
| **SG-10** | **HIGH** | **Floating Input-Only Encoder Pins (GPIOs 34–39) & ISR Flood Risk** | GPIOs `34, 35, 36, 39` have no internal pull-ups (`motor_controller_enc.ino:119-121`). Disconnected or open-drain encoders without external pull-ups induce 50/60 Hz noise, causing tick drift and potentially flooding `attachInterrupt(..., CHANGE)` ISRs. | `motor_controller_enc.ino:119-126`; `to_test_encoders/README.md:35` | Confirm OE-775 output stage (push-pull vs open-drain), add external `4.7–10 kΩ` pull-ups to `3.3 V` (plus optional RC debounce) on GPIOs 34/35/36/39 if open-drain, and consider ESP32 hardware PCNT peripheral to eliminate ISR CPU load. |
| **SG-11** | **MEDIUM** | **Serial Line Overflow Parser Bug & Unhandled Disconnect in ROS Bridge** | (a) ESP32 sketches clear `serialInput` at 120 chars without waiting for `\n`, allowing truncated garbage tails to execute. (b) `esp32_rover_bridge.py` lacks `try/except SerialException` and crashes on USB unplug. (c) `STOP` and `DRIVE` are unacknowledged; sequence numbers are ignored. | `Motor_controller.ino:983-989`; `motor_controller_enc.ino:542-546`; `esp32_rover_bridge.py:225,271-274` | Add `discardUntilNewline` state in ESP32 serial parser; wrap all pyserial I/O in exception/reconnect logic with immediate fault reporting in Jetson bridge; echo applied state + command seq/watchdog status in telemetry. |
| **SG-12** | **MEDIUM** | **RC Override Architecture Conflict & Unimplemented Actuators** | `Motor_controller.ino` / `motor_controller_enc.ino` / `SafetyManager` assume FlySky RC override, while `Rover_Jetson` states no RC transmitter exists. Actuators have zero firmware implementation vs `physical_2servo` GCS config. | `Rover_Jetson/README.md:3` vs `Motor_controller.ino:10-12`; `profile_physical.yaml:50-73` | Obtain formal hardware sign-off on RC transmitter presence and actuator hardware; keep `mechanisms_enabled: false` until physical actuators are built, wired, and current-limited. |
| **SG-13** | **MEDIUM** | **BNO085 Magnetometer / Compass Rule Violation** | `read_imu.py:25-26` enables `BNO_REPORT_MAGNETOMETER` and 9-DOF `BNO_REPORT_ROTATION_VECTOR` (uses magnetic north), conflicting with CAC no-compass rule and `profile_physical.yaml` (`LSM6DSO`). | `Rover_Jetson/read_imu.py:23-26`; `ros_worker.py:783` | Confirm physical IMU chip; if BNO085, use `BNO_REPORT_GAME_ROTATION_VECTOR` (6-DOF) only and disable magnetometer reporting. |
| **SG-14** | **LOW** | **Boot Banner Pin Swap & `DiffDriveOdom` Default Args** | `Motor_controller.ino:1143` prints `MOTOR_FR=PWM16_DIR4` instead of `PWM4_DIR16`. `esp32_rover_bridge.py:77-80` `DiffDriveOdom` defaults swap FR/RL indices relative to firmware `c0..c3`. | `Motor_controller.ino:1143`; `esp32_rover_bridge.py:77-80` | Fix banner in unified firmware and standardize `[FL, FR, RL, RR]` ordering across firmware `ENC` telemetry and bridge. |

---

## 10. Exact Implementation Steps (Priority Order)

Do **not** begin implementation until this audit is reviewed and hardware unknowns (Section 12) are confirmed.

1. **P0 — Hardware Team Sign-Off & Bench Electrical Audit (Zero Software Motion):**
   - Resolve all critical unknowns in Section 12 (RC receiver presence, exact IMU chip, actuator type, OE-775 encoder voltage, ADS1115 presence, physical E-stop verification).
   - Measure `GPIO 12`, `GPIO 5`, I2C bus voltage, encoder signal voltage, and GND continuity with power OFF / logic-only. Relocate `GPIO 12` (and `GPIO 5` if glitching) or fit external pull-downs as required.
2. **P1 — Consolidate Unified ESP32 Firmware (`rover_controller_v2.ino`):**
   - Merge `Rover_Serial_Controller.ino` + `motor_controller_enc.ino` into one canonical firmware with:
     - Explicit protocol version (`HELLO_ACK,2,ESP32_ROVER,ENC_STATE`), compile-time `RC_ENABLED` flag (matching confirmed hardware),
     - Unified `STATE,seq,applied_l,applied_r,mode,rc_ch5,fault_mask` + `ENC,ts_ms,fl,fr,rl,rr` telemetry at `20 Hz` (consistent `[FL, FR, RL, RR]` ordering!),
     - Non-blocking reversal dead-time (`150–200 ms`), `discardUntilNewline` overflow guard, `[SAFETY] HOST_TIMEOUT` reporting, and fixed FR boot banner.
   - Keep `MECHANISM_ACTIONS_ENABLED = false` until actuators are confirmed.
3. **P2 — Build Dedicated Jetson ROS 2 Hardware Bridge Package (`movis_hw_bridge`):**
   - Implement `hw_control_arbiter` (sole drive owner, `/teleop/cmd_vel` input, `/hw/select_teleop`, `/hw/select_none`, `/hw/software_stop`, `300 ms` wall-clock watchdog, zero-reset latch).
   - Implement `esp32_serial_bridge` (strict `HELLO_ACK` validation, continuous `20 Hz` `DRIVE`/`STOP` feed, `<= 250 ms` input timeout, safe PWM scaling without aggressive `min_pwm=80` jump, `SerialException` recovery, `/odom` + `/joint_states` + `/wheel_ticks` + `/hw/bridge_status` publishing, periodic `PING` RTT).
   - Add udev rules for stable `/dev/movis_esp32` and `/dev/movis_lidar` symlinks.
4. **P3 — Implement Jetson 6-DOF IMU ROS 2 Node (`jetson_imu_node`) & Optional Power Node:**
   - Wrap the confirmed IMU (BNO085 in **6-DOF `GAME_ROTATION_VECTOR` mode, no magnetometer**, or LSM6DSO) in a resilient ROS 2 node publishing `/imu` (`sensor_msgs/Imu`) with `imu_link` TF.
   - Add `jetson_power_node` (`/hw/battery_state`) only if ADS1115 hardware is confirmed and bench-calibrated.
5. **P4 — Extend MOVIS GCS for Opt-In `ros2_physical` Transport (Strict Isolation):**
   - Keep `profile_physical.yaml` default `transport_mode: "mock"` and all simulation/CAC profiles 100% untouched.
   - Decouple a shared GCS-internal `SafeTeleopCore` from `/home/lenovo/cac_sim_jazzy` so physical driving works standalone on Jetson/laptop.
   - Add `PhysicalRosTransport` / physical worker support consuming `/hw/bridge_status`, `/hw/battery_state`, `/odom`, `/joint_states`, `/imu`, `/scan`, `/map`, `/camera/image` and publishing ONLY `/teleop/cmd_vel` + `/hw/*` services; map `DataStatus.LIVE` cleanly in `TelemetryPanel` and feed `SafetyManager.on_rc_override_changed` & `on_power_rail_loss_changed`.
6. **P5 — Bench & Jack-Stand Calibration (Update Physical Profile Parameters):**
   - Run wheel-direction calibration (`MOTOR_INVERT`), 1 m roll-test (`ticks_per_meter`, `wheel_radius_m`), turn-in-place calibration (`effective_track_width_m`), and update `profile_physical.yaml` verification flags only after passing all Section 11 tests.

---

## 11. Tests Needed Before Hardware Commissioning

### 11.1 Offline / Automated Software Tests (No Hardware Required)

1. **ESP32 Protocol Parser & State-Machine Unit Tests:** Verify `HELLO,1`, `PING`, `DRIVE` bounds `[-255, 255]`, `STOP`, `ZERO_ENC`, line overflow `> 120` bytes (must discard until `\n`), malformed lines, 300 ms watchdog expiration, and direction-reversal dead-time.
2. **Jetson Bridge & Arbiter Unit Tests (Mocked PTY / Fake Serial):**
   - Handshake rejects wrong protocol version or silent port.
   - `hw_control_arbiter` boots in `active_source='none'`, rejects motion until `/hw/select_teleop`, trips within `300 ms` of `/teleop/cmd_vel` dropout, and never auto-resumes.
   - `/hw/software_stop` emits immediate `STOP` burst and latches `none`.
   - `esp32_serial_bridge` handles simulated `SerialException` unplug cleanly without crashing, zeroes outputs, and publishes `esp32_connected=false`.
   - Encoder tick deltas produce accurate `/odom` pose/twist and `/joint_states` wheel RPM across forward, reverse, spin-left, spin-right, and `millis()` rollover.
3. **MOVIS GCS Automated Regression Suite (`pytest`):**
   - All existing simulation/CAC tests pass unchanged (`test_config_and_profiles.py`, `test_cac2026_phase2a.py`, `test_phase3_cac_manual.py`, `test_phase4_autonomy_actuators.py`, `test_ros_transport.py`, `test_safety_manager.py`).
   - Physical profile tests verify: `serial_port` remains forbidden, `/cmd_vel` remains forbidden, `physical` defaults to `mock`, `ros2_physical` handles `RC_OVERRIDE`, `POWER_RAIL_LOSS`, `LINK_LOST`, `STOP_LATCHED`, and zero auto-resume.

### 11.2 Bench & Jack-Stand Hardware Verification Tests (Staged, Wheels Off Ground First)

1. **Electrical Safety Sign-Off (Power OFF → Logic-Only):**
   - Verify E-stop cuts 12 V rail to all MDD10A boards; measure `GPIO 12` & `GPIO 5` during boot/reset; verify encoder A/B logic high `<= 3.3 V`; verify I2C SDA/SCL `<= 3.3 V`; verify ground isolation / no USB isolator ground loop.
2. **ESP32 Reset Glitch Test (Rover on Jack Stands, E-Stop Ready):**
   - Power-cycle ESP32 and open/close USB serial port 10× while observing wheels; confirm **zero uncommanded motor twitch**.
3. **Read-Only Telemetry Test (E-Stop Pressed / Motor Power OFF):**
   - Launch Jetson bridge + IMU node + GCS in MONITOR mode; verify live `/hw/bridge_status`, RTT (`PING`/`PONG`), `/imu` 6-DOF roll/pitch/gyro (yaw `N/A`), and manually spin each wheel forward to confirm all 4 encoder channels count `+` (~2,800 ticks/rev) and appear on `/wheel_ticks` and `/joint_states`.
4. **Individual Wheel Direction & Low-PWM Test (Jack Stands, `max_pwm <= 60`):**
   - Verify FL, FR, RL, RR spin physically forward on positive command; confirm `MOTOR_INVERT` values; verify spin-left (`+ang_z`) runs left reverse / right forward.
5. **Fault & Watchdog Kill Tests (Jack Stands, Low Speed):**
   - While spinning slowly: (a) release GCS deadman → stop `< 100 ms`; (b) press GCS Space/STOP → stop `< 100 ms` + latched; (c) unplug USB cable from Jetson → ESP32 stops wheels in `<= 300 ms`; (d) disconnect GCS Wi-Fi/kill GCS → Jetson arbiter stops wheels in `<= 300 ms`; (e) toggle FlySky `CH5 > 1500` (if fitted) → immediate RC takeover + GCS locked out; (f) press physical E-stop → immediate power loss; confirm **zero auto-resume** on every recovery.
6. **Floor Calibration & Supervised Low-Speed Ground Test (Clear Area, Spotter on Physical E-Stop):**
   - Roll rover exactly `1.00 m` straight and verify `ticks_per_meter` within `< 2%`; perform `360°` turn-in-place to calibrate `effective_track_width_m`; verify `max_linear_mps` (`0.10–0.25 m/s`) before any SLAM/navigation testing.

---

## 12. Unknowns Requiring Confirmation from the Hardware Team

Every item below cannot be determined from the source code and must be explicitly confirmed before implementation/commissioning:

1. **Flashed ESP32 Firmware:** Which exact `.ino` file (if any) is currently flashed on the rover's ESP32 (`Motor_controller.ino`, `Rover_Serial_Controller.ino`, `motor_controller_enc.ino`, or another build)?
2. **FlySky RC Receiver Presence:** Is the FlySky FS-iA10B receiver physically installed on the rover (`Motor_controller.ino` / `profile_physical.yaml`), or is the rover strictly Jetson-serial + physical E-stop (`Rover_Jetson/README.md:3`)?
3. **GPIO 12 & GPIO 5 Wiring Flexibility:** Can `RL DIR` (`GPIO 12`) and `FL PWM` (`GPIO 5`) be moved to non-strapping pins on the ESP32 wiring harness, and are external pull-down resistors fitted on the MDD10A PWM inputs?
4. **OE-775 Encoder Electrical Specs:** What supply voltage powers the OE-775 encoders (3.3 V or 5 V), are outputs push-pull or open-drain, and are external pull-ups / level shifters fitted for GPIOs `34, 35, 36, 39`?
5. **Physical IMU Model & Mounting:** Is the physical IMU a **BNO085** (`Rover_Jetson/read_imu.py`), an **LSM6DSO** (`profile_physical.yaml:20`), or a RealSense internal IMU? What is its mounting orientation (`base_link -> imu_link`) and I2C bus number/voltage?
6. **Physical Actuator / Excavation Mechanism:** Does the physical rover have **2 open-loop RC servos** (`profile_physical.yaml`), a **3-DOF loader/hopper** (`cac2026_ops`), linear actuators, or no mechanism yet? Which controller (ESP32 vs Jetson/PCA9685) drives them, and what feedback/limit switches exist?
7. **Battery & Power Monitoring Hardware:** Is an **ADS1115** (and current shunts/voltage divider) actually wired to the Jetson? What battery chemistry/cell count (3S/4S LiPo/LiFePO4) and 5 V vs 3.3 V I2C level shifting are installed?
8. **Physical E-Stop Wiring:** Does the mushroom E-stop interrupt the 12 V motor/actuator bus via a hardwired relay while keeping Jetson/ESP32 logic powered? Is an auxiliary E-stop status contact wired to Jetson/ESP32?
9. **USB Isolator & Grounding Topology:** Is a USB isolator installed between Jetson and ESP32, and is there a confirmed ground path between ESP32 and MDD10A logic GND without creating a ground loop to Jetson 40-pin GND?
10. **Verified Mechanical Geometry & Motor Inversion:** Confirm measured outer wheel diameter (`0.175 m`?), physical track width (`0.66 m`?), gearbox ratio (`100:1`?), and actual `MOTOR_INVERT[4]` polarity for FL, FR, RL, RR.
11. **External `slam` ROS 2 Package:** Where does the team's `slam` package (referenced in `rover_2d_slam.launch.py:24` and `.vscode/settings.json`) live, and what LiDAR/camera hardware (RPLIDAR model, RealSense D435i/D455?) is physically mounted on the rover?
