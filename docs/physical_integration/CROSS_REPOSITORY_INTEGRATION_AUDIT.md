# MOVIS Physical GCS Integration — Cross-Repository Engineering Audit

- **Audit Date:** 2026-12-10
- **Audit Scope:** Strict read-only source-code and documentation audit for **manual rover control and physical GCS integration**. Autonomous navigation, path planning, and obstacle avoidance are explicitly out of scope (owned by the navigation team).
- **Hardware Execution Status:** **ZERO physical hardware, serial port, firmware flashing, or motor tests were executed during this audit.** Per `Caterpillar_2027_Final/docs/PROJECT_STATUS.md:5-6` and `docs/JETSON.md:3-5`, nothing in `final-implementation` has yet run on a physical Jetson or physical rover. Simulation test results do **not** establish hardware readiness.

## Repositories & Commits Audited

| Repository | Path | Branch | HEAD Commit | Role |
|---|---|---|---|---|
| **MOVIS GCS** | `/home/lenovo/movis_rover_gui` | `main` (working tree preserved) | `4ba81bc` (+ Phase 5 upgrades) | PySide6/Qt desktop Ground Control Station |
| **Final Implementation** | `/home/lenovo/Caterpillar_2027_Final` | `final-implementation` | `34f7816` | ROS 2 Jazzy hardware drivers, `velocity_gate`, `esp32_bridge`, Jetson deploy scripts, firmware |
| **Embedded Source** | `/home/lenovo/Caterpillar_2027_Embedded-Codes` | `Embedded-Codes` | `6bf9085` | Standalone ESP32 firmware & bench bridge repository |

> **Cross-Repository Diff Finding:** `Rover_Esp32/` is **100% byte-identical** between `Caterpillar_2027_Final` and `Caterpillar_2027_Embedded-Codes`. In `Rover_Jetson/`, only `README.md` differs (the `final-implementation` branch adds Windows/Linux port instructions and CP2102 troubleshooting). `Caterpillar_2027_Final` additionally contains the packaged ROS 2 hardware stack (`src/cac_sim/cac_sim/{velocity_gate.py,esp32_bridge.py,bno085_node.py,mechanism_bridge.py}`), `Bot_Code/`, `firmware/mechanism_esp32/`, `launch/cac_{drivers,hardware}.launch.py`, and `deploy/`.

---

## Executive Summary

1. **Maximum-Reuse Verdict:** `Caterpillar_2027_Final` (`final-implementation`) already implements a clean, unit-tested ROS 2 hardware drive path (`velocity_gate` → `/cmd_vel_safe` → `esp32_bridge` → USB 115200 baud ASCII → `motor_controller_enc.ino` → Cytron MDD10A). We should **reuse this ROS 2 stack directly** and **never** put `pyserial` in the GCS or create a duplicate Jetson watchdog/arbiter.
2. **Matching Firmware:** **`Rover_Esp32/to_test_encoders/motor_controller_enc.ino`** is the **only** ESP32 firmware that matches `esp32_bridge.py` (20 Hz `ENC` + `RC` telemetry, `ZERO_ENC`, 300 ms host watchdog, optional FlySky CH5 override that still permits host control when the RC receiver is off).
3. **Why Publishing Directly to `/cmd_vel` Is Unsafe Today:**
   - `velocity_gate` (`src/cac_sim/cac_sim/velocity_gate.py:76`) subscribes to a single `/cmd_vel` topic with **no source arbitration** between autonomous Nav2/mission publishers and manual GCS teleop.
   - `cac_drivers.launch.py:58` and `cac_hardware.launch.py:81` unconditionally pass all five `bringup.REQUIRED_SENSORS` (`/odom_raw`, `/odometry/filtered`, `/scan`, `/imu`, `/camera/camera_info`) to `velocity_gate`, causing `velocity_gate` to **permanently hold zero velocity** whenever run standalone (`cac_drivers.launch.py` has no EKF for `/odometry/filtered`) or during bench tests with optional sensors disabled (`lidar:=false camera:=false imu:=false`).
   - `esp32_bridge.py:296-304` parses FlySky `RC,ch5,...` override frames but **only logs them** (never publishes RC override state or ESP32 serial link health to ROS 2).
   - MOVIS GCS intentionally enforces `profile_physical.yaml` as mock-only (`config_loader.py:252-256`, `ros_transport.py:50-54`) and blocks direct `/cmd_vel` publishing (`ros_codecs.py:113-126`).
4. **Recommended Target Architecture:** Keep `profile_physical.yaml` mock-default and all simulation/CAC profiles isolated and unchanged. Add an opt-in physical manual GCS profile (`profile_physical_manual.yaml`) talking over ROS 2 DDS to a **minimally extended `velocity_gate`** (adding `/teleop/cmd_vel` + source ownership + `/velocity_gate/status` inside the single existing gate) and **`esp32_bridge`** (publishing `/esp32/status` with RC override & link health). Zero duplicate arbiters, zero duplicate watchdogs, and zero autonomous navigation required to drive manually.

---

## 1. Existing Architecture Diagram

```text
+======================================================================================+
|  MOVIS GCS (Operator Laptop or Jetson UI)  [/home/lenovo/movis_rover_gui]            |
|                                                                                      |
|  [MainWindow / DrivePanel / TopStatusBar]                                            |
|        |                                                                             |
|        v                                                                             |
|  [SafetyManager] <---> [ControlModeManager] <---> [DriveController / CacManualCtrl]  |
|        |                                                                             |
|        +-- profile_physical.yaml ---------> [MockTransport] (STRICTLY OFFLINE ONLY)  |
|        +-- profile_sim / cac2026* --------> [RosTransport] -> [RosWorkerThread]      |
|                                              (REJECTS profile == 'physical')         |
|  NOTE: HardwareBridgeContract (comms/hardware_interface.py) is contract-only;        |
|        NO live physical ROS 2 transport or Jetson serial code exists in GCS.         |
+======================================================================================+
                                     (NO LIVE LINK YET)
                                             :
                                             :  ROS 2 Jazzy DDS (ROS_DOMAIN_ID=27)
                                             v
+======================================================================================+
|  JETSON ORIN NANO  [/home/lenovo/Caterpillar_2027_Final @ final-implementation]        |
|                                                                                      |
|  Optional Autonomy (OFF by default in cac_hardware.launch.py):                       |
|    [Nav2 / field_mission] --/cmd_vel (Twist)-->+                                     |
|                                                |  (NO SOURCE ARBITER!)               |
|  Manual CLI today (teleop_twist_keyboard) ---->+                                     |
|                                                v                                     |
|  +-------------------------------------------------------------------------------+   |
|  | velocity_gate (cac_sim/velocity_gate.py)                                      |   |
|  |   IN : /cmd_vel (Twist), /estop (Empty), /mission/stop (Empty)                |   |
|  |        REQUIRED_SENSORS: /odom_raw, /odometry/filtered, /scan, /imu,          |   |
|  |                          /camera/camera_info (ALL 5 required!)                |   |
|  |   SRV: /velocity_gate/stop (Trigger), /velocity_gate/resume (Trigger)         |   |
|  |   OUT: /cmd_vel_safe (Twist @ 20 Hz), /velocity_gate/hold (String @ 20 Hz)    |   |
|  |   WD : 0.30 s cmd timeout | clamp: max_v=0.30 m/s, max_w=0.60 rad/s           |   |
|  +-------------------------------------------------------------------------------+   |
|                                      | /cmd_vel_safe (Twist, depth 10)               |
|                                      v                                               |
|  +-------------------------------------------------------------------------------+   |
|  | esp32_bridge (cac_sim/esp32_bridge.py, respawn=True)                          |   |
|  |   IN : /cmd_vel_safe (Twist, timeout=0.5 s in launch / 1.2 s node default)    |   |
|  |   OUT: /odom_raw (Odometry), /wheel_ticks (Int32MultiArray)                   |   |
|  |   GAP: RC override only logged; no /esp32/status; no /joint_states            |   |
|  |   SER: /dev/cac_esp32 @ 115200 8N1 (dtr=False, rts=False), 20 Hz TX           |   |
|  +-------------------------------------------------------------------------------+   |
|                                      | USB Serial (CP2102)                           |
|                                      | TX: HELLO,1 | ZERO_ENC | DRIVE,seq,L,R | STOP |
|                                      | RX: HELLO_ACK | RC,ch5,L,R | ENC,ts,c0..c3    |
|                                      v                                               |
|  Sensors (optional in cac_drivers.launch.py):                                        |
|    RPLIDAR A3M1 (/dev/cac_lidar) -> /scan                                            |
|    RealSense D435i               -> /camera/{image,depth,camera_info,points}         |
|    BNO085 (I2C, untested)        -> /imu (6-DOF GAME rot vec, no magnetometer)       |
|    robot_localization EKF        -> /odometry/filtered + TF odom->base_footprint     |
|    mechanism_bridge (optional)   -> /dev/cac_mechanism (2nd ESP32, 4-DOF arm)        |
+======================================================================================+
                                       |
                                       v
+======================================================================================+
|  DRIVE ESP32-WROOM-32  [Rover_Esp32/to_test_encoders/motor_controller_enc.ino]       |
|                                                                                      |
|  Serial2 RX GPIO 13 (115200): FlySky FS-iA10B iBUS (optional; CH5 > 1500 overrides)  |
|  Watchdogs: HOST_DRIVE_TIMEOUT_MS = 300 ms | IBUS_TIMEOUT_MS = 300 ms                |
|  Encoders : 4x ISR quadrature on (25,26), (32,33), (39,36), (34,35) @ 20 Hz          |
|  PWM/DIR  : FL(5,17) FR(4,16) RL(18,12) RR(21,22) @ 20 kHz 8-bit                     |
|                                      |                                               |
|                                      v                                               |
|  2x Cytron MDD10A Motor Drivers --[PHYSICAL E-STOP CUTS MOTOR POWER]--> 4x DC Motors |
+======================================================================================+

Standalone Non-ROS Bench Tools (Caterpillar_2027_Embedded-Codes & Final):
  - Rover_Jetson/Motor_test/Motor_test.ino                  (Arduino Serial Monitor test)
  - Rover_Jetson/rover_keyboard_bridge.py  <-> Rover_Serial_Controller.ino (no encoders, latched keys)
  - Bot_Code/bot_bridge.py                 <-> Bot_Code.ino                (10 Hz encoders, 8 cm wheel)
```

---

## 2. Exact Manual Command Path (End-to-End Trace)

### 2.1 Current Physical Drive Chain in `Caterpillar_2027_Final`

| Hop | Component & Source Reference | Interface / Message Type / QoS | Rates, Limits & Watchdog Behavior |
|---|---|---|---|
| **1. Input** | Currently any publisher to `/cmd_vel` (e.g., `teleop_twist_keyboard`, Nav2, or mission). **GCS is not yet connected.** | Topic `/cmd_vel` (`geometry_msgs/msg/Twist`, default Reliable / Volatile, depth 10) | Single un-arbitrated topic (`velocity_gate.py:76`). |
| **2. Safety Gate** | `VelocityGateNode` + `Gate` in `Caterpillar_2027_Final/src/cac_sim/cac_sim/velocity_gate.py:16-145` | **Subs:** `/cmd_vel` (`Twist`, d=10), `/estop` (`std_msgs/Empty`, d=10), `/mission/stop` (`std_msgs/Empty`, d=10), plus sensor watch topics (`qos_profile_sensor_data`, lines 83-90).<br>**Srvs:** `/velocity_gate/stop` (`std_srvs/Trigger`), `/velocity_gate/resume` (`std_srvs/Trigger`).<br>**Pubs:** `/cmd_vel_safe` (`Twist`, d=10), `/velocity_gate/hold` (`std_msgs/String`, d=10). | **Output rate:** 20 Hz (`0.05 s` timer, line 94).<br>**Timeout:** `0.30 s` (`timeout` default, line 71).<br>**Clamps:** `max_v=0.30 m/s`, `max_w=0.60 rad/s` (lines 72-73); non-finite forced to `0.0` (lines 28-29).<br>**STOP latch:** `/estop` or `/velocity_gate/stop` latches stopped until `/velocity_gate/resume`, and resume requires a fresh command (lines 38-46).<br>**`/mission/stop`:** pauses output for `3.0 s` then releases automatically (lines 48-51, 78).<br>**Sensor-silence hold:** zeros output whenever any topic in `require` is unseen or older than its budget (lines 53-62). |
| **3. Serial Bridge** | `Esp32RoverBridge` + `twist_to_pwm` + `DiffDriveOdom` in `Caterpillar_2027_Final/src/cac_sim/cac_sim/esp32_bridge.py:21-367` | **Sub:** `/cmd_vel_safe` (`Twist`, d=10; remapped via `cmd_vel_topic` param in `cac_drivers.launch.py:61`).<br>**Pubs:** `/odom_raw` (`nav_msgs/Odometry`, d=10; `publish_tf=False`), `/wheel_ticks` (`std_msgs/Int32MultiArray`, d=10). | **TX rate:** 20 Hz (`0.05 s` timer, line 221).<br>**Cmd timeout:** `0.5 s` in `cac_drivers.launch.py:65` (`1.2 s` node default, line 165).<br>**PWM scaling:** `twist_to_pwm` (lines 21-51) scales left/right proportionally with `min_pwm=80`, `max_pwm=120` (`cac_drivers.launch.py:97-98`; node default `max_pwm=160`), `max_wheel_speed=0.42 m/s`.<br>**Idle optimization:** When `left==0 and right==0`, sends `STOP,<seq>` **once** (`_stopped_sent=True`, lines 334-342) and goes silent until non-zero.<br>**Reconnect:** None in-process; relies on ROS `respawn=True` (`cac_drivers.launch.py:59`). |
| **4. Serial Protocol** | USB UART (`/dev/cac_esp32` via `deploy/99-cac-serial.rules:6`) | **115200 baud, 8N1, ASCII `\n`-terminated**, opened with `dtr=False, rts=False` (`esp32_bridge.py:199-200`).<br>**Startup:** `HELLO,1\n`, `ZERO_ENC\n`, `STOP,0\n` (line 213).<br>**Drive:** `DRIVE,<seq>,<left_pwm>,<right_pwm>\n` (`-255..255`).<br>**Stop:** `STOP,<seq>\n`.<br>**RX:** `HELLO_ACK,1,ESP32_ROVER,1`, `RC,<ch5>,<L>,<R>`, `ENC,<ts_ms>,<c0>,<c1>,<c2>,<c3>`. | **Framing:** Plain ASCII CSV (no CRC/checksum; line buffer discarded if `> 120` chars in `motor_controller_enc.ino:542-546`).<br>**Watchdog feed:** 20 Hz `DRIVE` keeps 300 ms MCU watchdog alive while moving. |
| **5. ESP32 Firmware** | `Rover_Esp32/to_test_encoders/motor_controller_enc.ino:1-635` | USB Serial + optional FlySky iBUS on `Serial2` RX `GPIO 13` (`115200` baud, line 612). | **Priority (`updateDriveSource`, lines 580-596):**<br>1. `mechanismBusy` → `stopMotors()`<br>2. `receiverValid && receiverCH5 > 1500` → RC override (`driveMotors(receiverLeft, receiverRight)`)<br>3. `!hostDriveReceived \|\| millis() - lastHostDriveTime > 300` → `stopMotors()`<br>4. Else → `driveMotors(hostLeft, hostRight)`<br>**Host drive works even when FlySky RC is OFF** (`!receiverValid`).<br>**`STOP,n` (lines 508-517):** zeroes host targets and calls `stopMotors()` immediately unless RC override is active.<br>**Telemetry:** `RC,...` and `ENC,...` at **20 Hz** (`TELEMETRY_INTERVAL_MS=50`, lines 555-574). |
| **6. Motor Drivers** | 2× Cytron MDD10A (PWM + DIR) | 20 kHz, 8-bit LEDC PWM (`0..255`) + `HIGH`/`LOW` DIR (`motor_controller_enc.ino:51-58, 224-259`). | **Physical E-Stop** (hardware mushroom switch/relay) must independently cut motor power (`docs/ROVER_DAY.md:22`). |

### 2.2 Manual Control Compatibility Assessment (Can `final-implementation` Accept Manual GCS Commands Without Autonomy?)

**YES — with three mandatory fixes before live use:**

1. **`cac_hardware.launch.py` already keeps autonomy OFF by default:** `navigation:=false`, `mission:=false`, `autonomy:=false` (`cac_hardware.launch.py:126-131`), and `deploy/start_rover.sh` without `--navigation` or `--competition` launches drivers + EKF + markers + `velocity_gate` with no Nav2 or mission node (`start_rover.sh:3, 16, 121-124`).
2. **Blocker #1 — `REQUIRED_SENSORS` holds manual bench/partial-sensor operation:** Both `cac_drivers.launch.py:58` and `cac_hardware.launch.py:81` hardcode `bringup.REQUIRED_SENSORS = ['/odom_raw:0.5', '/odometry/filtered:0.5', '/scan:0.6', '/imu:0.5', '/camera/camera_info:1.5']` (`bringup.py:200-201`). Running `cac_drivers.launch.py` standalone (no EKF) or setting `lidar:=false camera:=false imu:=false` causes `velocity_gate` to **permanently hold zero velocity** (`velocity_gate.py:60-61`), even though `cac_drivers.launch.py:101-103` exposes flags to turn those drivers off!
3. **Blocker #2 — No `/cmd_vel` source arbitration:** Publishing GCS commands directly to `/cmd_vel` is **NOT safe** if Nav2 or any mission/calibration node can also publish to `/cmd_vel` (competing Twist streams cause jerky or uncommanded motion, and MOVIS GCS's `validate_ros_drive_topic` explicitly forbids `/cmd_vel` in `movis_gcs/comms/ros_codecs.py:113-126`). Manual GCS commands should publish to `/teleop/cmd_vel` and require explicit mode ownership inside `velocity_gate` (with `start_stopped:=true` on startup).
4. **Blocker #3 — Missing hardware feedback to GCS `SafetyManager`:** `esp32_bridge.py` does not publish RC override (`CH5 > 1500`) or ESP32 serial link status to ROS 2, and `velocity_gate.py` only publishes a plain hold-reason string on `/velocity_gate/hold` rather than a structured state message distinguishing `STOP_LATCHED` vs `SENSOR_HOLD` vs `ACTIVE_SOURCE`.

### 2.3 Mode Ownership, STOP, Disconnect, Timeout, Re-Arm & Zero-Command Behavior

| Safety Event | MOVIS GCS Layer (`movis_gcs`) | Jetson Layer (`velocity_gate` + `esp32_bridge`) | MCU Layer (`motor_controller_enc.ino`) |
|---|---|---|---|
| **Startup / Reconnect** | `SafetyManager` starts `DISARMED` + `MONITOR` (`safety_manager.py:42-48`); reconnect never auto-arms (`lines 217-228`). | **Gap:** `start_stopped` defaults `False` (`velocity_gate.py:74`, `cac_hardware.launch.py:120`). Must launch with `start_stopped:=true` for manual GCS! | Starts `hostDriveReceived=false` → `stopMotors()` (`lines 164, 589-594`). |
| **Hold-to-Drive / Release** | `DriveController` / `CacManualController` immediately emits `0.0, 0.0` on release (`drive_controller.py:95-105`, `cac_manual_controller.py:428-430, 494-496`). | `velocity_gate` forwards `0.0, 0.0` at 20 Hz; `esp32_bridge` sends `STOP,<seq>` once (`esp32_bridge.py:334-342`). | `STOP,n` sets `hostLeft=hostRight=0` and calls `stopMotors()` immediately (`lines 508-516`). |
| **Window Focus Loss / App Close** | Emits zero velocity (`on_focus_lost`), and zero + `send_stop` on `on_app_closing` (`drive_controller.py:107-126`). | `velocity_gate` stops within `<= 50 ms` on STOP or `300 ms` on silence. | Stops immediately on `STOP`, or within `300 ms` on silence. |
| **GCS Disconnect / Wi-Fi Drop** | `SafetyManager` transitions to `LINK_LOST` + `MONITOR`, zeroes local drive (`safety_manager.py:230-241`). | `velocity_gate` 300 ms timeout zeroes `/cmd_vel_safe` (`velocity_gate.py:55-56`). | `esp32_bridge` sends `STOP`; if Jetson/USB dies too, MCU 300 ms watchdog stops motors (`line 589`). |
| **SOFTWARE STOP** | Latches `STOP_LATCHED`, forces `MONITOR`, calls transport `send_stop` (`safety_manager.py:157-168`). | Must call `/velocity_gate/stop` (and/or publish `/estop`), latching `velocity_gate` stopped (`velocity_gate.py:38-41`). | Receives `STOP,<seq>`, stops motors (unless FlySky RC CH5 > 1500 is actively overriding). |
| **Explicit Re-Arm** | `SafetyManager.request_rearm` verifies connected, no power loss, no RC override, deadman released, returns to `ARMED` + `MONITOR` (`lines 184-213`). | Calls `/velocity_gate/resume` (`velocity_gate.py:43-46`); gate still outputs `0.0` until a **new** command arrives. | Remains stopped until fresh `DRIVE` frames arrive at `> 3.33 Hz`. |
| **FlySky RC Override (CH5 > 1500)** | `SafetyManager.on_rc_override_changed` locks out GCS into `RC_OVERRIDE` + `MONITOR` (`lines 243-259`). | **Gap:** `esp32_bridge.py:296-304` only logs RC override — must publish `/esp32/status` so GCS receives it! | Firmware unconditionally prioritizes RC over host `DRIVE` and `STOP` (`lines 499, 509, 585-588`). |

---

## 3. Firmware / Bridge Compatibility Matrix

All six `.ino` sketches across `Caterpillar_2027_Final` and `Caterpillar_2027_Embedded-Codes` were inspected line-by-line.

| Firmware Sketch | Repo Presence | Matches Jetson ROS `esp32_bridge.py`? | Motor Pins (FL / FR / RL / RR) | Encoders (Pins, Rate, `ZERO_ENC`) | Telemetry Output | RC iBUS Behavior (`GPIO 13`) | Watchdogs | Protocol / `HELLO_ACK` | `STOP` Handling |
|---|---|---|---|---|---|---|---|---|---|
| **`Rover_Esp32/to_test_encoders/motor_controller_enc.ino`** | Final + Embedded (**identical**) | **YES — EXACT MATCH** (`esp32_bridge.py:2`) | PWM `{5,4,18,21}`<br>DIR `{17,16,12,22}`<br>Invert `{F,F,F,F}` (lines 56-58) | **Yes (4× ISR):**<br>c0 `(25,26)`<br>c1 `(32,33)`<br>c2 `(39,36)`<br>c3 `(34,35)`<br>**20 Hz**, `ZERO_ENC` supported (lines 66-69, 474-478) | **20 Hz:**<br>`RC,ch5,L,R`<br>`ENC,ts,c0,c1,c2,c3` (lines 555-574) | **Optional:** `CH5 > 1500` overrides host; host drive **allowed** when RC off (`lines 585-595`) | Host: **300 ms**<br>iBUS: **300 ms** (lines 72-73) | `HELLO,1` → `HELLO_ACK,1,ESP32_ROVER,1`<br>`IDENT?` → `ID:MOTOR`<br>`PING/DRIVE/STOP/ZERO_ENC/ACTION` | Stops motors immediately unless RC override active (`lines 508-517`) |
| **`Rover_Esp32/Motor_controller.ino`** | Final + Embedded (**identical**) | **NO** (no encoders, blocks host if RC off) | PWM `{5,4,18,21}`<br>DIR `{17,16,12,22}`<br>**Banner bug** line 1143 prints `FR=PWM16_DIR4`! | **None** (no `ENC`, no `ZERO_ENC`) | **20 Hz:**<br>`RC,ch5,L,R` only (lines 999-1023) | **MANDATORY:** `!receiverValid` forces `stopMotors()` (`lines 1041-1046`) — cannot drive without live FlySky TX | Host: **300 ms**<br>iBUS: **300 ms** (lines 90-93) | `HELLO_ACK,1,ESP32_ROVER,1`<br>`IDENT?` → `ID:MOTOR` | Stops motors unless RC override active (`lines 905-922`) |
| **`Rover_Jetson/Rover_Serial_Controller/Rover_Serial_Controller.ino`** | Final + Embedded (**identical**) | **NO** (no encoders; pairs with non-ROS `rover_keyboard_bridge.py`) | PWM `{5,4,18,21}`<br>DIR `{17,16,12,22}`<br>Invert `{F,F,F,F}` (lines 46-51) | **None** | **10 Hz:**<br>`STATE,L,R,mech` (lines 448-455) | **None** (Jetson serial only) | Host: **300 ms** + prints `[SAFETY] HOST_TIMEOUT` (lines 59, 428-438) | `HELLO_ACK,1,ESP32_ROVER,2`<br>`IDENT?` → `ID:MOTOR` | Always stops motors immediately (`lines 367-375`) |
| **`Bot_Code/Bot_Code.ino`** | Final only | **PARTIAL / NOT RECOMMENDED** (10 Hz `ENC` right on preflight 10 Hz edge; no `ZERO_ENC`; pairs with `bot_bridge.py`) | PWM `{5,4,18,21}`<br>DIR `{17,16,12,22}`<br>Invert `{F,F,F,F}` (lines 52-57) | **Yes (4× ISR):** same pins & `ENC_SIGN={-1,-1,-1,1}`, **10 Hz**, **NO `ZERO_ENC`** (lines 65-74, 385-464) | **10 Hz:**<br>`STATE,L,R,mech`<br>`ENC,ts,c0,c1,c2,c3` (lines 519-533) | **None** (Jetson serial only) | Host: **300 ms** + `[SAFETY] HOST_TIMEOUT` (lines 71, 499-509) | `HELLO_ACK,1,ESP32_ROVER,3`<br>`IDENT?` → `ID:MOTOR` | Always stops motors immediately (`lines 438-446`) |
| **`Rover_Jetson/Motor_test/Motor_test.ino`** | Final + Embedded (**identical**) | **NO** (bench-only single-char Serial Monitor tool) | PWM `{5,4,18,21}`<br>DIR `{17,16,12,22}`<br>Invert `{F,F,F,F}` (lines 49-51) | **None** | Interactive ASCII status (`printStatus`) | **None** | **5000 ms** auto-stop + **200 ms** reverse pause (lines 66-67, 166-169) | Single-char keys (`1..4,L,R,A,f,b,<,>,s,t`) | `s`/`space` stops immediately; any key aborts auto-test |
| **`firmware/mechanism_esp32/mechanism_esp32.ino`** | Final only | **Separate 2nd ESP32** (`mechanism_bridge.py`, `/dev/cac_mechanism`) | **4 hobby servos** on provisional pins `{25,26,27,14}` (line 37) | **None** (open-loop servo angle echo) | **5 Hz:**<br>`MECH,state,a,b,c,d` (lines 188-193) | **None** | Host: **1000 ms** during move (`line 42, 180`); **ships LOCKED** (`LIMITS_CONFIRMED=false`, line 43) | `HELLO_ACK,1,ESP32_MECHANISM,1`<br>`ACTION,seq,MOVE:a:b:c:d` / `ABORT` | `ABORT` halts slew in place (does not cut servo power) |

> **Key Protocol Note:** `Rover_Esp32/to_test_encoders/esp32_rover_bridge.py` (standalone) and `src/cac_sim/cac_sim/esp32_bridge.py` (packaged ROS 2 node) share the same protocol, **except** `src/cac_sim/cac_sim/esp32_bridge.py:38-50` fixes a steering bug by scaling both wheels proportionally when enforcing `min_pwm`/`max_pwm` (unit-tested in `test_hardware_support.py:144-154`). Always use the packaged `cac_sim` `esp32_bridge` node, not the standalone script.

---

## 4. GCS & Hardware Stack Reuse Matrix

### 4.1 MOVIS GCS Components (`/home/lenovo/movis_rover_gui`)

| Component | Source File & Lines | Disposition | Engineering Rationale |
|---|---|---|---|
| **`SafetyManager`** | `movis_gcs/safety/safety_manager.py:20-300` | **REUSE AS-IS** | Already implements `DISARMED`/`ARMED`/`STOP_LATCHED`/`LINK_LOST`/`RC_OVERRIDE`/`POWER_RAIL_LOSS`, `can_drive()`, `trigger_software_stop()`, `request_rearm()`, `on_rc_override_changed()`, and no-auto-resume on reconnect. |
| **`ControlModeManager`** | `movis_gcs/controllers/control_mode_manager.py:11-25` | **REUSE AS-IS** | Routes all mode changes strictly through `SafetyManager`. |
| **`DriveController`** | `movis_gcs/controllers/drive_controller.py:18-218` | **REUSE / SMALL HARDENING** | Already enforces hold-to-move deadman, release-to-zero, focus-loss zero, app-close zero+STOP, accel ramping, and speed caps. For physical manual control, pair with explicit Shift/mouse deadman & gate-ownership check (as proven in `CacManualController` without importing `cac_sim_jazzy`). |
| **`CacManualController`** | `movis_gcs/controllers/cac_manual_controller.py:68-661` | **KEEP ISOLATED (CAC SIM ONLY)** | Dynamically imports `/home/lenovo/cac_sim_jazzy/scripts/safe_teleop_core.py` (line 35). Must NOT couple physical rover to `cac_sim_jazzy`. Reuse its *pattern* (explicit ownership confirmation + Shift/hold deadman + 20 Hz heartbeat) in a clean physical manual controller or generalized `DriveController`. |
| **`TransportInterface` / `RosTransportContract`** | `movis_gcs/comms/base_transport.py:11-59`, `ros_interface.py:38-47` | **REUSE AS-IS** | Clean abstract contract decoupling UI/safety from backend transport; already defines `validate_arbiter_isolation()`. |
| **`HardwareBridgeContract`** | `movis_gcs/comms/hardware_interface.py:16-47` | **REUSE VOCABULARY** | `HardwareBridgeHealth` dataclass (`jetson_online`, `esp32_connected`, `mcu_mode`, `rc_override_active`, `bus_power_present`, `aux_estop_engaged`) maps directly to proposed `/esp32/status` telemetry. Keep zero `pyserial` in GCS. |
| **`RosTransport` & `RosWorkerThread`** | `movis_gcs/comms/ros_transport.py:40-460`, `ros_worker.py:1-1692` | **THIN ADAPTER / EXTEND OPT-IN** | Already keeps `rclpy` + NumPy media decoding strictly off the Qt main thread with bounded drop-oldest queues. Currently hard-blocks `physical` profile (`ros_transport.py:50-54`). Add a dedicated opt-in **`PhysicalRosTransport`** (or clean opt-in branch for `physical_manual` profile only) while keeping `profile_physical.yaml` strictly mock-only. |
| **`ros_codecs.py`** | `movis_gcs/comms/ros_codecs.py:1-472` | **REUSE + ADD 2 PARSERS** | Reuse `validate_ros_drive_topic`, `quat_to_euler`, `decode_image_to_rgb8`, `decode_occupancy_grid`, `scan_to_world_xy`, `parse_json_safe`. Add pure-Python parsers for `/wheel_ticks` (`Int32MultiArray`) and `/esp32/status` + `/velocity_gate/status`. |
| **`TelemetryStore` & UI Panels** | `telemetry_store.py`, `main_window.py`, `top_status_bar.py`, `drive_panel.py`, `telemetry_panel.py`, `vision_panel.py` | **REUSE AS-IS (MINOR WIRING)** | Single-page 1280×720 Jetson-optimized UI, decoupled 20/10/6.7 Hz timers, CAMERA/MAP toggle, SOFTWARE STOP / RE-ARM, and RC/watchdog status badges are already implemented and tested (108/108 tests). |
| **`config/profile_physical.yaml`** | `config/profile_physical.yaml:1-98` | **KEEP UNCHANGED (MOCK-DEFAULT)** | Preserve strictly offline (`allowed_transports: ["mock"]`) so M1/M2/Phase 5 regressions and safety invariants remain intact. Create separate opt-in `config/profile_physical_manual.yaml`. |
| **`profile_sim.yaml`, `profile_cac2026*.yaml`** | `config/profile_*.yaml` | **KEEP ISOLATED & UNCHANGED** | Zero cross-profile edits or command leakage. |

### 4.2 `Caterpillar_2027_Final` Components (`/home/lenovo/Caterpillar_2027_Final`)

| Component | Source File & Lines | Disposition | Engineering Rationale |
|---|---|---|---|
| **`velocity_gate.py`** | `src/cac_sim/cac_sim/velocity_gate.py:1-146` | **REUSE + MINIMAL EXTENSION** | Already owns `/cmd_vel_safe`, 300 ms timeout, speed clamps, `/estop`, and latched stop/resume. Extend backward-compatibly with `/teleop/cmd_vel` input, source selector (`select_teleop`/`select_none`), and `/velocity_gate/status` JSON rather than building a second arbiter. |
| **`esp32_bridge.py`** | `src/cac_sim/cac_sim/esp32_bridge.py:1-367` | **REUSE + MINIMAL EXTENSION** | Already implements 115200 baud serial, proportional `min_pwm`/`max_pwm` scaling, 4-wheel quadrature odom (`/odom_raw`, `/wheel_ticks`), and 20 Hz TX. Add `/esp32/status` JSON publisher (RC override, RX age, applied PWM, handshake state). |
| **`cac_drivers.launch.py`** | `src/cac_sim/launch/cac_drivers.launch.py:1-106` | **REUSE + FIX SENSOR REQUIREMENT** | Already enforces mandatory `wheel_diameter`/`track_width` and optional `lidar/camera/imu` flags. Fix line 58 so `velocity_gate` only requires topics of sensors actually enabled (plus optional `start_stopped:=true`). |
| **`cac_hardware.launch.py`** | `src/cac_sim/launch/cac_hardware.launch.py:1-145` | **REUSE AS-IS (OR VIA MANUAL WRAPPER)** | Already defaults `navigation:=false`, `mission:=false`, `autonomy:=false`, supports `start_stopped:=true` and `localization:=none\|external\|markers`. |
| **`preflight.py` & `calibrate.py`** | `src/cac_sim/cac_sim/preflight.py:1-67`, `calibrate.py` | **REUSE FOR BENCH/FLOOR** | Read-only preflight check and interactive `calibrate turn` / `drive` / `imu` tools. (Note: `preflight.py:11-16` checks all 6 topics, so a manual drive-only subset check is useful during wheels-raised bench tests.) |
| **`bno085_node.py`** | `src/cac_sim/cac_sim/bno085_node.py:1-105` | **REUSE IF BNO085 CONFIRMED** | Magnetometer-free 6-DOF GAME rotation vector, compliant with competition no-compass rule, but **untested on hardware** (line 6) and conflicts with `profile_physical.yaml` (`LSM6DSO`). |
| **`mechanism_bridge.py` / `mechanism_esp32.ino`** | `mechanism_bridge.py:1-453`, `firmware/mechanism_esp32/mechanism_esp32.ino:1-195` | **DEFER (OUT OF PHASE 1 MANUAL DRIVE)** | Separate 2nd ESP32, provisional pins, untested on hardware, ships `LIMITS_CONFIRMED=false`, conflicts with `physical_2servo` and 3-DOF loader models. |
| **`deploy/setup_jetson.sh`, `start_rover.sh`, `99-cac-serial.rules`** | `deploy/*` | **REUSE FOR JETSON DEPLOYMENT** | Solid udev physical-USB-port pinning (`cac_esp32`, `cac_lidar`), `flock` single-instance guard, `ROS_DOMAIN_ID=27`, process-group cleanup, rosbag recording. Needs a `--manual` mode (or manual env/launch path) to avoid `PREFLIGHT NO-GO` when only drive hardware is connected. |

---

## 5. Safety & Hardware Blockers

Every item below separates **verified source-code/documentation facts** from **physical facts requiring hardware-team confirmation** before energizing motors.

| # | Hazard / Discrepancy | Verified Evidence in Source & Docs | Physical Facts Requiring Hardware-Team Confirmation | Severity / Gate |
|---|---|---|---|---|
| **H-1** | **ESP32 GPIO 12 (`RL DIR`) & GPIO 5 (`FL PWM`) Boot-Strapping Pins** | - `motor_controller_enc.ino:56-57`: `MOTOR_PWM_PINS = {5, 4, 18, 21}`, `MOTOR_DIR_PINS = {17, 16, 12, 22}`.<br>- `Rover_Esp32/to_test_encoders/README.md:36`, `Rover_Jetson/README.md:162`, `docs/JETSON.md:67`, and `profile_physical.yaml:19` all warn `GPIO 12` (`MTDI`) is a boot-strapping pin: if pulled HIGH at reset, ESP32 selects 1.8 V flash voltage and fails to boot/flash.<br>- `GPIO 5` (`FL PWM`) is an ESP32 strapping pin (`MTDO` / SDIO timing) that outputs a **brief HIGH / PWM glitch during ROM boot** before `setup()` sets PWM to 0, risking a momentary FL wheel twitch if MDD10A motor power is live at ESP32 reset! | 1. Measure voltage on `GPIO 12` and `GPIO 5` at ESP32 reset with Cytron MDD10A connected (motor power OFF first).<br>2. Confirm whether `GPIO 12` and/or `GPIO 5` can be relocated to non-strapping GPIOs (e.g., `GPIO 27`, `GPIO 14`, `GPIO 23`, `GPIO 19`) or whether external pull-down resistors (`10 kΩ`) + power-sequencing (logic on before motor power) are installed. | **CRITICAL BLOCKER** (Before Stage 2/3) |
| **H-2** | **OE-775 Encoder Voltage Tolerance & Pull-Up Requirements (`GPIO 34–39`)** | - `motor_controller_enc.ino:8-9, 66-67, 119-123`: `c2 = (39, 36)` and `c3 = (34, 35)` use `INPUT` (ESP32 GPIOs 34–39 are **input-only with no internal pull-ups**).<br>- `Rover_Esp32/to_test_encoders/README.md:35` reports 50 Hz noise drift on `c2`/`c3` when floating.<br>- `Bot_Code/README.md:43` and `docs/JETSON.md:68`: *"Encoder outputs must not exceed 3.3 V."* ESP32-WROOM-32 GPIOs are **not 5 V tolerant**. | 1. Confirm OE-775 encoder supply rail (`3.3 V` vs `5 V`) and output stage (push-pull vs open-drain).<br>2. Measure peak high voltage on A/B channels with a multimeter/scope before connecting to ESP32.<br>3. Confirm external `3.3 V` pull-up resistors (e.g. `4.7–10 kΩ`) on GPIOs `34, 35, 36, 39` if open-drain, or level shifters if `5 V` output. | **CRITICAL BLOCKER** (Before Stage 2) |
| **H-3** | **Physical E-Stop Circuit, Power Monitoring & USB Ground Isolation** | - `profile_physical.yaml:20-21, 75-81`: flags **ADS1115 (5 V) vs Jetson (3.3 V) I2C voltage**, **USB isolator ground loop** between Jetson 40-pin GND and common bus GND, `adc_calibrated: false`, `aux_estop_contact_installed: false`.<br>- `Caterpillar_2027_Final` has **NO battery/ADC monitoring node** and **NO auxiliary E-stop status topic**.<br>- `docs/ROVER_DAY.md:22`: *"Physical E-stop cuts both drive and servo power."* | 1. Verify the physical mushroom E-stop directly interrupts main motor driver power (and servo power) via hardware contactor/relay — independent of Jetson/ESP32.<br>2. Confirm whether a USB isolator is installed on the ESP32 link and verify ground continuity (ESP32 GND ↔ MDD10A logic GND, no ground loop back to Jetson 40-pin GND).<br>3. Confirm whether an ADS1115 power monitor or aux E-stop contact actually exists on the physical rover; if 5 V ADS1115 is wired to Jetson 3.3 V I2C, verify a bidirectional level shifter is installed! | **CRITICAL BLOCKER** (Before Stage 2/3) |
| **H-4** | **Motor Direction & FR Pin Assignment Conflict + Reversal Dead-Time** | - All drive sketches set `MOTOR_INVERT[4] = {false, false, false, false}` (`motor_controller_enc.ino:58`).<br>- `Motor_controller.ino:1143` prints `MOTOR_FR=PWM16_DIR4` while lines 70 & 74 actually configure `FR: PWM=4, DIR=16`; `docs/JETSON.md:66` warns Webots firmware reverses FR PWM/DIR.<br>- `Motor_test.ino:67, 166-169` enforces a `200 ms` reverse pause to protect Cytron MDD10A drivers, whereas `motor_controller_enc.ino:229-259` has **no reversal dead-time** (relies on GCS/host ramping).<br>- `esp32_bridge.py:166-168` only has side-level `invert_left`, `invert_right`, `swap_sides` (cannot fix a single inverted wheel on one side — that requires `MOTOR_INVERT[i]` in firmware). | 1. Physically trace Cytron MDD10A `PWM`/`DIR` wires for all 4 wheels, especially **FR (`GPIO 4` vs `GPIO 16`)**.<br>2. Run `Motor_test.ino` on blocks (wheels off ground) to verify all 4 wheels individually spin forward on `+` and backward on `-`, and confirm `MOTOR_INVERT[4]` and `ENC_SIGN[4]`. | **HIGH BLOCKER** (Before Stage 3) |
| **H-5** | **Wheel Diameter & Track Width Conflicts Across Codebases** | **Five conflicting wheel diameters:** `0.08 m` (`Bot_Code/bot_bridge.py:60`), `0.16 m` (Webots/`cac_sim_jazzy`), `0.169 m` (`cac_bot.urdf.xacro:63`, `r=0.0845`), `0.175 m` (`esp32_bridge.py:145`), `0.24 m` (`rover_properties.xacro:14`), `null` (`profile_physical.yaml:34`).<br>**Four conflicting track widths:** `0.426 m` (`cac_bot.urdf.xacro:66`), `0.66 m` (`esp32_bridge.py:146`), `0.74 m` (`profile_cac2026_manual.yaml:87`), `null` (`profile_physical.yaml:35`).<br>`cac_drivers.launch.py:48-55` **refuses to start** without `wheel_diameter` and `track_width`. | 1. Measure actual outer tire diameter (m) and left-to-right wheel-center track width (m) on the physical rover.<br>2. Confirm gearbox ratio (`100:1`) and OE-775 encoder CPR (`7 CPR × 4 = 28` motor shaft → `2800` counts/wheel rev) via hand-spin test (`10` full turns).<br>3. Enter measured values in `deploy/rover.env`. | **HIGH BLOCKER** (Required to launch `cac_drivers.launch.py`) |
| **H-6** | **IMU Model, I2C Bus & Mounting Conflict** | - `Caterpillar_2027_Final/src/cac_sim/cac_sim/bno085_node.py:1-105` implements **BNO085** on Jetson I2C using `BNO_REPORT_GAME_ROTATION_VECTOR` (magnetometer-free, rule-compliant, **untested on hardware**).<br>- `profile_physical.yaml:20` references **LSM6DSO** (3.3 V I2C).<br>- `Rover_Jetson/read_imu.py:25-26` enables `BNO_REPORT_MAGNETOMETER` + `BNO_REPORT_ROTATION_VECTOR` (violates competition no-compass rule — bench only per `docs/JETSON.md:14-15`).<br>- `cac_bot.urdf.xacro:103` has placeholder `imu_xyz="0 0 0"`; `CAC_IMU_RPY="0 0 0"` is uncalibrated. | 1. Confirm which physical IMU is installed (**BNO085**, **LSM6DSO**, or RealSense D435i IMU).<br>2. Confirm I2C bus number/address (`i2cdetect`, 0x4a/0x4b for BNO085) and physical mounting orientation (`CAC_IMU_RPY`).<br>3. For Stage 3 manual drive-only tests, IMU is **not required** if `velocity_gate` sensor hold is made configurable. | **MEDIUM** (Optional for Phase 1 manual drive; required before EKF/navigation) |
| **H-7** | **Mechanism / Actuator Architecture Mismatch** | Four incompatible models exist across repos:<br>1. `firmware/mechanism_esp32/mechanism_esp32.ino` + `mechanism_bridge.py`: **2nd ESP32, 4 PWM hobby servos** on provisional pins `{25,26,27,14}`, ships `LIMITS_CONFIRMED=false`, **hazard:** first attach snaps servos at full speed to `HOME_DEG` (lines 23-25).<br>2. `profile_physical.yaml:50-73`: **2 open-loop RC servos** (`physical_2servo`, `mechanisms_enabled: false`).<br>3. `cac_bot.urdf.xacro:210-262`: **1-DOF arm + prismatic slide gate**.<br>4. `cac_sim_jazzy` / `profile_cac2026*.yaml`: **3-DOF loader + hopper gate**. | 1. Confirm actual as-built excavation/dump hardware (4 hobby servos vs 2 servos vs DC motors/linear actuators).<br>2. **Recommendation for Phase 1 manual integration:** Keep all physical actuators **LOCKED / DISABLED** (`allow_actuator_commands: false`, `CAC_MECH_PORT=""`) until drive is verified and mechanical/embedded teams finalize actuator hardware. | **HIGH** (Deferred out of Phase 1 manual drive) |
| **S-1** | **Software Stack Gaps for Manual GCS** | 1. `cac_drivers.launch.py:58` requires all 5 `REQUIRED_SENSORS` (including `/odometry/filtered` from EKF), locking out standalone manual/bench runs.<br>2. `velocity_gate.py:76` has no `/teleop/cmd_vel` vs `/cmd_vel` arbitration.<br>3. `velocity_gate.py:74` defaults `start_stopped=False`.<br>4. `esp32_bridge.py:296-304` logs RC override instead of publishing `/esp32/status`.<br>5. `esp32_bridge.py:334-342` stops sending serial frames when idle (OK for MCU, but bridge should track RX freshness of 20 Hz `ENC`/`RC` to report link loss immediately). | Software fixes only (Section 7); no hardware redesign needed. | **HIGH BLOCKER** (Software prerequisite before Stage 3) |

---

## 6. Recommended Target Architecture

### 6.1 Architectural Options Evaluated

| Option | Description | Pros | Cons / Risks | Verdict |
|---|---|---|---|---|
| **A. Direct Serial in GCS (`pyserial`)** | GCS opens `/dev/ttyUSB0` directly (like `bot_bridge.py`). | Minimal ROS setup. | Violates GCS architecture (`config_loader.py:281-282` forbids `serial_port`), cannot run remotely over Wi-Fi/DDS, conflicts with Jetson `esp32_bridge`, bypasses `velocity_gate` and navigation stack completely. | **REJECT** |
| **B. Build a Separate Hardware Arbiter + Bridge** | Create a brand-new Jetson `hardware_arbiter` + new ESP32 bridge node alongside `Caterpillar_2027_Final`. | Mirrors `cac_sim_jazzy` `drive_arbiter` 1:1. | **Duplicates** `velocity_gate` and `esp32_bridge` (two competing watchdogs, two serial owners, divergence from the navigation team's `final-implementation` stack). | **REJECT** |
| **C. Publish GCS Directly to `/cmd_vel` As-Is** | Point GCS straight at existing `velocity_gate`'s `/cmd_vel`. | Zero changes to `Caterpillar_2027_Final`. | Unsafe if Nav2/mission ever runs (dual `/cmd_vel` publishers); violates GCS `/cmd_vel` isolation invariant; still blocked by `REQUIRED_SENSORS` on bench tests and lacks RC override / ESP32 link telemetry. | **REJECT** |
| **D. Reuse `final-implementation` Stack + Minimal Backward-Compatible Extensions + Thin Opt-In GCS Physical Adapter (RECOMMENDED)** | Keep `velocity_gate` as the **sole** Jetson gate/watchdog and `esp32_bridge` as the **sole** serial owner. Minimally extend `velocity_gate` with `/teleop/cmd_vel` + source selection + `/velocity_gate/status`, extend `esp32_bridge` with `/esp32/status`, and add an opt-in `profile_physical_manual.yaml` + thin ROS physical transport in MOVIS GCS. | **Maximum code reuse**, **zero duplicate arbiters**, **zero duplicate watchdogs**, 100% compatible with navigation team's `final-implementation`, preserves mock-default `profile_physical.yaml` and all sim/CAC profiles untouched, safe remote laptop or onboard Jetson operation over ROS 2 DDS. | Requires small, clean, unit-tested PRs in both `movis_rover_gui` and `Caterpillar_2027_Final` (backward-compatible defaults so nav team is unaffected). | **RECOMMENDED** |

### 6.2 Target Architecture Diagram (Option D — Manual Physical Control)

```text
+======================================================================================+
|  MOVIS GCS  (--profile physical_manual --transport ros2_physical, ROS_DOMAIN_ID=27)  |
|                                                                                      |
|  [UI: TopStatusBar | DrivePanel | TelemetryPanel | VisionPanel (Camera/Map)]         |
|        |  Hold-to-Drive (Shift+WASD or Hold Button), Space/Esc STOP, Explicit RE-ARM |
|        v                                                                             |
|  [SafetyManager] <---> [ControlModeManager] <---> [PhysicalManualDriveController]    |
|        |   (Starts DISARMED + MONITOR; locks on RC override, gate fault, link loss)  |
|        v                                                                             |
|  [PhysicalRosTransport] ---> [RosWorkerThread] (QThread, off Qt UI thread)           |
|        |  FORBIDS /cmd_vel and /cmd_vel_safe (validate_ros_drive_topic)              |
+========|=============================================================================+
         |  PUB (20 Hz): /teleop/cmd_vel (Twist), /estop (Empty)
         |  SRV (async): /velocity_gate/{select_teleop, select_none, stop, resume}
         |  SUB (async): /velocity_gate/status (String JSON), /velocity_gate/hold,
         |               /esp32/status (String JSON), /odom_raw, /wheel_ticks,
         |               [optional when running: /odometry/filtered, /imu, /scan, /camera/image]
         v
+======================================================================================+
|  JETSON ORIN NANO  (deploy/start_rover.sh --manual   [NO Nav2, NO Mission])          |
|                                                                                      |
|  +--------------------------------------------------------------------------------+  |
|  | velocity_gate (SINGLE Jetson Gate & 300 ms Watchdog; start_stopped:=true)      |  |
|  |   IN : /teleop/cmd_vel (active ONLY when source == 'teleop')                   |  |
|  |        /cmd_vel        (active ONLY when source == 'auto'; ignored in manual)  |  |
|  |        /estop, /velocity_gate/{stop, resume, select_teleop, select_none}       |  |
|  |        require: ['/odom_raw:0.5'] in --manual mode (full list in autonomy)     |  |
|  |   OUT: /cmd_vel_safe (Twist @ 20 Hz), /velocity_gate/hold, /velocity_gate/status  |
|  +--------------------------------------------------------------------------------+  |
|                                       | /cmd_vel_safe (sole publisher)               |
|                                       v                                              |
|  +--------------------------------------------------------------------------------+  |
|  | esp32_bridge (SINGLE USB Serial Owner; /dev/cac_esp32 @ 115200 8N1)            |  |
|  |   OUT: /odom_raw, /wheel_ticks, /esp32/status (JSON: connected, rx_age_ms,     |  |
|  |        rc_override, rc_ch5, applied_l, applied_r, firmware_ack)                |  |
|  +--------------------------------------------------------------------------------+  |
|                                       | USB Serial (CP2102, udev /dev/cac_esp32)     |
|                                       v                                              |
|  [ESP32-WROOM-32: motor_controller_enc.ino] (300 ms host WD, optional CH5 override)  |
|                                       | 20 kHz PWM + DIR                             |
|                                       v                                              |
|  [2x Cytron MDD10A] ---[PHYSICAL MUSHROOM E-STOP]---> [4x Drive Motors + OE-775]     |
+======================================================================================+
```

### 6.3 Deployment Readiness on a Real Jetson Without Autonomous Navigation

From inspecting `deploy/setup_jetson.sh`, `deploy/start_rover.sh`, `deploy/rover.env.example`, `deploy/99-cac-serial.rules`, `cac_drivers.launch.py`, and `cac_hardware.launch.py`, running manual GCS control on a real Jetson **without** starting autonomous navigation requires:

1. **Jetson OS & Packages (`deploy/setup_jetson.sh:49-133`):** JetPack 7.2+ (Ubuntu 24.04 aarch64), ROS 2 Jazzy (`ros-jazzy-ros-base` + `python3-serial`, `ros-jazzy-robot-state-publisher`, etc.), user in `dialout` (and `i2c`/`video` if sensors used), remove `brltty` if present (`line 176`).
2. **Measured `deploy/rover.env` (`deploy/rover.env.example:4-35`):**
   - `CAC_WHEEL_DIAMETER` and `CAC_TRACK_WIDTH` **measured** on the real rover (launch refuses empty values).
   - `CAC_USB_ESP32` set via `deploy/setup_jetson.sh --ports`, then `deploy/setup_jetson.sh` re-run to install `/etc/udev/rules.d/99-cac-serial.rules` (`/dev/cac_esp32`).
   - Conservative initial PWM caps: `CAC_MAX_PWM=100` (or `120`), `CAC_MIN_PWM=80`.
   - `CAC_MECH_PORT=` (leave **empty** for Phase 1 manual drive).
   - `ROS_DOMAIN_ID=27` matched on both Jetson and GCS laptop (and ensure `ROS_LOCALHOST_ONLY=0` / DDS multicast or Cyclonedds unicast peer list across Wi-Fi/Ethernet, since MOVIS sim profiles expect `localhost_only_expected: true`!).
3. **Manual-Only Launch Capability (Currently Missing Flag):**
   - Today, `deploy/start_rover.sh` always launches `cac_hardware.launch.py` with `localization:=markers` + all sensors in `REQUIRED_SENSORS` and runs full 6-topic `preflight` (which latches `/velocity_gate/stop` on NO-GO if camera/LiDAR/IMU aren't attached, lines 141-155).
   - Adding a `--manual` flag to `start_rover.sh` (or passing `manual_mode:=true start_stopped:=true localization:=none lidar:=$CAC_LIDAR camera:=$CAC_CAMERA imu:=$CAC_IMU`) lets the Jetson boot cleanly for manual GCS control with **zero Nav2, zero mission, and `velocity_gate` requiring only enabled drivers (`/odom_raw:0.5`)** while still keeping `start_stopped:=true` until GCS explicitly re-arms and selects `teleop`.

---

## 7. Minimum Implementation Plan for Manual Physical Control

Strictly scoped to **manual drive + physical GCS integration** (no autonomous navigation, no path planning, no arm/excavation actuation):

1. **Step 1 — Resolve Hardware Blockers (Hardware Team + Bench Audit):**
   - Measure `GPIO 12` / `GPIO 5` boot voltages, OE-775 encoder signal voltage (`<= 3.3 V`) & pull-ups on `34–39`, physical E-stop motor-power cut, USB/GND isolation, wheel diameter, and track width.
   - Verify individual wheel directions with `Motor_test.ino` on blocks; record `MOTOR_INVERT[4]` and `ENC_SIGN[4]`; flash `motor_controller_enc.ino` with verified inversions.
2. **Step 2 — Minimal Backward-Compatible Extensions in `Caterpillar_2027_Final`:**
   - **`velocity_gate.py`:** Add optional `/teleop/cmd_vel` subscriber, `source_mode` (`auto` default for full backward compatibility; `none` when `manual_mode:=true`), `/velocity_gate/select_teleop` & `/velocity_gate/select_none` (`std_srvs/Trigger`), and 10 Hz `/velocity_gate/status` (`std_msgs/String` JSON). Reject non-active source cleanly; STOP resets source to `none` and latches stopped.
   - **`esp32_bridge.py`:** Publish 10 Hz `/esp32/status` (`std_msgs/String` JSON with `connected`, `hello_ack`, `rx_age_ms`, `rc_override`, `rc_ch5`, `applied_pwm_l`, `applied_pwm_r`), and detect stale RX (> 0.5 s without `ENC`/`RC`) as `connected=false`.
   - **`cac_drivers.launch.py` & `cac_hardware.launch.py` & `deploy/start_rover.sh`:** Compute `velocity_gate`'s `require` list dynamically from enabled sensors when `manual_mode:=true` (always requiring `/odom_raw:0.5`), default `start_stopped:=true` in manual mode, and add `start_rover.sh --manual` (no Nav2, no mission, drive-only preflight check).
   - Add unit tests in `src/cac_sim/test/test_hardware_support.py` covering `/teleop/cmd_vel` arbitration, `/velocity_gate/status`, and `/esp32/status` parsing.
3. **Step 3 — Thin Opt-In Physical Manual Integration in `movis_rover_gui`:**
   - Preserve `config/profile_physical.yaml` untouched (strictly `allowed_transports: ["mock"]`).
   - Add `config/profile_physical_manual.yaml` (`transport_mode: "mock"` default, `allowed_transports: ["mock", "ros2_physical"]`, `use_sim_time: false`, `localhost_only_expected: false`, `allow_autonomous_mode: false`, `allow_actuator_commands: false`, conservative initial speeds `0.10 m/s` / `0.30 rad/s`, hard ceilings matching `velocity_gate` `0.30 m/s` / `0.60 rad/s`, `drive_cmd_topic: "/teleop/cmd_vel"`, `forbidden_drive_topics: ["/cmd_vel", "/cmd_vel_safe", ...]`).
   - Add `PhysicalRosTransport` (or minimal `ros2_physical` mode in `RosTransport` + `RosWorkerThread`) implementing `/teleop/cmd_vel`, `/estop`, `/velocity_gate/{stop,resume,select_teleop,select_none}`, and subscribing to `/velocity_gate/status`, `/velocity_gate/hold`, `/esp32/status`, `/odom_raw`, `/wheel_ticks` (+ optional `/odometry/filtered`, `/imu`, `/scan`, `/camera/image`). Wire `/esp32/status` `rc_override` directly into `SafetyManager.on_rc_override_changed()`.
   - Reuse hold-to-drive Shift/button deadman, focus-loss zeroing, explicit MONITOR → RE-ARM → MANUAL gating, and `TopStatusBar` / `DrivePanel` / `TelemetryPanel` badges.
   - Add full offline unit tests and fake-ESP32 loopback integration tests in `movis_rover_gui/tests/`.

---

## 8. Staged Test Plan

Progression from one stage to the next requires **100% pass** on all safety criteria and explicit operator sign-off.

### Stage 1 — Software-Only Tests (No Physical Hardware)
- **Unit tests (`movis_rover_gui`):**
  - Verify `profile_physical.yaml` stays strictly mock-only (`allowed_transports == ('mock',)`); verify `simulation`, `cac2026`, `cac2026_manual`, `cac2026_ops` regression suite (`108+` tests) passes with zero changes.
  - Verify `profile_physical_manual.yaml` rejects `/cmd_vel` and `/cmd_vel_safe`, disables autonomous and actuator commands, and starts in `DISARMED` + `MONITOR`.
  - Verify `SafetyManager` + `PhysicalRosTransport` transitions: startup `DISARMED`, explicit `RE-ARM` → `ARMED/MONITOR`, explicit `MANUAL` requires `/velocity_gate/select_teleop` confirmation, deadman release emits zero, focus loss emits zero, `RC_OVERRIDE` from `/esp32/status` locks out GCS drive and requires explicit re-arm after clear, `STOP` latches until explicit re-arm.
- **Unit & Fake-Board Loopback Tests (`Caterpillar_2027_Final`):**
  - Extend `pytest` suite (`test_hardware_support.py`) to test `velocity_gate` dual-input arbitration (`/teleop/cmd_vel` ignored in `auto`, `/cmd_vel` ignored in `teleop`, STOP sets `none` + latches).
  - Run `velocity_gate` + `esp32_bridge` against a PTY simulated ESP32 speaking `motor_controller_enc.ino` protocol + live MOVIS GCS `--profile physical_manual --transport ros2_physical`: verify 20 Hz `DRIVE` frames, `STOP` latency `< 50 ms`, 300 ms silence timeout, RC override lockout, `/odom_raw` & `/wheel_ticks` display in GCS, and clean shutdown.

### Stage 2 — Bench Tests Without Motor Power (Motors Electrically Disconnected / Power Rail OFF)
- **Electrical Safety Verification (Mandatory before powering logic/drivers):**
  - Measure `GPIO 12` and `GPIO 5` voltages at ESP32 boot/reset; confirm ESP32 boots cleanly and flashes reliably.
  - Measure OE-775 encoder A/B signal high voltage (`<= 3.3 V` confirmed); verify external pull-ups on GPIOs `34, 35, 36, 39` if open-drain.
  - Verify physical mushroom E-stop open-circuits motor power bus with multimeter continuity check.
  - Audit USB isolator and logic GND continuity (no ground loop to Jetson 40-pin GND).
- **USB, Firmware & Read-Only Telemetry Check:**
  - Pin USB ports via `deploy/setup_jetson.sh --ports` and verify `/dev/cac_esp32` udev symlink.
  - Flash verified `motor_controller_enc.ino`; launch Jetson manual stack (`start_rover.sh --manual`, motor power **OFF**).
  - Connect MOVIS GCS over ROS 2 DDS (`ROS_DOMAIN_ID=27`): verify `DISARMED/MONITOR` startup, `/esp32/status` `connected=true`, zero drift on `/wheel_ticks` while stationary.
  - Hand-spin each wheel 1 full turn forward: verify all 4 channels count **positive** (`~2800` counts/rev) and `/odom_raw` updates smoothly.
  - Toggle FlySky CH5 (if RC receiver installed): verify GCS displays `RC_OVERRIDE` and blocks MANUAL mode; toggle CH5 back and verify GCS remains `DISARMED` until explicit Re-Arm.
  - Test GCS `RE-ARM` → `MANUAL` → hold/release → `SOFTWARE STOP` and verify `velocity_gate` `/cmd_vel_safe` and `esp32_bridge` TX logs match expectations with zero motor power applied.

### Stage 3 — Wheels-Raised Tests (Rover Securely on Blocks, All 4 Wheels Clear of Floor, Physical E-Stop in Hand)
- **Individual Motor Direction Calibration:**
  - Run `Rover_Jetson/Motor_test/Motor_test.ino` at low PWM (`80–100`) to verify FL, FR, RL, RR individually spin forward/backward correctly; update `MOTOR_INVERT[4]` in `motor_controller_enc.ino` if any wheel is reversed and reflash.
- **GCS Live Manual Control on Blocks (`CAC_MAX_PWM=100`, GCS speed `0.10 m/s` / `0.25 rad/s`):**
  - Launch Jetson manual stack (`start_stopped:=true`), confirm wheels remain stationary before GCS connects and after GCS connects (`MONITOR`).
  - Explicitly `RE-ARM` → select `MANUAL` → confirm wheels stay stopped with deadman released.
  - Test short hold-to-drive pulses: **Forward**, **Reverse**, **Turn Left**, **Turn Right** — verify wheel spin directions match commands and `/wheel_ticks` / `/odom_raw` signs match motion.
  - **Deadman Release Test:** Release Shift / UI drive button mid-spin → verify immediate zero command and stop.
  - **Focus-Loss Test:** Alt-Tab / click outside GCS while holding drive → verify immediate stop.
  - **SOFTWARE STOP Test:** Press `Space` / `SOFTWARE STOP` while spinning → verify immediate stop, `velocity_gate` latched stopped, and drive rejected until explicit `RE-ARM` + `MANUAL`.
  - **RC Override Test (if FlySky used):** Flip CH5 > 1500 while GCS driving → verify RC takes over and GCS drops to `RC_OVERRIDE` + `MONITOR`.
  - **Communication-Loss / USB Pull Watchdog Test:** Unplug ESP32 USB cable (or disconnect GCS network) while spinning → verify wheels stop within **300 ms** (`HOST_DRIVE_TIMEOUT_MS`) and do **not** resume on reconnect.
  - **Physical E-Stop Test:** Press physical mushroom E-stop while wheels spin → verify instantaneous motor power cut; release E-stop and verify rover does **not** auto-start.

### Stage 4 — Controlled Floor Tests (Clear Flat Indoor Area, >= 3 m Clearance, Spotter Holding Physical E-Stop)
- **Low-Speed Floor Maneuvers (`CAC_MAX_PWM=100..120`, GCS `0.10–0.15 m/s`, `0.25–0.35 rad/s`):**
  - Short straight forward (`0.5 m` then `1.0 m`) and reverse (`0.5 m`): verify tracking, straightness, smooth start/stop, and no wheel chatter/stalling (tune `CAC_MIN_PWM` if needed).
  - Controlled left and right spot turns (`45°`–`90°`): verify skid-steer turning direction matches yaw sign (`+angular.z` = CCW / left).
  - **Odometry Calibration Check:** Measure 2.0 m tape-measure straight roll against `/odom_raw` (`ros2 run cac_sim calibrate drive`) and 360° turn (`calibrate turn`, once IMU is verified) to refine `CAC_WHEEL_DIAMETER` and `CAC_TRACK_WIDTH` in `deploy/rover.env`.
  - **Floor Safety Checks:** Repeat deadman release, `SOFTWARE STOP`, Wi-Fi/DDS drop test (verify `<= 300 ms` stop), and physical E-stop cut at low floor speed.
  - **Stop Here:** Do **not** enable Nav2 or autonomous missions until the navigation team completes sensor mount calibration (`urdf/cac_bot/cac_bot.urdf.xacro`), marker calibration, and full `preflight` GO.

---

## 9. Exact Files That Would Need Changes in a Later Implementation Phase

> **Strict Isolation Guarantee:** None of the files below were modified during this audit. In a later implementation phase, `config/profile_physical.yaml`, `config/profile_sim.yaml`, `config/profile_cac2026*.yaml`, `/home/lenovo/Caterpillar_2027_Embedded-Codes`, and all autonomous Nav2/mission nodes remain **100% untouched**.

### 9.1 MOVIS GCS Repository (`/home/lenovo/movis_rover_gui`)

| File | Action | Planned Scope |
|---|---|---|
| `config/profile_physical_manual.yaml` | **NEW** | Opt-in physical manual profile (`allowed_transports: ["mock", "ros2_physical"]`, `use_sim_time: false`, `drive_cmd_topic: "/teleop/cmd_vel"`, `forbidden_drive_topics: ["/cmd_vel", "/cmd_vel_safe", ...]`, `allow_autonomous_mode: false`, `allow_actuator_commands: false`). |
| `movis_gcs/core/config_schema.py` | **EDIT** | Allow `ros2_physical` transport config fields (or add `RosPhysicalConfig` / extend `RosSimulationConfig` cleanly without breaking existing profiles). |
| `movis_gcs/core/config_loader.py` | **EDIT** | Register `"physical_manual": "profile_physical_manual.yaml"` in `PROFILE_FILES`; keep `profile_name == "physical"` strictly locked to `("mock",)` (`lines 252-256`). |
| `movis_gcs/comms/ros_codecs.py` | **EDIT** | Add pure-Python parsers for `/wheel_ticks` (`Int32MultiArray`), `/esp32/status` JSON, and `/velocity_gate/status` JSON, plus QoS map entries for `physical_manual`. |
| `movis_gcs/comms/physical_ros_transport.py` (or `ros_transport.py` + `ros_worker.py`) | **NEW / EDIT** | Implement `ros2_physical` transport talking to `/teleop/cmd_vel`, `/estop`, `/velocity_gate/{stop,resume,select_teleop,select_none}`, `/velocity_gate/{status,hold}`, `/esp32/status`, `/odom_raw`, `/wheel_ticks`, and optional `/imu`, `/scan`, `/camera/image`. Wire `rc_override` into `SafetyManager.on_rc_override_changed`. |
| `movis_gcs/controllers/drive_controller.py` (or `physical_manual_controller.py`) | **EDIT / NEW** | Add explicit gate-ownership confirmation (`select_teleop` / `select_none`), Shift/hold-button deadman, and 20 Hz heartbeat without importing `cac_sim_jazzy`. |
| `movis_gcs/ui/main_window.py`, `top_status_bar.py`, `main.py` | **EDIT** | Register `--profile physical_manual --transport ros2_physical` in CLI/profile switcher and wire `PhysicalRosTransport` in `_build_backend()`. |
| `tests/test_physical_manual_integration.py` | **NEW** | Offline unit tests for config isolation, forbidden topics, `SafetyManager` interlocks, RC override lockout, `/esp32/status` & `/velocity_gate/status` codecs, and fake-backend transitions. |

### 9.2 Final Implementation Repository (`/home/lenovo/Caterpillar_2027_Final`, branch `final-implementation`)

| File | Action | Planned Scope |
|---|---|---|
| `src/cac_sim/cac_sim/velocity_gate.py` | **EDIT** | Backward-compatible addition of `/teleop/cmd_vel`, `source_mode` (`auto` default / `none` in manual), `/velocity_gate/select_teleop` & `/velocity_gate/select_none` services, and 10 Hz `/velocity_gate/status` JSON topic. |
| `src/cac_sim/cac_sim/esp32_bridge.py` | **EDIT** | Add 10 Hz `/esp32/status` JSON publisher (`connected`, `hello_ack`, `rx_age_ms`, `rc_override`, `rc_ch5`, `applied_pwm_l`, `applied_pwm_r`). |
| `src/cac_sim/launch/cac_drivers.launch.py` | **EDIT** | Add `manual_mode` & `start_stopped` args; compute `velocity_gate` `require` list dynamically from enabled sensors when `manual_mode:=true` (always requiring `/odom_raw:0.5`). |
| `src/cac_sim/launch/cac_hardware.launch.py` | **EDIT** | Pass through `manual_mode` to `velocity_gate_node` so manual bringup without optional sensors does not permanently hold. |
| `deploy/start_rover.sh` | **EDIT** | Add `--manual` flag (launches `cac_hardware.launch.py` with `manual_mode:=true start_stopped:=true navigation:=false mission:=false autonomy:=false`, no mechanism bridge, drive-focused preflight). |
| `src/cac_sim/test/test_hardware_support.py` | **EDIT** | Add unit tests for `velocity_gate` `/teleop/cmd_vel` source arbitration, `/velocity_gate/status`, and `esp32_bridge` `/esp32/status` RC/timeout reporting. |
| `Rover_Esp32/to_test_encoders/motor_controller_enc.ino` | **CALIBRATION ONLY** | Update `MOTOR_INVERT[4]` / `ENC_SIGN[4]` (and GPIO 12/5 pins ONLY if hardware team relocates wires after Stage 2 bench audit). Optional future enhancement: short reversal dead-time matching `Motor_test.ino:67`. |
| `deploy/rover.env` (untracked, created on Jetson from `rover.env.example`) | **CONFIG ON JETSON** | Fill measured `CAC_WHEEL_DIAMETER`, `CAC_TRACK_WIDTH`, `CAC_USB_ESP32`, `CAC_MAX_PWM`, `CAC_MIN_PWM`, `ROS_DOMAIN_ID=27`. |
