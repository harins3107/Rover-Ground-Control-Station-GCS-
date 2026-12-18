# MOVIS Rover — Physical Rover Transition & Readiness Roadmap

**Status:** **NOT READY FOR PHYSICAL HARDWARE — STRICTLY OFFLINE (`MockTransport` ONLY)**
**Hardware Tests Executed / Passed:** **ZERO (0)** — No physical rover hardware, ESP32, Jetson Orin Nano, serial port, or motor driver has been connected or tested.
**Source Files Audited (Unmodified):**
- `/home/lenovo/movis_rover_gui/config/profile_physical.yaml`
- `/home/lenovo/movis_rover_gui/config/default.yaml`
- `/home/lenovo/movis_rover_gui/movis_gcs/comms/hardware_interface.py`
- `/home/lenovo/movis_rover_gui/movis_gcs/comms/ros_interface.py`
- `/home/lenovo/movis_rover_gui/movis_gcs/controllers/arm_physical_2servo.py`
- `/home/lenovo/movis_rover_gui/movis_gcs/core/config_loader.py`

> **CRITICAL ISOLATION INVARIANT:**
> - `config/profile_physical.yaml` MUST remain strictly isolated from all simulation profiles (`simulation`, `cac2026`, `cac2026_manual`, `cac2026_ops`).
> - `ConfigLoader` and `RosTransport` currently enforce `allowed_transports: ["mock"]` and forbid `serial_port` keys on the physical profile. Do **NOT** relax this lock until a dedicated, bench-verified Jetson ROS 2 hardware bridge exists.
> - **NEVER reuse simulator speed, torque, PID, or joint-position limits as physical rover limits** without independent mechanical and electrical validation on the actual as-built hardware.

---

## 1. Current Physical Profile & Hardware Abstraction Audit

| Subsystem | Current GCS Code / Config State | Verification Flags |
|---|---|---|
| **Profile & Transport** | `profile_physical.yaml` locked to `allowed_transports: ["mock"]`; `RosTransport` rejects `physical`. Zero `pyserial` / serial ports in GCS. | `as_built_verified: false`, `firmware_verified: false`, `wiring_diagram_assumed_final: false` |
| **Drive Configuration** | `4wd_skid_steer`, placeholder caps `0.25 m/s` linear, `0.35 rad/s` angular, `15 Hz`, `deadman_timeout_ms: 300`, `max_pwm: 255`. | `wheel_radius_m: null`, `track_width_m: null`, `effective_track_width_m: null`, `encoder_cpr: null`, `encoder_feedback_expected: false` |
| **Actuator Configuration** | `physical_2servo` (`servo_1`, `servo_2`, open-loop `1000–2000 us`, neutral `1500 us`), `has_position_feedback: false`, `mechanisms_enabled: false`. | `calibrated: false`; **Architectural mismatch** vs. CAC 2026 3-DOF closed-loop loader (`lift`, `bucket`, `hopper_gate`) — must confirm actual physical mechanism! |
| **Power & E-Stop** | `battery_monitoring_available: true`, `nominal_bus_v: 12.0`, `low_voltage_warn_v: 11.1`, `rail_loss_threshold_v: 5.0`. | `adc_calibrated: false`, `aux_estop_contact_installed: false` |
| **ESP32 Reference Spec** | `hardware_interface.py` (`Esp32ProtocolSpec`): `115200 baud`, `host_watchdog_ms=300`, `ibus_watchdog_ms=300`, `rc_override_ch5_threshold=1500`, `pwm [-255, 255]`, v1 current / v2 proposed. | Unverified against flashed MCU firmware |
| **ROS 2 Hardware Contract** | `ros_interface.py` (`RosTopicContract`): `/teleop/cmd_vel`, `/teleop/arm_cmd`, `/hw/{software_stop,arm_system,control_mode,battery_state}`, `/odometry/filtered`, `/imu`, `/joint_states`, `/scan_filtered`, `/camera/image`. | Contract only — **no Jetson ROS 2 hardware bridge package implemented yet** |

---

## 2. Missing Hardware & Software Information (Mandatory Confirmation Before Commissioning)

Every item below MUST be measured/confirmed on the as-built MOVIS rover before writing or running any live physical transport:

| # | Domain | Unknowns / Items Requiring Physical Confirmation | Why Blocking / Risk |
|---|---|---|---|
| **1** | **Motor Drivers & Controller** | Exact motor driver model(s) (MD1/MD2), PWM/DIR signal polarity, braking vs. coasting on zero PWM, thermal/overcurrent limits, exact flashed ESP32 firmware source & commit hash. | Wrong polarity or unverified firmware causes runaway or reverse motion on first enable. |
| **2** | **Wheel Motors & Encoders** | Whether quadrature encoders are physically installed and wired; ESP32 PCNT firmware v2 implementation; ticks per revolution (`encoder_cpr`), gear ratio, left/right sign conventions. | Current ESP32 v1 reference has **NO encoder decoding** (`encoder_feedback_expected: false`). |
| **3** | **Wheel Geometry & Odometry** | Measured `wheel_radius_m`, physical `track_width_m`, empirically calibrated `effective_track_width_m` (skid-steer slip multiplier on target surface). | Required for accurate velocity scaling, EKF fusion, and safe autonomous navigation. |
| **4** | **IMU & LiDAR** | Physical IMU chip & mounting orientation (`LSM6DSO` on I2C vs. RealSense IMU), verified 6-DOF no-compass gyro calibration; physical LiDAR model (e.g., RPLiDAR A2), mounting height/tilt angle, USB port / udev symlink, driver QoS. | Wrong TF extrinsics or tilted scan projection corrupts SLAM and obstacle detection. |
| **5** | **Camera & Localization** | Physical camera model (e.g., RealSense D435i/D455), USB3 bandwidth on Jetson Orin Nano, calibrated `CameraInfo` intrinsics, legal competition localization stack (RTAB-Map + ArUco start markers, zero compass/ground truth). | Uncalibrated intrinsics break ArUco range estimates and RGB-D depth maps. |
| **6** | **Loader Actuators & Feedback** | **Critical reconciliation:** confirm whether physical rover uses 2 open-loop RC servos (`profile_physical.yaml`) OR 3 closed-loop loader/hopper actuators (`cac2026_ops`). Confirm driver electronics, current limits, physical hard stops, position sensors (potentiometer/encoder/limit switches), and safe stowed envelope. | Open-loop uncalibrated PWM can stall motors, strip gears, or break mechanical linkages. |
| **7** | **Battery & Power Monitoring** | Battery chemistry/cell count (3S/4S LiPo/LiFePO4), exact voltage divider ratio, ADS1115 calibration curve (`adc_calibrated`), shunt resistors for main/MD1/MD2 current, verified low-voltage & rail-loss thresholds. | Uncalibrated ADC causes false 12 V rail-loss trips or misses real undervoltage. |
| **8** | **Hardware Emergency Stop** | Physical mushroom E-stop switch wiring (must cut motor/actuator power directly via hardware relay independent of Jetson/ESP32); confirm whether an auxiliary contact (`aux_estop_contact_installed`) reports state to Jetson/ESP32. | Software STOP **cannot** substitute for a hardwired physical E-stop relay. |
| **9** | **Physical Watchdog & Comm Loss** | Confirmed ESP32 host serial watchdog (`300 ms`), FlySky iBUS RC watchdog (`300 ms`), RC CH5 override priority (`CH5 > 1500` locks out GCS immediately), and Jetson-side arbiter timeout when Wi-Fi/Ethernet link to operator GCS drops. | Prevents runaway if GCS laptop freezes, Wi-Fi drops, or Jetson hangs. |
| **10** | **ROS 2 Interfaces & QoS** | Authoritative topic names, message types, QoS (`BEST_EFFORT` vs `RELIABLE`, `TRANSIENT_LOCAL` for `/map`), `ROS_DOMAIN_ID` / discovery config (DDS over LAN/Wi-Fi, NOT localhost-only when operator GCS is remote). | QoS mismatches silently drop telemetry or safety status messages. |
| **11** | **Hardware Launch & Jetson Perf** | Jetson Orin Nano bringup launch files (`robot_state_publisher` with physical URDF, hardware bridge nodes, sensors, SLAM), thermal/power mode (`15W`/`MAXN`), and **real Jetson hardware UI/CPU/memory benchmarks** (Phase 5 benchmarks were WSL x86_64 only!). | Unverified Jetson load can starve watchdog heartbeats. |
| **12** | **Electrical & Mechanical Interlocks** | **Three explicit electrical hazards already flagged in `profile_physical.yaml`:**<br>1. **ESP32 GPIO 12 (Rear Left DIR)** strapping-pin boot voltage measurement.<br>2. **ADS1115 (5 V) vs. Jetson/LSM6DSO (3.3 V)** I2C pull-up voltage check (level shifter required if 5 V!).<br>3. **USB isolator ground loop** audit between Jetson 40-pin GND and Common Bus GND. | Electrical faults can permanently damage the Jetson Orin Nano or cause uncommanded boot-time wheel twitches. |

---

## 3. Target Physical Integration Architecture

```text
[Operator Laptop / Jetson Desktop: MOVIS GCS]
  (Profile: physical_ros2 [future], ZERO serial ports)
        │  ROS 2 Jazzy (DDS)
        │  /teleop/cmd_vel, /teleop/arm_cmd, /hw/* services
        ▼
[Jetson Orin Nano — Dedicated ROS 2 Hardware Bridge Package (TO BE BUILT)]
  ├── control_arbiter_node   (sole owner of drive/actuator outputs, 300 ms wall-clock watchdog,
  │                           FlySky RC override lock, mode interlocks: MONITOR / MANUAL / AUTO)
  ├── esp32_bridge_node      (115200 baud framed protocol v2: ARM / ESTOP / CMD / STAT,
  │                           PCNT encoders -> /joint_states & /odom)
  ├── jetson_imu_node        (6-DOF IMU -> /imu, yaw excluded per CAC rule)
  ├── jetson_power_node      (calibrated ADS1115 -> /hw/battery_state, rail-loss & aux E-stop)
  └── sensors + SLAM         (RealSense, RPLiDAR, EKF, RTAB-Map, mission_controller)
        │  Isolated USB-UART (115200 baud, 300 ms MCU host watchdog)
        ▼
[ESP32-WROOM-32 MCU] ──► Motor Drivers (MD1/MD2) & Actuators
        ▲                           ▲
[FlySky RC (CH5 Override)]   [Hardware E-Stop Mushroom Relay (cuts 12V motor power)]
```

### Component Reuse vs. Hardware-Specific Work

| Existing GCS Component | Reuse Status | Required Changes / Verification for Physical Rover |
|---|---|---|
| `MainWindow`, `TopStatusBar`, `VisionPanel` (SLAM + Arena Ref + Camera), `TelemetryPanel`, `SettingsDialog` | **Directly Reusable** | Benchmark on actual Jetson Orin Nano / operator laptop; wire `/hw/battery_state` & RC override status displays in `RosWorkerThread`. |
| `SafetyManager`, `ControlModeManager` | **Directly Reusable** | Already supports `RC_OVERRIDE`, `POWER_RAIL_LOSS`, `LINK_LOST`, `STOP_LATCHED`, explicit `RE-ARM`, and zero auto-resume. |
| `CacManualController` / `SafeTeleopCore` | **Reusable with Physical Limits** | Re-parameterize velocity limits and topics from bench-verified physical profile; never reuse sim `0.35 / 1.50` ceilings blindly. |
| `CacMissionController` & `MissionPanel` | **Reusable** | Requires Jetson-side `mission_controller` + physical legal navigation/obstacle avoidance. |
| `RosTransport` & `RosWorkerThread` | **Needs Physical Profile Extension** | Add separate `ros2_physical` transport mode ONLY after hardware bridge exists; subscribe to `/hw/battery_state`, RC override, aux E-stop, and Jetson arbiter status; keep `physical` mock fallback intact. |
| `PhysicalTwoServoController` vs. `CacActuatorController` | **Hardware-Dependent Audit Required** | Match actual as-built physical actuators (2 open-loop servos vs. 3 closed-loop loader joints) and implement hardware limit/current/stall protection. |
| **Jetson ROS 2 Hardware Bridge Package** | **NEW IMPLEMENTATION REQUIRED** | Does not exist yet (`control_arbiter_node`, `esp32_bridge_node`, `jetson_imu_node`, `jetson_power_node`, physical URDF & launch files). |
| **ESP32 Firmware v2** | **NEW / VERIFICATION REQUIRED** | Add PCNT quadrature encoder decoding, framed `ARM`/`ESTOP`/`STAT` protocol, verified GPIO 12 boot safety, calibrated actuator PWM/feedback. |

---

## 4. Staged Physical Rover Commissioning Sequence

Do **NOT** skip stages. Every stage requires passing criteria and sign-off before advancing:

1. **Stage P1 — Bench Hardware, Electrical & Wiring Inspection (Power OFF, then Logic-Only):**
   - Inspect wiring vs. as-built schematic; verify physical E-stop relay cuts 12 V motor/actuator rail cleanly.
   - Measure **ESP32 GPIO 12** boot voltage, **I2C bus voltage** (`<= 3.3 V` on Jetson/LSM6DSO side), and **USB isolator ground continuity** (no ground loop).
   - Confirm flashed ESP32 firmware version and calibrate ADS1115 voltage/current divider against a multimeter.
2. **Stage P2 — ROS 2 Graph & Read-Only Telemetry Observation (Motor Power OFF / E-Stop Pressed):**
   - Launch Jetson sensors (`imu`, `lidar`, `camera`), power node, and read-only `esp32_bridge_node` (`read_only` GCS profile, zero publishers).
   - Verify live `/imu`, `/scan`, `/camera/image`, `/hw/battery_state`, RC CH5 status, and E-stop/rail-loss status in GCS.
3. **Stage P3 — Motor Controller Communication with Wheels Safely Elevated (Jack Stands):**
   - Lift rover securely on jack stands so all 4 wheels spin freely off the ground with clear perimeter.
   - Verify `control_arbiter_node` boots in `active_source='none'` with zero PWM, FlySky RC CH5 override immediately locks out GCS, and physical E-stop immediately kills motor power.
4. **Stage P4 — Individual Low-Speed Motor Tests (On Jack Stands):**
   - Using ultra-conservative PWM/velocity limits (`<= 10–15%`), test FL, FR, RL, RR spin direction independently.
   - Confirm deadman release stops wheels immediately and `300 ms` serial/arbiter watchdog halts wheels if heartbeat stops.
5. **Stage P5 — Encoder Direction & Odometry Calibration:**
   - Verify all 4 wheel encoders increment positively for forward rotation; measure exact `encoder_cpr`, `wheel_radius_m`, and `track_width_m`.
   - Validate `/odom` and `/odometry/filtered` (EKF) against measured wheel rotations.
6. **Stage P6 — Controlled Low-Speed Ground Movement (Clear Test Area, Spotter on Physical E-Stop):**
   - Place rover on flat, clear test area with a dedicated spotter holding the physical E-stop / RC override transmitter.
   - Run short `0.5–1.0 m` forward, reverse, left, and right pulses; calibrate `effective_track_width_m` on actual surface; confirm RTAB-Map `/map` stability.
7. **Stage P7 — Physical E-Stop, RC Override & Communication-Loss Validation:**
   - During slow forward motion: test (a) GCS `SOFTWARE STOP`, (b) FlySky RC `CH5 > 1500` override, (c) physical E-stop press, and (d) deliberate Wi-Fi/Ethernet link disconnect.
   - Verify immediate halt in all 4 cases and **zero auto-resume** upon restoring link, clearing RC override, or releasing E-stop.
8. **Stage P8 — Individual Physical Actuator Commissioning (Mechanism Mechanically Clear / Current-Limited):**
   - Commission one actuator at a time with bench power supply current limiting and physical end-stop verification.
   - Record real safe limits, stowed positions, velocity caps, and feedback calibration (never copy simulator limits unverified).
9. **Stage P9 — Supervised Integrated Physical Operation:**
   - Integrated manual drive + loader verification on test course, followed by gated short-segment autonomous verification only after physical obstacle avoidance and localization accuracy are validated.
