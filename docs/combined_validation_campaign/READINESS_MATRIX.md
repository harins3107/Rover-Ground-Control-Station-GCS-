# MOVIS Rover — Master Verification & Readiness Matrix

**Last Updated:** 2026-12-10
**Scope:** Combined Simulation Validation Campaign (Stages 3, 4, 6) + Physical Rover Transition Roadmap
**Legend:**
- **VERIFIED (Unit)** — Covered by passing automated unit/headless UI tests (`68` GCS + `40` `cac_sim_jazzy` = `108/108`).
- **VERIFIED (Passive Live)** — Observed live on ROS 2 Jazzy + Gazebo Harmonic (`cac_sim_jazzy`) with zero motion/actuator commands.
- **UNVERIFIED (Awaiting Gate Approval)** — Implemented and unit-tested, awaiting explicit operator approval for live simulation execution.
- **BLOCKED** — Missing prerequisite hardware, firmware, planner, or safety validation.

---

## 1. Phase A–F & Stage 1–2 Baseline Readiness

| ID | Requirement | Evidence Source | Status | Next Required Action |
|---|---|---|---|---|
| **B-01** | GCS unit & headless UI regression suite across all 5 profiles (`physical`, `simulation`, `cac2026`, `cac2026_manual`, `cac2026_ops`) | `QT_QPA_PLATFORM=offscreen .venv/bin/pytest -v` (`68 passed`) | **VERIFIED (Unit)** | Re-run after any future code change |
| **B-02** | Simulator arbiter, teleop core, and mission supervisor unit tests | `pytest cac_sim_jazzy/test/test_{mission_controller,drive_arbiter,safe_teleop}.py` (`40 passed`) | **VERIFIED (Unit)** | Re-run if `cac_sim_jazzy` is updated |
| **B-03** | Arena map & live SLAM rendering (coverage, stable non-jumping viewport, zoom/pan/reset, trajectory, honest unaligned Arena Reference inset) | `tests/test_slam_map_rendering.py`, `tests/test_master_upgrade_validation.py`, Phase 5 live screenshots | **VERIFIED (Unit + Passive Live)** | Verify live rover trajectory & map growth stability during Gate A (Stage 3) motion |
| **B-04** | Coordinate-frame honesty (`map → base_footprint` live; confirmed NO `arena → map` TF in `cac_sim_jazzy`; zero `/ground_truth/pose` subscription) | `docs/phase5_master_upgrade/ros_graph_verification.txt` | **VERIFIED (Passive Live)** | Keep unaligned inset unless a competition-legal `arena → map` TF publisher is added |
| **B-05** | GUI responsiveness & non-blocking ROS pipeline (10-min live soak, 90 live CAMERA↔MAP switches, disconnect/reconnect recovery, clean shutdown) | `docs/phase5_master_upgrade/stage2_passive_live_benchmark.json` (mean jitter `1.27 ms`, p95 `5.34 ms`, `41.9 ms` close) | **VERIFIED (Passive Live on WSL Host)** | Verify live responsiveness during moving Gazebo runs (Gate A/C) |
| **B-06** | NVIDIA Jetson Orin Nano hardware performance | None — benchmarks ran on Ubuntu 24.04 WSL host | **UNVERIFIED (Hardware Unavailable)** | Run benchmark suite on physical Jetson Orin Nano during physical commissioning |
| **B-07** | Exclusive `/cmd_vel` arbiter ownership (`Publisher count = 1: drive_arbiter`) & independent watchdogs (`300 ms` arbiter + `400 ms` Gazebo `CmdVelWatchdog`) | `docs/phase5_master_upgrade/ros_graph_verification.txt`, `src/cmd_vel_watchdog.cc` | **VERIFIED (Unit + Passive Live)** | Verify live watchdog health (`trip_count=0`) under active Gate A/C motion |
| **B-08** | Complete GUI control audit (no decorative/unwired controls; disabled controls explained; `1280×720` zero-scroll fit) | `IMPLEMENTATION_AND_READINESS_REPORT.md` Section 4, `test_master_upgrade_validation.py` | **VERIFIED (Unit + Passive Live)** | Confirm live interactive button feel during Gates A, B, C |

---

## 2. Gate A — Stage 3 (Individual Manual Drive) Readiness

| ID | Requirement | Evidence Source | Status | Next Required Action |
|---|---|---|---|---|
| **S3-01** | Explicit `MONITOR → MANUAL` handoff via `/drive_arbiter/select_teleop`, zero motion before confirmation | `cac_manual_controller.py`, `test_phase3_cac_manual.py` | **VERIFIED (Unit)** · **UNVERIFIED (Live `cac2026_ops`)** | Execute Step 3.1 after Gate A approval |
| **S3-02** | Low-speed individual FWD / REV / LEFT / RIGHT (`0.10 m/s`, `0.30 rad/s`) + Shift/mouse deadman & outside-release zeroing | `safe_teleop_core.py`, `test_phase3_cac_manual.py`, prior pre-Phase 5 `phase3_live_verification.json` | **UNVERIFIED (Live `cac2026_ops`)** | Execute Steps 3.2–3.6 after Gate A approval; confirm `/teleop/cmd_vel >= 15 Hz` |
| **S3-03** | Live rover trajectory & stable non-recentering SLAM map while moving | `vision_panel.py`, `test_master_upgrade_validation.py` | **VERIFIED (Unit)** · **UNVERIFIED (Live Motion)** | Confirm visually in Step 3.3–3.6 |
| **S3-04** | Mid-motion `SOFTWARE STOP` (`Space`/`Esc`), `STOP_LATCHED`, explicit `RE-ARM` into `MONITOR` | `safety_manager.py`, `cac_mission_controller.py`, `test_phase3_cac_manual.py` | **VERIFIED (Unit)** · **UNVERIFIED (Live `cac2026_ops`)** | Execute Steps 3.8–3.9 after Gate A approval |
| **S3-05** | Controlled communication-loss & reconnect recovery (no auto-arm, no auto-resume) | `stage2_passive_live_benchmark.json` (passive), `test_phase3_cac_manual.py` | **VERIFIED (Unit + Passive Live)** · **UNVERIFIED (Active Manual Mode)** | Execute Step 3.10 after Gate A approval |

---

## 3. Gate B — Stage 4 (Individual 3-DOF Loader Actuators) Readiness

| ID | Requirement | Evidence Source | Status | Next Required Action |
|---|---|---|---|---|
| **S4-01** | Authoritative URDF limits & Gazebo PID interfaces confirmed (`lift [-2.10,+0.50]`, `bucket [-1.20,+2.00]`, `gate [0.00,+1.70]`) | `cac_sim_jazzy/urdf/rover.urdf.xacro:352-502,795-847`, `launch/sim.launch.py:175-184` | **VERIFIED (Configured in URDF + Passive `/joint_states`)** | Confirm live tracking in Gate B |
| **S4-02** | Smoothstep ramped control (`<= 0.50/0.75 rad/s`), freshness gate (`1.5 s`), timeout (`dur + 4.0 s`), anti-conflict & stationary-drive interlocks | `cac_actuator_controller.py`, `test_phase4_autonomy_actuators.py` | **VERIFIED (Unit)** · **UNVERIFIED (Live Sim)** | Execute Steps 4.1–4.4 after Gate A & Gate B approval |
| **S4-03** | Individual live moves: Gate (`+0.40`), Bucket (`+0.90→+0.60`), Lift (`-1.45→-1.15`), per-joint `STOP`, `STOP ALL`, coordinated `STOW` | `actuator_readiness_report.md`, `MASTER_TEST_CAMPAIGN.md` | **UNVERIFIED (Awaiting Gate B Approval)** | Locked behind Gate A pass + Gate B approval |

---

## 4. Gate C — Stage 6 (Supervised Autonomous Competition Mission) Readiness

| ID | Requirement | Evidence Source | Status | Next Required Action |
|---|---|---|---|---|
| **S6-01** | Mission supervisor node boots safely in `IDLE`/`READY`, zero auto-start, zero `/ground_truth/pose`, zero `/cmd_vel` publisher | `mission_controller.py`, `test_mission_controller.py`, live `ros_graph_verification.txt` | **VERIFIED (Unit + Passive Live)** | Ready for Gate C once Gates A & B pass |
| **S6-02** | 14-state competition display (`DIGGING`/`CARRYING`/`DUMPING`), duplicate `START` block, `CLEAR ERR` fault gating, honest STOP ACKs | `cac_mission_controller.py`, `mission_panel.py`, `test_master_upgrade_validation.py` | **VERIFIED (Unit)** · **UNVERIFIED (Live Run)** | Validate live in Gate C Phase 6A |
| **S6-03** | Phase 6A: `short_segment_mode:=true` (`+0.60 m`), stationary `20 Hz` zero heartbeat (`0-HB`), `PAUSE`→`AUTONOMOUS`→`RESUME`, `ABORT`, Global `STOP`, `COMPLETED` | `mission_controller_core.py`, `test_mission_controller.py` | **UNVERIFIED (Awaiting Gate C Approval)** | Locked behind Gate A & B pass + Gate C approval |
| **S6-04** | Phase 6B: Full-arena autonomous obstacle-zone navigation & multi-cycle `DIG → CARRY → DUMP` | `mission_controller_core.py:581-600`, `autonomous_readiness_report.md:64` | **BLOCKED (No Obstacle-Avoidance Planner)** | Requires integrating legal RTAB-Map/LiDAR obstacle avoidance & lane localization (straight-corridor cycle testing only after Phase 6A + separate approval) |

---

## 5. Physical Rover Readiness Matrix

| ID | Requirement | Evidence Source | Status | Next Required Action |
|---|---|---|---|---|
| **P-01** | Physical profile isolation (`allowed_transports: ["mock"]`, zero serial in GCS) | `config/profile_physical.yaml`, `config_loader.py`, `ros_transport.py` | **VERIFIED (Unit)** | Maintain strict isolation |
| **P-02** | As-built electrical safety audit (GPIO 12 boot strapping, ADS1115 5 V vs 3.3 V I2C, USB isolator GND loop, physical E-stop relay) | `config/profile_physical.yaml:12-23` | **BLOCKED (Unverified Hardware)** | Perform Stage P1 bench measurements |
| **P-03** | Physical wheel geometry (`wheel_radius_m`, `track_width_m`, `encoder_cpr`) & ESP32 v2 PCNT encoder firmware | `config/profile_physical.yaml:34-48`, `hardware_interface.py` | **BLOCKED (Null / Unimplemented)** | Flash & verify ESP32 firmware v2 + calibrate on rover (Stages P4–P5) |
| **P-04** | Physical actuator reconciliation (`physical_2servo` open-loop vs. 3-DOF closed-loop loader) & calibration | `config/profile_physical.yaml:50-73`, `arm_physical_2servo.py` | **BLOCKED (Uncalibrated / Mechanism Mismatch)** | Confirm as-built physical mechanism & commission in Stage P8 |
| **P-05** | Jetson Orin Nano ROS 2 hardware bridge package (`control_arbiter_node`, `esp32_bridge_node`, `jetson_imu_node`, `jetson_power_node`) | `hardware_interface.py`, `ros_interface.py`, `README.md:268` | **BLOCKED (Not Implemented)** | Implement & bench-test separate ROS 2 Jazzy hardware bridge package |
| **P-06** | Physical ADC power monitoring & auxiliary E-stop contact | `config/profile_physical.yaml:75-81` | **BLOCKED (`adc_calibrated: false`, `aux_estop_contact_installed: false`)** | Calibrate ADS1115 & confirm hardware E-stop status reporting |
