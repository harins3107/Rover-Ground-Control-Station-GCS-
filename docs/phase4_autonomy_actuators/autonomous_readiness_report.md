# Phase 4H — Stage 4: Autonomous Mission Readiness Report

**Status:** **READY FOR OPERATOR APPROVAL (NO AUTONOMOUS MISSION HAS BEEN STARTED)**
**Target System:** CAC 2026 Gazebo Harmonic competition simulator (`/home/lenovo/cac_sim_jazzy`) via MOVIS GCS (`--profile cac2026_ops --transport ros2_sim`)
**Scope:** Gazebo simulation ONLY — physical rover hardware remains strictly disabled.

---

## 1. Mission Architecture & Distinction from Legacy Evaluation Harnesses

- **Legacy Scripts (`scripts/competition_mission.py`, `scripts/loader_mission.py`):** Standalone CLI evaluation harnesses that subscribe to `/ground_truth/pose`, use blocking `time.sleep()` waits (which violate `drive_arbiter`'s 300 ms wall-clock watchdog), and lack pause/resume/abort/status interfaces.
- **New Phase 4 Autonomous Mission Supervisor (`scripts/mission_controller_core.py`, `scripts/mission_controller.py`, `launch/mission_controller.launch.py`):**
  - Competition-legal localization ONLY: TF `map -> base_footprint` (RTAB-Map + EKF) with `/odometry/filtered` & `/odom` fallback. **ZERO `/ground_truth/pose` subscriptions** (verified by AST unit test and live `ros2 node info /mission_controller`).
  - Publishes drive commands **ONLY to `/mission/cmd_vel`** (NEVER `/cmd_vel`).
  - Exposes `std_srvs/Trigger` services (`/mission/start`, `/mission/pause`, `/mission/resume`, `/mission/abort`, `/mission/stop`, `/mission/reset`) and 5 Hz + event-driven JSON status on `/mission/status`.
  - Always boots in `IDLE`/`READY` — never auto-starts or auto-resumes on restart or reconnect.

---

## 2. Mission State Machine & 11-Stage Sequence

**Explicit 11-State Machine:**
`IDLE` · `READY` · `STARTING` · `RUNNING` · `PAUSING` · `PAUSED` · `RESUMING` · `ABORTING` · `COMPLETED` · `FAILED` · `SAFETY_STOPPED`.
The GCS `MissionPanel` strictly reflects confirmed state from `/mission/status` and never displays `RUNNING` before confirmation.

**11-Stage Sequence (`MISSION_STAGES`):**
1. `VALIDATE_LOCALIZATION` *(stationary zero-velocity heartbeat + stow verify)*
2. `NAVIGATE_TO_DIG` *(supports `short_segment_mode:=true` for Stage 5 short supervised segment test)*
3. `POSITION_FOR_DIG` *(align lane + carry pose)*
4. `LOWER_BUCKET` *(stationary zero-velocity heartbeat + smoothstep dig pose)*
5. `COLLECT_MATERIAL` *(low-speed push `0.12 m/s` + stationary zero-velocity heartbeat over-the-top dump into hopper)*
6. `NAVIGATE_TO_UNLOAD` *(stowed reverse to berm target)*
7. `POSITION_FOR_UNLOAD` *(hold unload pose)*
8. `UNLOAD_HOPPER` *(stationary zero-velocity heartbeat + hopper gate open)*
9. `COMPLETE_CYCLE` *(stationary zero-velocity heartbeat + gate close & stow)*
10. `REPEAT_CYCLE` *(loop for Cycle 2/2)*
11. `SAFE_FINAL_STATE` *(zero drive, stow arm, close gate, `/drive_arbiter/select_none`, `COMPLETED`)*

---

## 3. Navigation, Localization, Arbitration & Watchdog Verification

- **Localization Readiness (Verified Live in Stage 2):**
  - RTAB-Map + EKF publishing TF `map -> base_footprint`, `/odometry/filtered`, and `/map` (`144×91 @ 0.05 m`, `frame_id="map"`).
  - `/mission/status` live confirmation: `state="READY"`, `ready=true`, `localization_live=true`, `joint_feedback_live=true`, `arbiter_healthy=true`, `gz_watchdog_healthy=true`.
- **Exclusive Arbiter Ownership (`drive_arbiter`):**
  - `/cmd_vel` has strictly **1 publisher** (`drive_arbiter`).
  - `MONITOR -> AUTONOMOUS`: requires mission readiness + `/drive_arbiter/select_mission` confirmation before `START` is enabled.
  - `MANUAL -> AUTONOMOUS`: requires deadman released -> `/drive_arbiter/select_none` -> confirmed `active_source="none"` -> `/drive_arbiter/select_mission` -> confirmed `active_source="mission"`.
  - `AUTONOMOUS -> MANUAL` / `MONITOR`: pauses/aborts mission, zeroes `/mission/cmd_vel`, calls `/drive_arbiter/select_none` before any manual source can be selected.
- **Watchdog & Safe 20 Hz Zero-Velocity Heartbeat:**
  - `mission_controller.py` binds its 20 Hz tick timer to `ClockType.STEADY_TIME` (monotonic wall clock, immune to paused `/clock`).
  - During stationary loader stages (`VALIDATE_LOCALIZATION`, `LOWER_BUCKET`, `UNLOAD_HOPPER`, dump waits, `COMPLETE_CYCLE`, `SAFE_FINAL_STATE`), the controller publishes explicit `(0.0, 0.0)` at `20 Hz` to `/mission/cmd_vel` — keeping `drive_arbiter`'s `300 ms` watchdog healthy without ever replaying a prior non-zero velocity.
  - Independent Gazebo `cac_sim::CmdVelWatchdog` (`400 ms` `std::chrono::steady_clock`) remains active and unmodified (`trip_count=0`).
- **Pause, Abort & Global STOP Termination:**
  - `PAUSE` / `ABORT` immediately emit a 5× zero burst on `/mission/cmd_vel`, hold actuators at live measured angles, and call `/drive_arbiter/select_none`.
  - Global `SOFTWARE STOP` (`Space` / `Esc` / `SOFTWARE STOP` button) independently halts manual, sends `/drive_arbiter/stop`, sends `/mission/stop`, and halts actuators — displaying per-subsystem STOP ACKs.

---

## 4. Expected Path, Obstacles & Known Limitations

- **Current Spawn Pose:** Competition arena `world:=competition` at `(-3.5, -1.5, yaw=0)` (starting zone, clear forward runway toward obstacle zone; boulders & craters ahead in `x ∈ [-2.5, 0.0]`).
- **Known Limitation (Honest Scope):** The competition mission's full multi-waypoint obstacle-avoidance path planner over the live RTAB-Map occupancy grid is NOT yet a full Nav2/D* planner; therefore, **Stage 5 MUST begin with `short_segment_mode:=true` (`+0.60 m` straight segment in open starting-zone space)** before any full-arena autonomous cycle is authorized.

---

## 5. Proposed Stage 5 Supervised Autonomous Test Sequence (Awaiting Approval)

1. **Short Segment Test (`short_segment_mode:=true`, `0.60 m`, `max_linear_vel:=0.12`):**
   - Switch `MONITOR -> AUTONOMOUS` (verify `active_source="mission"`).
   - Press `START` -> verify `VALIDATE_LOCALIZATION` stationary 20 Hz zero heartbeat -> verify short `+0.60 m` segment -> verify `PAUSE`, `RESUME`, `ABORT`, and Global `SOFTWARE STOP` -> verify clean return to `active_source="none"` and `0.0 m` post-stop drift.
2. **Full Competition Cycle:** Only after Step 1 passes and the operator explicitly approves a full-arena run (with cubes spawned and route clearance verified).

**Awaiting explicit operator approval before executing Stage 5 live autonomous testing.**
