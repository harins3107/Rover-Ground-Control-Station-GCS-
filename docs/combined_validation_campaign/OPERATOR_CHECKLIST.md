# MOVIS Rover — Operator Checklists (Stages 3, 4 & 6)

> **Usage:** Follow sequentially. Check every box before advancing. Press **`Space`** or **`Esc`** (or click **`SOFTWARE STOP`**) immediately if any anomaly occurs. **Software STOP is NOT a physical E-stop.**

---

## Pre-Campaign Stack Launch Checklist

- [ ] Terminal 1: `source /opt/ros/jazzy/setup.bash && source /home/lenovo/cac_sim_jazzy/install/setup.bash && export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 && ros2 launch cac_sim sim.launch.py world:=competition x:=-3.5 y:=-1.5 yaw:=0 route_markers:=false`
- [ ] Terminal 2: `ros2 launch cac_sim rtabmap.launch.py viz:=false` *(with same ROS/GZ env)*
- [ ] Terminal 4: `cd /home/lenovo/movis_rover_gui && .venv/bin/python main.py --profile cac2026_ops --transport ros2_sim` *(with same ROS/GZ env)*
- [ ] Verified `ros2 topic info /cmd_vel -v` → **`Publisher count: 1`** (`drive_arbiter` ONLY)
- [ ] GCS top bar shows `ROS 2 · SIM LIVE`, `MONITOR`, `STANDBY`
- [ ] `DrivePanel` shows `Arbiter: NONE | A:OK G:OK`, `Linear = 0.10 m/s`, `Angular = 0.30 rad/s`
- [ ] `VisionPanel` shows live `/map`, rover marker in `map` frame (`POSE [SIM · map]`), `ARENA REF · UNALIGNED` inset, and clear camera view ahead
- [ ] `ActuatorPanel` (expanded) shows stowed `/joint_states`: `Lift -1.45r`, `Bucket +0.90r`, `Gate 0.00r`

---

## GATE A — Stage 3: Manual Drive Checklist

- [ ] **Explicit Operator Approval Recorded for Gate A (Stage 3)**
- [ ] **3.1** Click **`MANUAL`** (or `T`) → confirm `CONTROL ENABLED`, `Arbiter: TELEOP | A:OK G:OK`, rover stationary
- [ ] **3.2** Press `W` *without* `Shift` → confirm `CMD Vel = 0.00`, zero motion
- [ ] **3.3** Hold `Shift + W` (1.5 s) → confirm forward `+X` motion, trajectory draws on SLAM map, viewport does not jump/recenter, immediate stop on release (drift `< 0.02 m`)
- [ ] **3.4** Hold `Shift + S` (1.5 s) → confirm reverse `-X` motion, immediate stop on release
- [ ] **3.5** Hold `Shift + A` (1.0 s) → confirm CCW `+yaw` turn, immediate stop on release
- [ ] **3.6** Hold mouse `RIGHT` (1.0 s), drag cursor *outside* button, release → confirm CW `-yaw` turn and immediate stop on outside-release
- [ ] **3.7** Toggle `CAMERA` ↔ `ARENA MAP` 5× → confirm smooth switching, ROS link and `MANUAL` mode uninterrupted
- [ ] **3.8** While holding `Shift + W`, press **`Space`** → confirm immediate halt, `STOPPED` latch, `MONITOR`, `Arbiter: NONE`, subsequent drive inputs blocked
- [ ] **3.9** Click **`RE-ARM`** → confirm safe `STANDBY` in `MONITOR` with zero motion
- [ ] **3.10** Enter `MANUAL` → **Settings → Disconnect** (wait 2 s) → **Connect** → confirm `UNAVAILABLE` on disconnect and **`DISARMED` / `MONITOR`** (zero auto-motion) on reconnect
- [ ] **Gate A Verdict:** `PASS` / `FAIL` — *Do NOT proceed to Gate B unless PASS.*

---

## GATE B — Stage 4: Individual 3-DOF Loader Actuator Checklist

- [ ] **Gate A Passed & Explicit Operator Approval Recorded for Gate B (Stage 4)**
- [ ] Rover stationary (`CMD Vel = 0.00`, `MEAS Vel = 0.00`), `ARMED` + `MANUAL`, area ahead clear (`>= 1.5 m`)
- [ ] **4.0 Stationary Check:** Observe 5 s with no command → `Lift -1.45r`, `Bucket +0.90r`, `Gate 0.00r` steady
- [ ] **4.1 Hopper Gate:** Command `+0.40 rad` → confirm smooth tracking; command `+1.00 rad` and click Gate **`STOP`** mid-move → confirm freeze; click **`GATE CLOSE`** → confirm `0.00 ± 0.08 rad`
- [ ] **4.2 Loader Bucket:** From `+0.90 rad`, command `+0.60 rad` → confirm smooth tracking; test per-joint **`STOP`** on return; complete return to `+0.90 ± 0.08 rad`
- [ ] **4.3 Loader Lift:** Confirm clear ahead; from `-1.45 rad`, command `-1.15 rad` → confirm smooth tracking & stable chassis; test **`STOP ALL`**; click **`STOW`** → confirm `(-1.45, +0.90, 0.00 ± 0.08 rad)`
- [ ] **4.4 Interlock & Global STOP:** Switch to `MONITOR` → confirm sliders/buttons locked; re-enter `MANUAL`, start Gate move (`+0.40`), press **`Space`** → confirm immediate freeze + `STOP_LATCHED`; click **`RE-ARM`** → confirm zero auto-resume
- [ ] **Gate B Verdict:** `PASS` / `FAIL` — *Do NOT proceed to Gate C unless PASS.*

---

## GATE C — Stage 6: Supervised Autonomous Mission Checklist

- [ ] **Gates A & B Passed & Explicit Operator Approval Recorded for Gate C (Stage 6A)**
- [ ] Terminal 3 launched: `ros2 launch cac_sim mission_controller.launch.py short_segment_mode:=true short_segment_distance_m:=0.60 max_linear_vel:=0.12`
- [ ] Confirm `>= 1.2 m` clear open path straight ahead (`+X`) in CAMERA view and rover stowed
- [ ] **6A.1 Readiness:** `MissionPanel` shows `CTRL: LIVE`, `READY`, `Stage: STANDBY`, `0%`, `Arbiter: NONE`, `START` disabled
- [ ] **6A.2 Handoff:** Click **`AUTONOMOUS`** → confirm `Arbiter: MISSION | A:OK G:OK`, manual pad & actuator sliders locked, **`START`** enabled, zero motion
- [ ] **6A.3 Short Segment Run:** Click **`START`** once → verify `VALIDATE_LOCALIZATION` (`0-HB` stationary heartbeat) → `NAVIGATE_TO_DIG` (`+0.60 m`, `<= 0.12 m/s`) → `SAFE_FINAL_STATE` → **`COMPLETED` (`100%`)** and `Arbiter` automatically drops to **`NONE`**
- [ ] **6A.4 Pause & Resume:** Click **`RESET`** → **`AUTONOMOUS`** → **`START`** → click **`PAUSE`** → confirm `PAUSED` & `Arbiter: NONE` → click **`AUTONOMOUS`** → click **`RESUME`** → confirm clean completion
- [ ] **6A.5 Global STOP & Error Recovery:** Reset & start again → press **`Space`** mid-motion → confirm immediate halt, `SAFETY_STOPPED`, `RESUME` blocked → click **`RE-ARM`** → click **`CLR ERR`** → confirm clean return to `MONITOR` / `READY`
- [ ] **Post-Mission Shutdown:** Confirm `MONITOR`, `Arbiter: NONE`, `CMD/MEAS = 0.00`, `gz_watchdog trip_count = 0`, joints stowed; close GCS cleanly, then stop T3 → T2 → T1
- [ ] **Gate C (Phase 6A) Verdict:** `PASS` / `FAIL` *(Separate approval required before any Phase 6B `short_segment_mode:=false` full-cycle run.)*
