"""Pure-Python / NumPy message decoders, QoS specs, and safety validators for ROS 2 simulation data.

Deliberately imports NO `rclpy` and NO `PySide6` so every codec can be unit-tested
offline and kept strictly decoupled from the Qt GUI thread.
"""

from __future__ import annotations

import json
import math
import struct
from dataclasses import dataclass
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from movis_gcs.core.telemetry_models import (
    DataStatus,
    MotorId,
    OccupancyGridData,
    WheelFeedbackState,
)

WHEEL_JOINT_TO_MOTOR: Dict[str, MotorId] = {
    "front_left_wheel_joint": MotorId.FL,
    "front_right_wheel_joint": MotorId.FR,
    "rear_left_wheel_joint": MotorId.RL,
    "rear_right_wheel_joint": MotorId.RR,
}

COLLISION_MONITOR_ACTIONS: Dict[int, str] = {
    0: "CLEAR",
    1: "STOP",
    2: "SLOWDOWN",
    3: "APPROACH",
    4: "LIMIT",
}

LIFECYCLE_STATES: Dict[int, str] = {
    0: "UNKNOWN",
    1: "UNCONFIGURED",
    2: "INACTIVE",
    3: "ACTIVE",
    4: "FINALIZED",
}


@dataclass(frozen=True)
class QosPolicySpec:
    """Pure-data QoS descriptor unit-testable without importing rclpy."""

    reliability: str  # "best_effort" | "reliable"
    durability: str  # "volatile" | "transient_local"
    depth: int


# Verified CAC 2026 simulator QoS profiles (from cac_sim_jazzy source):
# - BEST_EFFORT subscribers match both BEST_EFFORT and RELIABLE publishers (aruco_detector.py:112-118)
# - /map from RTAB-Map is latched RELIABLE + TRANSIENT_LOCAL (map_snapshot.py:42-46, mapping.rviz:16-19)
CAC2026_QOS_SPECS: Dict[str, QosPolicySpec] = {
    "clock": QosPolicySpec("best_effort", "volatile", 1),
    "odom_filtered": QosPolicySpec("reliable", "volatile", 10),
    "odom_fallback": QosPolicySpec("best_effort", "volatile", 10),
    "imu": QosPolicySpec("best_effort", "volatile", 5),
    "scan_raw": QosPolicySpec("best_effort", "volatile", 5),
    "lidar_points": QosPolicySpec("best_effort", "volatile", 5),
    "camera_image": QosPolicySpec("best_effort", "volatile", 2),
    "depth_image": QosPolicySpec("best_effort", "volatile", 2),
    "camera_info": QosPolicySpec("best_effort", "volatile", 5),
    "joint_states": QosPolicySpec("best_effort", "volatile", 20),
    "map": QosPolicySpec("reliable", "transient_local", 1),
    "arbiter_status": QosPolicySpec("reliable", "volatile", 10),
    "gz_watchdog_status": QosPolicySpec("reliable", "volatile", 10),
    "mission_status": QosPolicySpec("reliable", "volatile", 10),
}

PHYSICAL_MANUAL_QOS_SPECS: Dict[str, QosPolicySpec] = {
    "gate_status": QosPolicySpec("reliable", "volatile", 10),
    "gate_hold": QosPolicySpec("reliable", "volatile", 10),
    "esp32_status": QosPolicySpec("reliable", "volatile", 10),
    "odom_raw": QosPolicySpec("best_effort", "volatile", 10),
    "odom_filtered": QosPolicySpec("reliable", "volatile", 10),
    "wheel_ticks": QosPolicySpec("best_effort", "volatile", 10),
    "imu": QosPolicySpec("best_effort", "volatile", 5),
    "scan_raw": QosPolicySpec("best_effort", "volatile", 5),
    "scan_filtered": QosPolicySpec("best_effort", "volatile", 5),
    "crater_cells": QosPolicySpec("best_effort", "volatile", 5),
    "camera_image": QosPolicySpec("best_effort", "volatile", 2),
    "depth_image": QosPolicySpec("best_effort", "volatile", 2),
    "camera_info": QosPolicySpec("best_effort", "volatile", 5),
    "localization_status": QosPolicySpec("reliable", "volatile", 10),
    "mission_state": QosPolicySpec("reliable", "volatile", 10),
    "mission_status": QosPolicySpec("reliable", "volatile", 10),
    "payload_level": QosPolicySpec("reliable", "volatile", 10),
    "container_level": QosPolicySpec("reliable", "volatile", 10),
    "arena_boundary": QosPolicySpec("reliable", "transient_local", 1),
    "global_costmap": QosPolicySpec("reliable", "transient_local", 1),
    "local_costmap": QosPolicySpec("reliable", "volatile", 1),
    "slam_map": QosPolicySpec("reliable", "transient_local", 1),
    "collision_monitor_state": QosPolicySpec("reliable", "volatile", 10),
}

CAC2027_SIM_QOS_SPECS: Dict[str, QosPolicySpec] = {
    "clock": QosPolicySpec("best_effort", "volatile", 1),
    "odom_filtered": QosPolicySpec("reliable", "volatile", 10),
    "odom_fallback": QosPolicySpec("best_effort", "volatile", 10),
    "imu": QosPolicySpec("best_effort", "volatile", 5),
    "scan_raw": QosPolicySpec("best_effort", "volatile", 5),
    "scan_filtered": QosPolicySpec("best_effort", "volatile", 5),
    "crater_cells": QosPolicySpec("best_effort", "volatile", 5),
    "camera_image": QosPolicySpec("best_effort", "volatile", 2),
    "depth_image": QosPolicySpec("best_effort", "volatile", 2),
    "camera_info": QosPolicySpec("best_effort", "volatile", 5),
    "joint_states": QosPolicySpec("best_effort", "volatile", 20),
    "localization_status": QosPolicySpec("reliable", "volatile", 10),
    "mission_state": QosPolicySpec("reliable", "volatile", 10),
    "mission_status": QosPolicySpec("reliable", "volatile", 10),
    "payload_level": QosPolicySpec("reliable", "volatile", 10),
    "container_level": QosPolicySpec("reliable", "volatile", 10),
    "arena_boundary": QosPolicySpec("reliable", "transient_local", 1),
    "global_costmap": QosPolicySpec("reliable", "transient_local", 1),
    "local_costmap": QosPolicySpec("reliable", "volatile", 1),
    "slam_map": QosPolicySpec("reliable", "transient_local", 1),
    "map": QosPolicySpec("reliable", "transient_local", 1),
    "collision_monitor_state": QosPolicySpec("reliable", "volatile", 10),
}

# Exact 19 states of origin/dev & origin/navigation_simulation `mission_state_machine.py`
CAC2027_MISSION_STAGE_ORDER: Tuple[str, ...] = (
    "START",
    "LOCALIZE",
    "SURVEY",
    "TRAVEL_TO_EXCAVATION",
    "POSITION_ARM",
    "EXCAVATE",
    "VERIFY_BUCKET_PAYLOAD",
    "MOVE_TO_TRANSFER",
    "RELEASE_TO_CONTAINER",
    "VERIFY_TRANSFER",
    "STOW_ARM",
    "TRAVEL_TO_CONSTRUCTION",
    "POSITION_FOR_DISCHARGE",
    "DISCHARGE",
    "VERIFY_DELIVERY",
    "RETURN",
    "COMPLETE",
)

CAC2027_MISSION_STATES: frozenset[str] = frozenset(
    set(CAC2027_MISSION_STAGE_ORDER) | {"FAILED", "STOPPED"}
)


def get_subscription_qos_spec(profile_name: str, key: str) -> QosPolicySpec:
    """Return the verified QoS specification for a subscription key in the active profile."""
    if profile_name in ("physical_manual", "cac2027_ops") and key in PHYSICAL_MANUAL_QOS_SPECS:
        return PHYSICAL_MANUAL_QOS_SPECS[key]
    if profile_name == "cac2027_sim" and key in CAC2027_SIM_QOS_SPECS:
        return CAC2027_SIM_QOS_SPECS[key]
    if profile_name in ("cac2026", "cac2026_manual", "cac2026_ops") and key in CAC2026_QOS_SPECS:
        return CAC2026_QOS_SPECS[key]
    # Preserved Milestone 2 QoS policy (unchanged)
    m2_defaults: Dict[str, QosPolicySpec] = {
        "clock": QosPolicySpec("best_effort", "volatile", 1),
        "odom_filtered": QosPolicySpec("reliable", "volatile", 10),
        "imu": QosPolicySpec("best_effort", "volatile", 5),
        "scan_raw": QosPolicySpec("best_effort", "volatile", 5),
        "scan_filtered": QosPolicySpec("best_effort", "volatile", 5),
        "crater_cells": QosPolicySpec("reliable", "volatile", 5),
        "camera_image": QosPolicySpec("reliable", "volatile", 2),
        "joint_states": QosPolicySpec("reliable", "volatile", 20),
        "localization_status": QosPolicySpec("reliable", "volatile", 10),
        "mission_state": QosPolicySpec("reliable", "volatile", 10),
        "mission_status": QosPolicySpec("reliable", "volatile", 10),
        "collision_monitor_state": QosPolicySpec("reliable", "volatile", 10),
        "map": QosPolicySpec("reliable", "transient_local", 1),
    }
    return m2_defaults.get(key, QosPolicySpec("reliable", "volatile", 10))


def build_wheel_joint_map(raw_map: Optional[Mapping[str, str]]) -> Dict[str, MotorId]:
    """Convert config wheel_joint_map (joint_name -> 'FL'|'FR'|'RL'|'RR') to MotorId dict."""
    if not raw_map:
        return dict(WHEEL_JOINT_TO_MOTOR)
    out: Dict[str, MotorId] = {}
    for joint_name, mid_str in raw_map.items():
        key = str(mid_str).strip().upper()
        if key in MotorId.__members__:
            out[str(joint_name).strip()] = MotorId[key]
    return out or dict(WHEEL_JOINT_TO_MOTOR)


def validate_ros_drive_topic(
    topic: str,
    forbidden_topics: Iterable[str],
    protected_topics: Iterable[str],
) -> None:
    """Ensure GCS never publishes directly to forbidden or arbiter-protected drive topics."""
    t = topic.strip()
    if not t or not t.startswith("/"):
        raise ValueError(f"Invalid ROS drive command topic: {topic!r}")
    blocked = {x.strip() for x in forbidden_topics} | {x.strip() for x in protected_topics}
    if t in blocked:
        raise ValueError(
            f"Drive command topic '{t}' is forbidden: GCS must route through velocity_smoother and collision_monitor."
        )


def quat_to_euler(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to (roll_rad, pitch_rad, yaw_rad)."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def rad_s_to_rpm(rad_s: float) -> float:
    return (rad_s / (2.0 * math.pi)) * 60.0


def parse_wheel_feedback_from_joint_state(
    names: Sequence[str],
    positions: Sequence[float],
    velocities: Sequence[float],
    timestamp: float,
    status: DataStatus = DataStatus.SIMULATION_LIVE,
    joint_to_motor: Optional[Mapping[str, MotorId]] = None,
) -> Dict[MotorId, WheelFeedbackState]:
    """Extract measured wheel RPM & direction from Gazebo /joint_states.

    Note: `encoder_ticks` remains None because Gazebo JointState reports joint angle (rad)
    and angular velocity (rad/s), not hardware quadrature encoder ticks.
    Handles missing, empty, or mismatched JointState arrays safely.
    """
    out: Dict[MotorId, WheelFeedbackState] = {}
    if not names:
        return out
    mapping = joint_to_motor if joint_to_motor is not None else WHEEL_JOINT_TO_MOTOR
    vel_map = {n: v for n, v in zip(names, velocities)} if velocities else {}
    pos_map = {n: p for n, p in zip(names, positions)} if positions else {}

    for joint_name, mid in mapping.items():
        if joint_name in vel_map and math.isfinite(vel_map[joint_name]):
            rpm = round(rad_s_to_rpm(float(vel_map[joint_name])), 1)
            direction = "FWD" if rpm > 0.3 else "REV" if rpm < -0.3 else "STOP"
            out[mid] = WheelFeedbackState(
                motor_id=mid,
                encoder_ticks=None,  # Honest: simulation JointState provides rad/s, not raw encoder ticks
                measured_rpm=rpm,
                measured_direction=direction,
                status=status,
                timestamp=timestamp,
            )
        elif joint_name in pos_map:
            out[mid] = WheelFeedbackState(
                motor_id=mid,
                encoder_ticks=None,
                measured_rpm=None,
                measured_direction=None,
                status=DataStatus.UNAVAILABLE,
                timestamp=None,
            )
    return out


def parse_arm_measured_from_joint_state(
    names: Sequence[str],
    positions: Sequence[float],
    expected_joints: Iterable[str],
) -> Dict[str, Optional[float]]:
    if not names or not positions:
        return {j: None for j in expected_joints}
    pos_map = {n: float(p) for n, p in zip(names, positions) if math.isfinite(p)}
    return {j: pos_map.get(j) for j in expected_joints}


def decode_image_to_rgb8(
    data: bytes | bytearray | memoryview,
    width: int,
    height: int,
    encoding: str,
    step: int,
) -> Optional[bytes]:
    """Decode ROS sensor_msgs/Image bytes to tightly packed RGB8 bytes (zero-copy fast path for rgb8)."""
    if width <= 0 or height <= 0 or not data or step <= 0:
        return None
    enc = encoding.lower().strip()

    # Zero-copy fast path for tightly packed RGB8 (e.g., 640x480 or 848x480 rgb8)
    if enc == "rgb8" and step == width * 3 and len(data) == width * height * 3:
        return data if isinstance(data, bytes) else bytes(data)

    buf = np.frombuffer(data, dtype=np.uint8)
    expected_rows = height

    if enc in ("rgb8", "bgr8"):
        row_bytes = width * 3
        if step < row_bytes or buf.size < expected_rows * step:
            return None
        arr = buf[: expected_rows * step].reshape(expected_rows, step)[:, :row_bytes].reshape(height, width, 3)
        if enc == "bgr8":
            arr = arr[:, :, ::-1]
        return np.ascontiguousarray(arr).tobytes()

    if enc in ("rgba8", "bgra8"):
        row_bytes = width * 4
        if step < row_bytes or buf.size < expected_rows * step:
            return None
        arr = buf[: expected_rows * step].reshape(expected_rows, step)[:, :row_bytes].reshape(height, width, 4)
        rgb = arr[:, :, :3] if enc == "rgba8" else arr[:, :, 2::-1]
        return np.ascontiguousarray(rgb).tobytes()

    if enc in ("mono8", "8uc1"):
        row_bytes = width
        if step < row_bytes or buf.size < expected_rows * step:
            return None
        gray = buf[: expected_rows * step].reshape(expected_rows, step)[:, :row_bytes].reshape(height, width)
        rgb = np.repeat(gray[:, :, None], 3, axis=2)
        return np.ascontiguousarray(rgb).tobytes()

    return None


def decode_depth_image_stats(
    data: bytes | bytearray | memoryview,
    width: int,
    height: int,
    encoding: str,
    step: int,
    *,
    min_valid_m: float = 0.05,
    max_valid_m: float = 20.0,
) -> Optional[Dict[str, object]]:
    """Defensively validate and summarize 32FC1 or 16UC1 depth frames for observation."""
    if width <= 0 or height <= 0 or not data or step <= 0:
        return None
    enc = encoding.strip().upper()
    if enc == "32FC1":
        bytes_per_px = 4
        row_bytes = width * bytes_per_px
        if step < row_bytes or len(data) < height * step:
            return None
        raw = np.frombuffer(data, dtype=np.uint8)[: height * step].reshape(height, step)[:, :row_bytes]
        arr = np.ascontiguousarray(raw).view(np.float32).reshape(height, width)
        valid = arr[np.isfinite(arr) & (arr >= min_valid_m) & (arr <= max_valid_m)]
    elif enc == "16UC1":
        bytes_per_px = 2
        row_bytes = width * bytes_per_px
        if step < row_bytes or len(data) < height * step:
            return None
        raw = np.frombuffer(data, dtype=np.uint8)[: height * step].reshape(height, step)[:, :row_bytes]
        arr_mm = np.ascontiguousarray(raw).view(np.uint16).reshape(height, width)
        arr_m = arr_mm.astype(np.float32) * 0.001
        valid = arr_m[(arr_m >= min_valid_m) & (arr_m <= max_valid_m)]
    else:
        return None

    return {
        "width": int(width),
        "height": int(height),
        "encoding": enc,
        "valid_pixels": int(valid.size),
        "min_m": round(float(valid.min()), 2) if valid.size else None,
        "max_m": round(float(valid.max()), 2) if valid.size else None,
    }


def parse_camera_info(
    width: int,
    height: int,
    k_matrix: Sequence[float],
    frame_id: str,
) -> Dict[str, object]:
    """Extract camera intrinsics health summary from sensor_msgs/CameraInfo."""
    fx = float(k_matrix[0]) if len(k_matrix) >= 9 and math.isfinite(k_matrix[0]) else 0.0
    fy = float(k_matrix[4]) if len(k_matrix) >= 9 and math.isfinite(k_matrix[4]) else 0.0
    cx = float(k_matrix[2]) if len(k_matrix) >= 9 and math.isfinite(k_matrix[2]) else 0.0
    cy = float(k_matrix[5]) if len(k_matrix) >= 9 and math.isfinite(k_matrix[5]) else 0.0
    calibrated = width > 0 and height > 0 and fx > 0.0 and fy > 0.0
    summary = (
        f"{width}x{height} fx={fx:.1f} fy={fy:.1f} ({frame_id or 'no_frame'})"
        if calibrated
        else f"{width}x{height} UNCALIBRATED (fx={fx:.1f})"
    )
    return {
        "width": int(width),
        "height": int(height),
        "fx": fx,
        "fy": fy,
        "cx": cx,
        "cy": cy,
        "frame_id": str(frame_id),
        "calibrated": calibrated,
        "summary": summary,
    }


# Dark aerospace semantic palette for SLAM OccupancyGrid (RGBA8888, 4-byte-aligned):
# - Unknown (-1): clearly distinguishable dark slate against #0B0F14 viewport canvas
# - Free (0): lighter desaturated blue-grey explored surface
# - Occupied (100): high-contrast amber/coral, distinct from cyan rover footprint (#38A3C7)
OCC_COLOR_UNKNOWN: Tuple[int, int, int, int] = (28, 37, 50, 255)
OCC_COLOR_FREE: Tuple[int, int, int, int] = (68, 89, 114, 255)
OCC_COLOR_OCCUPIED: Tuple[int, int, int, int] = (232, 132, 60, 255)

# Nav2 Costmap2D semantic palette (distinguishes dark unknown, slate-grey free,
# subtle muted inflation halo 1..98, inscribed 99, and high-contrast orange lethal 100):
COSTMAP_COLOR_UNKNOWN: Tuple[int, int, int, int] = (18, 24, 34, 255)
COSTMAP_COLOR_FREE: Tuple[int, int, int, int] = (40, 50, 64, 255)
COSTMAP_COLOR_INFL_LOW: Tuple[int, int, int, int] = (50, 54, 62, 255)
COSTMAP_COLOR_INFL_HIGH: Tuple[int, int, int, int] = (118, 72, 42, 255)
COSTMAP_COLOR_INSCRIBED: Tuple[int, int, int, int] = (156, 86, 40, 255)
COSTMAP_COLOR_LETHAL: Tuple[int, int, int, int] = (244, 138, 46, 255)
BOUNDARY_COLOR_KEEPOUT: Tuple[int, int, int, int] = (196, 106, 48, 95)

# Translucent overlay palettes (free/unknown fully transparent so raw SLAM /map stays crisp underneath)
COSTMAP_OVERLAY_INFL_LOW: Tuple[int, int, int, int] = (217, 119, 6, 28)
COSTMAP_OVERLAY_INFL_HIGH: Tuple[int, int, int, int] = (234, 88, 12, 86)
COSTMAP_OVERLAY_INSCRIBED: Tuple[int, int, int, int] = (234, 88, 12, 128)
COSTMAP_OVERLAY_LETHAL: Tuple[int, int, int, int] = (249, 115, 22, 178)

LOCAL_OVERLAY_INFL_LOW: Tuple[int, int, int, int] = (56, 189, 248, 22)
LOCAL_OVERLAY_INFL_HIGH: Tuple[int, int, int, int] = (139, 92, 246, 78)
LOCAL_OVERLAY_INSCRIBED: Tuple[int, int, int, int] = (168, 85, 247, 124)
LOCAL_OVERLAY_LETHAL: Tuple[int, int, int, int] = (236, 72, 153, 176)


def decode_occupancy_grid(
    data: Sequence[int],
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    origin_yaw: float,
    frame_id: str,
    stamp_sec: Optional[float] = None,
    timestamp: Optional[float] = None,
    status: DataStatus = DataStatus.SIMULATION_LIVE,
    palette_mode: str = "slam",
) -> Optional[OccupancyGridData]:
    """Validate and convert nav_msgs/OccupancyGrid into 4-byte-aligned RGBA8888 OccupancyGridData.

    `palette_mode`:
      - "slam" (default): classic CAC 2026 dark/grey/orange SLAM occupancy palette.
      - "costmap": Nav2 Costmap2D palette separating free (0), muted inflation (1..98),
        inscribed (99), and bright orange lethal obstacles (100).
      - "boundary": transparent free interior + subtle keepout outline for /arena_boundary fallback.
    """
    if width <= 0 or height <= 0 or not math.isfinite(resolution) or resolution <= 0.0:
        return None
    if not (math.isfinite(origin_x) and math.isfinite(origin_y) and math.isfinite(origin_yaw)):
        return None
    expected = width * height
    if len(data) != expected:
        return None
    # Guard against absurdly huge malformed grids on Jetson RAM
    if expected > 16_000_000:
        return None

    cells_arr = np.asarray(data, dtype=np.int8)
    raw_bytes = cells_arr.tobytes()

    # Flip vertically: ROS grid row 0 (origin_y, south) -> image bottom row (height - 1)
    grid_2d = cells_arr.reshape(height, width)[::-1, :]
    rgba = np.empty((height, width, 4), dtype=np.uint8)

    mode = str(palette_mode or "slam").strip().lower()
    known_mask = grid_2d >= 0
    known_count = int(np.count_nonzero(known_mask))
    unknown_count = expected - known_count
    occupied_count = 0
    free_count = 0

    if mode == "boundary":
        rgba[:, :] = (0, 0, 0, 0)
        if known_count > 0:
            clamped = np.clip(grid_2d[known_mask].astype(np.int16), 0, 100)
            occupied_count = int(np.count_nonzero(clamped >= 50))
            free_count = known_count - occupied_count
        occ_mask = grid_2d >= 50
        rgba[occ_mask] = BOUNDARY_COLOR_KEEPOUT
    elif mode in ("costmap_overlay", "local_costmap_overlay"):
        # Transparent free/unknown interior so overlaid costmaps never obscure the primary SLAM /map
        rgba[:, :] = (0, 0, 0, 0)
        is_local = mode == "local_costmap_overlay"
        c_low = LOCAL_OVERLAY_INFL_LOW if is_local else COSTMAP_OVERLAY_INFL_LOW
        c_high = LOCAL_OVERLAY_INFL_HIGH if is_local else COSTMAP_OVERLAY_INFL_HIGH
        c_insc = LOCAL_OVERLAY_INSCRIBED if is_local else COSTMAP_OVERLAY_INSCRIBED
        c_leth = LOCAL_OVERLAY_LETHAL if is_local else COSTMAP_OVERLAY_LETHAL
        if known_count > 0:
            clamped_all = np.clip(grid_2d.astype(np.int16), -1, 100)
            clamped_known = clamped_all[known_mask]
            occupied_count = int(np.count_nonzero(clamped_known >= 50))
            free_count = known_count - occupied_count

            infl_m = (clamped_all >= 1) & (clamped_all <= 98)
            insc_m = clamped_all == 99
            leth_m = clamped_all >= 100
            if np.any(infl_m):
                t = (clamped_all[infl_m].astype(np.float32) - 1.0) / 97.0
                for ch in range(4):
                    rgba[infl_m, ch] = np.rint(c_low[ch] + t * (c_high[ch] - c_low[ch])).astype(np.uint8)
            rgba[insc_m] = c_insc
            rgba[leth_m] = c_leth
    elif mode == "costmap":
        rgba[:, :] = COSTMAP_COLOR_UNKNOWN
        if known_count > 0:
            clamped_all = np.clip(grid_2d.astype(np.int16), -1, 100)
            clamped_known = clamped_all[known_mask]
            occupied_count = int(np.count_nonzero(clamped_known >= 50))
            free_count = known_count - occupied_count

            free_m = clamped_all == 0
            infl_m = (clamped_all >= 1) & (clamped_all <= 98)
            insc_m = clamped_all == 99
            leth_m = clamped_all >= 100

            rgba[free_m] = COSTMAP_COLOR_FREE
            if np.any(infl_m):
                t = (clamped_all[infl_m].astype(np.float32) - 1.0) / 97.0
                rgba[infl_m, 0] = np.rint(
                    COSTMAP_COLOR_INFL_LOW[0] + t * (COSTMAP_COLOR_INFL_HIGH[0] - COSTMAP_COLOR_INFL_LOW[0])
                ).astype(np.uint8)
                rgba[infl_m, 1] = np.rint(
                    COSTMAP_COLOR_INFL_LOW[1] + t * (COSTMAP_COLOR_INFL_HIGH[1] - COSTMAP_COLOR_INFL_LOW[1])
                ).astype(np.uint8)
                rgba[infl_m, 2] = np.rint(
                    COSTMAP_COLOR_INFL_LOW[2] + t * (COSTMAP_COLOR_INFL_HIGH[2] - COSTMAP_COLOR_INFL_LOW[2])
                ).astype(np.uint8)
                rgba[infl_m, 3] = 255
            rgba[insc_m] = COSTMAP_COLOR_INSCRIBED
            rgba[leth_m] = COSTMAP_COLOR_LETHAL
    else:
        # Default: classic SLAM palette (unknown dark slate, free blue-grey, occupied bright orange)
        rgba[:, :] = OCC_COLOR_UNKNOWN
        if known_count > 0:
            clamped_known = np.clip(grid_2d[known_mask].astype(np.int16), 0, 100)
            occupied_count = int(np.count_nonzero(clamped_known >= 50))
            free_count = known_count - occupied_count
            vals = clamped_known.astype(np.float32)
            t = vals / 100.0
            r = np.rint(OCC_COLOR_FREE[0] + t * (OCC_COLOR_OCCUPIED[0] - OCC_COLOR_FREE[0])).astype(np.uint8)
            g = np.rint(OCC_COLOR_FREE[1] + t * (OCC_COLOR_OCCUPIED[1] - OCC_COLOR_FREE[1])).astype(np.uint8)
            b = np.rint(OCC_COLOR_FREE[2] + t * (OCC_COLOR_OCCUPIED[2] - OCC_COLOR_FREE[2])).astype(np.uint8)
            rgba[known_mask, 0] = r
            rgba[known_mask, 1] = g
            rgba[known_mask, 2] = b
            rgba[known_mask, 3] = 255

    cell_area = float(resolution) * float(resolution)
    explored_pct = round((known_count / float(expected)) * 100.0, 1) if expected > 0 else 0.0
    explored_area_m2 = round(known_count * cell_area, 2)
    occupied_area_m2 = round(occupied_count * cell_area, 2)

    return OccupancyGridData(
        width=int(width),
        height=int(height),
        resolution=float(resolution),
        origin_x=float(origin_x),
        origin_y=float(origin_y),
        origin_yaw=float(origin_yaw),
        frame_id=str(frame_id or "map"),
        stamp_sec=stamp_sec,
        cells=raw_bytes,
        rgba_bytes=np.ascontiguousarray(rgba).tobytes(),
        bytes_per_line=int(width) * 4,
        free_cells=free_count,
        occupied_cells=occupied_count,
        unknown_cells=unknown_count,
        explored_pct=explored_pct,
        explored_area_m2=explored_area_m2,
        occupied_area_m2=occupied_area_m2,
        status=status,
        timestamp=timestamp,
    )


def scan_to_world_xy(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    pose_x: float,
    pose_y: float,
    pose_yaw: float,
    stride: int = 2,
    max_points: int = 240,
) -> Tuple[Tuple[float, float], ...]:
    """Project valid LaserScan returns into arena world coordinates."""
    pts: List[Tuple[float, float]] = []
    step = max(1, int(stride))
    for i in range(0, len(ranges), step):
        r = float(ranges[i])
        if not math.isfinite(r) or r <= range_min or r >= range_max:
            continue
        ang = pose_yaw + angle_min + i * angle_increment
        pts.append((round(pose_x + r * math.cos(ang), 3), round(pose_y + r * math.sin(ang), 3)))
        if len(pts) >= max_points:
            break
    return tuple(pts)


def scan_to_world_xy_3d(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    tx: float,
    ty: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
    stride: int = 1,
    max_points: int = 360,
) -> Tuple[Tuple[float, float], ...]:
    """Project valid LaserScan returns into map (x, y) using full 3D TF rotation (supports pitched LiDAR)."""
    # First two rows of 3x3 rotation matrix from quaternion (x, y, z, w) applied to (r*cos(a), r*sin(a), 0)
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)

    pts: List[Tuple[float, float]] = []
    step = max(1, int(stride))
    for i in range(0, len(ranges), step):
        r = float(ranges[i])
        if not math.isfinite(r) or r <= range_min or r >= range_max:
            continue
        ang = angle_min + i * angle_increment
        lx = r * math.cos(ang)
        ly = r * math.sin(ang)
        wx = tx + r00 * lx + r01 * ly
        wy = ty + r10 * lx + r11 * ly
        pts.append((round(wx, 3), round(wy, 3)))
        if len(pts) >= max_points:
            break
    return tuple(pts)


def parse_pointcloud2_xy(
    data: bytes,
    point_step: int,
    width: int,
    height: int,
    x_offset: int,
    y_offset: int,
    max_points: int = 300,
) -> Tuple[Tuple[float, float], ...]:
    """Extract (x, y) float32 points from sensor_msgs/PointCloud2 (e.g., /crater_cells)."""
    n_pts = width * height
    if n_pts <= 0 or point_step < 8 or len(data) < n_pts * point_step:
        return ()
    stride = max(1, n_pts // max_points)
    out: List[Tuple[float, float]] = []
    for idx in range(0, n_pts, stride):
        base = idx * point_step
        x = struct.unpack_from("<f", data, base + x_offset)[0]
        y = struct.unpack_from("<f", data, base + y_offset)[0]
        if math.isfinite(x) and math.isfinite(y):
            out.append((round(x, 3), round(y, 3)))
    return tuple(out)


def parse_json_safe(raw: str) -> Dict[str, object]:
    try:
        parsed = json.loads(raw)
        return parsed if isinstance(parsed, dict) else {}
    except (TypeError, ValueError):
        return {}


def parse_esp32_status_json(raw: str) -> Dict[str, object]:
    """Defensively parse `/esp32/status` JSON published by Jetson `esp32_bridge`."""
    data = parse_json_safe(raw)
    if not data:
        return {}
    return {
        "connected": bool(data.get("connected", False)),
        "port": str(data.get("port", "")),
        "hello_ack": bool(data.get("hello_ack", False)),
        "firmware_id": str(data.get("firmware_id", "")),
        "boot_count": int(data.get("boot_count", 0) or 0),
        "restarted": bool(data.get("restarted", False)),
        "rx_age_ms": None if data.get("rx_age_ms") is None else float(data["rx_age_ms"]),
        "enc_age_ms": None if data.get("enc_age_ms") is None else float(data["enc_age_ms"]),
        "enc_stale": bool(data.get("enc_stale", True)),
        "enc_stale_timeout_sec": float(data.get("enc_stale_timeout_sec", 0.5) or 0.5),
        "rc_valid": bool(data.get("rc_valid", False)),
        "rc_override": bool(data.get("rc_override", False)),
        "rc_ch5": int(data.get("rc_ch5", 0) or 0),
        "cmd_age_ms": None if data.get("cmd_age_ms") is None else float(data["cmd_age_ms"]),
        "applied_pwm_left": int(data.get("applied_pwm_left", 0) or 0),
        "applied_pwm_right": int(data.get("applied_pwm_right", 0) or 0),
        "serial_error": str(data.get("serial_error", "")),
    }


def parse_velocity_gate_status_json(raw: str) -> Dict[str, object]:
    """Defensively parse `/velocity_gate/status` JSON published by Jetson `velocity_gate`."""
    data = parse_json_safe(raw)
    if not data:
        return {}
    stale_raw = data.get("stale_sensors", [])
    stale_tuple = tuple(str(x) for x in stale_raw) if isinstance(stale_raw, list) else ()
    return {
        "manual_mode": bool(data.get("manual_mode", False)),
        "active_source": str(data.get("active_source", "none")),
        "stopped": bool(data.get("stopped", True)),
        "stop_reason": str(data.get("stop_reason", "")),
        "paused": bool(data.get("paused", False)),
        "stale_sensors": stale_tuple,
        "teleop_cmd_age_ms": None if data.get("teleop_cmd_age_ms") is None else float(data["teleop_cmd_age_ms"]),
        "output_linear_mps": float(data.get("output_linear_mps", 0.0) or 0.0),
        "output_angular_rps": float(data.get("output_angular_rps", 0.0) or 0.0),
        "max_v": float(data.get("max_v", 0.30) or 0.30),
        "max_w": float(data.get("max_w", 0.60) or 0.60),
        "timeout_ms": int(data.get("timeout_ms", 300) or 300),
        "rc_override_blocked": bool(data.get("rc_override_blocked", False)),
        "rc_ch5": int(data.get("rc_ch5", 0) or 0),
        "esp32_connected": bool(data.get("esp32_connected", False)),
    }


def parse_wheel_ticks_feedback(
    ticks: Sequence[int],
    prev_ticks: Optional[Sequence[int]],
    dt_sec: Optional[float],
    timestamp: float,
    *,
    counts_per_rev: Optional[float] = None,
    channel_map: Optional[Mapping[str, int]] = None,
    status: DataStatus = DataStatus.LIVE,
) -> Dict[MotorId, WheelFeedbackState]:
    """Convert `/wheel_ticks` Int32MultiArray `[c0, c1, c2, c3]` into honest measured WheelFeedbackState.

    RPM is computed ONLY when `counts_per_rev` is calibrated/known and `dt_sec > 0`; otherwise
    `measured_rpm` stays None while raw `encoder_ticks` and tick-delta direction are reported.
    """
    out: Dict[MotorId, WheelFeedbackState] = {}
    if not ticks or len(ticks) < 4:
        return out
    ch_map = channel_map or {"FL": 0, "RL": 1, "FR": 2, "RR": 3}
    valid_dt = dt_sec is not None and math.isfinite(dt_sec) and dt_sec > 1e-4

    for mid in MotorId:
        idx = int(ch_map.get(mid.value, -1))
        if idx < 0 or idx >= len(ticks):
            continue
        cur = int(ticks[idx])
        rpm: Optional[float] = None
        direction: Optional[str] = None
        if prev_ticks is not None and idx < len(prev_ticks) and valid_dt:
            delta = cur - int(prev_ticks[idx])
            direction = "FWD" if delta > 0 else "REV" if delta < 0 else "STOP"
            if counts_per_rev is not None and counts_per_rev > 0.0:
                rpm = round((delta / float(counts_per_rev)) * (60.0 / float(dt_sec)), 1)
        out[mid] = WheelFeedbackState(
            motor_id=mid,
            encoder_ticks=cur,
            measured_rpm=rpm,
            measured_direction=direction,
            status=status,
            timestamp=timestamp,
        )
    return out


def parse_cac2027_mission_status_json(raw: str) -> Dict[str, object]:
    """Parse `/mission_status` JSON published by `cac_rover` / `cac_sim` `mission_state_machine.py`."""
    data = parse_json_safe(raw)
    if not data:
        return {}
    state = str(data.get("state", "UNAVAILABLE") or "UNAVAILABLE").strip().upper()
    summary = data.get("summary") if isinstance(data.get("summary"), dict) else {}
    material = summary.get("material") if isinstance(summary.get("material"), dict) else {}

    stage_index = 0
    progress_pct = 0.0
    if state in CAC2027_MISSION_STAGE_ORDER:
        stage_index = CAC2027_MISSION_STAGE_ORDER.index(state) + 1
        progress_pct = round(
            (stage_index / float(len(CAC2027_MISSION_STAGE_ORDER))) * 100.0, 1
        )
    elif state == "COMPLETE":
        stage_index = len(CAC2027_MISSION_STAGE_ORDER)
        progress_pct = 100.0

    cycles_ok = summary.get("cycles_ok")
    cycles_started = summary.get("cycles_started")
    cycles_left = data.get("cycles_left")
    total_cycles = 1
    if cycles_ok is not None and cycles_left is not None:
        try:
            total_cycles = max(1, int(cycles_ok) + int(cycles_left))
        except (TypeError, ValueError):
            total_cycles = 1
    elif cycles_started is not None:
        try:
            total_cycles = max(1, int(cycles_started))
        except (TypeError, ValueError):
            total_cycles = 1

    def _opt_float(val: object) -> Optional[float]:
        if val is None:
            return None
        try:
            f = float(val)  # type: ignore[arg-type]
            return f if math.isfinite(f) else None
        except (TypeError, ValueError):
            return None

    def _opt_int(val: object) -> Optional[int]:
        if val is None:
            return None
        try:
            return int(val)  # type: ignore[arg-type]
        except (TypeError, ValueError):
            return None

    return {
        "state": state,
        "note": str(data.get("note", "") or ""),
        "fail_reason": str(data.get("fail_reason", "") or ""),
        "stop_requests": int(data.get("stop_requests", 0) or 0),
        "cycles_left": _opt_int(cycles_left),
        "cycles_ok": _opt_int(cycles_ok),
        "cycles_started": _opt_int(cycles_started),
        "total_cycles": total_cycles,
        "elapsed_sec": _opt_float(summary.get("run_time_sec")),
        "budget_sec": _opt_float(summary.get("time_budget_sec")) or 600.0,
        "bucket_l": _opt_float(material.get("bucket_l", material.get("in_bucket_l"))),
        "container_l": _opt_float(material.get("container_l", material.get("in_container_l"))),
        "berm_target_l": _opt_float(
            material.get("berm_target_l", material.get("deposited_in_target_l", material.get("delivered_l")))
        ),
        "stage_index": stage_index,
        "total_stages": len(CAC2027_MISSION_STAGE_ORDER),
        "progress_pct": progress_pct,
        "autonomy_enabled": (
            None if "autonomy_enabled" not in data or data["autonomy_enabled"] is None else bool(data["autonomy_enabled"])
        ),
        "stamp_sec": _opt_float(data.get("stamp_sec")),
        "start_service_available": bool(data.get("start_service_available", False)),
        "startable": bool(data.get("startable", False)),
        "start_blockers": (
            tuple(str(b) for b in data["start_blockers"] if str(b).strip())
            if isinstance(data.get("start_blockers"), list)
            else ()
        ),
    }


def parse_localization_status_json(raw: str) -> Dict[str, object]:
    """Parse `/localization/status` JSON published by `marker_localizer.py`."""
    data = parse_json_safe(raw)
    if not data:
        return {}
    m2o = data.get("map_to_odom")
    pose: Optional[Tuple[float, float, float]] = None
    if isinstance(m2o, (list, tuple)) and len(m2o) >= 3:
        try:
            vals = (float(m2o[0]), float(m2o[1]), float(m2o[2]))
            if all(math.isfinite(v) for v in vals):
                pose = vals
        except (TypeError, ValueError):
            pose = None
    age_raw = data.get("last_fix_age_sec")
    age_sec: Optional[float] = None
    if age_raw is not None:
        try:
            f = float(age_raw)
            if math.isfinite(f):
                age_sec = f
        except (TypeError, ValueError):
            age_sec = None
    detected_ids: Tuple[int, ...] = ()
    last_det = data.get("last_detection")
    if isinstance(last_det, dict) and isinstance(last_det.get("ids"), list):
        ids_clean: List[int] = []
        for raw_id in last_det["ids"]:
            try:
                ids_clean.append(int(raw_id))
            except (TypeError, ValueError):
                pass
        detected_ids = tuple(sorted(set(ids_clean)))
    return {
        "initialized": bool(data.get("initialized", False)),
        "fixes": int(data.get("fixes", 0) or 0),
        "last_fix_age_sec": age_sec,
        "map_to_odom": pose,
        "detected_ids": detected_ids,
    }
