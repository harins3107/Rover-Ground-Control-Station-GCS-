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


# Verified CAC 2026 simulator QoS profiles (from /home/lenovo/cac_sim_jazzy source):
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


def get_subscription_qos_spec(profile_name: str, key: str) -> QosPolicySpec:
    """Return the verified QoS specification for a subscription key in the active profile."""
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
    data: bytes,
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
        return data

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
    data: bytes,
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
) -> Optional[OccupancyGridData]:
    """Validate and convert nav_msgs/OccupancyGrid into 4-byte-aligned RGBA8888 OccupancyGridData."""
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

    # Default: unknown (< 0, including -1 and any defensively rejected negative values)
    rgba[:, :] = OCC_COLOR_UNKNOWN

    # Known cells (>= 0): defensively clamp > 100 to 100 and interpolate 0..100 smoothly
    known_mask = grid_2d >= 0
    if np.any(known_mask):
        vals = np.clip(grid_2d[known_mask].astype(np.int16), 0, 100).astype(np.float32)
        t = vals / 100.0
        r = np.rint(OCC_COLOR_FREE[0] + t * (OCC_COLOR_OCCUPIED[0] - OCC_COLOR_FREE[0])).astype(np.uint8)
        g = np.rint(OCC_COLOR_FREE[1] + t * (OCC_COLOR_OCCUPIED[1] - OCC_COLOR_FREE[1])).astype(np.uint8)
        b = np.rint(OCC_COLOR_FREE[2] + t * (OCC_COLOR_OCCUPIED[2] - OCC_COLOR_FREE[2])).astype(np.uint8)
        rgba[known_mask, 0] = r
        rgba[known_mask, 1] = g
        rgba[known_mask, 2] = b
        rgba[known_mask, 3] = 255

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
