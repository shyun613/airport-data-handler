#!/usr/bin/env python3
"""Interactive plane annotation tool.

Displays camera image (top) + satellite map (bottom) for each entry in gt_meta.json.
Click on the satellite map to annotate ground plane points (planes_latlon).
Results are saved to gt_meta_plane.json (original gt_meta.json is never modified).
When moving to next frame, points are carried forward and out-of-view points
for the next satellite panel are removed.

Controls:
  --mode label (default)            Full interactive labeling workflow
  --mode viz                        Read-only lightweight viewer
  --mode save                       Batch-save viz-style JPGs (no GUI)
  r                                Toggle label ↔ viz mode
  Left-click          (satellite)  Add green annotation point
  Shift + Left-click  (satellite)  Drag nearest point to new position
  Ctrl + Left-click   (satellite)  Delete nearest point (+future frames)
  Ctrl+Shift + Left-click          Delete nearest point (current frame only)
  Right-click         (satellite)  Delete nearest point (macOS-friendly)
  - / +                             Zoom out / in satellite map
  n / Right-arrow                  Next entry (auto-saves)
  p / Left-arrow                   Previous entry (auto-saves)
  Up-arrow                         Jump forward 10 frames (auto-saves)
  Down-arrow                       Jump back 10 frames (auto-saves)
  ]                                Next scene/folder (auto-saves)
  [                                Previous scene/folder (auto-saves)
  z                                Toggle satellite preview window
  t                                Toggle front→tele propagation (front only)
  q / Esc                          Quit (auto-saves)
"""

from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

import cv2
import numpy as np
from PIL import Image
from staticmap import CircleMarker, StaticMap

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

ESRI_SATELLITE_URL = (
    "https://server.arcgisonline.com/ArcGIS/rest/services/"
    "World_Imagery/MapServer/tile/{z}/{y}/{x}"
)
TILE_SIZE = 256
EARTH_R = 6_371_000.0

COLOR_EGO = (0, 0, 220)       # red (BGR)
COLOR_POINT = (0, 200, 0)     # green (BGR)
COLOR_DRAG = (0, 255, 255)    # yellow highlight while dragging
COLOR_EGO_OUTLINE = (240, 240, 240)
POINT_RADIUS = 8
EGO_RADIUS = 7
EGO_HEADING_LENGTH_M = 8.0
COLOR_FOV = (0, 0, 0)         # black (BGR)
FOV_LINE_THICKNESS = 2
DRAG_RADIUS = 15              # pixels to detect nearest point for drag/delete
STATUS_HEIGHT = 28
STATUS_BG = (40, 40, 40)
STATUS_FG = (220, 220, 220)
DISPLAY_SCALE = 1.5

# Cross-platform key codes for navigation.
# OpenCV may return different values by backend/OS, so we check both full code
# and low byte for robustness.
KEY_NEXT = {ord("n"), ord("N"), 83, 2555904, 65363, 63235}
KEY_PREV = {ord("p"), ord("P"), 81, 2424832, 65361, 63234}
KEY_JUMP_FWD = {0, 82, 2490368, 65362, 63232}   # Up arrow   → +10
KEY_JUMP_BACK = {1, 84, 2621440, 65364, 63233}  # Down arrow → −10
FRAME_JUMP = 10
KEY_QUIT = {ord("q"), ord("Q"), 27}
KEY_NEXT_SCENE = {ord("]"), ord("}"), 93, 125, 65366, 63277}
KEY_PREV_SCENE = {ord("["), ord("{"), 91, 123}
KEY_ZOOM_OUT = {ord("-"), ord("_"), 45, 173, 189}
KEY_ZOOM_IN = {ord("="), ord("+"), 61, 43, 171, 187}
KEY_TOGGLE_SAT_PREVIEW = {ord("z"), ord("Z")}
KEY_TOGGLE_PROPAGATION = {ord("t"), ord("T")}
KEY_TOGGLE_MODE = {ord("r"), ord("R")}
ZOOM_MIN = 3
ZOOM_MAX = 20
POINT_MATCH_TOL = 1e-9
DEFAULT_CAM_INTRINSIC_YAML = "/Users/albert/data/icn/ego/cam_intrinsic.yaml"
SAT_PREVIEW_WIN_NAME = "Satellite Preview (Default Zoom)"
SAT_PREVIEW_CENTER_ROUND_DECIMALS = 5

# Front → tele annotation propagation: match frames whose image timestamps
# (ns-encoded filename stems) differ by at most 50 ms.
TELE_PROPAGATION_TOL_NS = 50_000_000

PlaneId = int
LatLon = Tuple[float, float]
BlockIntervals = Dict[PlaneId, List[List[Optional[int]]]]
ManualKeyframes = Dict[PlaneId, Set[int]]


def _key_matches(key: int, candidates: set[int]) -> bool:
    return key in candidates or (key & 0xFF) in candidates


def _run_osascript(script: str) -> Optional[str]:
    try:
        return subprocess.check_output(
            ["osascript", "-e", script],
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
    except (FileNotFoundError, subprocess.SubprocessError):
        return None


def _terminal_app_name() -> Optional[str]:
    term_program = os.environ.get("TERM_PROGRAM", "").lower()
    if term_program in {"apple_terminal", "terminal", "apple_terminal.app"}:
        return "Terminal"
    if term_program in {"iterm.app", "iterm2"}:
        return "iTerm2"
    return None


def _terminal_window_origin_on_macos() -> Optional[Tuple[int, int]]:
    if sys.platform != "darwin":
        return None
    app_name = _terminal_app_name()
    if not app_name:
        return None
    raw = _run_osascript(f'tell application "{app_name}" to get bounds of front window')
    if not raw:
        return None
    nums = re.findall(r"-?\d+", raw)
    if len(nums) < 2:
        return None
    return int(nums[0]), int(nums[1])


def move_window_to_terminal_monitor(win_name: str) -> None:
    """Best-effort: place OpenCV window near the terminal window on macOS."""
    origin = _terminal_window_origin_on_macos()
    if origin is None:
        return
    x, y = origin
    try:
        cv2.moveWindow(win_name, x + 20, y + 40)
    except cv2.error:
        pass

# ---------------------------------------------------------------------------
# Mercator helpers
# ---------------------------------------------------------------------------

def _lon_to_world_x(lon: float, zoom: int) -> float:
    return (lon + 180.0) / 360.0 * TILE_SIZE * (2 ** zoom)


def _lat_to_world_y(lat: float, zoom: int) -> float:
    lat_r = math.radians(lat)
    return (
        (1.0 - math.log(math.tan(lat_r) + 1.0 / math.cos(lat_r)) / math.pi)
        / 2.0
        * TILE_SIZE
        * (2 ** zoom)
    )


def pixel_to_latlon(
    px: float,
    py: float,
    center_lat: float,
    center_lon: float,
    zoom: int,
    width: int,
    height: int,
) -> Tuple[float, float]:
    """Satellite panel pixel → (lat, lon)."""
    world_x = _lon_to_world_x(center_lon, zoom) - width / 2 + px
    world_y = _lat_to_world_y(center_lat, zoom) - height / 2 + py
    lon = world_x / (TILE_SIZE * 2 ** zoom) * 360.0 - 180.0
    n = math.pi - 2.0 * math.pi * world_y / (TILE_SIZE * 2 ** zoom)
    lat = math.degrees(math.atan(math.sinh(n)))
    return lat, lon


def latlon_to_pixel(
    lat: float,
    lon: float,
    center_lat: float,
    center_lon: float,
    zoom: int,
    width: int,
    height: int,
) -> Tuple[int, int]:
    """(lat, lon) → satellite panel pixel."""
    wx = _lon_to_world_x(lon, zoom)
    wy = _lat_to_world_y(lat, zoom)
    cx = _lon_to_world_x(center_lon, zoom)
    cy = _lat_to_world_y(center_lat, zoom)
    return int(wx - cx + width / 2), int(wy - cy + height / 2)


def _enu_offset_to_latlon(
    east_m: float,
    north_m: float,
    lat0: float,
    lon0: float,
) -> LatLon:
    lat = lat0 + math.degrees(north_m / EARTH_R)
    cos_lat0 = math.cos(math.radians(lat0))
    if abs(cos_lat0) < 1e-9:
        lon = lon0
    else:
        lon = lon0 + math.degrees(east_m / (EARTH_R * cos_lat0))
    return lat, lon


def _parse_float_list_yaml_section(text: str, section_name: str) -> Dict[str, List[float]]:
    """Parse a simple YAML section where each row is: camera: [f1, f2, ...]."""
    lines = text.replace("\t", " ").splitlines()
    in_section = False
    parsed: Dict[str, List[float]] = {}
    row_pattern = re.compile(r"^\s*([A-Za-z0-9_]+)\s*:\s*\[(.*?)\]\s*$")

    for line in lines:
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue

        if not in_section:
            if stripped == f"{section_name}:":
                in_section = True
            continue

        # Stop when the next top-level YAML section starts.
        if not line.startswith(" "):
            break

        match = row_pattern.match(line)
        if not match:
            continue
        cam = match.group(1)
        vals = [v.strip() for v in match.group(2).split(",")]
        parsed[cam] = [float(v) for v in vals if v]

    return parsed


def load_camera_distortion_map(cam_intrinsic_yaml: Path) -> Dict[str, np.ndarray]:
    """Load {camera: distortion_coeffs} from cam_intrinsic.yaml cam_int_distortion."""
    text = cam_intrinsic_yaml.read_text(encoding="utf-8")
    raw = _parse_float_list_yaml_section(text, "cam_int_distortion")
    distortions: Dict[str, np.ndarray] = {}
    for cam, coeffs in raw.items():
        if len(coeffs) < 4:
            continue
        distortions[cam] = np.array(coeffs, dtype=float)
    return distortions


# ---------------------------------------------------------------------------
# 3-D projection: lat/lon → camera pixel
# ---------------------------------------------------------------------------

def _latlon_to_enu(
    lat: float, lon: float, lat0: float, lon0: float
) -> np.ndarray:
    """Local ENU coordinates (homogeneous) relative to origin (lat0, lon0)."""
    e = math.radians(lon - lon0) * math.cos(math.radians(lat0)) * EARTH_R
    n = math.radians(lat - lat0) * EARTH_R
    return np.array([e, n, 0.0, 1.0])


def project_to_camera(
    lat: float,
    lon: float,
    entry: dict,
    distortion_coeffs: Optional[np.ndarray] = None,
) -> Optional[Tuple[int, int]]:
    """Project a lat/lon ground point onto the camera image plane.

    Uses the ENU → vehicle (RPY, degrees) → L2C transform chain.
    Nav pose frame is FLU (x=forward, y=left, z=up).
    L2C calibration expects LFD (x=left, y=forward, z=down), so we convert
    FLU → LFD before projection.
    Returns pixel (u, v) or None if point is behind the camera.
    """
    pose = entry["pose"]
    lat0, lon0 = pose[0], pose[1]
    roll = math.radians(pose[3])
    pitch = math.radians(pose[4])
    yaw = math.radians(pose[5])

    enu = _latlon_to_enu(lat, lon, lat0, lon0)

    # Nav RPY is interpreted as vehicle(FLU) orientation in ENU.
    # Build R_veh2enu and invert to get ENU → vehicle.
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    R_veh2enu_3x3 = Rz @ Ry @ Rx
    R_enu2veh_3x3 = R_veh2enu_3x3.T

    R_enu2veh = np.eye(4)
    R_enu2veh[:3, :3] = R_enu2veh_3x3
    veh_pt_flu = R_enu2veh @ enu

    # l2c_extrinsic is calibrated in LFD (left, forward, down).
    veh_pt_lfd = np.array(
        [veh_pt_flu[1], veh_pt_flu[0], -veh_pt_flu[2], 1.0],
        dtype=float,
    )

    L2C = np.array(entry["extrinsics"][0])  # 4×4 lidar→camera
    cam_pt = L2C @ veh_pt_lfd

    if cam_pt[2] <= 0.0:
        return None  # behind camera

    K = np.array(entry["intrinsics"][0], dtype=float)  # 3×3
    if K.shape != (3, 3):
        return None

    # Distortion-aware projection for raw images; fallback to pinhole when
    # distortion is unavailable.
    if distortion_coeffs is not None and distortion_coeffs.size >= 4:
        try:
            obj = np.array([[[cam_pt[0], cam_pt[1], cam_pt[2]]]], dtype=np.float64)
            rvec = np.zeros((3, 1), dtype=np.float64)
            tvec = np.zeros((3, 1), dtype=np.float64)
            img_pts, _ = cv2.projectPoints(obj, rvec, tvec, K, distortion_coeffs)
            u = float(img_pts[0, 0, 0])
            v = float(img_pts[0, 0, 1])
            return int(round(u)), int(round(v))
        except cv2.error:
            pass

    u = K[0, 0] * cam_pt[0] / cam_pt[2] + K[0, 2]
    v = K[1, 1] * cam_pt[1] / cam_pt[2] + K[1, 2]
    return int(round(u)), int(round(v))


def _vehicle_forward_latlon(entry: dict, distance_m: float) -> Optional[LatLon]:
    pose = entry.get("pose")
    if not isinstance(pose, list) or len(pose) < 6:
        return None

    lat0, lon0 = float(pose[0]), float(pose[1])
    yaw = math.radians(float(pose[5]))
    # Nav pose uses vehicle FLU axes (x=forward, y=left, z=up), so yaw follows
    # the vehicle +x axis in ENU: 0 deg=east, 90 deg=north.
    east_m = math.cos(yaw) * distance_m
    north_m = math.sin(yaw) * distance_m
    return _enu_offset_to_latlon(
        east_m=east_m,
        north_m=north_m,
        lat0=lat0,
        lon0=lon0,
    )


def _camera_ray_bearing_latlon(
    entry: dict,
    u_px: float,
    v_px: float,
    distance_m: float,
    distortion_coeffs: Optional[np.ndarray] = None,
) -> Optional[LatLon]:
    """Return lat/lon of a point `distance_m` away along the camera ray
    passing through image pixel (u_px, v_px), projected onto the horizontal
    ENU plane. Returns None if entry lacks intrinsics/extrinsics/pose or if
    the ray has no horizontal component."""
    intr = entry.get("intrinsics")
    extr = entry.get("extrinsics")
    pose = entry.get("pose")
    if not intr or not extr or not isinstance(pose, list) or len(pose) < 6:
        return None
    try:
        K = np.array(intr[0], dtype=float)
        L2C = np.array(extr[0], dtype=float)
    except (TypeError, ValueError, IndexError):
        return None
    if K.shape != (3, 3) or L2C.shape != (4, 4):
        return None

    fx = K[0, 0]
    fy = K[1, 1]
    cx = K[0, 2]
    cy = K[1, 2]
    if fx == 0.0 or fy == 0.0:
        return None

    # Camera-frame ray direction through pixel (u, v).
    # If distortion is available, undistort first so the FOV ray follows
    # the real edge angle seen in the raw image.
    dir_cam: np.ndarray
    if distortion_coeffs is not None and distortion_coeffs.size >= 4:
        try:
            src = np.array([[[u_px, v_px]]], dtype=np.float64)
            und = cv2.undistortPoints(src, K, distortion_coeffs).reshape(-1, 2)[0]
            dir_cam = np.array([float(und[0]), float(und[1]), 1.0], dtype=float)
        except cv2.error:
            dir_cam = np.array(
                [(u_px - cx) / fx, (v_px - cy) / fy, 1.0],
                dtype=float,
            )
    else:
        dir_cam = np.array(
            [(u_px - cx) / fx, (v_px - cy) / fy, 1.0],
            dtype=float,
        )

    # Camera → lidar(LFD) using rotation part of L2C (direction only, ignore
    # translation).
    dir_lfd = L2C[:3, :3].T @ dir_cam

    # LFD → FLU (inverse of the FLU→LFD mapping used in project_to_camera).
    flu = np.array(
        [dir_lfd[1], dir_lfd[0], -dir_lfd[2]],
        dtype=float,
    )

    # FLU → ENU using vehicle yaw (same convention as _vehicle_forward_latlon).
    yaw = math.radians(float(pose[5]))
    east = flu[0] * math.cos(yaw) - flu[1] * math.sin(yaw)
    north = flu[0] * math.sin(yaw) + flu[1] * math.cos(yaw)

    horiz_norm = math.hypot(east, north)
    if horiz_norm == 0.0:
        return None

    scale = distance_m / horiz_norm
    return _enu_offset_to_latlon(
        east_m=east * scale,
        north_m=north * scale,
        lat0=float(pose[0]),
        lon0=float(pose[1]),
    )


def _clamp_int_to_size(value: int, size: int) -> int:
    if size <= 0:
        return 0
    return max(0, min(int(value), size - 1))


def _clamp_uv_to_image(
    uv: Tuple[int, int],
    img_w: int,
    img_h: int,
) -> Tuple[int, int]:
    return (
        _clamp_int_to_size(uv[0], img_w),
        _clamp_int_to_size(uv[1], img_h),
    )


def _project_to_camera_clamped(
    lat: float,
    lon: float,
    entry: dict,
    img_w: int,
    img_h: int,
    distortion_coeffs: Optional[np.ndarray] = None,
) -> Optional[Tuple[int, int]]:
    uv = project_to_camera(
        lat,
        lon,
        entry,
        distortion_coeffs=distortion_coeffs,
    )
    if uv is None:
        return None
    return _clamp_uv_to_image(uv, img_w, img_h)


def _image_uv_to_panel_px(
    uv: Tuple[int, int],
    img_w: int,
    img_h: int,
    panel_w: int,
    panel_h: int,
) -> Tuple[int, int]:
    if panel_w <= 0 or panel_h <= 0:
        return 0, 0
    if img_w <= 0 or img_h <= 0:
        return _clamp_int_to_size(0, panel_w), _clamp_int_to_size(0, panel_h)

    u_img, v_img = _clamp_uv_to_image(uv, img_w, img_h)
    u_scaled = int(u_img * panel_w / img_w)
    v_scaled = int(v_img * panel_h / img_h)
    return (
        _clamp_int_to_size(u_scaled, panel_w),
        _clamp_int_to_size(v_scaled, panel_h),
    )


def _normalize_points_pixel(
    points: List[Tuple[float, float]],
    points_pixel: List[Optional[Tuple[int, int]]],
    img_w: int,
    img_h: int,
    entry: Optional[dict] = None,
    distortion_coeffs: Optional[np.ndarray] = None,
) -> Tuple[List[Optional[Tuple[int, int]]], bool]:
    normalized: List[Optional[Tuple[int, int]]] = []
    for i in range(len(points)):
        uv = points_pixel[i] if i < len(points_pixel) else None
        if uv is None:
            normalized.append(None)
            continue
        try:
            u = int(uv[0])
            v = int(uv[1])
        except (TypeError, ValueError, IndexError):
            normalized.append(None)
            continue
        clamped_uv = _clamp_uv_to_image((u, v), img_w, img_h)
        if entry is not None and entry.get("intrinsics") and entry.get("extrinsics"):
            auto_uv = _project_to_camera_clamped(
                points[i][0],
                points[i][1],
                entry,
                img_w,
                img_h,
                distortion_coeffs=distortion_coeffs,
            )
            # Backward compatibility: old files may contain auto-projection
            # snapshots in planes_pixel. Treat those as no manual override.
            if auto_uv is not None and clamped_uv == auto_uv:
                normalized.append(None)
                continue
        normalized.append(clamped_uv)
    return normalized, normalized != points_pixel


# ---------------------------------------------------------------------------
# Satellite tile cache
# ---------------------------------------------------------------------------

_tile_cache: Dict[Tuple, np.ndarray] = {}


def get_satellite_bgr(
    lat: float, lon: float, width: int, height: int, zoom: int
) -> np.ndarray:
    key = (round(lat, 6), round(lon, 6), zoom, width, height)
    if key not in _tile_cache:
        m = StaticMap(width, height, url_template=ESRI_SATELLITE_URL)
        pil_img = m.render(zoom=zoom, center=[lon, lat])
        _tile_cache[key] = cv2.cvtColor(np.array(pil_img), cv2.COLOR_RGB2BGR)
    return _tile_cache[key].copy()


# ---------------------------------------------------------------------------
# GT file helpers
# ---------------------------------------------------------------------------

def get_plane_path(gt_path: Path) -> Path:
    return gt_path.parent / "gt_meta_plane.json"


def get_plane_state_path(gt_path: Path) -> Path:
    return gt_path.parent / "gt_meta_plane_state.json"


def load_gt_data(gt_path: Path) -> List[dict]:
    plane_path = get_plane_path(gt_path)
    load_from = plane_path if plane_path.exists() else gt_path
    return json.loads(load_from.read_text(encoding="utf-8"))


def _entry_timestamp_utc_text(entry: dict) -> str:
    img_rel = entry.get("images")
    if not img_rel:
        return "UTC: unavailable"
    try:
        timestamp_ns = int(Path(str(img_rel)).stem)
    except ValueError:
        return f"UTC: unavailable (image={img_rel})"

    seconds, ns = divmod(timestamp_ns, 1_000_000_000)
    dt_utc = datetime.fromtimestamp(seconds, tz=timezone.utc)
    return (
        f"UTC: {dt_utc.strftime('%Y-%m-%d %H:%M:%S')}"
        f".{ns:09d}  ({timestamp_ns})"
    )


def _latlon_equal(a: LatLon, b: LatLon, tol: float = POINT_MATCH_TOL) -> bool:
    return abs(a[0] - b[0]) < tol and abs(a[1] - b[1]) < tol


def _normalize_interval_list(intervals: List[List[Optional[int]]]) -> List[List[Optional[int]]]:
    cleaned: List[List[Optional[int]]] = []
    for interval in intervals:
        if not isinstance(interval, list) or len(interval) != 2:
            continue
        try:
            start = int(interval[0])
        except (TypeError, ValueError):
            continue
        end_raw = interval[1]
        end: Optional[int]
        if end_raw is None:
            end = None
        else:
            try:
                end = int(end_raw)
            except (TypeError, ValueError):
                continue
        if start < 0:
            continue
        if end is not None and end <= start:
            continue
        cleaned.append([start, end])
    cleaned.sort(key=lambda x: x[0])
    merged: List[List[Optional[int]]] = []
    for start, end in cleaned:
        if not merged:
            merged.append([start, end])
            continue
        prev_start, prev_end = merged[-1]
        prev_end_cmp = float("inf") if prev_end is None else prev_end
        end_cmp = float("inf") if end is None else end
        if start <= prev_end_cmp:
            merged[-1][1] = None if prev_end is None or end is None else int(max(prev_end, end))
        else:
            merged.append([start, end])
    return merged


def _is_id_blocked(
    id_block_intervals: BlockIntervals,
    plane_id: PlaneId,
    frame_idx: int,
) -> bool:
    for start, end in id_block_intervals.get(plane_id, []):
        if frame_idx < start:
            continue
        if end is None or frame_idx < end:
            return True
    return False


def _open_block_interval(
    id_block_intervals: BlockIntervals,
    plane_id: PlaneId,
    start_idx: int,
) -> None:
    intervals = id_block_intervals.get(plane_id, [])
    intervals.append([int(start_idx), None])
    id_block_intervals[plane_id] = _normalize_interval_list(intervals)


def _close_block_interval_at(
    id_block_intervals: BlockIntervals,
    plane_id: PlaneId,
    frame_idx: int,
) -> bool:
    intervals = id_block_intervals.get(plane_id, [])
    changed = False
    closed: List[List[Optional[int]]] = []
    target_idx = int(frame_idx)
    for start, end in intervals:
        if changed:
            closed.append([start, end])
            continue
        if target_idx < start:
            closed.append([start, end])
            continue
        if end is None:
            if target_idx > start:
                closed.append([start, target_idx])
            changed = True
            continue
        if target_idx < end:
            if target_idx > start:
                closed.append([start, target_idx])
            changed = True
            continue
        closed.append([start, end])
    if changed:
        normalized = _normalize_interval_list(closed)
        if normalized:
            id_block_intervals[plane_id] = normalized
        else:
            id_block_intervals.pop(plane_id, None)
    return changed


def _normalize_point_ids(
    raw_ids: Any,
    expected_len: Optional[int] = None,
) -> Optional[List[PlaneId]]:
    if not isinstance(raw_ids, list):
        return None
    if expected_len is not None and len(raw_ids) != expected_len:
        return None
    result: List[PlaneId] = []
    seen: Set[PlaneId] = set()
    for raw_id in raw_ids:
        try:
            plane_id = int(raw_id)
        except (TypeError, ValueError):
            return None
        if plane_id <= 0 or plane_id in seen:
            return None
        seen.add(plane_id)
        result.append(plane_id)
    return result


def _max_valid_plane_id(frame_point_ids: List[List[PlaneId]]) -> int:
    max_id = 0
    for ids in frame_point_ids:
        for pid in ids:
            max_id = max(max_id, int(pid))
    return max_id


def _normalize_latlon_points(raw_points: List[Any]) -> List[LatLon]:
    points: List[LatLon] = []
    for p in raw_points:
        try:
            points.append((float(p[0]), float(p[1])))
        except (TypeError, ValueError, IndexError):
            continue
    return points


def _normalize_manual_keyframes(raw: Any) -> ManualKeyframes:
    normalized: ManualKeyframes = {}
    if not isinstance(raw, dict):
        return normalized
    for raw_pid, raw_frames in raw.items():
        try:
            plane_id = int(raw_pid)
        except (TypeError, ValueError):
            continue
        if plane_id <= 0 or not isinstance(raw_frames, list):
            continue
        frames: Set[int] = set()
        for raw_idx in raw_frames:
            try:
                frame_idx = int(raw_idx)
            except (TypeError, ValueError):
                continue
            if frame_idx >= 0:
                frames.add(frame_idx)
        if frames:
            normalized[plane_id] = frames
    return normalized


def _serialize_manual_keyframes(id_manual_keyframes: ManualKeyframes) -> Dict[str, List[int]]:
    return {
        str(pid): sorted(int(frame_idx) for frame_idx in frames if int(frame_idx) >= 0)
        for pid, frames in sorted(id_manual_keyframes.items())
        if frames
    }


def _id_index_in_frame(
    frame_point_ids: List[List[PlaneId]],
    frame_idx: int,
    plane_id: PlaneId,
) -> Optional[int]:
    if frame_idx < 0 or frame_idx >= len(frame_point_ids):
        return None
    ids = frame_point_ids[frame_idx]
    for i, pid in enumerate(ids):
        if int(pid) == int(plane_id):
            return i
    return None


def _infer_manual_keyframes_from_gt(
    gt_data: List[dict],
    frame_point_ids: List[List[PlaneId]],
    tol: float = POINT_MATCH_TOL,
) -> ManualKeyframes:
    inferred: ManualKeyframes = {}
    last_point_by_id: Dict[PlaneId, LatLon] = {}
    last_frame_by_id: Dict[PlaneId, int] = {}

    for frame_idx, entry in enumerate(gt_data):
        points = _normalize_latlon_points(entry.get("planes_latlon", []))
        ids = frame_point_ids[frame_idx] if frame_idx < len(frame_point_ids) else []
        if len(points) != len(ids):
            continue
        for point, raw_pid in zip(points, ids):
            plane_id = int(raw_pid)
            if plane_id <= 0:
                continue
            keyframes = inferred.setdefault(plane_id, set())
            prev_frame = last_frame_by_id.get(plane_id)
            prev_point = last_point_by_id.get(plane_id)
            if prev_frame is None:
                keyframes.add(frame_idx)
            else:
                # Start a new segment after a gap or when position changed.
                if frame_idx != prev_frame + 1 or prev_point is None:
                    keyframes.add(frame_idx)
                elif not _latlon_equal(point, prev_point, tol):
                    keyframes.add(frame_idx)
            last_frame_by_id[plane_id] = frame_idx
            last_point_by_id[plane_id] = point
    return inferred


def _prune_manual_keyframes(
    id_manual_keyframes: ManualKeyframes,
    frame_point_ids: List[List[PlaneId]],
) -> bool:
    changed = False
    to_delete: List[PlaneId] = []
    for plane_id, frames in list(id_manual_keyframes.items()):
        kept = {
            frame_idx
            for frame_idx in frames
            if _id_index_in_frame(frame_point_ids, int(frame_idx), plane_id) is not None
        }
        if kept != frames:
            id_manual_keyframes[plane_id] = kept
            changed = True
        if not kept:
            to_delete.append(plane_id)
    for plane_id in to_delete:
        id_manual_keyframes.pop(plane_id, None)
    if to_delete:
        changed = True
    return changed


def bootstrap_frame_point_ids(
    gt_data: List[dict],
    state_frame_point_ids: Optional[Dict[int, List[PlaneId]]] = None,
    tol: float = POINT_MATCH_TOL,
) -> Tuple[bool, List[List[PlaneId]], int]:
    changed = False
    next_plane_id = 1
    frame_point_ids: List[List[PlaneId]] = [[] for _ in gt_data]
    state_frame_point_ids = state_frame_point_ids or {}
    prev_points: List[Tuple[float, float, int]] = []

    for idx, entry in enumerate(gt_data):
        if "planes_latlon" not in entry:
            if "planes_ids" in entry:
                del entry["planes_ids"]
                changed = True
            prev_points = []
            continue

        points = _normalize_latlon_points(entry.get("planes_latlon", []))
        normalized_points_json = [[lat, lon] for lat, lon in points]
        if entry.get("planes_latlon") != normalized_points_json:
            entry["planes_latlon"] = normalized_points_json
            changed = True

        point_ids = _normalize_point_ids(
            state_frame_point_ids.get(idx), expected_len=len(points)
        )
        if point_ids is None:
            point_ids = _normalize_point_ids(
                entry.get("planes_ids"), expected_len=len(points)
            )

        if point_ids is None:
            used_prev: Set[int] = set()
            point_ids = []
            for lat, lon in points:
                matched_id: Optional[int] = None
                for prev_idx, (plat, plon, prev_id) in enumerate(prev_points):
                    if prev_idx in used_prev:
                        continue
                    if _latlon_equal((lat, lon), (plat, plon), tol):
                        matched_id = prev_id
                        used_prev.add(prev_idx)
                        break
                if matched_id is None:
                    matched_id = next_plane_id
                    next_plane_id += 1
                point_ids.append(matched_id)
        frame_point_ids[idx] = point_ids
        if "planes_ids" in entry:
            del entry["planes_ids"]
            changed = True
        for pid in point_ids:
            next_plane_id = max(next_plane_id, int(pid) + 1)

        if points and point_ids:
            prev_points = [(lat, lon, pid) for (lat, lon), pid in zip(points, point_ids)]
        else:
            prev_points = []

    next_plane_id = max(next_plane_id, _max_valid_plane_id(frame_point_ids) + 1)
    return changed, frame_point_ids, next_plane_id


def load_plane_state(
    gt_path: Path,
) -> Tuple[
    int,
    BlockIntervals,
    Dict[PlaneId, LatLon],
    Dict[int, List[PlaneId]],
    ManualKeyframes,
]:
    state_path = get_plane_state_path(gt_path)
    next_plane_id = 1
    id_block_intervals: BlockIntervals = {}
    id_last_latlon: Dict[PlaneId, LatLon] = {}
    frame_point_ids: Dict[int, List[PlaneId]] = {}
    id_manual_keyframes: ManualKeyframes = {}

    if not state_path.exists():
        return (
            next_plane_id,
            id_block_intervals,
            id_last_latlon,
            frame_point_ids,
            id_manual_keyframes,
        )

    try:
        raw = json.loads(state_path.read_text(encoding="utf-8"))
    except Exception as exc:
        print(f"[warn] failed to read state file {state_path}: {exc}")
        return (
            next_plane_id,
            id_block_intervals,
            id_last_latlon,
            frame_point_ids,
            id_manual_keyframes,
        )

    try:
        next_plane_id = max(1, int(raw.get("next_plane_id", 1)))
    except (TypeError, ValueError):
        next_plane_id = 1

    intervals_raw = raw.get("id_block_intervals", {})
    if isinstance(intervals_raw, dict):
        for k, v in intervals_raw.items():
            try:
                plane_id = int(k)
            except (TypeError, ValueError):
                continue
            if plane_id <= 0 or not isinstance(v, list):
                continue
            normalized = _normalize_interval_list(v)
            if normalized:
                id_block_intervals[plane_id] = normalized

    last_raw = raw.get("id_last_latlon", {})
    if isinstance(last_raw, dict):
        for k, v in last_raw.items():
            try:
                plane_id = int(k)
                lat = float(v[0])
                lon = float(v[1])
            except (TypeError, ValueError, IndexError):
                continue
            if plane_id > 0:
                id_last_latlon[plane_id] = (lat, lon)

    frame_ids_raw = raw.get("frame_point_ids", {})
    if isinstance(frame_ids_raw, dict):
        for k, v in frame_ids_raw.items():
            try:
                frame_idx = int(k)
            except (TypeError, ValueError):
                continue
            if frame_idx < 0:
                continue
            normalized = _normalize_point_ids(v)
            if normalized is not None:
                frame_point_ids[frame_idx] = normalized

    id_manual_keyframes = _normalize_manual_keyframes(raw.get("id_manual_keyframes", {}))

    return (
        next_plane_id,
        id_block_intervals,
        id_last_latlon,
        frame_point_ids,
        id_manual_keyframes,
    )


def save_plane_state(
    gt_path: Path,
    next_plane_id: int,
    id_block_intervals: BlockIntervals,
    id_last_latlon: Dict[PlaneId, LatLon],
    frame_point_ids: List[List[PlaneId]],
    id_manual_keyframes: ManualKeyframes,
) -> None:
    state_path = get_plane_state_path(gt_path)
    payload = {
        "next_plane_id": max(1, int(next_plane_id)),
        "id_block_intervals": {
            str(pid): _normalize_interval_list(intervals)
            for pid, intervals in sorted(id_block_intervals.items())
            if intervals
        },
        "id_last_latlon": {
            str(pid): [lat, lon]
            for pid, (lat, lon) in sorted(id_last_latlon.items())
        },
        "frame_point_ids": {
            str(i): [int(pid) for pid in ids]
            for i, ids in enumerate(frame_point_ids)
            if ids
        },
        "id_manual_keyframes": _serialize_manual_keyframes(id_manual_keyframes),
    }
    state_path.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )


def build_id_last_latlon_from_gt(
    gt_data: List[dict],
    frame_point_ids: List[List[PlaneId]],
    base: Optional[Dict[PlaneId, LatLon]] = None,
) -> Dict[PlaneId, LatLon]:
    result: Dict[PlaneId, LatLon] = dict(base or {})
    for entry, point_ids in zip(gt_data, frame_point_ids):
        points = _normalize_latlon_points(entry.get("planes_latlon", []))
        if len(point_ids) != len(points):
            continue
        for point, plane_id in zip(points, point_ids):
            result[int(plane_id)] = point
    return result


def _remove_ids_from_index(
    gt_data: List[dict],
    frame_point_ids: List[List[PlaneId]],
    start_idx: int,
    deleted_ids: List[int],
) -> None:
    deleted_set = {int(pid) for pid in deleted_ids}
    if not deleted_set:
        return
    start_idx = max(0, min(int(start_idx), len(gt_data)))
    while len(frame_point_ids) < len(gt_data):
        frame_point_ids.append([])
    for frame_idx in range(start_idx, len(gt_data)):
        entry = gt_data[frame_idx]
        if "planes_latlon" not in entry:
            frame_point_ids[frame_idx] = []
            entry.pop("planes_ids", None)
            continue
        points = _normalize_latlon_points(entry.get("planes_latlon", []))
        ids = frame_point_ids[frame_idx]
        if len(ids) != len(points):
            continue
        keep_mask = [int(pid) not in deleted_set for pid in ids]
        kept_points = [p for p, keep in zip(points, keep_mask) if keep]
        kept_ids = [int(pid) for pid, keep in zip(ids, keep_mask) if keep]
        if kept_points:
            entry["planes_latlon"] = [[lat, lon] for lat, lon in kept_points]
            frame_point_ids[frame_idx] = kept_ids
            if "planes_pixel" in entry:
                pixels = entry.get("planes_pixel", [])
                if isinstance(pixels, list):
                    entry["planes_pixel"] = [uv for uv, keep in zip(pixels, keep_mask) if keep]
                else:
                    del entry["planes_pixel"]
        else:
            entry.pop("planes_latlon", None)
            entry.pop("planes_pixel", None)
            frame_point_ids[frame_idx] = []
        entry.pop("planes_ids", None)


def _write_gt_data(gt_data: List[dict], gt_path: Path) -> None:
    plane_path = get_plane_path(gt_path)
    plane_path.write_text(
        json.dumps(gt_data, indent=2, ensure_ascii=False), encoding="utf-8"
    )


def _entry_timestamp_ns(entry: dict) -> Optional[int]:
    """Parse the ns-encoded timestamp from an entry's image filename stem."""
    img_rel = entry.get("images")
    if not img_rel:
        return None
    try:
        return int(Path(str(img_rel)).stem)
    except (TypeError, ValueError):
        return None


def _build_tele_ts_index(
    tele_gt_data: List[dict],
) -> Tuple[List[int], List[int]]:
    """Return (sorted_ts_ns, entry_idx) parallel lists for bisect lookups."""
    pairs: List[Tuple[int, int]] = []
    for idx, entry in enumerate(tele_gt_data):
        ts = _entry_timestamp_ns(entry)
        if ts is not None:
            pairs.append((ts, idx))
    pairs.sort(key=lambda p: p[0])
    sorted_ts = [ts for ts, _ in pairs]
    idx_list = [i for _, i in pairs]
    return sorted_ts, idx_list


def _find_nearest_tele_idx(
    target_ts_ns: int,
    sorted_ts: List[int],
    idx_list: List[int],
    tol_ns: int,
) -> Optional[int]:
    """Locate the tele entry whose timestamp is closest to target within tol_ns."""
    if not sorted_ts:
        return None
    pos = bisect.bisect_left(sorted_ts, target_ts_ns)
    best_idx: Optional[int] = None
    best_delta = tol_ns + 1
    for cand_pos in (pos - 1, pos):
        if 0 <= cand_pos < len(sorted_ts):
            delta = abs(sorted_ts[cand_pos] - target_ts_ns)
            if delta < best_delta:
                best_delta = delta
                best_idx = idx_list[cand_pos]
    if best_idx is None or best_delta > tol_ns:
        return None
    return best_idx


@dataclass
class TeleContext:
    """In-memory state for the sibling tele session that front propagates into."""

    gt_path: Path
    gt_data: List[dict]
    next_plane_id: int
    id_block_intervals: BlockIntervals
    id_last_latlon: Dict[PlaneId, LatLon]
    frame_point_ids: List[List[PlaneId]]
    id_manual_keyframes: ManualKeyframes
    ts_sorted: List[int]
    idx_list: List[int]


def save_points(
    gt_data: List[dict],
    frame_point_ids: List[List[PlaneId]],
    idx: int,
    points: List[LatLon],
    point_ids: List[PlaneId],
    gt_path: Path,
    deleted_ids: Optional[List[PlaneId]] = None,
    delete_start_idx: Optional[int] = None,
    points_pixel: Optional[List[Optional[Tuple[int, int]]]] = None,
) -> None:
    """Persist planes_latlon/planes_pixel to gt_meta_plane.json and IDs to sidecar state."""
    if len(points) != len(point_ids):
        raise ValueError("points and point_ids length mismatch")
    if idx < 0 or idx >= len(gt_data):
        raise IndexError(f"idx out of range: {idx}")
    while len(frame_point_ids) < len(gt_data):
        frame_point_ids.append([])

    if deleted_ids:
        start_idx = idx if delete_start_idx is None else delete_start_idx
        _remove_ids_from_index(
            gt_data=gt_data,
            frame_point_ids=frame_point_ids,
            start_idx=start_idx,
            deleted_ids=[int(pid) for pid in deleted_ids],
        )

    if points:
        gt_data[idx]["planes_latlon"] = [[lat, lon] for lat, lon in points]
        frame_point_ids[idx] = [int(pid) for pid in point_ids]
        if points_pixel is not None:
            normalized_pixel: List[Optional[Tuple[int, int]]] = []
            for i in range(len(points)):
                uv = points_pixel[i] if i < len(points_pixel) else None
                normalized_pixel.append(uv)
            gt_data[idx]["planes_pixel"] = [
                list(uv) if uv is not None else None for uv in normalized_pixel
            ]
        elif "planes_pixel" in gt_data[idx]:
            del gt_data[idx]["planes_pixel"]
    else:
        gt_data[idx].pop("planes_latlon", None)
        gt_data[idx].pop("planes_pixel", None)
        frame_point_ids[idx] = []
    gt_data[idx].pop("planes_ids", None)
    _write_gt_data(gt_data, gt_path)


# ---------------------------------------------------------------------------
# Rendering
# ---------------------------------------------------------------------------

def _render_camera_panel(
    entry: dict,
    points: List[Tuple[float, float]],
    point_ids: Optional[List[PlaneId]],
    samples_root: Path,
    width: int,
    drag_idx: Optional[int],
    points_pixel: Optional[List[Optional[Tuple[int, int]]]] = None,
    cam_drag_idx: Optional[int] = None,
    camera_distortion_map: Optional[Dict[str, np.ndarray]] = None,
    show_point_ids: bool = True,
) -> Tuple[np.ndarray, int, int, Optional[np.ndarray]]:
    img_rel = entry["images"]
    camera_name = Path(img_rel).parent.name
    distortion_coeffs: Optional[np.ndarray] = None
    if camera_distortion_map:
        distortion_coeffs = camera_distortion_map.get(camera_name)

    # --- Camera image panel ---
    img_path = samples_root / img_rel
    if img_path.exists():
        cam_bgr = cv2.imread(str(img_path))
        if cam_bgr is None:
            cam_bgr = np.zeros((width * 9 // 16, width, 3), dtype=np.uint8)
    else:
        cam_bgr = np.zeros((width * 9 // 16, width, 3), dtype=np.uint8)
        cv2.putText(
            cam_bgr, f"Image not found: {img_rel}",
            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 200), 1,
        )

    cam_h_orig, cam_w_orig = cam_bgr.shape[:2]
    cam_h = int(cam_h_orig * width / cam_w_orig)
    cam_panel = cv2.resize(cam_bgr, (width, cam_h), interpolation=cv2.INTER_AREA)

    # Project annotation points onto camera image (green circles)
    if entry.get("intrinsics") and entry.get("extrinsics"):
        for i, (plat, plon) in enumerate(points):
            # Use manual 2D override if available, otherwise project from lat/lon
            uv_img = None
            if points_pixel and i < len(points_pixel):
                uv_override = points_pixel[i]
                if uv_override is not None:
                    uv_img = _clamp_uv_to_image(uv_override, cam_w_orig, cam_h_orig)
            if uv_img is None:
                uv_img = _project_to_camera_clamped(
                    plat,
                    plon,
                    entry,
                    cam_w_orig,
                    cam_h_orig,
                    distortion_coeffs=distortion_coeffs,
                )
                if uv_img is None:
                    continue  # behind camera
            # Scale from original image coords to resized panel coords
            u_scaled, v_scaled = _image_uv_to_panel_px(
                uv=uv_img,
                img_w=cam_w_orig,
                img_h=cam_h_orig,
                panel_w=width,
                panel_h=cam_h,
            )
            is_dragging = (i == cam_drag_idx) or (i == drag_idx)
            color = COLOR_DRAG if is_dragging else COLOR_POINT
            label = str(point_ids[i]) if point_ids and i < len(point_ids) else str(i)
            cv2.circle(cam_panel, (u_scaled, v_scaled), POINT_RADIUS, color, -1)
            if show_point_ids:
                cv2.putText(
                    cam_panel, label,
                    (u_scaled + POINT_RADIUS + 2, v_scaled + 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
                )
    return cam_panel, cam_w_orig, cam_h_orig, distortion_coeffs


def _render_satellite_panel(
    entry: dict,
    points: List[Tuple[float, float]],
    point_ids: Optional[List[PlaneId]],
    width: int,
    map_height: int,
    zoom: int,
    drag_idx: Optional[int],
    show_point_ids: bool,
    cam_w_orig: int,
    cam_h_orig: int,
    distortion_coeffs: Optional[np.ndarray] = None,
) -> np.ndarray:
    lat0, lon0 = entry["pose"][0], entry["pose"][1]

    # --- Satellite map panel ---
    sat_bgr = get_satellite_bgr(lat0, lon0, width, map_height, zoom)

    # Draw ego position (red dot at center) with a forward-direction bar.
    ego_px = latlon_to_pixel(lat0, lon0, lat0, lon0, zoom, width, map_height)

    # Draw camera horizontal FOV boundary lines on satellite (black).
    if (
        entry.get("intrinsics")
        and entry.get("extrinsics")
        and entry.get("pose")
        and cam_w_orig > 0
        and cam_h_orig > 0
    ):
        try:
            K_cam = np.array(entry["intrinsics"][0], dtype=float)
            cy_px = float(K_cam[1, 2])
        except (TypeError, ValueError, IndexError):
            cy_px = None
        if cy_px is not None:
            # Extend FOV lines far enough to reach (and exceed) the satellite
            # panel edges — cv2.line will clip out-of-bounds endpoints.
            mpp = (
                156543.03392
                * math.cos(math.radians(lat0))
                / (2 ** zoom)
            )
            fov_dist_m = math.hypot(width, map_height) * mpp
            for edge_u in (0.0, float(cam_w_orig - 1)):
                edge_latlon = _camera_ray_bearing_latlon(
                    entry,
                    edge_u,
                    cy_px,
                    fov_dist_m,
                    distortion_coeffs=distortion_coeffs,
                )
                if edge_latlon is None:
                    continue
                edge_px = latlon_to_pixel(
                    edge_latlon[0], edge_latlon[1],
                    lat0, lon0, zoom, width, map_height,
                )
                cv2.line(
                    sat_bgr, ego_px, edge_px, COLOR_FOV,
                    FOV_LINE_THICKNESS, cv2.LINE_AA,
                )

    ego_forward = _vehicle_forward_latlon(entry, EGO_HEADING_LENGTH_M)
    if ego_forward is not None:
        head_px = latlon_to_pixel(
            ego_forward[0], ego_forward[1], lat0, lon0, zoom, width, map_height
        )
        cv2.line(sat_bgr, ego_px, head_px, COLOR_EGO_OUTLINE, 5, cv2.LINE_AA)
        cv2.line(sat_bgr, ego_px, head_px, COLOR_EGO, 3, cv2.LINE_AA)
    cv2.circle(sat_bgr, ego_px, EGO_RADIUS + 2, COLOR_EGO_OUTLINE, -1)
    cv2.circle(sat_bgr, ego_px, EGO_RADIUS, COLOR_EGO, -1)

    # Draw annotation points (green)
    for i, (plat, plon) in enumerate(points):
        px = latlon_to_pixel(plat, plon, lat0, lon0, zoom, width, map_height)
        color = COLOR_DRAG if i == drag_idx else COLOR_POINT
        label = str(point_ids[i]) if point_ids and i < len(point_ids) else str(i)
        cv2.circle(sat_bgr, px, POINT_RADIUS, color, -1)
        if show_point_ids:
            cv2.putText(
                sat_bgr, label,
                (px[0] + POINT_RADIUS + 2, px[1] + 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
            )
    return sat_bgr


def _render_status_bar(
    points: List[Tuple[float, float]],
    width: int,
    zoom: int,
    total_entries: int,
    global_idx: int,
    scene_label: str,
    front_tele_status: Optional[str] = None,
    sat_preview_status: Optional[str] = None,
    mode: str = "label",
) -> np.ndarray:
    status_bar = np.full((STATUS_HEIGHT, width, 3), STATUS_BG, dtype=np.uint8)
    if mode == "viz":
        status_text = (
            f"Scene: {scene_label}  |  "
            f"Entry: {global_idx + 1}/{total_entries}  |  "
            f"Zoom: {zoom}  |  "
            f"Points: {len(points)}  |  "
            "Mode: VIZ (read-only)  |  "
            f"[n]ext  [p]rev  [↑]/[↓] ±{FRAME_JUMP}  []] next-scene  [[] prev-scene  "
            "[r] toggle  [q]uit  [+]/[-] zoom"
        )
    else:
        status_text = (
            f"Scene: {scene_label}  |  "
            f"Entry: {global_idx + 1}/{total_entries}  |  "
            f"Zoom: {zoom}  |  "
            f"Points: {len(points)}  |  "
            f"[n]ext  [p]rev  []] next-scene  [r] toggle  [q]uit  [+]/[-] zoom"
        )
        if front_tele_status is not None:
            status_text += f"  [t] front→tele: {front_tele_status}"
        if sat_preview_status is not None:
            status_text += f"  [z] sat-preview: {sat_preview_status}"
        status_text += (
            "  |  click=add  shift+click=drag  ctrl=del+future  "
            "ctrl+shift=del-current  right-click=del+future"
        )
    cv2.putText(
        status_bar, status_text,
        (6, STATUS_HEIGHT - 7),
        cv2.FONT_HERSHEY_SIMPLEX, 0.42, STATUS_FG, 1,
    )
    return status_bar


def render_frame(
    entry: dict,
    points: List[Tuple[float, float]],
    point_ids: Optional[List[PlaneId]],
    samples_root: Path,
    width: int,
    map_height: int,
    zoom: int,
    drag_idx: Optional[int],
    total_entries: int,
    global_idx: int,
    scene_label: str,
    points_pixel: Optional[List[Optional[Tuple[int, int]]]] = None,
    cam_drag_idx: Optional[int] = None,
    camera_distortion_map: Optional[Dict[str, np.ndarray]] = None,
    front_tele_status: Optional[str] = None,
    sat_preview_status: Optional[str] = None,
    mode: str = "label",
    show_point_ids: bool = True,
) -> np.ndarray:
    cam_panel, cam_w_orig, cam_h_orig, distortion_coeffs = _render_camera_panel(
        entry=entry,
        points=points,
        point_ids=point_ids,
        samples_root=samples_root,
        width=width,
        drag_idx=drag_idx,
        points_pixel=points_pixel,
        cam_drag_idx=cam_drag_idx,
        camera_distortion_map=camera_distortion_map,
        show_point_ids=show_point_ids,
    )
    sat_bgr = _render_satellite_panel(
        entry=entry,
        points=points,
        point_ids=point_ids,
        width=width,
        map_height=map_height,
        zoom=zoom,
        drag_idx=drag_idx,
        show_point_ids=show_point_ids,
        cam_w_orig=cam_w_orig,
        cam_h_orig=cam_h_orig,
        distortion_coeffs=distortion_coeffs,
    )
    status_bar = _render_status_bar(
        points=points,
        width=width,
        zoom=zoom,
        total_entries=total_entries,
        global_idx=global_idx,
        scene_label=scene_label,
        front_tele_status=front_tele_status,
        sat_preview_status=sat_preview_status,
        mode=mode,
    )

    return np.vstack([status_bar, cam_panel, sat_bgr])


# ---------------------------------------------------------------------------
# Mouse callback state
# ---------------------------------------------------------------------------

class AnnotatorState:
    def __init__(self) -> None:
        self.points: List[LatLon] = []
        self.point_ids: List[PlaneId] = []
        self.points_pixel: List[Optional[Tuple[int, int]]] = []  # manual 2D camera overrides (orig img coords)
        self.drag_idx: Optional[int] = None       # satellite panel drag
        self.cam_drag_idx: Optional[int] = None   # camera panel drag
        self.cam_h: int = 0          # camera panel height (pixels, after resize)
        self.cam_w_orig: int = 0     # original image width
        self.cam_h_orig: int = 0     # original image height
        self.sat_h: int = 0          # satellite panel height
        self.width: int = 0
        self.zoom: int = 18
        self.center_lat: float = 0.0
        self.center_lon: float = 0.0
        self.current_idx: int = 0
        self.dirty: bool = False     # points changed since last save
        self.deleted_ids: List[PlaneId] = []
        self.frame_point_ids: List[List[PlaneId]] = []
        self.next_plane_id: int = 1
        self.id_block_intervals: BlockIntervals = {}
        self.id_last_latlon: Dict[PlaneId, LatLon] = {}
        self.id_manual_keyframes: ManualKeyframes = {}
        self.sidecar_dirty: bool = False
        self.entry: Optional[dict] = None  # current entry (for projection in mouse cb)
        self.sat_drag_plane_id: Optional[PlaneId] = None
        self.sat_drag_moved: bool = False
        self.pending_interp_id: Optional[PlaneId] = None
        self.pending_interp_frame_idx: Optional[int] = None
        self.camera_distortion_coeffs: Optional[np.ndarray] = None
        self.front_tele_propagation_enabled: bool = False
        self.default_sat_zoom: int = 18
        self.sat_preview_window_name: str = SAT_PREVIEW_WIN_NAME
        self.sat_preview_enabled: bool = False
        self.sat_preview_visible: bool = False
        self.sat_preview_w: int = 480
        self.sat_preview_h: int = 320
        self.sat_preview_last_center: Optional[Tuple[float, float]] = None
        self.view_mode: str = "label"  # "label" | "viz"


def _nearest_point_idx(
    state: AnnotatorState, px: int, py: int
) -> Optional[int]:
    """Return index of the nearest annotation point within DRAG_RADIUS pixels."""
    best_idx = None
    best_dist = DRAG_RADIUS
    for i, (plat, plon) in enumerate(state.points):
        qx, qy = latlon_to_pixel(
            plat, plon,
            state.center_lat, state.center_lon,
            state.zoom, state.width, state.sat_h,
        )
        dist = math.hypot(px - qx, py - qy)
        if dist < best_dist:
            best_dist = dist
            best_idx = i
    return best_idx


def _nearest_point_idx_cam(
    state: AnnotatorState, px: int, py: int
) -> Optional[int]:
    """Return index of the nearest annotation point on camera panel within DRAG_RADIUS."""
    if not (state.entry and state.entry.get("intrinsics") and state.entry.get("extrinsics")):
        return None
    best_idx = None
    best_dist = DRAG_RADIUS
    for i, (plat, plon) in enumerate(state.points):
        uv_img = None
        if i < len(state.points_pixel):
            uv_override = state.points_pixel[i]
            if uv_override is not None:
                uv_img = _clamp_uv_to_image(uv_override, state.cam_w_orig, state.cam_h_orig)
        if uv_img is None:
            uv_img = _project_to_camera_clamped(
                plat,
                plon,
                state.entry,
                state.cam_w_orig,
                state.cam_h_orig,
                distortion_coeffs=state.camera_distortion_coeffs,
            )
            if uv_img is None:
                continue
        # Scale to panel coords
        u_s, v_s = _image_uv_to_panel_px(
            uv=uv_img,
            img_w=state.cam_w_orig,
            img_h=state.cam_h_orig,
            panel_w=state.width,
            panel_h=state.cam_h,
        )
        dist = math.hypot(px - u_s, py - v_s)
        if dist < best_dist:
            best_dist = dist
            best_idx = i
    return best_idx


def _filter_points_with_ids_in_sat_view(
    points: List[LatLon],
    point_ids: List[PlaneId],
    center_lat: float,
    center_lon: float,
    zoom: int,
    width: int,
    sat_h: int,
) -> List[Tuple[LatLon, PlaneId]]:
    kept: List[Tuple[LatLon, PlaneId]] = []
    for (lat, lon), plane_id in zip(points, point_ids):
        px, py = latlon_to_pixel(
            lat, lon,
            center_lat, center_lon,
            zoom, width, sat_h,
        )
        if 0 <= px < width and 0 <= py < sat_h:
            kept.append(((lat, lon), plane_id))
    return kept


def _find_reusable_plane_id(
    id_last_latlon: Dict[PlaneId, LatLon],
    id_block_intervals: BlockIntervals,
    frame_idx: int,
    lat: float,
    lon: float,
    tol: float = POINT_MATCH_TOL,
) -> Optional[PlaneId]:
    candidates = sorted(id_last_latlon.keys())
    for plane_id in candidates:
        last = id_last_latlon.get(plane_id)
        if last is None:
            continue
        if not _is_id_blocked(id_block_intervals, plane_id, frame_idx):
            continue
        if _latlon_equal((lat, lon), last, tol):
            return plane_id
    return None


def make_mouse_callback(
    state: AnnotatorState,
    handler: Optional[Callable[[int, int, int, int], None]] = None,
):
    """Adapter to connect OpenCV mouse events to session-level handlers."""
    if handler is None:
        def on_mouse(_event, _x, _y, _flags, _param):
            return

        return on_mouse

    def on_mouse(event, x, y, flags, _param):
        handler(event, x, y, flags)

    return on_mouse


# ---------------------------------------------------------------------------
# Save-mode batch rendering
# ---------------------------------------------------------------------------

def save_session_images(
    gt_path: Path,
    samples_root: Path,
    out_dir: Path,
    width: int,
    map_height: int,
    zoom: int,
    camera_distortion_map: Optional[Dict[str, np.ndarray]] = None,
) -> Tuple[int, int]:
    """Batch-save viz-style frames as JPG without opening the GUI."""
    _tile_cache.clear()

    gt_data = load_gt_data(gt_path)
    (
        _loaded_next_id,
        id_block_intervals,
        _loaded_id_last_latlon,
        stored_frame_point_ids,
        _loaded_manual_keyframes,
    ) = load_plane_state(gt_path)
    _ids_changed, frame_point_ids, _boot_next_id = bootstrap_frame_point_ids(
        gt_data, state_frame_point_ids=stored_frame_point_ids
    )

    n = len(gt_data)
    if n == 0:
        print(f"[warn] empty gt file: {gt_path}")
        return 0, 0

    scene_label = "/".join(gt_path.parts[-4:-1])  # date/scene/camera
    print(f"  saving {n} frame(s) → {scene_label}")
    saved = 0
    errors = 0

    for idx, entry in enumerate(gt_data):
        image_rel = entry.get("images")
        if not isinstance(image_rel, str) or not image_rel:
            print(f"  [warn] invalid image path at frame {idx + 1}/{n}")
            errors += 1
            continue

        points = _normalize_latlon_points(entry.get("planes_latlon", []))
        raw_ids = frame_point_ids[idx] if idx < len(frame_point_ids) else []
        point_ids = _normalize_point_ids(raw_ids, expected_len=len(points))
        if point_ids is None:
            # IDs are hidden in save mode; keep stable placeholder IDs only to
            # satisfy render-time indexing without mutating source files.
            point_ids = [i + 1 for i in range(len(points))]

        raw_pixels = entry.get("planes_pixel", [])
        points_pixel: List[Optional[Tuple[int, int]]] = []
        for j in range(len(points)):
            uv = raw_pixels[j] if isinstance(raw_pixels, list) and j < len(raw_pixels) else None
            if uv is None:
                points_pixel.append(None)
                continue
            try:
                points_pixel.append((int(uv[0]), int(uv[1])))
            except (TypeError, ValueError, IndexError):
                points_pixel.append(None)

        filtered_points: List[LatLon] = []
        filtered_ids: List[PlaneId] = []
        filtered_pixels: List[Optional[Tuple[int, int]]] = []
        for i, (point, plane_id) in enumerate(zip(points, point_ids)):
            if _is_id_blocked(id_block_intervals, plane_id, idx):
                continue
            filtered_points.append(point)
            filtered_ids.append(plane_id)
            filtered_pixels.append(points_pixel[i] if i < len(points_pixel) else None)

        img_w_orig = width
        img_h_orig = max(1, int(width * 9 / 16))
        img_path = samples_root / image_rel
        if img_path.exists():
            tmp = cv2.imread(str(img_path))
            if tmp is not None:
                h_orig, w_orig = tmp.shape[:2]
                img_w_orig = w_orig
                img_h_orig = h_orig

        distortion_coeffs: Optional[np.ndarray] = None
        if camera_distortion_map:
            cam_name = Path(image_rel).parent.name
            distortion_coeffs = camera_distortion_map.get(cam_name)

        filtered_pixels, _ = _normalize_points_pixel(
            filtered_points,
            filtered_pixels,
            img_w_orig,
            img_h_orig,
            entry=entry,
            distortion_coeffs=distortion_coeffs,
        )

        try:
            frame = render_frame(
                entry=entry,
                points=filtered_points,
                point_ids=filtered_ids,
                samples_root=samples_root,
                width=width,
                map_height=map_height,
                zoom=zoom,
                drag_idx=None,
                total_entries=n,
                global_idx=idx,
                scene_label=scene_label,
                points_pixel=filtered_pixels,
                cam_drag_idx=None,
                camera_distortion_map=camera_distortion_map,
                front_tele_status=None,
                sat_preview_status=None,
                mode="viz",
                show_point_ids=False,
            )
        except Exception as exc:
            print(f"  [error] render failed at frame {idx + 1}/{n}: {exc}")
            errors += 1
            continue

        out_path = out_dir / Path(image_rel)
        if out_path.suffix.lower() != ".jpg":
            out_path = out_path.with_suffix(".jpg")
        out_path.parent.mkdir(parents=True, exist_ok=True)
        ok = cv2.imwrite(str(out_path), frame)
        if not ok:
            print(f"  [error] save failed: {out_path}")
            errors += 1
            continue
        saved += 1

    _tile_cache.clear()
    print(f"  saved {saved}/{n} image(s) to: {out_dir}")
    if errors:
        print(f"  [warn] {errors} frame(s) failed")
    return saved, errors


# ---------------------------------------------------------------------------
# Main annotation loop
# ---------------------------------------------------------------------------

class AnnotationSession:
    """Encapsulated interactive session runtime for plane annotation."""

    def __init__(
        self,
        gt_path: Path,
        samples_root: Path,
        width: int,
        map_height: int,
        zoom: int,
        window_on_terminal_monitor: bool,
        start_at_last: bool = False,
        camera_distortion_map: Optional[Dict[str, np.ndarray]] = None,
        front_tele_propagation_enabled: bool = False,
        mode: str = "label",
    ) -> None:
        self.gt_path = gt_path
        self.samples_root = samples_root
        self.width = width
        self.map_height = map_height
        self.zoom = zoom
        self.window_on_terminal_monitor = window_on_terminal_monitor
        self.start_at_last = start_at_last
        self.camera_distortion_map = camera_distortion_map
        self.front_tele_requested_enabled = bool(front_tele_propagation_enabled)

        self.mode = str(mode).lower()
        if self.mode not in {"label", "viz"}:
            raise ValueError(f"unsupported mode: {mode}")
        self.is_viz_mode = self.mode == "viz"

        self.gt_data: List[dict] = []
        self.n = 0
        self.scene_label = ""
        self.win_name = ""
        self.idx = 0
        self.redraw = True
        self.nav_action = "next"
        self.last_reported_idx: Optional[int] = None

        self.state = AnnotatorState()
        self.is_front_session = False
        self.tele_ctx: Optional[TeleContext] = None
        self.tele_ctx_attempted = False

    def _ensure_tele_context_loaded(self) -> None:
        if self.tele_ctx_attempted or not self.is_front_session:
            return
        self.tele_ctx_attempted = True
        tele_gt_path = self.gt_path.parent.parent / "tele" / self.gt_path.name
        if tele_gt_path.exists():
            try:
                tele_gt_data = load_gt_data(tele_gt_path)
                (
                    tele_next_id,
                    tele_block_intervals,
                    tele_id_last_latlon,
                    tele_stored_frame_ids,
                    tele_manual_keyframes,
                ) = load_plane_state(tele_gt_path)
                _, tele_frame_ids, tele_boot_next = bootstrap_frame_point_ids(
                    tele_gt_data, state_frame_point_ids=tele_stored_frame_ids
                )
                tele_ts_sorted, tele_idx_list = _build_tele_ts_index(tele_gt_data)
                self.tele_ctx = TeleContext(
                    gt_path=tele_gt_path,
                    gt_data=tele_gt_data,
                    next_plane_id=max(
                        tele_next_id,
                        tele_boot_next,
                        _max_valid_plane_id(tele_frame_ids) + 1,
                    ),
                    id_block_intervals=tele_block_intervals,
                    id_last_latlon=tele_id_last_latlon,
                    frame_point_ids=tele_frame_ids,
                    id_manual_keyframes=tele_manual_keyframes,
                    ts_sorted=tele_ts_sorted,
                    idx_list=tele_idx_list,
                )
                print(
                    f"[front→tele] context ready "
                    f"({len(tele_ts_sorted)} tele frames indexed)"
                )
            except Exception as exc:
                print(f"[front→tele] failed to load tele context: {exc}")
                self.tele_ctx = None
        else:
            print(
                f"[front→tele] no sibling 'tele/' found at {tele_gt_path}, "
                "propagation disabled"
            )

    def _load_points(self, i: int) -> List[LatLon]:
        raw = self.gt_data[i].get("planes_latlon", [])
        return [(p[0], p[1]) for p in raw]

    def _persist_sidecar(self) -> None:
        if self.is_viz_mode:
            self.state.sidecar_dirty = False
            return
        save_plane_state(
            gt_path=self.gt_path,
            next_plane_id=self.state.next_plane_id,
            id_block_intervals=self.state.id_block_intervals,
            id_last_latlon=self.state.id_last_latlon,
            frame_point_ids=self.state.frame_point_ids,
            id_manual_keyframes=self.state.id_manual_keyframes,
        )
        self.state.sidecar_dirty = False

    def _load_points_pixel(self, i: int) -> List[Optional[Tuple[int, int]]]:
        raw = self.gt_data[i].get("planes_pixel", [])
        n_pts = len(self.gt_data[i].get("planes_latlon", []))
        result: List[Optional[Tuple[int, int]]] = []
        for j in range(n_pts):
            if j < len(raw) and raw[j] is not None:
                result.append((int(raw[j][0]), int(raw[j][1])))
            else:
                result.append(None)
        return result

    def _load_point_ids(self, i: int) -> List[PlaneId]:
        points = self._load_points(i)
        while len(self.state.frame_point_ids) < len(self.gt_data):
            self.state.frame_point_ids.append([])
        raw = (
            self.state.frame_point_ids[i]
            if i < len(self.state.frame_point_ids)
            else []
        )
        normalized = _normalize_point_ids(raw, expected_len=len(points))
        if normalized is not None:
            return list(normalized)

        repaired: List[PlaneId] = []
        prev_candidates: List[Tuple[float, float, PlaneId]] = []
        if i > 0:
            prev_points = self._load_points(i - 1)
            prev_ids = (
                self.state.frame_point_ids[i - 1]
                if i - 1 < len(self.state.frame_point_ids)
                else []
            )
            if len(prev_points) == len(prev_ids):
                prev_candidates = [
                    (plat, plon, pid)
                    for (plat, plon), pid in zip(prev_points, prev_ids)
                ]

        used_prev: Set[int] = set()
        for lat, lon in points:
            matched_id: Optional[PlaneId] = None
            for prev_idx, (plat, plon, prev_id) in enumerate(prev_candidates):
                if prev_idx in used_prev:
                    continue
                if _latlon_equal((lat, lon), (plat, plon), POINT_MATCH_TOL):
                    matched_id = prev_id
                    used_prev.add(prev_idx)
                    break
            if matched_id is None:
                matched_id = self.state.next_plane_id
                self.state.next_plane_id += 1
            repaired.append(matched_id)
            self.state.id_last_latlon[matched_id] = (lat, lon)

        self.state.frame_point_ids[i] = repaired
        self.state.sidecar_dirty = True
        return repaired

    def _frame_point_index(self, frame_idx: int, plane_id: PlaneId) -> Optional[int]:
        return _id_index_in_frame(self.state.frame_point_ids, frame_idx, plane_id)

    def _apply_state_points_to_gt(self, entry_idx: int) -> None:
        while len(self.state.frame_point_ids) < len(self.gt_data):
            self.state.frame_point_ids.append([])

        if self.state.points:
            self.gt_data[entry_idx]["planes_latlon"] = [
                [lat, lon] for lat, lon in self.state.points
            ]
            self.state.frame_point_ids[entry_idx] = [
                int(pid) for pid in self.state.point_ids
            ]
            normalized_pixel: List[Optional[Tuple[int, int]]] = []
            for i in range(len(self.state.points)):
                uv = (
                    self.state.points_pixel[i]
                    if i < len(self.state.points_pixel)
                    else None
                )
                normalized_pixel.append(uv)
            self.gt_data[entry_idx]["planes_pixel"] = [
                list(uv) if uv is not None else None for uv in normalized_pixel
            ]
        else:
            self.gt_data[entry_idx].pop("planes_latlon", None)
            self.gt_data[entry_idx].pop("planes_pixel", None)
            self.state.frame_point_ids[entry_idx] = []
        self.gt_data[entry_idx].pop("planes_ids", None)

    def _get_frame_point(self, frame_idx: int, plane_id: PlaneId) -> Optional[LatLon]:
        point_idx = self._frame_point_index(frame_idx, plane_id)
        if point_idx is None:
            return None
        raw_points = self.gt_data[frame_idx].get("planes_latlon", [])
        try:
            lat = float(raw_points[point_idx][0])
            lon = float(raw_points[point_idx][1])
        except (TypeError, ValueError, IndexError):
            return None
        return lat, lon

    def _set_frame_point(
        self,
        frame_idx: int,
        plane_id: PlaneId,
        point: LatLon,
        clear_pixel_override: bool = False,
    ) -> bool:
        point_idx = self._frame_point_index(frame_idx, plane_id)
        if point_idx is None:
            return False
        entry = self.gt_data[frame_idx]
        raw_points = entry.get("planes_latlon", [])
        if not isinstance(raw_points, list) or point_idx >= len(raw_points):
            return False

        changed = False
        old_point: Optional[LatLon]
        try:
            old_point = (float(raw_points[point_idx][0]), float(raw_points[point_idx][1]))
        except (TypeError, ValueError, IndexError):
            old_point = None
        if old_point is None or not _latlon_equal(old_point, point, POINT_MATCH_TOL):
            raw_points[point_idx] = [point[0], point[1]]
            changed = True

        if clear_pixel_override and "planes_pixel" in entry:
            raw_pixels = entry.get("planes_pixel", [])
            if isinstance(raw_pixels, list):
                while len(raw_pixels) < len(raw_points):
                    raw_pixels.append(None)
                    changed = True
                if (
                    point_idx < len(raw_pixels)
                    and raw_pixels[point_idx] is not None
                ):
                    raw_pixels[point_idx] = None
                    changed = True
                entry["planes_pixel"] = raw_pixels
            else:
                del entry["planes_pixel"]
                changed = True

        return changed

    def _interpolate_segment(
        self,
        plane_id: PlaneId,
        start_idx: int,
        end_idx: int,
    ) -> bool:
        if end_idx <= start_idx:
            return False
        start_point = self._get_frame_point(start_idx, plane_id)
        end_point = self._get_frame_point(end_idx, plane_id)
        if start_point is None or end_point is None:
            return False

        changed = False
        span = end_idx - start_idx
        for frame_idx in range(start_idx + 1, end_idx):
            if self._frame_point_index(frame_idx, plane_id) is None:
                continue
            alpha = (frame_idx - start_idx) / span
            lat = start_point[0] + (end_point[0] - start_point[0]) * alpha
            lon = start_point[1] + (end_point[1] - start_point[1]) * alpha
            changed = self._set_frame_point(
                frame_idx=frame_idx,
                plane_id=plane_id,
                point=(lat, lon),
                clear_pixel_override=False,
            ) or changed
        return changed

    def _apply_pending_interpolation(self, current_frame_idx: int) -> bool:
        plane_id = self.state.pending_interp_id
        keyframe_idx = self.state.pending_interp_frame_idx
        self.state.pending_interp_id = None
        self.state.pending_interp_frame_idx = None

        if plane_id is None or keyframe_idx is None:
            return False
        if keyframe_idx != current_frame_idx:
            return False

        self._apply_state_points_to_gt(current_frame_idx)

        changed = False
        current_point = self._get_frame_point(current_frame_idx, plane_id)
        if current_point is None:
            return False
        changed = self._set_frame_point(
            frame_idx=current_frame_idx,
            plane_id=plane_id,
            point=current_point,
            clear_pixel_override=False,
        ) or changed

        keyframes = self.state.id_manual_keyframes.setdefault(plane_id, set())
        if current_frame_idx not in keyframes:
            keyframes.add(current_frame_idx)
            changed = True

        valid_keyframes = {
            frame_idx
            for frame_idx in keyframes
            if self._frame_point_index(frame_idx, plane_id) is not None
        }
        if valid_keyframes != keyframes:
            self.state.id_manual_keyframes[plane_id] = valid_keyframes
            keyframes = valid_keyframes
            changed = True
        if not keyframes:
            self.state.id_manual_keyframes.pop(plane_id, None)
            return changed

        prev_keyframes = [f for f in keyframes if f < current_frame_idx]
        next_keyframes = [f for f in keyframes if f > current_frame_idx]
        prev_keyframe = max(prev_keyframes) if prev_keyframes else None
        next_keyframe = min(next_keyframes) if next_keyframes else None

        if prev_keyframe is not None:
            changed = self._interpolate_segment(
                plane_id=plane_id,
                start_idx=prev_keyframe,
                end_idx=current_frame_idx,
            ) or changed
        if next_keyframe is not None:
            changed = self._interpolate_segment(
                plane_id=plane_id,
                start_idx=current_frame_idx,
                end_idx=next_keyframe,
            ) or changed

        self.state.id_last_latlon = build_id_last_latlon_from_gt(
            self.gt_data,
            self.state.frame_point_ids,
            base=self.state.id_last_latlon,
        )
        self.state.sidecar_dirty = True
        return changed

    def _filter_blocked_points(
        self,
        frame_idx: int,
        points: List[LatLon],
        point_ids: List[PlaneId],
        points_pixel: List[Optional[Tuple[int, int]]],
    ) -> Tuple[List[LatLon], List[PlaneId], List[Optional[Tuple[int, int]]], bool]:
        filtered_points: List[LatLon] = []
        filtered_ids: List[PlaneId] = []
        filtered_pixels: List[Optional[Tuple[int, int]]] = []
        changed = False
        for i, (point, plane_id) in enumerate(zip(points, point_ids)):
            if _is_id_blocked(self.state.id_block_intervals, plane_id, frame_idx):
                changed = True
                continue
            filtered_points.append(point)
            filtered_ids.append(plane_id)
            filtered_pixels.append(points_pixel[i] if i < len(points_pixel) else None)
        if len(point_ids) != len(points):
            changed = True
        return filtered_points, filtered_ids, filtered_pixels, changed

    def _propagate_to_tele(
        self,
        front_idx: int,
        points: List[LatLon],
        point_ids: List[PlaneId],
    ) -> None:
        if self.tele_ctx is None:
            return
        front_ts = _entry_timestamp_ns(self.gt_data[front_idx])
        if front_ts is None:
            return
        tele_idx = _find_nearest_tele_idx(
            front_ts,
            self.tele_ctx.ts_sorted,
            self.tele_ctx.idx_list,
            TELE_PROPAGATION_TOL_NS,
        )
        if tele_idx is None:
            return
        while len(self.tele_ctx.frame_point_ids) < len(self.tele_ctx.gt_data):
            self.tele_ctx.frame_point_ids.append([])
        tele_entry = self.tele_ctx.gt_data[tele_idx]
        if points:
            tele_entry["planes_latlon"] = [[lat, lon] for lat, lon in points]
            tele_entry["planes_pixel"] = [None] * len(points)
            self.tele_ctx.frame_point_ids[tele_idx] = [int(pid) for pid in point_ids]
            for (lat, lon), pid in zip(points, point_ids):
                self.tele_ctx.id_last_latlon[int(pid)] = (lat, lon)
            self.tele_ctx.next_plane_id = max(
                self.tele_ctx.next_plane_id,
                max((int(pid) for pid in point_ids), default=0) + 1,
            )
        else:
            tele_entry.pop("planes_latlon", None)
            tele_entry.pop("planes_pixel", None)
            self.tele_ctx.frame_point_ids[tele_idx] = []
        tele_entry.pop("planes_ids", None)
        _write_gt_data(self.tele_ctx.gt_data, self.tele_ctx.gt_path)
        save_plane_state(
            gt_path=self.tele_ctx.gt_path,
            next_plane_id=self.tele_ctx.next_plane_id,
            id_block_intervals=self.tele_ctx.id_block_intervals,
            id_last_latlon=self.tele_ctx.id_last_latlon,
            frame_point_ids=self.tele_ctx.frame_point_ids,
            id_manual_keyframes=self.tele_ctx.id_manual_keyframes,
        )

    def _persist_entry(
        self,
        entry_idx: int,
        points: List[LatLon],
        point_ids: List[PlaneId],
        points_pixel: List[Optional[Tuple[int, int]]],
        deleted_ids: Optional[List[PlaneId]] = None,
        delete_start_idx: Optional[int] = None,
    ) -> None:
        if self.is_viz_mode:
            return
        save_points(
            gt_data=self.gt_data,
            frame_point_ids=self.state.frame_point_ids,
            idx=entry_idx,
            points=points,
            point_ids=point_ids,
            gt_path=self.gt_path,
            deleted_ids=deleted_ids,
            delete_start_idx=delete_start_idx,
            points_pixel=points_pixel,
        )
        if self.is_front_session and self.state.front_tele_propagation_enabled:
            self._propagate_to_tele(entry_idx, points, point_ids)
        if _prune_manual_keyframes(
            self.state.id_manual_keyframes,
            self.state.frame_point_ids,
        ):
            self.state.sidecar_dirty = True
        self.state.id_last_latlon = build_id_last_latlon_from_gt(
            self.gt_data,
            self.state.frame_point_ids,
            base=self.state.id_last_latlon,
        )
        self._persist_sidecar()

    def _persist_current_entry(self, entry_idx: int) -> None:
        if self.is_viz_mode:
            self.state.deleted_ids.clear()
            return
        deleted_ids = list(self.state.deleted_ids) if self.state.deleted_ids else None
        self._persist_entry(
            entry_idx=entry_idx,
            points=self.state.points,
            point_ids=self.state.point_ids,
            points_pixel=self.state.points_pixel,
            deleted_ids=deleted_ids,
            delete_start_idx=entry_idx if deleted_ids else None,
        )
        self.state.deleted_ids.clear()

    def _load_frame_snapshot(
        self,
        frame_idx: int,
    ) -> Tuple[List[LatLon], List[PlaneId], List[Optional[Tuple[int, int]]]]:
        frame_points = self._load_points(frame_idx)
        frame_ids = self._load_point_ids(frame_idx)
        frame_pixels = self._load_points_pixel(frame_idx)
        frame_points, frame_ids, frame_pixels, filtered = self._filter_blocked_points(
            frame_idx=frame_idx,
            points=frame_points,
            point_ids=frame_ids,
            points_pixel=frame_pixels,
        )
        if filtered and not self.is_viz_mode:
            self._persist_entry(
                entry_idx=frame_idx,
                points=frame_points,
                point_ids=frame_ids,
                points_pixel=frame_pixels,
            )
        return frame_points, frame_ids, frame_pixels

    def _close_sat_preview_window(self) -> None:
        if not self.state.sat_preview_visible:
            return
        try:
            cv2.destroyWindow(self.state.sat_preview_window_name)
        except cv2.error:
            pass
        self.state.sat_preview_visible = False
        self.state.sat_preview_last_center = None

    def _switch_view_mode(self, target_mode: str) -> None:
        target = str(target_mode).lower()
        if target not in {"label", "viz"} or target == self.mode:
            return

        prev_mode = self.mode
        if prev_mode == "label" and target == "viz":
            self._persist_current_entry(self.idx)
            self.state.dirty = False
            self.state.pending_interp_id = None
            self.state.pending_interp_frame_idx = None
            self.state.drag_idx = None
            self.state.cam_drag_idx = None
            self.state.sat_drag_plane_id = None
            self.state.sat_drag_moved = False
            self.state.sat_preview_enabled = False
            self._close_sat_preview_window()

        self.mode = target
        self.is_viz_mode = self.mode == "viz"
        self.state.view_mode = self.mode

        if self.is_front_session:
            if self.is_viz_mode:
                print("[front→tele] disabled in viz mode (read-only)")
            else:
                self._ensure_tele_context_loaded()
                if self.tele_ctx is None:
                    print("[front→tele] unavailable (no sibling tele context)")
                else:
                    tele_mode = (
                        "ON" if self.state.front_tele_propagation_enabled else "OFF"
                    )
                    print(f"[front→tele] mode: {tele_mode}")

        print(f"[mode] {prev_mode.upper()} -> {self.mode.upper()}")
        self.redraw = True

    def _step_label_forward(self, next_idx: int) -> None:
        next_entry = self.gt_data[next_idx]
        next_lat0, next_lon0 = next_entry["pose"][0], next_entry["pose"][1]
        carried_pairs = _filter_points_with_ids_in_sat_view(
            points=self.state.points,
            point_ids=self.state.point_ids,
            center_lat=next_lat0,
            center_lon=next_lon0,
            zoom=self.state.zoom,
            width=self.width,
            sat_h=self.map_height,
        )
        carried_pairs = [
            (point, plane_id)
            for point, plane_id in carried_pairs
            if not _is_id_blocked(self.state.id_block_intervals, plane_id, next_idx)
        ]

        existing_points = self._load_points(next_idx)
        existing_ids = self._load_point_ids(next_idx)
        existing_pixels = self._load_points_pixel(next_idx)
        (
            existing_points,
            existing_ids,
            existing_pixels,
            existing_filtered,
        ) = self._filter_blocked_points(
            frame_idx=next_idx,
            points=existing_points,
            point_ids=existing_ids,
            points_pixel=existing_pixels,
        )
        if existing_filtered:
            self._persist_entry(
                entry_idx=next_idx,
                points=existing_points,
                point_ids=existing_ids,
                points_pixel=existing_pixels,
            )

        if existing_points:
            merged_points = list(existing_points)
            merged_ids = list(existing_ids)
            merged_points_pixel = list(existing_pixels)
            existing_id_set = set(merged_ids)
            merged_changed = False
            for point, plane_id in carried_pairs:
                if plane_id in existing_id_set:
                    continue
                merged_points.append(point)
                merged_ids.append(plane_id)
                merged_points_pixel.append(None)
                existing_id_set.add(plane_id)
                merged_changed = True
            self.state.points = merged_points
            self.state.point_ids = merged_ids
            self.state.points_pixel = merged_points_pixel
            if merged_changed:
                self._persist_entry(
                    entry_idx=next_idx,
                    points=self.state.points,
                    point_ids=self.state.point_ids,
                    points_pixel=self.state.points_pixel,
                )
        else:
            self.state.points = [point for point, _ in carried_pairs]
            self.state.point_ids = [plane_id for _, plane_id in carried_pairs]
            self.state.points_pixel = [None] * len(self.state.points)
            self._persist_entry(
                entry_idx=next_idx,
                points=self.state.points,
                point_ids=self.state.point_ids,
                points_pixel=self.state.points_pixel,
            )

        self.idx = next_idx

    def _delete_nearest_sat_point(
        self,
        px: int,
        py: int,
        current_frame_only: bool = False,
    ) -> None:
        idx = _nearest_point_idx(self.state, px, py)
        if idx is None:
            return
        removed = self.state.points.pop(idx)
        removed_id = self.state.point_ids.pop(idx)
        if idx < len(self.state.points_pixel):
            self.state.points_pixel.pop(idx)
        if not current_frame_only:
            if removed_id not in self.state.deleted_ids:
                self.state.deleted_ids.append(removed_id)
            _open_block_interval(
                self.state.id_block_intervals,
                removed_id,
                self.state.current_idx,
            )
            self.state.id_last_latlon[removed_id] = removed
            self.state.sidecar_dirty = True
        self.state.dirty = True

    def _show_sat_preview(self, px: int, py: int) -> None:
        if self.state.width <= 0 or self.state.sat_h <= 0:
            return
        cursor_lat, cursor_lon = pixel_to_latlon(
            px,
            py,
            self.state.center_lat,
            self.state.center_lon,
            self.state.zoom,
            self.state.width,
            self.state.sat_h,
        )
        center_lat = round(cursor_lat, SAT_PREVIEW_CENTER_ROUND_DECIMALS)
        center_lon = round(cursor_lon, SAT_PREVIEW_CENTER_ROUND_DECIMALS)
        center = (center_lat, center_lon)

        preview_bgr = get_satellite_bgr(
            lat=center_lat,
            lon=center_lon,
            width=self.state.sat_preview_w,
            height=self.state.sat_preview_h,
            zoom=self.state.default_sat_zoom,
        )

        marker_x, marker_y = latlon_to_pixel(
            cursor_lat,
            cursor_lon,
            center_lat,
            center_lon,
            self.state.default_sat_zoom,
            self.state.sat_preview_w,
            self.state.sat_preview_h,
        )
        marker_x = _clamp_int_to_size(marker_x, self.state.sat_preview_w)
        marker_y = _clamp_int_to_size(marker_y, self.state.sat_preview_h)
        cross_len = 10
        cv2.line(
            preview_bgr,
            (marker_x - cross_len, marker_y),
            (marker_x + cross_len, marker_y),
            (255, 255, 255),
            3,
            cv2.LINE_AA,
        )
        cv2.line(
            preview_bgr,
            (marker_x, marker_y - cross_len),
            (marker_x, marker_y + cross_len),
            (255, 255, 255),
            3,
            cv2.LINE_AA,
        )
        cv2.line(
            preview_bgr,
            (marker_x - cross_len, marker_y),
            (marker_x + cross_len, marker_y),
            (0, 0, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.line(
            preview_bgr,
            (marker_x, marker_y - cross_len),
            (marker_x, marker_y + cross_len),
            (0, 0, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.circle(preview_bgr, (marker_x, marker_y), 2, (0, 0, 255), -1, cv2.LINE_AA)
        try:
            if not self.state.sat_preview_visible:
                cv2.namedWindow(self.state.sat_preview_window_name, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(
                    self.state.sat_preview_window_name,
                    self.state.sat_preview_w,
                    self.state.sat_preview_h,
                )
                self.state.sat_preview_visible = True
            cv2.imshow(self.state.sat_preview_window_name, preview_bgr)
            self.state.sat_preview_last_center = center
        except cv2.error:
            self._close_sat_preview_window()

    def _on_mouse(self, event: int, x: int, y: int, flags: int) -> None:
        cam_top = STATUS_HEIGHT
        cam_y = y - cam_top
        in_cam = 0 <= cam_y < self.state.cam_h

        sat_top = STATUS_HEIGHT + self.state.cam_h
        sat_y = y - sat_top
        in_sat = 0 <= sat_y < self.state.sat_h

        shift = bool(flags & cv2.EVENT_FLAG_SHIFTKEY)
        ctrl = bool(flags & cv2.EVENT_FLAG_CTRLKEY)

        if self.state.view_mode != "label":
            self._close_sat_preview_window()
            self.state.drag_idx = None
            self.state.cam_drag_idx = None
            self.state.sat_drag_moved = False
            self.state.sat_drag_plane_id = None
            return

        if in_sat and self.state.sat_preview_enabled:
            self._show_sat_preview(x, sat_y)
        else:
            self._close_sat_preview_window()

        if event == cv2.EVENT_LBUTTONDOWN:
            if in_cam and shift:
                idx = _nearest_point_idx_cam(self.state, x, cam_y)
                if idx is not None:
                    self.state.cam_drag_idx = idx
            elif in_sat:
                if ctrl and shift:
                    self._delete_nearest_sat_point(x, sat_y, current_frame_only=True)
                elif ctrl:
                    self._delete_nearest_sat_point(x, sat_y)
                elif shift:
                    idx = _nearest_point_idx(self.state, x, sat_y)
                    if idx is not None:
                        self.state.drag_idx = idx
                        self.state.sat_drag_moved = False
                        if idx < len(self.state.point_ids):
                            self.state.sat_drag_plane_id = self.state.point_ids[idx]
                else:
                    lat, lon = pixel_to_latlon(
                        x,
                        sat_y,
                        self.state.center_lat,
                        self.state.center_lon,
                        self.state.zoom,
                        self.state.width,
                        self.state.sat_h,
                    )
                    reusable_id = _find_reusable_plane_id(
                        id_last_latlon=self.state.id_last_latlon,
                        id_block_intervals=self.state.id_block_intervals,
                        frame_idx=self.state.current_idx,
                        lat=lat,
                        lon=lon,
                    )
                    if reusable_id is not None:
                        _close_block_interval_at(
                            self.state.id_block_intervals,
                            reusable_id,
                            self.state.current_idx,
                        )
                        plane_id = reusable_id
                    else:
                        plane_id = self.state.next_plane_id
                        self.state.next_plane_id += 1
                    self.state.points.append((lat, lon))
                    self.state.point_ids.append(plane_id)
                    self.state.points_pixel.append(None)
                    self.state.id_last_latlon[plane_id] = (lat, lon)
                    self.state.id_manual_keyframes.setdefault(plane_id, set()).add(
                        self.state.current_idx
                    )
                    self.state.sidecar_dirty = True
                    self.state.dirty = True

        elif event == cv2.EVENT_RBUTTONDOWN and in_sat:
            self._delete_nearest_sat_point(x, sat_y, current_frame_only=shift)

        elif event == cv2.EVENT_MOUSEMOVE:
            if self.state.drag_idx is not None and in_sat:
                lat, lon = pixel_to_latlon(
                    x,
                    sat_y,
                    self.state.center_lat,
                    self.state.center_lon,
                    self.state.zoom,
                    self.state.width,
                    self.state.sat_h,
                )
                self.state.points[self.state.drag_idx] = (lat, lon)
                if self.state.drag_idx < len(self.state.point_ids):
                    moved_id = self.state.point_ids[self.state.drag_idx]
                    self.state.id_last_latlon[moved_id] = (lat, lon)
                    self.state.sidecar_dirty = True
                self.state.sat_drag_moved = True
                self.state.dirty = True
            elif self.state.cam_drag_idx is not None:
                if self.state.cam_w_orig and self.state.cam_h_orig:
                    cam_y_local = max(0, min(cam_y, self.state.cam_h - 1))
                    cam_x_local = max(0, min(x, self.state.width - 1))
                    u_orig = int(cam_x_local * self.state.cam_w_orig / self.state.width)
                    v_orig = int(cam_y_local * self.state.cam_h_orig / self.state.cam_h)
                    while len(self.state.points_pixel) < len(self.state.points):
                        self.state.points_pixel.append(None)
                    self.state.points_pixel[self.state.cam_drag_idx] = _clamp_uv_to_image(
                        (u_orig, v_orig),
                        self.state.cam_w_orig,
                        self.state.cam_h_orig,
                    )
                    self.state.dirty = True

        elif event == cv2.EVENT_LBUTTONUP:
            if self.state.drag_idx is not None:
                if self.state.sat_drag_moved and self.state.sat_drag_plane_id is not None:
                    self.state.pending_interp_id = self.state.sat_drag_plane_id
                    self.state.pending_interp_frame_idx = self.state.current_idx
                    self.state.dirty = True
                self.state.drag_idx = None
                self.state.sat_drag_moved = False
                self.state.sat_drag_plane_id = None
            if self.state.cam_drag_idx is not None:
                self.state.cam_drag_idx = None

    def run(self) -> Tuple[str, str]:
        _tile_cache.clear()

        self.gt_data = load_gt_data(self.gt_path)
        (
            loaded_next_id,
            id_block_intervals,
            loaded_id_last_latlon,
            stored_frame_point_ids,
            loaded_manual_keyframes,
        ) = load_plane_state(self.gt_path)
        ids_changed, frame_point_ids, boot_next_id = bootstrap_frame_point_ids(
            self.gt_data,
            state_frame_point_ids=stored_frame_point_ids,
        )
        id_last_latlon = build_id_last_latlon_from_gt(
            self.gt_data,
            frame_point_ids,
            base=loaded_id_last_latlon,
        )
        next_plane_id = max(
            boot_next_id,
            loaded_next_id,
            _max_valid_plane_id(frame_point_ids) + 1,
        )
        id_manual_keyframes = (
            loaded_manual_keyframes
            if loaded_manual_keyframes
            else _infer_manual_keyframes_from_gt(self.gt_data, frame_point_ids)
        )
        _prune_manual_keyframes(id_manual_keyframes, frame_point_ids)

        if ids_changed and not self.is_viz_mode:
            _write_gt_data(self.gt_data, self.gt_path)
        if not self.is_viz_mode:
            save_plane_state(
                gt_path=self.gt_path,
                next_plane_id=next_plane_id,
                id_block_intervals=id_block_intervals,
                id_last_latlon=id_last_latlon,
                frame_point_ids=frame_point_ids,
                id_manual_keyframes=id_manual_keyframes,
            )

        self.is_front_session = self.gt_path.parent.name == "front"
        if self.is_front_session and not self.is_viz_mode:
            self._ensure_tele_context_loaded()

        self.n = len(self.gt_data)
        if self.n == 0:
            print(f"[warn] empty gt file: {self.gt_path}")
            return "next", self.mode

        self.scene_label = "/".join(self.gt_path.parts[-4:-1])
        self.win_name = f"Annotate Planes — {self.scene_label}"
        cv2.namedWindow(self.win_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.win_name, self.width, self.width)
        if self.window_on_terminal_monitor:
            move_window_to_terminal_monitor(self.win_name)

        self.state.width = self.width
        self.state.sat_h = self.map_height
        self.state.zoom = self.zoom
        self.state.default_sat_zoom = self.zoom
        self.state.sat_preview_w = max(320, min(960, int(self.width * 0.7)))
        self.state.sat_preview_h = max(240, min(720, int(self.map_height * 0.7)))
        self.state.next_plane_id = next_plane_id
        self.state.id_block_intervals = id_block_intervals
        self.state.id_last_latlon = id_last_latlon
        self.state.frame_point_ids = frame_point_ids
        self.state.id_manual_keyframes = id_manual_keyframes
        self.state.front_tele_propagation_enabled = self.front_tele_requested_enabled
        self.state.view_mode = self.mode

        if self.is_front_session:
            if self.is_viz_mode:
                print("[front→tele] disabled in viz mode (read-only)")
            elif self.tele_ctx is None:
                print("[front→tele] unavailable (no sibling tele context)")
            else:
                mode_text = "ON" if self.state.front_tele_propagation_enabled else "OFF"
                print(f"[front→tele] mode: {mode_text}")

        self.idx = self.n - 1 if self.start_at_last else 0
        self.redraw = True
        self.nav_action = "next"
        self.last_reported_idx = None

        self.state.points, self.state.point_ids, self.state.points_pixel = (
            self._load_frame_snapshot(self.idx)
        )
        self.state.current_idx = self.idx

        cv2.setMouseCallback(
            self.win_name,
            make_mouse_callback(self.state, self._on_mouse),
        )

        try:
            while True:
                entry = self.gt_data[self.idx]
                self.state.entry = entry
                camera_name = Path(str(entry.get("images", ""))).parent.name
                self.state.camera_distortion_coeffs = None
                if self.camera_distortion_map:
                    self.state.camera_distortion_coeffs = (
                        self.camera_distortion_map.get(camera_name)
                    )
                self.state.current_idx = self.idx
                if self.last_reported_idx != self.idx:
                    print(
                        f"  frame {self.idx + 1}/{self.n}  |  "
                        f"{_entry_timestamp_utc_text(entry)}",
                        flush=True,
                    )
                    self.last_reported_idx = self.idx
                lat0, lon0 = entry["pose"][0], entry["pose"][1]
                self.state.center_lat = lat0
                self.state.center_lon = lon0

                if self.redraw or self.state.dirty:
                    self.state.cam_h = int(self.width * 9 / 16)
                    self.state.cam_w_orig = self.width
                    self.state.cam_h_orig = self.state.cam_h
                    img_path = self.samples_root / entry["images"]
                    if img_path.exists():
                        tmp = cv2.imread(str(img_path))
                        if tmp is not None:
                            h_orig, w_orig = tmp.shape[:2]
                            self.state.cam_h = int(h_orig * self.width / w_orig)
                            self.state.cam_w_orig = w_orig
                            self.state.cam_h_orig = h_orig

                    self.state.points_pixel, normalized_changed = _normalize_points_pixel(
                        self.state.points,
                        self.state.points_pixel,
                        self.state.cam_w_orig,
                        self.state.cam_h_orig,
                        entry=entry,
                        distortion_coeffs=self.state.camera_distortion_coeffs,
                    )
                    if normalized_changed and not self.is_viz_mode:
                        self.state.dirty = True

                    frame = render_frame(
                        entry=entry,
                        points=self.state.points,
                        point_ids=self.state.point_ids,
                        samples_root=self.samples_root,
                        width=self.width,
                        map_height=self.map_height,
                        zoom=self.state.zoom,
                        drag_idx=self.state.drag_idx,
                        total_entries=self.n,
                        global_idx=self.idx,
                        scene_label=self.scene_label,
                        points_pixel=self.state.points_pixel,
                        cam_drag_idx=self.state.cam_drag_idx,
                        camera_distortion_map=self.camera_distortion_map,
                        front_tele_status=(
                            (
                                "ON"
                                if self.state.front_tele_propagation_enabled
                                else "OFF"
                            )
                            if self.tele_ctx is not None
                            else "N/A"
                            if self.is_front_session
                            else None
                        )
                        if not self.is_viz_mode
                        else None,
                        sat_preview_status=(
                            f"{'ON' if self.state.sat_preview_enabled else 'OFF'}"
                            f"(z{self.state.default_sat_zoom})"
                        )
                        if not self.is_viz_mode
                        else None,
                        mode=self.mode,
                        show_point_ids=not self.is_viz_mode,
                    )
                    cv2.resizeWindow(self.win_name, self.width, frame.shape[0])
                    cv2.imshow(self.win_name, frame)

                    if (
                        not self.is_viz_mode
                        and self.state.dirty
                        and self.state.drag_idx is None
                        and self.state.cam_drag_idx is None
                    ):
                        self._persist_current_entry(self.idx)
                        self.state.dirty = False

                    self.redraw = False

                key = cv2.waitKeyEx(30)
                if not self.is_viz_mode and self.state.pending_interp_id is not None:
                    if self._apply_pending_interpolation(self.idx):
                        self.state.dirty = True
                    self.redraw = True

                if _key_matches(key, KEY_NEXT):
                    self._persist_current_entry(self.idx)
                    if self.idx < self.n - 1:
                        if self.is_viz_mode:
                            self.idx += 1
                            (
                                self.state.points,
                                self.state.point_ids,
                                self.state.points_pixel,
                            ) = self._load_frame_snapshot(self.idx)
                        else:
                            self._step_label_forward(self.idx + 1)
                        self.state.drag_idx = None
                        self.state.cam_drag_idx = None
                        self.state.dirty = False
                        self.redraw = True
                    else:
                        break

                elif _key_matches(key, KEY_PREV):
                    self._persist_current_entry(self.idx)
                    if self.idx == 0:
                        self.nav_action = "prev"
                        break
                    if self.idx > 0:
                        self.idx -= 1
                        (
                            self.state.points,
                            self.state.point_ids,
                            self.state.points_pixel,
                        ) = self._load_frame_snapshot(self.idx)
                        self.state.drag_idx = None
                        self.state.cam_drag_idx = None
                        self.state.dirty = False
                        self.redraw = True

                elif _key_matches(key, KEY_JUMP_FWD):
                    self._persist_current_entry(self.idx)
                    if self.is_viz_mode:
                        target_idx = min(self.n - 1, self.idx + FRAME_JUMP)
                        if target_idx != self.idx:
                            self.idx = target_idx
                            (
                                self.state.points,
                                self.state.point_ids,
                                self.state.points_pixel,
                            ) = self._load_frame_snapshot(self.idx)
                            self.state.drag_idx = None
                            self.state.cam_drag_idx = None
                            self.state.dirty = False
                            self.redraw = True
                    else:
                        steps = min(FRAME_JUMP, self.n - 1 - self.idx)
                        for _ in range(steps):
                            self._step_label_forward(self.idx + 1)
                        if steps > 0:
                            self.state.drag_idx = None
                            self.state.cam_drag_idx = None
                            self.state.dirty = False
                            self.redraw = True

                elif _key_matches(key, KEY_JUMP_BACK):
                    self._persist_current_entry(self.idx)
                    target_idx = max(0, self.idx - FRAME_JUMP)
                    if target_idx != self.idx:
                        self.idx = target_idx
                        (
                            self.state.points,
                            self.state.point_ids,
                            self.state.points_pixel,
                        ) = self._load_frame_snapshot(self.idx)
                        self.state.drag_idx = None
                        self.state.cam_drag_idx = None
                        self.state.dirty = False
                        self.redraw = True

                elif _key_matches(key, KEY_ZOOM_OUT):
                    if self.state.zoom > ZOOM_MIN:
                        self.state.zoom -= 1
                        self.redraw = True

                elif _key_matches(key, KEY_ZOOM_IN):
                    if self.state.zoom < ZOOM_MAX:
                        self.state.zoom += 1
                        self.redraw = True

                elif _key_matches(key, KEY_TOGGLE_MODE):
                    self._switch_view_mode("label" if self.is_viz_mode else "viz")

                elif _key_matches(key, KEY_TOGGLE_SAT_PREVIEW):
                    if not self.is_viz_mode:
                        self.state.sat_preview_enabled = not self.state.sat_preview_enabled
                        mode_text = "ON" if self.state.sat_preview_enabled else "OFF"
                        print(
                            f"[sat-preview] mode: {mode_text} "
                            f"(zoom={self.state.default_sat_zoom})"
                        )
                        if (
                            not self.state.sat_preview_enabled
                            and self.state.sat_preview_visible
                        ):
                            self._close_sat_preview_window()
                        self.redraw = True

                elif _key_matches(key, KEY_TOGGLE_PROPAGATION):
                    if not self.is_viz_mode:
                        if not self.is_front_session:
                            print("[front→tele] toggle ignored (not front camera session)")
                        elif self.tele_ctx is None:
                            print("[front→tele] toggle ignored (tele context unavailable)")
                        else:
                            self.state.front_tele_propagation_enabled = (
                                not self.state.front_tele_propagation_enabled
                            )
                            mode_text = (
                                "ON"
                                if self.state.front_tele_propagation_enabled
                                else "OFF"
                            )
                            print(f"[front→tele] mode: {mode_text}")
                            self.redraw = True

                elif _key_matches(key, KEY_NEXT_SCENE):
                    self._persist_current_entry(self.idx)
                    self.nav_action = "next"
                    break

                elif _key_matches(key, KEY_PREV_SCENE):
                    self._persist_current_entry(self.idx)
                    self.nav_action = "prev"
                    break

                elif _key_matches(key, KEY_QUIT):
                    self._persist_current_entry(self.idx)
                    self.nav_action = "exit"
                    break

                if self.state.drag_idx is not None or self.state.cam_drag_idx is not None:
                    self.redraw = True
        finally:
            if not self.is_viz_mode and self.state.dirty:
                self._persist_current_entry(self.idx)
                self.state.dirty = False
            if not self.is_viz_mode and self.state.sidecar_dirty:
                self._persist_sidecar()
            cv2.destroyWindow(self.win_name)
            if self.state.sat_preview_visible:
                self._close_sat_preview_window()
            _tile_cache.clear()

        plane_path = get_plane_path(self.gt_path)
        annotated = sum(1 for e in self.gt_data if e.get("planes_latlon"))
        if self.is_viz_mode:
            print(f"  viewed → {plane_path}  ({annotated}/{self.n} entries annotated)")
        else:
            print(f"  saved → {plane_path}  ({annotated}/{self.n} entries annotated)")
        return self.nav_action, self.mode


def annotate_session(
    gt_path: Path,
    samples_root: Path,
    width: int,
    map_height: int,
    zoom: int,
    window_on_terminal_monitor: bool,
    start_at_last: bool = False,
    camera_distortion_map: Optional[Dict[str, np.ndarray]] = None,
    front_tele_propagation_enabled: bool = False,
    mode: str = "label",
) -> Tuple[str, str]:
    """Run an annotation session. Returns (action, mode)."""
    return AnnotationSession(
        gt_path=gt_path,
        samples_root=samples_root,
        width=width,
        map_height=map_height,
        zoom=zoom,
        window_on_terminal_monitor=window_on_terminal_monitor,
        start_at_last=start_at_last,
        camera_distortion_map=camera_distortion_map,
        front_tele_propagation_enabled=front_tele_propagation_enabled,
        mode=mode,
    ).run()


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Interactive plane annotation tool for gt_meta.json entries."
    )
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--gt-json", help="Path to a single gt_meta.json file.")
    group.add_argument(
        "--gt-root",
        help="Root directory; recursively finds all gt_meta.json files.",
    )
    parser.add_argument(
        "--samples-root",
        default="data/icn/samples",
        help="Root directory of sample images (default: data/icn/samples).",
    )
    parser.add_argument(
        "--cam-intrinsic-yaml",
        default=DEFAULT_CAM_INTRINSIC_YAML,
        help=(
            "Path to cam_intrinsic.yaml used to load distortion coefficients "
            "for FOV edge rendering "
            f"(default: {DEFAULT_CAM_INTRINSIC_YAML})."
        ),
    )
    parser.add_argument(
        "--width", type=int, default=800,
        help="Base display width in pixels before 1.5x scaling (default: 800).",
    )
    parser.add_argument(
        "--map-height", type=int, default=400,
        help="Base satellite height in pixels before 1.5x scaling (default: 400).",
    )
    parser.add_argument(
        "--zoom", type=int, default=18,
        help="Satellite map zoom level (default: 18, smaller is zoomed out).",
    )
    parser.add_argument(
        "--mode",
        choices=["label", "viz", "save"],
        default="label",
        help=(
            "Run mode: 'label' keeps full interactive annotation "
            "(default), 'viz' is read-only lightweight viewing, "
            "'save' batch-saves viz-style JPGs."
        ),
    )
    parser.add_argument(
        "--out-dir",
        default=None,
        help=(
            "Output root for --mode save. Rendered JPGs are written as "
            "{out-dir}/{date}/{scene}/{camera}/{timestamp}.jpg."
        ),
    )
    parser.add_argument(
        "--window-on-terminal-monitor",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Try to open the annotation window on the same monitor as the current "
            "terminal (default: enabled)."
        ),
    )
    parser.add_argument(
        "--front-tele-propagation",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Enable front→tele label propagation. "
            "Default is OFF; use --front-tele-propagation to start ON."
        ),
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    samples_root = Path(args.samples_root).resolve()
    cam_intrinsic_yaml = Path(args.cam_intrinsic_yaml).expanduser().resolve()
    scaled_width = max(1, int(round(args.width * DISPLAY_SCALE)))
    scaled_map_height = max(1, int(round(args.map_height * DISPLAY_SCALE)))
    out_dir: Optional[Path] = None
    if args.out_dir:
        out_dir = Path(args.out_dir).expanduser().resolve()
    camera_distortion_map: Dict[str, np.ndarray] = {}

    if cam_intrinsic_yaml.exists():
        try:
            camera_distortion_map = load_camera_distortion_map(cam_intrinsic_yaml)
            if camera_distortion_map:
                print(
                    f"Loaded camera distortion for {len(camera_distortion_map)} cameras "
                    f"from: {cam_intrinsic_yaml}"
                )
            else:
                print(
                    f"[warn] cam_int_distortion not found or empty in: {cam_intrinsic_yaml} "
                    "(FOV edges will use pinhole rays)"
                )
        except Exception as exc:
            print(
                f"[warn] failed to load distortion YAML ({cam_intrinsic_yaml}): {exc} "
                "(FOV edges will use pinhole rays)"
            )
    else:
        print(
            f"[warn] cam_intrinsic YAML not found: {cam_intrinsic_yaml} "
            "(FOV edges will use pinhole rays)"
        )

    if args.gt_json:
        gt_jsons = [Path(args.gt_json).resolve()]
    else:
        gt_root = Path(args.gt_root).resolve()
        if not gt_root.exists():
            print(f"[ERROR] --gt-root does not exist: {gt_root}", file=sys.stderr)
            return 2
        gt_jsons = sorted(gt_root.rglob("gt_meta.json"))
        if not gt_jsons:
            print(f"No gt_meta.json files found under: {gt_root}")
            return 0
        print(f"Found {len(gt_jsons)} gt_meta.json files")

    if args.gt_json and not gt_jsons[0].exists():
        print(f"[ERROR] File not found: {gt_jsons[0]}", file=sys.stderr)
        return 2

    if args.mode == "save":
        if out_dir is None:
            print(
                "[ERROR] --out-dir is required when --mode save",
                file=sys.stderr,
            )
            return 2
        out_dir.mkdir(parents=True, exist_ok=True)
        total_saved = 0
        total_errors = 0
        for gt_path in gt_jsons:
            scene_label = "/".join(gt_path.parts[-4:-1])  # date/scene/camera
            print(f"\n[{scene_label}]")
            try:
                saved, errors = save_session_images(
                    gt_path=gt_path,
                    samples_root=samples_root,
                    out_dir=out_dir,
                    width=scaled_width,
                    map_height=scaled_map_height,
                    zoom=args.zoom,
                    camera_distortion_map=camera_distortion_map,
                )
            except KeyboardInterrupt:
                print("\n[Interrupted]")
                break
            total_saved += saved
            total_errors += errors
        print(
            f"\nSave mode finished. saved={total_saved}  errors={total_errors}"
        )
        print("\nDone.")
        return 0

    session_mode = args.mode if args.mode in {"label", "viz"} else "label"
    i = 0
    start_at_last = False
    while 0 <= i < len(gt_jsons):
        gt_path = gt_jsons[i]
        scene_label = "/".join(gt_path.parts[-4:-1])  # date/scene/camera
        print(f"\n[{scene_label}]")
        try:
            action, session_mode = annotate_session(
                gt_path=gt_path,
                samples_root=samples_root,
                width=scaled_width,
                map_height=scaled_map_height,
                zoom=args.zoom,
                window_on_terminal_monitor=args.window_on_terminal_monitor,
                start_at_last=start_at_last,
                camera_distortion_map=camera_distortion_map,
                front_tele_propagation_enabled=args.front_tele_propagation,
                mode=session_mode,
            )
        except KeyboardInterrupt:
            print("\n[Interrupted]")
            break
        if action == "exit":
            break
        if action == "prev":
            if i == 0:
                # Already at the first scene — stay here, restart at first frame.
                start_at_last = False
                continue
            i -= 1
            start_at_last = True
        else:  # "next"
            i += 1
            start_at_last = False

    print("\nDone.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
