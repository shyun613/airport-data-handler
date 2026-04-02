#!/usr/bin/env python3
"""Interactive plane annotation tool.

Displays camera image (top) + satellite map (bottom) for each entry in gt_meta.json.
Click on the satellite map to annotate ground plane points (planes_latlon).
Results are saved to gt_meta_plane.json (original gt_meta.json is never modified).
When moving to next frame, points are carried forward and out-of-view points
for the next satellite panel are removed.

Controls:
  Left-click          (satellite)  Add green annotation point
  Shift + Left-click  (satellite)  Drag nearest point to new position
  Ctrl + Left-click   (satellite)  Delete nearest point
  Right-click         (satellite)  Delete nearest point (macOS-friendly)
  - / +                             Zoom out / in satellite map
  n / Right-arrow                  Next entry (auto-saves)
  p / Left-arrow                   Previous entry (auto-saves)
  q / Esc                          Quit (auto-saves)
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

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
POINT_RADIUS = 8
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
KEY_QUIT = {ord("q"), ord("Q"), 27}
KEY_ZOOM_OUT = {ord("-"), ord("_"), 45, 173, 189}
KEY_ZOOM_IN = {ord("="), ord("+"), 61, 43, 171, 187}
ZOOM_MIN = 3
ZOOM_MAX = 20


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
    lat: float, lon: float, entry: dict
) -> Optional[Tuple[int, int]]:
    """Project a lat/lon ground point onto the camera image plane.

    Uses the ENU → vehicle (RPY, degrees) → L2C transform chain.
    Vehicle/lidar frame is Left-Forward-Down.
    Returns pixel (u, v) or None if point is behind the camera.
    """
    pose = entry["pose"]
    lat0, lon0 = pose[0], pose[1]
    roll = math.radians(pose[3])
    pitch = math.radians(pose[4])
    yaw = math.radians(pose[5])

    enu = _latlon_to_enu(lat, lon, lat0, lon0)

    # ENU → vehicle frame: pose RPY encodes R_enu2veh directly.
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    R_enu2veh_3x3 = Rx @ Ry @ Rz

    # Lidar/vehicle frame is Left-Forward-Down: negate X to match convention.
    R_enu2veh = np.eye(4)
    R_enu2veh[:3, :3] = R_enu2veh_3x3
    veh_pt = R_enu2veh @ enu
    veh_pt[0] = -veh_pt[0]

    L2C = np.array(entry["extrinsics"][0])  # 4×4 lidar→camera
    cam_pt = L2C @ veh_pt

    if cam_pt[2] <= 0.0:
        return None  # behind camera

    K = np.array(entry["intrinsics"][0])  # 3×3
    u = K[0, 0] * cam_pt[0] / cam_pt[2] + K[0, 2]
    v = K[1, 1] * cam_pt[1] / cam_pt[2] + K[1, 2]
    return int(round(u)), int(round(v))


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
) -> Optional[Tuple[int, int]]:
    uv = project_to_camera(lat, lon, entry)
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
        normalized.append(_clamp_uv_to_image((u, v), img_w, img_h))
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


def load_gt_data(gt_path: Path) -> List[dict]:
    plane_path = get_plane_path(gt_path)
    load_from = plane_path if plane_path.exists() else gt_path
    return json.loads(load_from.read_text(encoding="utf-8"))


def _remove_points_globally(
    gt_data: List[dict],
    deleted: List[Tuple[float, float]],
    tol: float = 1e-9,
) -> None:
    """Remove deleted points from every entry in gt_data."""
    for entry in gt_data:
        if "planes_latlon" not in entry:
            continue
        keep_mask = [
            not any(abs(p[0] - d[0]) < tol and abs(p[1] - d[1]) < tol for d in deleted)
            for p in entry["planes_latlon"]
        ]
        entry["planes_latlon"] = [p for p, k in zip(entry["planes_latlon"], keep_mask) if k]
        if "planes_pixel" in entry:
            entry["planes_pixel"] = [uv for uv, k in zip(entry["planes_pixel"], keep_mask) if k]
            if not entry["planes_pixel"]:
                del entry["planes_pixel"]
        if not entry["planes_latlon"]:
            del entry["planes_latlon"]


def save_points(
    gt_data: List[dict],
    idx: int,
    points: List[Tuple[float, float]],
    gt_path: Path,
    deleted: Optional[List[Tuple[float, float]]] = None,
    points_pixel: Optional[List[Optional[Tuple[int, int]]]] = None,
) -> None:
    """Persist planes_latlon and planes_pixel to gt_meta_plane.json."""
    if deleted:
        _remove_points_globally(gt_data, deleted)
    if points:
        gt_data[idx]["planes_latlon"] = [[lat, lon] for lat, lon in points]
        if points_pixel is not None:
            gt_data[idx]["planes_pixel"] = [
                list(uv) if uv is not None else None for uv in points_pixel
            ]
        elif "planes_pixel" in gt_data[idx]:
            del gt_data[idx]["planes_pixel"]
    else:
        if "planes_latlon" in gt_data[idx]:
            del gt_data[idx]["planes_latlon"]
        if "planes_pixel" in gt_data[idx]:
            del gt_data[idx]["planes_pixel"]
    plane_path = get_plane_path(gt_path)
    plane_path.write_text(
        json.dumps(gt_data, indent=2, ensure_ascii=False), encoding="utf-8"
    )


# ---------------------------------------------------------------------------
# Rendering
# ---------------------------------------------------------------------------

def render_frame(
    entry: dict,
    points: List[Tuple[float, float]],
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
) -> np.ndarray:
    lat0, lon0 = entry["pose"][0], entry["pose"][1]
    img_rel = entry["images"]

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
                    plat, plon, entry, cam_w_orig, cam_h_orig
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
            cv2.circle(cam_panel, (u_scaled, v_scaled), POINT_RADIUS, color, -1)
            cv2.putText(
                cam_panel, str(i),
                (u_scaled + POINT_RADIUS + 2, v_scaled + 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
            )

    # --- Satellite map panel ---
    sat_bgr = get_satellite_bgr(lat0, lon0, width, map_height, zoom)

    # Draw ego position (red dot at center)
    ego_px = latlon_to_pixel(lat0, lon0, lat0, lon0, zoom, width, map_height)
    cv2.circle(sat_bgr, ego_px, 7, COLOR_EGO, -1)

    # Draw annotation points (green)
    for i, (plat, plon) in enumerate(points):
        px = latlon_to_pixel(plat, plon, lat0, lon0, zoom, width, map_height)
        color = COLOR_DRAG if i == drag_idx else COLOR_POINT
        cv2.circle(sat_bgr, px, POINT_RADIUS, color, -1)
        cv2.putText(
            sat_bgr, str(i),
            (px[0] + POINT_RADIUS + 2, px[1] + 5),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
        )

    # --- Status bar ---
    status_bar = np.full((STATUS_HEIGHT, width, 3), STATUS_BG, dtype=np.uint8)
    status_text = (
        f"Scene: {scene_label}  |  "
        f"Entry: {global_idx + 1}/{total_entries}  |  "
        f"Zoom: {zoom}  |  "
        f"Points: {len(points)}  |  "
        f"[n]ext  [p]rev  [q]uit  [+]/[-] zoom  |  "
        f"click=add  shift+click=drag  ctrl/right-click=del"
    )
    cv2.putText(
        status_bar, status_text,
        (6, STATUS_HEIGHT - 7),
        cv2.FONT_HERSHEY_SIMPLEX, 0.42, STATUS_FG, 1,
    )

    return np.vstack([status_bar, cam_panel, sat_bgr])


# ---------------------------------------------------------------------------
# Mouse callback state
# ---------------------------------------------------------------------------

class AnnotatorState:
    def __init__(self) -> None:
        self.points: List[Tuple[float, float]] = []
        self.points_pixel: List[Optional[Tuple[int, int]]] = []  # manual 2D overrides (orig img coords)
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
        self.dirty: bool = False     # points changed since last save
        self.deleted: List[Tuple[float, float]] = []  # globally deleted points
        self.entry: Optional[dict] = None  # current entry (for projection in mouse cb)
        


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
                plat, plon, state.entry, state.cam_w_orig, state.cam_h_orig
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


def _filter_points_in_sat_view(
    points: List[Tuple[float, float]],
    center_lat: float,
    center_lon: float,
    zoom: int,
    width: int,
    sat_h: int,
) -> List[Tuple[float, float]]:
    """Keep only points that fall within current satellite panel bounds."""
    kept: List[Tuple[float, float]] = []
    for lat, lon in points:
        px, py = latlon_to_pixel(
            lat, lon,
            center_lat, center_lon,
            zoom, width, sat_h,
        )
        if 0 <= px < width and 0 <= py < sat_h:
            kept.append((lat, lon))
    return kept


def make_mouse_callback(state: AnnotatorState):
    def delete_nearest_sat_point(px: int, py: int) -> None:
        idx = _nearest_point_idx(state, px, py)
        if idx is None:
            return
        removed = state.points.pop(idx)
        if idx < len(state.points_pixel):
            state.points_pixel.pop(idx)
        state.deleted.append(removed)
        state.dirty = True

    def on_mouse(event, x, y, flags, _param):
        # Convert window y to panel-local coordinates
        cam_top = STATUS_HEIGHT
        cam_y = y - cam_top
        in_cam = 0 <= cam_y < state.cam_h

        sat_top = STATUS_HEIGHT + state.cam_h
        sat_y = y - sat_top
        in_sat = 0 <= sat_y < state.sat_h

        shift = bool(flags & cv2.EVENT_FLAG_SHIFTKEY)
        ctrl = bool(flags & cv2.EVENT_FLAG_CTRLKEY)

        if event == cv2.EVENT_LBUTTONDOWN:
            if in_cam and shift:
                # Start drag on nearest projected point in camera panel
                idx = _nearest_point_idx_cam(state, x, cam_y)
                if idx is not None:
                    state.cam_drag_idx = idx
            elif in_sat:
                if ctrl:
                    # Delete nearest point (propagates to all frames)
                    delete_nearest_sat_point(x, sat_y)
                elif shift:
                    # Start drag on nearest point in satellite panel
                    idx = _nearest_point_idx(state, x, sat_y)
                    if idx is not None:
                        state.drag_idx = idx
                else:
                    # Add new point
                    lat, lon = pixel_to_latlon(
                        x, sat_y,
                        state.center_lat, state.center_lon,
                        state.zoom, state.width, state.sat_h,
                    )
                    state.points.append((lat, lon))
                    uv = (
                        _project_to_camera_clamped(
                            lat, lon, state.entry, state.cam_w_orig, state.cam_h_orig
                        )
                        if state.entry else None
                    )
                    state.points_pixel.append(uv)
                    state.dirty = True

        elif event == cv2.EVENT_RBUTTONDOWN and in_sat:
            # On macOS, Ctrl+Left-click often arrives as right-click.
            delete_nearest_sat_point(x, sat_y)

        elif event == cv2.EVENT_MOUSEMOVE:
            if state.drag_idx is not None and in_sat:
                lat, lon = pixel_to_latlon(
                    x, sat_y,
                    state.center_lat, state.center_lon,
                    state.zoom, state.width, state.sat_h,
                )
                state.points[state.drag_idx] = (lat, lon)
                # Recompute projection for the moved point
                uv = (
                    _project_to_camera_clamped(
                        lat, lon, state.entry, state.cam_w_orig, state.cam_h_orig
                    )
                    if state.entry else None
                )
                if state.drag_idx < len(state.points_pixel):
                    state.points_pixel[state.drag_idx] = uv
                state.dirty = True
            elif state.cam_drag_idx is not None:
                # Convert panel coords to original image coords
                if state.cam_w_orig and state.cam_h_orig:
                    cam_y_local = max(0, min(cam_y, state.cam_h - 1))
                    cam_x_local = max(0, min(x, state.width - 1))
                    u_orig = int(cam_x_local * state.cam_w_orig / state.width)
                    v_orig = int(cam_y_local * state.cam_h_orig / state.cam_h)
                    while len(state.points_pixel) < len(state.points):
                        state.points_pixel.append(None)
                    state.points_pixel[state.cam_drag_idx] = _clamp_uv_to_image(
                        (u_orig, v_orig), state.cam_w_orig, state.cam_h_orig
                    )
                    state.dirty = True

        elif event == cv2.EVENT_LBUTTONUP:
            if state.drag_idx is not None:
                state.drag_idx = None
            if state.cam_drag_idx is not None:
                state.cam_drag_idx = None

    return on_mouse


# ---------------------------------------------------------------------------
# Main annotation loop
# ---------------------------------------------------------------------------

def annotate_session(
    gt_path: Path,
    samples_root: Path,
    width: int,
    map_height: int,
    zoom: int,
    window_on_terminal_monitor: bool,
) -> bool:
    # Keep tile cache scoped to one scene/folder session.
    _tile_cache.clear()

    gt_data = load_gt_data(gt_path)
    n = len(gt_data)
    if n == 0:
        print(f"[warn] empty gt file: {gt_path}")
        return False

    scene_label = "/".join(gt_path.parts[-4:-1])  # date/scene/camera
    win_name = f"Annotate Planes — {scene_label}"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win_name, width, width)  # initial; will adjust per frame
    if window_on_terminal_monitor:
        move_window_to_terminal_monitor(win_name)

    state = AnnotatorState()
    state.width = width
    state.sat_h = map_height
    state.zoom = zoom

    idx = 0
    redraw = True
    should_exit = False

    # Load existing points for first entry
    def load_points(i: int) -> List[Tuple[float, float]]:
        raw = gt_data[i].get("planes_latlon", [])
        return [(p[0], p[1]) for p in raw]

    def load_points_pixel(i: int) -> List[Optional[Tuple[int, int]]]:
        raw = gt_data[i].get("planes_pixel", [])
        n_pts = len(gt_data[i].get("planes_latlon", []))
        result: List[Optional[Tuple[int, int]]] = []
        for j in range(n_pts):
            if j < len(raw) and raw[j] is not None:
                result.append((int(raw[j][0]), int(raw[j][1])))
            else:
                result.append(None)
        return result

    state.points = load_points(idx)
    state.points_pixel = load_points_pixel(idx)

    cv2.setMouseCallback(win_name, make_mouse_callback(state))

    try:
        while True:
            entry = gt_data[idx]
            state.entry = entry
            lat0, lon0 = entry["pose"][0], entry["pose"][1]
            state.center_lat = lat0
            state.center_lon = lon0

            if redraw or state.dirty:
                # Compute cam_h from actual image for coordinate mapping
                # Reset to safe defaults first so values never stay stale
                # across frames when an image is missing/read-failed.
                state.cam_h = int(width * 9 / 16)
                state.cam_w_orig = width
                state.cam_h_orig = state.cam_h
                img_path = samples_root / entry["images"]
                if img_path.exists():
                    tmp = cv2.imread(str(img_path))
                    if tmp is not None:
                        h_orig, w_orig = tmp.shape[:2]
                        state.cam_h = int(h_orig * width / w_orig)
                        state.cam_w_orig = w_orig
                        state.cam_h_orig = h_orig

                state.points_pixel, normalized_changed = _normalize_points_pixel(
                    state.points,
                    state.points_pixel,
                    state.cam_w_orig,
                    state.cam_h_orig,
                )
                if normalized_changed:
                    state.dirty = True

                frame = render_frame(
                    entry=entry,
                    points=state.points,
                    samples_root=samples_root,
                    width=width,
                    map_height=map_height,
                    zoom=state.zoom,
                    drag_idx=state.drag_idx,
                    total_entries=n,
                    global_idx=idx,
                    scene_label=scene_label,
                    points_pixel=state.points_pixel,
                    cam_drag_idx=state.cam_drag_idx,
                )
                cv2.resizeWindow(win_name, width, frame.shape[0])
                cv2.imshow(win_name, frame)

                if state.dirty:
                    save_points(gt_data, idx, state.points, gt_path,
                                deleted=state.deleted, points_pixel=state.points_pixel)
                    state.deleted.clear()
                    state.dirty = False

                redraw = False

            key = cv2.waitKeyEx(30)

            if _key_matches(key, KEY_NEXT):  # n or Right-arrow
                save_points(gt_data, idx, state.points, gt_path, points_pixel=state.points_pixel)
                if idx < n - 1:
                    next_idx = idx + 1
                    next_entry = gt_data[next_idx]
                    next_lat0, next_lon0 = next_entry["pose"][0], next_entry["pose"][1]
                    existing = load_points(next_idx)
                    if existing:
                        # Next frame already has annotations; respect them.
                        state.points = existing
                        state.points_pixel = load_points_pixel(next_idx)
                    else:
                        # Carry current points forward to speed up labeling.
                        old_points = state.points
                        state.points = _filter_points_in_sat_view(
                            points=old_points,
                            center_lat=next_lat0,
                            center_lon=next_lon0,
                            zoom=state.zoom,
                            width=width,
                            sat_h=map_height,
                        )
                        # Reset pixel coords for new frame (will be recomputed via projection)
                        kept_set = set((p[0], p[1]) for p in state.points)
                        state.points_pixel = [
                            None for p in old_points
                            if (p[0], p[1]) in kept_set
                        ]
                        save_points(gt_data, next_idx, state.points, gt_path,
                                    points_pixel=state.points_pixel)
                    idx = next_idx
                    state.drag_idx = None
                    state.cam_drag_idx = None
                    state.dirty = False
                    redraw = True

            elif _key_matches(key, KEY_PREV):  # p or Left-arrow
                save_points(gt_data, idx, state.points, gt_path, points_pixel=state.points_pixel)
                if idx > 0:
                    idx -= 1
                    state.points = load_points(idx)
                    state.points_pixel = load_points_pixel(idx)
                    state.drag_idx = None
                    state.cam_drag_idx = None
                    state.dirty = False
                    redraw = True

            elif _key_matches(key, KEY_ZOOM_OUT):  # - : zoom out (see wider area)
                if state.zoom > ZOOM_MIN:
                    state.zoom -= 1
                    redraw = True

            elif _key_matches(key, KEY_ZOOM_IN):  # +/= : zoom in
                if state.zoom < ZOOM_MAX:
                    state.zoom += 1
                    redraw = True

            elif _key_matches(key, KEY_QUIT):  # q or Esc
                save_points(gt_data, idx, state.points, gt_path, points_pixel=state.points_pixel)
                should_exit = True
                break

            # Redraw whenever drag is active (smooth drag)
            if state.drag_idx is not None or state.cam_drag_idx is not None:
                redraw = True
    finally:
        cv2.destroyWindow(win_name)
        _tile_cache.clear()

    plane_path = get_plane_path(gt_path)
    annotated = sum(1 for e in gt_data if "planes_latlon" in e)
    print(f"  saved → {plane_path}  ({annotated}/{n} entries annotated)")
    return should_exit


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
        "--window-on-terminal-monitor",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Try to open the annotation window on the same monitor as the current "
            "terminal (default: enabled)."
        ),
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    samples_root = Path(args.samples_root).resolve()
    scaled_width = max(1, int(round(args.width * DISPLAY_SCALE)))
    scaled_map_height = max(1, int(round(args.map_height * DISPLAY_SCALE)))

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

    for gt_path in gt_jsons:
        scene_label = "/".join(gt_path.parts[-4:-1])  # date/scene/camera
        print(f"\n[{scene_label}]")
        try:
            should_exit = annotate_session(
                gt_path=gt_path,
                samples_root=samples_root,
                width=scaled_width,
                map_height=scaled_map_height,
                zoom=args.zoom,
                window_on_terminal_monitor=args.window_on_terminal_monitor,
            )
            if should_exit:
                break
        except KeyboardInterrupt:
            print("\n[Interrupted]")
            break

    print("\nDone.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
