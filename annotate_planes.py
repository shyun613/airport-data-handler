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

    Uses the ENU → vehicle (yaw rotation) → L2C transform chain.
    Yaw convention: degrees, CCW-positive from East (nav_fusion convention).
    Returns pixel (u, v) or None if point is behind the camera.
    """
    pose = entry["pose"]
    lat0, lon0 = pose[0], pose[1]
    roll_deg, pitch_deg, yaw_deg = pose[3], pose[4], pose[5]  # degrees
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    print(f"  [pose] roll={roll_deg:.2f}°  pitch={pitch_deg:.2f}°  yaw={yaw_deg:.2f}°")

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
    cam_pt_inv = np.linalg.inv(L2C) @ veh_pt  # test: what if it's actually C2L?

    print(f"  [proj] latlon=({lat:.6f}, {lon:.6f})")
    print(f"         enu={enu[:3]}")
    print(f"         veh={veh_pt[:3]}")
    print(f"         cam(L2C)={cam_pt[:3]}")
    print(f"         cam(inv)={cam_pt_inv[:3]}")
    print(f"         L2C rotation:\n{L2C[:3, :3]}")
    print(f"         L2C translation: {L2C[:3, 3]}")

    if cam_pt[2] <= 0.0:
        print(f"  [proj] BEHIND CAMERA with L2C (cam_z={cam_pt[2]:.3f})")
        if cam_pt_inv[2] > 0.0:
            K = np.array(entry["intrinsics"][0])
            u_inv = K[0, 0] * cam_pt_inv[0] / cam_pt_inv[2] + K[0, 2]
            v_inv = K[1, 1] * cam_pt_inv[1] / cam_pt_inv[2] + K[1, 2]
            print(f"  [proj] BUT inv(L2C) gives pixel=({int(round(u_inv))}, {int(round(v_inv))})")
        return None  # behind camera

    K = np.array(entry["intrinsics"][0])  # 3×3
    u = K[0, 0] * cam_pt[0] / cam_pt[2] + K[0, 2]
    v = K[1, 1] * cam_pt[1] / cam_pt[2] + K[1, 2]
    print(f"  [proj] → pixel=({int(round(u))}, {int(round(v))})")
    return int(round(u)), int(round(v))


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
        kept = [
            p for p in entry["planes_latlon"]
            if not any(abs(p[0] - d[0]) < tol and abs(p[1] - d[1]) < tol for d in deleted)
        ]
        if kept:
            entry["planes_latlon"] = kept
        else:
            del entry["planes_latlon"]


def save_points(
    gt_data: List[dict],
    idx: int,
    points: List[Tuple[float, float]],
    gt_path: Path,
    deleted: Optional[List[Tuple[float, float]]] = None,
) -> None:
    """Persist current entry's planes_latlon to gt_meta_plane.json immediately."""
    if deleted:
        _remove_points_globally(gt_data, deleted)
    if points:
        gt_data[idx]["planes_latlon"] = [[lat, lon] for lat, lon in points]
    elif "planes_latlon" in gt_data[idx]:
        del gt_data[idx]["planes_latlon"]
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
            uv = project_to_camera(plat, plon, entry)
            if uv is not None:
                # Scale from original image coords to resized panel coords
                u_scaled = int(uv[0] * width / cam_w_orig)
                v_scaled = int(uv[1] * cam_h / cam_h_orig)
                if 0 <= u_scaled < width and 0 <= v_scaled < cam_h:
                    color = COLOR_DRAG if i == drag_idx else COLOR_POINT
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
        f"click=add  shift+click=drag  ctrl+click=del"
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
        self.drag_idx: Optional[int] = None
        self.cam_h: int = 0          # camera panel height (pixels, after resize)
        self.sat_h: int = 0          # satellite panel height
        self.width: int = 0
        self.zoom: int = 18
        self.center_lat: float = 0.0
        self.center_lon: float = 0.0
        self.dirty: bool = False     # points changed since last save
        self.deleted: List[Tuple[float, float]] = []  # globally deleted points
        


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
    def on_mouse(event, x, y, flags, _param):
        # Convert window y to satellite-panel-local y
        sat_top = STATUS_HEIGHT + state.cam_h
        sat_y = y - sat_top
        in_sat = 0 <= sat_y < state.sat_h

        shift = bool(flags & cv2.EVENT_FLAG_SHIFTKEY)
        ctrl = bool(flags & cv2.EVENT_FLAG_CTRLKEY)

        if event == cv2.EVENT_LBUTTONDOWN and in_sat:
            if ctrl:
                # Delete nearest point (propagates to all frames)
                idx = _nearest_point_idx(state, x, sat_y)
                if idx is not None:
                    removed = state.points.pop(idx)
                    state.deleted.append(removed)
                    state.dirty = True
            elif shift:
                # Start drag on nearest point
                idx = _nearest_point_idx(state, x, sat_y)
                if idx is not None:
                    state.drag_idx = idx
            else:
                # Add new point immediately on click.
                lat, lon = pixel_to_latlon(
                    x, sat_y,
                    state.center_lat, state.center_lon,
                    state.zoom, state.width, state.sat_h,
                )
                state.points.append((lat, lon))
                state.dirty = True

        elif event == cv2.EVENT_MOUSEMOVE and state.drag_idx is not None and in_sat:
            lat, lon = pixel_to_latlon(
                x, sat_y,
                state.center_lat, state.center_lon,
                state.zoom, state.width, state.sat_h,
            )
            state.points[state.drag_idx] = (lat, lon)
            state.dirty = True

        elif event == cv2.EVENT_LBUTTONUP and state.drag_idx is not None:
            state.drag_idx = None
            # dirty flag already set during move; save will happen on next render tick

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

    state.points = load_points(idx)

    cv2.setMouseCallback(win_name, make_mouse_callback(state))

    try:
        while True:
            entry = gt_data[idx]
            lat0, lon0 = entry["pose"][0], entry["pose"][1]
            state.center_lat = lat0
            state.center_lon = lon0

            if redraw or state.dirty:
                # Compute cam_h from actual image for coordinate mapping
                img_path = samples_root / entry["images"]
                if img_path.exists():
                    tmp = cv2.imread(str(img_path))
                    if tmp is not None:
                        h_orig, w_orig = tmp.shape[:2]
                        state.cam_h = int(h_orig * width / w_orig)
                # fallback if image missing
                if state.cam_h == 0:
                    state.cam_h = int(width * 9 / 16)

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
                )
                cv2.resizeWindow(win_name, width, frame.shape[0])
                cv2.imshow(win_name, frame)

                if state.dirty:
                    save_points(gt_data, idx, state.points, gt_path, deleted=state.deleted)
                    state.deleted.clear()
                    state.dirty = False

                redraw = False

            key = cv2.waitKeyEx(30)

            if _key_matches(key, KEY_NEXT):  # n or Right-arrow
                save_points(gt_data, idx, state.points, gt_path)
                if idx < n - 1:
                    next_idx = idx + 1
                    next_entry = gt_data[next_idx]
                    next_lat0, next_lon0 = next_entry["pose"][0], next_entry["pose"][1]
                    existing = load_points(next_idx)
                    if existing:
                        # Next frame already has annotations; respect them.
                        state.points = existing
                    else:
                        # Carry current points forward to speed up labeling.
                        state.points = _filter_points_in_sat_view(
                            points=state.points,
                            center_lat=next_lat0,
                            center_lon=next_lon0,
                            zoom=state.zoom,
                            width=width,
                            sat_h=map_height,
                        )
                        save_points(gt_data, next_idx, state.points, gt_path)
                    idx = next_idx
                    state.drag_idx = None
                    state.dirty = False
                    redraw = True

            elif _key_matches(key, KEY_PREV):  # p or Left-arrow
                save_points(gt_data, idx, state.points, gt_path)
                if idx > 0:
                    idx -= 1
                    state.points = load_points(idx)
                    state.drag_idx = None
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
                save_points(gt_data, idx, state.points, gt_path)
                should_exit = True
                break

            # Redraw whenever drag is active (smooth drag)
            if state.drag_idx is not None:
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
