#!/usr/bin/env python3
"""Visualize ego pose on satellite map combined with camera images.

Normal mode:
  - Top: camera image (resized to output width)
  - Bottom: satellite map with red dot at vehicle GPS position

Pano mode:
  - Anchor timeline: tele camera timestamps
  - Top center panel: nearest tele frame
  - Bottom row: nearest left frame | satellite with ego marker | nearest right frame
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import signal
import sys
from pathlib import Path
from typing import List, Sequence, TypeVar

from PIL import Image, ImageDraw, ImageFont
from staticmap import StaticMap
from tqdm import tqdm

ESRI_SATELLITE_URL = (
    "https://server.arcgisonline.com/ArcGIS/rest/services/"
    "World_Imagery/MapServer/tile/{z}/{y}/{x}"
)
TILE_SIZE = 256
EARTH_R = 6_371_000.0
EGO_RADIUS = 7
EGO_HEADING_LENGTH_M = 8.0
COLOR_EGO = (220, 0, 0)
COLOR_EGO_OUTLINE = (240, 240, 240)
CAMERA_DIR_NAMES = {
    "front",
    "tele",
    "front_left",
    "left",
    "rear_left",
    "front_right",
    "right",
    "rear_right",
}
CameraRow = tuple[int, dict, str]  # (timestamp_ns, entry, image_rel)
T = TypeVar("T")
STOP_REQUESTED = False


def _handle_sigint(_signum: int, _frame: object) -> None:
    global STOP_REQUESTED
    STOP_REQUESTED = True


def _stop_requested() -> bool:
    return STOP_REQUESTED


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Visualize ego pose on satellite map combined with camera images."
    )
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        "--gt-json",
        help="Path to a single gt_meta.json file.",
    )
    group.add_argument(
        "--gt-root",
        help="Root directory; recursively finds all gt_meta.json files under it.",
    )
    parser.add_argument(
        "--samples-root",
        default="data/icn/samples",
        help="Root directory of sample images (default: data/icn/samples).",
    )
    parser.add_argument(
        "--output-dir",
        required=True,
        help="Output root directory. Mirrors the samples folder structure.",
    )
    parser.add_argument(
        "--mode",
        type=str.lower,
        choices=("normal", "pano"),
        default="normal",
        help="Visualization mode: normal (top+map) or pano (top:tele, bottom:left|sat|right).",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=960,
        help="Output image width in pixels (default: 960).",
    )
    parser.add_argument(
        "--map-height",
        type=int,
        default=480,
        help="Satellite map height in pixels (default: 480).",
    )
    parser.add_argument(
        "--zoom",
        type=int,
        default=18,
        help="Satellite map zoom level (default: 18).",
    )
    parser.add_argument(
        "--every-n",
        type=int,
        default=1,
        help="Process every Nth entry per file for sampling (default: 1 = all).",
    )
    parser.add_argument(
        "--max-count",
        type=int,
        default=0,
        help="Max entries per gt_meta.json (0 = unlimited, default: 0).",
    )
    return parser.parse_args()


def discover_gt_jsons(root: Path) -> List[Path]:
    return sorted(root.rglob("gt_meta.json"))


def _parse_entries(gt_path: Path) -> list[dict]:
    with gt_path.open(encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, list):
        raise ValueError(f"Expected list in {gt_path}, got {type(data).__name__}")
    return data


def _sample_sequence(items: Sequence[T], every_n: int, max_count: int) -> list[T]:
    sampled = list(items[::every_n]) if every_n > 1 else list(items)
    if max_count > 0:
        sampled = sampled[:max_count]
    return sampled


def _extract_timestamp_ns(image_rel: str) -> int | None:
    try:
        return int(Path(image_rel).stem)
    except ValueError:
        return None


def _infer_scene_dir(gt_path: Path) -> Path:
    # Canonical shape: .../{date}/{scene}/{camera}/gt_meta.json
    if gt_path.parent.name in CAMERA_DIR_NAMES:
        return gt_path.parent.parent
    return gt_path.parent


def _discover_scene_dirs(gt_jsons: Sequence[Path]) -> list[Path]:
    scene_dirs: dict[Path, None] = {}
    for gt_path in gt_jsons:
        scene_dirs[_infer_scene_dir(gt_path)] = None
    return sorted(scene_dirs)


def _scene_label(scene_dir: Path) -> str:
    if scene_dir.parent == scene_dir:
        return str(scene_dir)
    return f"{scene_dir.parent.name}/{scene_dir.name}"


def _load_camera_rows(scene_dir: Path, camera: str) -> list[CameraRow]:
    gt_path = scene_dir / camera / "gt_meta.json"
    if not gt_path.exists():
        return []

    rows: list[CameraRow] = []
    for entry in _parse_entries(gt_path):
        image_rel = entry.get("images")
        if not isinstance(image_rel, str):
            continue
        ts_ns = _extract_timestamp_ns(image_rel)
        if ts_ns is None:
            continue
        rows.append((ts_ns, entry, image_rel))
    rows.sort(key=lambda row: row[0])
    return rows


def _nearest_row(
    rows: Sequence[CameraRow], timestamps: Sequence[int], target_ts_ns: int
) -> CameraRow | None:
    if not rows:
        return None

    idx = bisect.bisect_left(timestamps, target_ts_ns)
    candidates: list[int] = []
    if idx < len(timestamps):
        candidates.append(idx)
    if idx > 0:
        candidates.append(idx - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda i: abs(timestamps[i] - target_ts_ns))
    return rows[best]


def _open_rgb(path: Path) -> Image.Image | None:
    try:
        with Image.open(path) as img:
            return img.convert("RGB")
    except Exception:
        return None


def _resize_to_width(img: Image.Image, target_width: int) -> Image.Image:
    new_h = max(1, int(round(img.height * target_width / img.width)))
    return img.resize((target_width, new_h), Image.LANCZOS)


def _resize_to_panel(img: Image.Image, panel_w: int, panel_h: int) -> Image.Image:
    # Keep aspect ratio, then center-crop to remove any letterboxing.
    scale = max(panel_w / img.width, panel_h / img.height)
    new_w = max(1, int(round(img.width * scale)))
    new_h = max(1, int(round(img.height * scale)))
    resized = img.resize((new_w, new_h), Image.LANCZOS)
    left = max(0, (new_w - panel_w) // 2)
    top = max(0, (new_h - panel_h) // 2)
    return resized.crop((left, top, left + panel_w, top + panel_h))


def _draw_corner_label(panel: Image.Image, text: str) -> None:
    draw = ImageDraw.Draw(panel)
    font = ImageFont.load_default()
    bbox = draw.textbbox((0, 0), text, font=font)
    tw = bbox[2] - bbox[0]
    th = bbox[3] - bbox[1]
    pad = 6
    draw.rectangle((0, 0, tw + pad * 2, th + pad * 2), fill=(0, 0, 0), outline=(255, 255, 255))
    draw.text((pad, pad), text, fill=(255, 255, 255), font=font)


def _create_missing_panel(panel_w: int, panel_h: int, camera_name: str) -> Image.Image:
    panel = Image.new("RGB", (panel_w, panel_h), (0, 0, 0))
    draw = ImageDraw.Draw(panel)
    font = ImageFont.load_default()
    text = f"MISSING: {camera_name}"
    bbox = draw.textbbox((0, 0), text, font=font)
    tw = bbox[2] - bbox[0]
    th = bbox[3] - bbox[1]
    draw.text(
        ((panel_w - tw) // 2, (panel_h - th) // 2),
        text,
        fill=(255, 255, 255),
        font=font,
    )
    return panel


def _build_camera_panel(
    image: Image.Image | None, camera_name: str, panel_w: int, panel_h: int
) -> Image.Image:
    if image is None:
        panel = _create_missing_panel(panel_w, panel_h, camera_name)
    else:
        panel = _resize_to_panel(image, panel_w, panel_h)
    _draw_corner_label(panel, camera_name)
    return panel


def _extract_date_scene(image_rel: str, fallback_scene_dir: Path) -> tuple[str, str]:
    parts = Path(image_rel).parts
    if len(parts) >= 2:
        return parts[0], parts[1]
    return fallback_scene_dir.parent.name, fallback_scene_dir.name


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


def latlon_to_pixel(
    lat: float,
    lon: float,
    center_lat: float,
    center_lon: float,
    zoom: int,
    width: int,
    height: int,
) -> tuple[int, int]:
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
) -> tuple[float, float]:
    lat = lat0 + math.degrees(north_m / EARTH_R)
    cos_lat0 = math.cos(math.radians(lat0))
    if abs(cos_lat0) < 1e-9:
        lon = lon0
    else:
        lon = lon0 + math.degrees(east_m / (EARTH_R * cos_lat0))
    return lat, lon


def _vehicle_forward_latlon(entry: dict, distance_m: float) -> tuple[float, float] | None:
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


def create_satellite_image(
    entry: dict,
    width: int,
    height: int,
    zoom: int,
) -> Image.Image:
    """Render a satellite map tile centered on ego pose with heading marker."""
    pose = entry.get("pose")
    if not isinstance(pose, list) or len(pose) < 6:
        raise ValueError("invalid pose: expected [lat, lon, alt, roll, pitch, yaw]")

    lat, lon = float(pose[0]), float(pose[1])
    m = StaticMap(width, height, url_template=ESRI_SATELLITE_URL)
    sat_img = m.render(zoom=zoom, center=[lon, lat]).convert("RGB")

    ego_px = latlon_to_pixel(lat, lon, lat, lon, zoom, width, height)
    head_latlon = _vehicle_forward_latlon(entry, EGO_HEADING_LENGTH_M)
    draw = ImageDraw.Draw(sat_img)
    if head_latlon is not None:
        head_px = latlon_to_pixel(
            head_latlon[0], head_latlon[1], lat, lon, zoom, width, height
        )
        draw.line((ego_px, head_px), fill=COLOR_EGO_OUTLINE, width=5)
        draw.line((ego_px, head_px), fill=COLOR_EGO, width=3)

    draw.ellipse(
        (
            ego_px[0] - (EGO_RADIUS + 2),
            ego_px[1] - (EGO_RADIUS + 2),
            ego_px[0] + (EGO_RADIUS + 2),
            ego_px[1] + (EGO_RADIUS + 2),
        ),
        fill=COLOR_EGO_OUTLINE,
    )
    draw.ellipse(
        (
            ego_px[0] - EGO_RADIUS,
            ego_px[1] - EGO_RADIUS,
            ego_px[0] + EGO_RADIUS,
            ego_px[1] + EGO_RADIUS,
        ),
        fill=COLOR_EGO,
    )
    return sat_img


def _compose_center_panel(
    ego_entry: dict,
    panel_w: int,
    panel_h: int,
    zoom: int,
) -> Image.Image:
    try:
        center = create_satellite_image(ego_entry, panel_w, panel_h, zoom)
    except Exception:
        center = _create_missing_panel(panel_w, panel_h, "ego/map")
    _draw_corner_label(center, "sat")
    return center


def _create_pano_image(
    ego_entry: dict,
    tele_img: Image.Image | None,
    left_img: Image.Image | None,
    right_img: Image.Image | None,
    panel_w: int,
    panel_h: int,
    zoom: int,
) -> Image.Image:
    left_panel = _build_camera_panel(left_img, "left", panel_w, panel_h)
    right_panel = _build_camera_panel(right_img, "right", panel_w, panel_h)
    tele_panel = _build_camera_panel(tele_img, "tele", panel_w, panel_h)
    center_panel = _compose_center_panel(
        ego_entry=ego_entry,
        panel_w=panel_w,
        panel_h=panel_h,
        zoom=zoom,
    )

    combined = Image.new("RGB", (panel_w * 3, panel_h * 2), (0, 0, 0))
    combined.paste(tele_panel, (panel_w, 0))
    combined.paste(left_panel, (0, panel_h))
    combined.paste(center_panel, (panel_w, panel_h))
    combined.paste(right_panel, (panel_w * 2, panel_h))
    return combined


def _load_row_image(
    samples_root: Path,
    row: CameraRow | None,
    camera_name: str,
    anchor_ts_ns: int,
) -> Image.Image | None:
    if row is None:
        return None

    image_path = samples_root / row[2]
    if not image_path.exists():
        tqdm.write(
            f"  [warn] {camera_name} image not found (tele={anchor_ts_ns}): {image_path}"
        )
        return None

    image = _open_rgb(image_path)
    if image is None:
        tqdm.write(
            f"  [warn] {camera_name} image load failed (tele={anchor_ts_ns}): {image_path}"
        )
    return image


def _save_jpeg(image: Image.Image, out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    image.save(str(out_path), "JPEG", quality=90)


def _process_normal_gt_json(
    gt_path: Path,
    samples_root: Path,
    output_dir: Path,
    width: int,
    map_height: int,
    zoom: int,
    every_n: int,
    max_count: int,
) -> tuple[int, int, bool]:
    entries = _sample_sequence(_parse_entries(gt_path), every_n, max_count)
    scene_label = "/".join(gt_path.parts[-3:-1]) if len(gt_path.parts) >= 3 else str(gt_path)
    print(f"\n[{scene_label}]  {len(entries)} entries")

    saved = 0
    errors = 0
    interrupted = False

    with tqdm(total=len(entries), desc="  generating", unit="img", leave=True) as pbar:
        for entry in entries:
            if _stop_requested():
                interrupted = True
                break

            image_rel = entry.get("images")
            if not isinstance(image_rel, str):
                tqdm.write("  [warn] invalid entry: missing 'images' string")
                errors += 1
                pbar.update(1)
                continue

            image_path = samples_root / image_rel
            if not image_path.exists():
                tqdm.write(f"  [warn] image not found: {image_path}")
                errors += 1
                pbar.update(1)
                continue

            try:
                cam_img = _open_rgb(image_path)
                if cam_img is None:
                    raise ValueError(f"failed to open image: {image_path}")
                cam_resized = _resize_to_width(cam_img, width)

                sat_img = create_satellite_image(entry, width, map_height, zoom)

                combined = Image.new("RGB", (width, cam_resized.height + map_height))
                combined.paste(cam_resized, (0, 0))
                combined.paste(sat_img, (0, cam_resized.height))

                out_path = output_dir / image_rel
                _save_jpeg(combined, out_path)
                saved += 1
            except KeyboardInterrupt:
                interrupted = True
                pbar.update(1)
                break
            except Exception as e:
                if _stop_requested():
                    interrupted = True
                    pbar.update(1)
                    break
                tqdm.write(f"  [error] {image_rel}: {e}")
                errors += 1

            pbar.update(1)

    return saved, errors, interrupted


def _process_pano_scene(
    scene_dir: Path,
    samples_root: Path,
    output_dir: Path,
    panel_width: int,
    map_height: int,
    zoom: int,
    every_n: int,
    max_count: int,
) -> tuple[int, int, bool]:
    tele_rows_all = _load_camera_rows(scene_dir, "tele")
    left_rows = _load_camera_rows(scene_dir, "left")
    right_rows = _load_camera_rows(scene_dir, "right")

    if not tele_rows_all:
        print(f"\n[{_scene_label(scene_dir)}]  0 entries")
        tqdm.write(f"  [warn] tele gt missing or empty: {scene_dir / 'tele' / 'gt_meta.json'}")
        return 0, 1, False

    tele_rows_anchor = _sample_sequence(tele_rows_all, every_n, max_count)
    tele_timestamps = [row[0] for row in tele_rows_all]
    left_timestamps = [row[0] for row in left_rows]
    right_timestamps = [row[0] for row in right_rows]

    print(f"\n[{_scene_label(scene_dir)}]  {len(tele_rows_anchor)} entries (tele anchor)")
    if not left_rows:
        tqdm.write(f"  [warn] left gt missing or empty: {scene_dir / 'left' / 'gt_meta.json'}")
    if not right_rows:
        tqdm.write(f"  [warn] right gt missing or empty: {scene_dir / 'right' / 'gt_meta.json'}")

    saved = 0
    errors = 0
    interrupted = False

    with tqdm(total=len(tele_rows_anchor), desc="  generating", unit="img", leave=True) as pbar:
        for tele_row in tele_rows_anchor:
            if _stop_requested():
                interrupted = True
                break

            tele_ts_ns = tele_row[0]
            tele_image_rel = tele_row[2]
            try:
                ego_row = _nearest_row(tele_rows_all, tele_timestamps, tele_ts_ns)
                if ego_row is None:
                    raise ValueError("no ego row matched from tele timeline")
                left_row = _nearest_row(left_rows, left_timestamps, tele_ts_ns)
                right_row = _nearest_row(right_rows, right_timestamps, tele_ts_ns)

                tele_img = _load_row_image(samples_root, tele_row, "tele", tele_ts_ns)
                left_img = _load_row_image(samples_root, left_row, "left", tele_ts_ns)
                right_img = _load_row_image(samples_root, right_row, "right", tele_ts_ns)

                pano_img = _create_pano_image(
                    ego_entry=ego_row[1],
                    tele_img=tele_img,
                    left_img=left_img,
                    right_img=right_img,
                    panel_w=panel_width,
                    panel_h=map_height,
                    zoom=zoom,
                )

                date, scene = _extract_date_scene(tele_image_rel, scene_dir)
                out_path = output_dir / date / scene / "pano" / f"{tele_ts_ns}.jpg"
                _save_jpeg(pano_img, out_path)
                saved += 1
            except KeyboardInterrupt:
                interrupted = True
                pbar.update(1)
                break
            except Exception as e:
                if _stop_requested():
                    interrupted = True
                    pbar.update(1)
                    break
                tqdm.write(f"  [error] tele={tele_ts_ns}: {e}")
                errors += 1

            pbar.update(1)

    return saved, errors, interrupted


def main() -> int:
    signal.signal(signal.SIGINT, _handle_sigint)
    args = parse_args()

    if args.every_n < 1:
        print("[ERROR] --every-n must be >= 1", file=sys.stderr)
        return 2

    samples_root = Path(args.samples_root).resolve()
    output_dir = Path(args.output_dir).resolve()

    # Collect gt_meta.json files
    if args.gt_json:
        gt_jsons = [Path(args.gt_json).resolve()]
    else:
        gt_root = Path(args.gt_root).resolve()
        if not gt_root.exists():
            print(f"[ERROR] --gt-root does not exist: {gt_root}", file=sys.stderr)
            return 2
        gt_jsons = discover_gt_jsons(gt_root)
        if not gt_jsons:
            print(f"No gt_meta.json files found under: {gt_root}")
            return 0
        print(f"Found {len(gt_jsons)} gt_meta.json files under {gt_root}")

    # Validate single-file mode
    if args.gt_json and not gt_jsons[0].exists():
        print(f"[ERROR] gt_meta.json not found: {gt_jsons[0]}", file=sys.stderr)
        return 2

    output_dir.mkdir(parents=True, exist_ok=True)

    total_saved = 0
    total_errors = 0
    interrupted = False

    mode = args.mode.lower()
    if mode == "normal":
        work_items: Sequence[Path] = gt_jsons
    else:
        work_items = _discover_scene_dirs(gt_jsons)
        print(f"Processing {len(work_items)} scene(s) in pano mode.")

    for work_item in work_items:
        if _stop_requested():
            interrupted = True
            break

        try:
            if mode == "normal":
                saved, errors, interrupted = _process_normal_gt_json(
                    gt_path=work_item,
                    samples_root=samples_root,
                    output_dir=output_dir,
                    width=args.width,
                    map_height=args.map_height,
                    zoom=args.zoom,
                    every_n=args.every_n,
                    max_count=args.max_count,
                )
            else:
                saved, errors, interrupted = _process_pano_scene(
                    scene_dir=work_item,
                    samples_root=samples_root,
                    output_dir=output_dir,
                    panel_width=args.width,
                    map_height=args.map_height,
                    zoom=args.zoom,
                    every_n=args.every_n,
                    max_count=args.max_count,
                )
        except KeyboardInterrupt:
            interrupted = True
            break
        except Exception as e:
            if _stop_requested():
                interrupted = True
                break
            print(f"[ERROR] {work_item}: {e}", file=sys.stderr)
            saved = 0
            errors = 1

        print(f"  saved={saved}, errors={errors}")
        total_saved += saved
        total_errors += errors
        if interrupted:
            break

    print(f"\n=== {'Interrupted' if interrupted else 'Done'} ===")
    print(f"Mode={mode}")
    print(f"Total saved={total_saved}, errors={total_errors}")
    print(f"Output: {output_dir}")
    return 130 if interrupted else 0


if __name__ == "__main__":
    sys.exit(main())
