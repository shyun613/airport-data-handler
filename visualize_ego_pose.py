#!/usr/bin/env python3
"""Visualize ego pose on satellite map combined with camera images.

For each entry in gt_meta.json, creates a combined image:
  - Top: camera image (resized to output width)
  - Bottom: satellite map with red dot at vehicle GPS position
Saved as a single JPEG file.

Modes:
  --gt-json PATH   process a single gt_meta.json
  --gt-root DIR    recursively find all gt_meta.json files under DIR
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import List

from PIL import Image, ImageDraw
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
    lat, lon = float(entry["pose"][0]), float(entry["pose"][1])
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


def process_gt_json(
    gt_path: Path,
    samples_root: Path,
    output_dir: Path,
    width: int,
    map_height: int,
    zoom: int,
    every_n: int,
    max_count: int,
) -> tuple[int, int]:
    """Process one gt_meta.json. Returns (saved, errors)."""
    with gt_path.open(encoding="utf-8") as f:
        entries = json.load(f)

    if every_n > 1:
        entries = entries[::every_n]
    if max_count > 0:
        entries = entries[:max_count]

    saved = 0
    errors = 0

    for entry in entries:
        img_rel = entry["images"]
        img_path = samples_root / img_rel

        if not img_path.exists():
            tqdm.write(f"  [warn] image not found: {img_path}")
            errors += 1
            continue

        try:
            cam_img = Image.open(img_path).convert("RGB")
            cam_w, cam_h = cam_img.size
            new_h = int(cam_h * width / cam_w)
            cam_resized = cam_img.resize((width, new_h), Image.LANCZOS)

            sat_img = create_satellite_image(entry, width, map_height, zoom)

            combined = Image.new("RGB", (width, new_h + map_height))
            combined.paste(cam_resized, (0, 0))
            combined.paste(sat_img, (0, new_h))

            out_path = output_dir / img_rel
            out_path.parent.mkdir(parents=True, exist_ok=True)
            combined.save(str(out_path), "JPEG", quality=90)
            saved += 1

        except KeyboardInterrupt:
            raise
        except Exception as e:
            tqdm.write(f"  [error] {img_rel}: {e}")
            errors += 1

    return saved, errors


def main() -> int:
    args = parse_args()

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

    for gt_path in gt_jsons:
        # Count entries for progress bar
        with gt_path.open(encoding="utf-8") as f:
            all_entries = json.load(f)
        n = len(all_entries[:: args.every_n] if args.every_n > 1 else all_entries)
        if args.max_count > 0:
            n = min(n, args.max_count)

        scene_label = "/".join(gt_path.parts[-3:-1])  # e.g. 251126/_20251126_...
        print(f"\n[{scene_label}]  {n} entries")

        with tqdm(total=n, desc="  generating", unit="img", leave=True) as pbar:
            # Wrap process_gt_json to update tqdm per entry
            with gt_path.open(encoding="utf-8") as f:
                entries = json.load(f)
            if args.every_n > 1:
                entries = entries[:: args.every_n]
            if args.max_count > 0:
                entries = entries[: args.max_count]

            saved = 0
            errors = 0
            for entry in entries:
                img_rel = entry["images"]
                img_path = samples_root / img_rel

                if not img_path.exists():
                    tqdm.write(f"  [warn] image not found: {img_path}")
                    errors += 1
                    pbar.update(1)
                    continue

                try:
                    cam_img = Image.open(img_path).convert("RGB")
                    cam_w, cam_h = cam_img.size
                    new_h = int(cam_h * args.width / cam_w)
                    cam_resized = cam_img.resize((args.width, new_h), Image.LANCZOS)

                    sat_img = create_satellite_image(
                        entry, args.width, args.map_height, args.zoom
                    )

                    combined = Image.new("RGB", (args.width, new_h + args.map_height))
                    combined.paste(cam_resized, (0, 0))
                    combined.paste(sat_img, (0, new_h))

                    out_path = output_dir / img_rel
                    out_path.parent.mkdir(parents=True, exist_ok=True)
                    combined.save(str(out_path), "JPEG", quality=90)
                    saved += 1
                except KeyboardInterrupt:
                    interrupted = True
                    pbar.update(1)
                    break
                except Exception as e:
                    tqdm.write(f"  [error] {img_rel}: {e}")
                    errors += 1
                pbar.update(1)

        print(f"  saved={saved}, errors={errors}")
        total_saved += saved
        total_errors += errors
        if interrupted:
            break

    print(f"\n=== {'Interrupted' if interrupted else 'Done'} ===")
    print(f"Total saved={total_saved}, errors={total_errors}")
    print(f"Output: {output_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
