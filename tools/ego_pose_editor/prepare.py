#!/usr/bin/env python3
"""Prepare a portable, offline ICN ego-pose annotation bundle."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import shutil

from PIL import Image


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
MAP_ZOOM = 19
NEW_SCENE = "_20260112_144739_gse_dcv"


def world_pixel(latitude, longitude, zoom=MAP_ZOOM):
    size = 256 * 2 ** zoom
    latitude = max(-85.0511287798066, min(85.0511287798066, latitude))
    return ((longitude + 180) / 360 * size,
            (1 - math.asinh(math.tan(math.radians(latitude))) / math.pi) / 2 * size)


def natural_key(path):
    return tuple((0, int(part)) if part.isdigit() else (1, part.casefold())
                 for part in re.split(r"(\d+)", path.stem)) + ((2, str(path)),)


def discover_images(folder):
    return sorted((path for path in folder.rglob("*")
                   if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
                   and not path.name.startswith(".")), key=natural_key)


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8") as handle:
        json.dump(value, handle, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        handle.write("\n")
    temporary.replace(path)


def scene_id(source, name):
    slug = re.sub(r"[^a-zA-Z0-9_-]", "_", name).strip("_")[:85]
    digest = hashlib.sha256(name.encode("utf-8")).hexdigest()[:10]
    return f"{source}_{slug}_{digest}"


def frame_times(images):
    """Subtract integer nanoseconds *before* conversion to floating-point seconds."""
    epoch = all(path.stem.isdigit() and len(path.stem) >= 18 for path in images)
    if epoch:
        timestamps = [int(path.stem) for path in images]
        return [(value - timestamps[0]) / 1_000_000_000 for value in timestamps], [str(value) for value in timestamps], "epoch_ns_filename"
    return [float(index) for index in range(len(images))], [None] * len(images), "user_confirmed_1s_nominal"


def prepare_scene(folder, source, name, output, image_mode, annotations=None):
    images = discover_images(folder)
    if not images:
        return None
    identifier = scene_id(source, name)
    times, timestamps, time_source = frame_times(images)
    frames, labels = [], []
    for path, time_s, timestamp in zip(images, times, timestamps):
        relative = path.relative_to(folder)
        # Include the subdirectory when a scene contains front_1/front_2 fragments.
        frame_id = relative.with_suffix("").as_posix()
        if image_mode == "copy":
            image = (Path("images") / identifier / relative).as_posix()
            destination = output / image
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, destination)
        else:
            image = str(path.resolve())
        original = annotations.get(path.name) if annotations is not None else None
        if annotations is not None and original is None:
            raise ValueError(f"No existing annotation for {path}")
        pose = original.get("pose") if original else None
        pose_source = original.get("pose_source") if original else None
        pose_status = original.get("pose_status") if original else None
        label_source = "nav_fusion" if source == "260112" and pose is not None else pose_source
        frame = {"id": frame_id, "image": image, "time_s": time_s,
                 "timestamp_ns": timestamp, "time_source": time_source,
                 "original_pose": pose, "original_pose_source": pose_source,
                 "original_pose_status": pose_status}
        frames.append(frame)
        labels.append({"id": frame_id, "images": image, "time_s": time_s,
                       "timestamp_ns": timestamp, "pose": pose,
                       "pose_source": label_source, "manual_keyframe": False,
                       "scene_use": False, "scene_use_keyframe": False,
                       "original_pose_status": pose_status})
    frames_file = f"scenes/{identifier}/frames.json"
    labels_file = f"labels/{identifier}.json"
    write_json(output / frames_file, frames)
    write_json(output / labels_file, {"schema_version": 2, "scene_use_scope": "frame_forward", "scene_id": identifier,
                                    "scene_use": False, "revision": 0, "frames": labels})
    return {"id": identifier, "name": name, "source": source,
            "frame_count": len(frames), "frames_file": frames_file,
            "labels_file": labels_file, "time_source": time_source}


def _cell_edges(coordinates, low, high):
    coordinates = sorted(set(coordinates))
    return {center: (low if index == 0 else (coordinates[index - 1] + center) / 2,
                     high if index == len(coordinates) - 1 else (center + coordinates[index + 1]) / 2)
            for index, center in enumerate(coordinates)}


def prepare_satellite(root, output, overview_size=2000):
    """Small overview plus original-resolution tiles; never allocate the full mosaic."""
    tiles = []
    for path in sorted(root.glob("satellite_*.png")):
        parts = path.stem.split("_")
        if len(parts) != 3:
            continue
        latitude, longitude = map(float, parts[1:])
        x, y = world_pixel(latitude, longitude)
        with Image.open(path) as image:
            width, height = image.size
        # Snap tiny floating-point grid noise only (far below a source pixel).
        x, y = round(x, 6), round(y, 6)
        tiles.append({"source": path, "center": (x, y), "size": (width, height),
                      "bounds_world": [x - width / 2, y - height / 2,
                                       x + width / 2, y + height / 2]})
    if not tiles:
        raise ValueError(f"No satellite_LAT_LON.png tiles in {root}")
    bounds = [min(tile["bounds_world"][0] for tile in tiles),
              min(tile["bounds_world"][1] for tile in tiles),
              max(tile["bounds_world"][2] for tile in tiles),
              max(tile["bounds_world"][3] for tile in tiles)]
    scale = min(1.0, overview_size / max(bounds[2] - bounds[0], bounds[3] - bounds[1]))
    overview = Image.new("RGB", (max(1, round((bounds[2] - bounds[0]) * scale)),
                                max(1, round((bounds[3] - bounds[1]) * scale))), (31, 41, 48))
    x_edges = _cell_edges([tile["center"][0] for tile in tiles], bounds[0], bounds[2])
    y_edges = _cell_edges([tile["center"][1] for tile in tiles], bounds[1], bounds[3])
    manifests = []
    (output / "map" / "tiles").mkdir(parents=True, exist_ok=True)
    for tile in tiles:
        path = tile["source"]
        image_path = f"map/tiles/{path.name}"
        shutil.copy2(path, output / image_path)
        manifests.append({"image": image_path, "bounds_world": tile["bounds_world"]})
        x, y = tile["center"]
        left, right = x_edges[x]
        top, bottom = y_edges[y]
        tile_left, tile_top, tile_right, tile_bottom = tile["bounds_world"]
        left, right = max(left, tile_left), min(right, tile_right)
        top, bottom = max(top, tile_top), min(bottom, tile_bottom)
        destination = (round((left - bounds[0]) * scale), round((top - bounds[1]) * scale),
                       round((right - bounds[0]) * scale), round((bottom - bounds[1]) * scale))
        if destination[2] <= destination[0] or destination[3] <= destination[1]:
            continue
        with Image.open(path) as image:
            region = image.convert("RGB").crop((round(left - tile_left), round(top - tile_top),
                                                 round(right - tile_left), round(bottom - tile_top)))
            region = region.resize((destination[2] - destination[0], destination[3] - destination[1]), Image.Resampling.LANCZOS)
            overview.paste(region, destination[:2])
    overview.save(output / "map/icn.jpg", quality=92)
    return {"image": "map/icn.jpg", "bounds_world": bounds, "zoom": MAP_ZOOM,
            "overview_size": list(overview.size), "tiles": manifests}


def prepare(thorlane_root, icn_root, satellite_root, output, image_mode="copy", overview_size=2000):
    thorlane_root, icn_root, satellite_root, output = map(Path, (thorlane_root, icn_root, satellite_root, output))
    if image_mode not in {"copy", "link"}:
        raise ValueError("image_mode must be copy or link")
    if overview_size < 64:
        raise ValueError("overview_size must be at least 64")
    if (output / "dataset.json").exists() or any((output / "labels").glob("*.json")):
        raise ValueError("Output already contains a dataset or labels; use a new output directory to preserve edits")
    for root in (thorlane_root, icn_root, satellite_root):
        if not root.is_dir():
            raise ValueError(f"Source directory does not exist: {root}")
        if output.resolve().is_relative_to(root.resolve()):
            raise ValueError("Output must be outside source directories")
    new_folder = icn_root / "samples/260112" / NEW_SCENE / "front"
    annotation_file = icn_root / "annos/dcv/260112" / NEW_SCENE / "front/gt_meta.json"
    if not new_folder.is_dir():
        raise ValueError(f"Front camera directory does not exist: {new_folder}")
    with annotation_file.open(encoding="utf-8") as handle:
        annotations = json.load(handle)
    by_image = {}
    for record in annotations:
        image_name = Path(record["images"]).name
        if image_name in by_image:
            raise ValueError(f"Duplicate annotation image: {image_name}")
        by_image[image_name] = record
    scenes = []
    for folder in sorted(thorlane_root.iterdir()):
        if not folder.is_dir() or folder.name.startswith("."):
            continue
        scene = prepare_scene(folder, "thorlane", folder.name, output, image_mode)
        if scene:
            scenes.append(scene)
            print(f"Prepared {scene['name']}: {scene['frame_count']} frames", flush=True)
    scene = prepare_scene(new_folder, "260112", NEW_SCENE, output, image_mode, by_image)
    if scene is None:
        raise ValueError("260112 front camera has no images")
    scenes.append(scene)
    print(f"Prepared {scene['name']}: {scene['frame_count']} frames", flush=True)
    print("Preparing offline satellite overview and native tiles...", flush=True)
    satellite = prepare_satellite(satellite_root, output, overview_size)
    dataset = {"schema_version": 1, "image_mode": image_mode, "satellite": satellite, "scenes": scenes,
               "time_notes": {"epoch_ns_filename": "Integer nanosecond filename differences; absolute timestamp retained as string.",
                              "user_confirmed_1s_nominal": "User-confirmed one-second extraction cadence; sequential index, not verified capture time."}}
    write_json(output / "dataset.json", dataset)
    print(f"Done: {len(scenes)} scenes, {sum(scene['frame_count'] for scene in scenes)} frames -> {output}", flush=True)
    return dataset


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--thorlane-root", type=Path, required=True)
    parser.add_argument("--icn-root", type=Path, required=True)
    parser.add_argument("--satellite-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--image-mode", choices=("copy", "link"), default="copy",
                        help="copy creates a portable bundle; link keeps original absolute image paths")
    parser.add_argument("--overview-size", type=int, default=2000,
                        help="Maximum overview side in pixels; native satellite tile detail is retained")
    args = parser.parse_args()
    try:
        prepare(args.thorlane_root, args.icn_root, args.satellite_root, args.output, args.image_mode, args.overview_size)
    except (ValueError, OSError, KeyError, TypeError) as exc:
        parser.exit(1, f"Preparation failed: {exc}\n")


if __name__ == "__main__":
    main()
