#!/usr/bin/env python3
"""Extract ego pose synced with sample images from ROS2 MCAP bags.

For each image in samples/, finds the closest nav_fusion message in the
corresponding MCAP session and outputs per-camera JSON files in
gt_meta_satellite format.

Session matching: folder names contain _YYYYMMDD_HHMMSS — pairs whose
timestamps differ by less than --session-gap-sec (default 60s) are matched.

Processing is done session-by-session (method B) to bound memory usage.
"""

from __future__ import annotations

import argparse
from tqdm import tqdm
import bisect
import json
import re
import sys
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import struct

import numpy as np
import yaml

NAV_FUSION_TOPIC = "/thor/sensor/nav/nav_fusion"

SESSION_RE = re.compile(r"_(\d{8})_(\d{6})")


# ---------------------------------------------------------------------------
# Session matching helpers
# ---------------------------------------------------------------------------

def parse_session_time(folder_name: str) -> Optional[datetime]:
    m = SESSION_RE.search(folder_name)
    if not m:
        return None
    return datetime.strptime(m.group(1) + m.group(2), "%Y%m%d%H%M%S")


def match_sessions(
    ego_root: Path,
    samples_root: Path,
    session_gap_sec: int = 60,
) -> List[Tuple[Path, Path, str]]:
    """Return [(ego_session_dir, samples_session_dir, date_str)] pairs."""
    pairs: List[Tuple[Path, Path, str]] = []

    # Collect date folders present in both trees
    ego_dates = {d.name for d in ego_root.iterdir() if d.is_dir()}
    samples_dates = {d.name for d in samples_root.iterdir() if d.is_dir()}
    common_dates = sorted(ego_dates & samples_dates)

    for date in common_dates:
        ego_sessions = [
            d for d in (ego_root / date).iterdir()
            if d.is_dir() and parse_session_time(d.name)
        ]
        sample_sessions = [
            d for d in (samples_root / date).iterdir()
            if d.is_dir() and parse_session_time(d.name)
        ]

        used_ego: set = set()
        for s_dir in sample_sessions:
            s_time = parse_session_time(s_dir.name)
            best_ego: Optional[Path] = None
            best_diff = float("inf")
            for e_dir in ego_sessions:
                if e_dir in used_ego:
                    continue
                e_time = parse_session_time(e_dir.name)
                diff = abs((s_time - e_time).total_seconds())
                if diff < best_diff:
                    best_diff = diff
                    best_ego = e_dir
            if best_ego and best_diff <= session_gap_sec:
                pairs.append((best_ego, s_dir, date))
                used_ego.add(best_ego)
                print(
                    f"  [match] {best_ego.name} <-> {s_dir.name}  "
                    f"(Δ{best_diff:.0f}s)"
                )
            else:
                print(
                    f"  [skip]  {s_dir.name} — no ego within {session_gap_sec}s "
                    f"(closest Δ{best_diff:.0f}s)"
                )

    return pairs


# ---------------------------------------------------------------------------
# Nav CDR deserializer (replaces custom_msgs build dependency)
# ---------------------------------------------------------------------------

_CDR_BASE = 4  # CDR encapsulation header size; alignment is measured from this offset


def _cdr_align(pos: int, size: int) -> int:
    """Align pos to a multiple of size, measured from _CDR_BASE (byte 4).

    ROS2 CDR alignment is relative to the start of the message data (byte 4),
    not from the absolute start of the buffer (byte 0).
    """
    rel = pos - _CDR_BASE
    return _CDR_BASE + ((rel + size - 1) & ~(size - 1))


def parse_nav_cdr(data: bytes) -> Tuple[float, float, float, float, float, float]:
    """Parse CDR-encoded custom_msgs/msg/Nav without the custom_msgs build.

    Returns (lat, lon, alt, roll, pitch, yaw).

    CDR layout (XCDR1 little-endian, alignment relative to byte 4):
      [0-3]  CDR encapsulation header
      [4-7]  Header.stamp.sec   (int32)
      [8-11] Header.stamp.nanosec (uint32)
      [12..] Header.frame_id   (uint32 len + chars incl. null)
      [pad]  align to 8 bytes from byte 4
      [6×8]  lat, lon, alt, roll, pitch, yaw (float64)
    """
    pos = _CDR_BASE                                  # skip CDR header
    pos += 8                                         # skip stamp.sec + nanosec
    pos = _cdr_align(pos, 4)                         # align for frame_id length
    str_len = struct.unpack_from('<I', data, pos)[0]
    pos += 4 + str_len                               # skip length + string bytes
    pos = _cdr_align(pos, 8)                         # align for float64
    return struct.unpack_from('<6d', data, pos)      # lat, lon, alt, roll, pitch, yaw


# ---------------------------------------------------------------------------
# Calibration helpers
# ---------------------------------------------------------------------------

def load_intrinsics(yaml_path: Path) -> Dict[str, List[List[float]]]:
    """Return {camera: 3x3 K matrix} from cam_intrinsic.yaml."""
    text = yaml_path.read_text(encoding="utf-8").replace("\t", " ")
    data = yaml.safe_load(text)
    result: Dict[str, List[List[float]]] = {}
    for cam, vals in data["cam_int_pinhole"].items():
        fx, fy, cx, cy, _ = vals
        result[cam] = [
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0],
        ]
    return result


def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rx(roll) * Ry(pitch) * Rz(yaw) → 3×3."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


def load_extrinsics(yaml_path: Path) -> Dict[str, List[List[float]]]:
    """Return {camera: 4×4 SE3 matrix} from l2c_extrinsic.yaml."""
    text = yaml_path.read_text(encoding="utf-8").replace("\t", " ")
    data = yaml.safe_load(text)
    result: Dict[str, List[List[float]]] = {}
    for cam, vals in data["l2c_ext_pose"].items():
        x, y, z, roll, pitch, yaw = vals
        R = rpy_to_rotation_matrix(roll, pitch, yaw)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x, y, z]
        result[cam] = T.tolist()
    return result


# ---------------------------------------------------------------------------
# MCAP reader — nav_fusion only
# ---------------------------------------------------------------------------

@dataclass
class NavPose:
    timestamp_ns: int
    lat: float
    lon: float
    alt: float
    roll: float
    pitch: float
    yaw: float


def parse_total_message_count(metadata_path: Path) -> int:
    """Return total message_count from metadata.yaml."""
    try:
        for line in metadata_path.read_text(encoding="utf-8", errors="ignore").splitlines():
            stripped = line.strip()
            if stripped.startswith("message_count:"):
                return int(stripped.split(":", 1)[1].strip())
    except (OSError, ValueError):
        pass
    return 0


def read_nav_fusion(
    bag_dir: Path,
    storage_id: str,
    rosbag2_py,
) -> List[NavPose]:
    """Read all nav_fusion messages from a bag session, sorted by timestamp."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )

    # Check topic exists
    topic_types = {m.name: m.type for m in reader.get_all_topics_and_types()}
    if NAV_FUSION_TOPIC not in topic_types:
        print(f"  [warn] {NAV_FUSION_TOPIC} not found in {bag_dir.name}")
        return []

    total = parse_total_message_count(bag_dir / "metadata.yaml")
    poses: List[NavPose] = []

    with tqdm(total=total, unit="msg", desc="  reading MCAP", leave=False) as pbar:
        while reader.has_next():
            topic, data, ts_ns = reader.read_next()
            pbar.update(1)
            if topic != NAV_FUSION_TOPIC:
                continue
            lat, lon, alt, roll, pitch, yaw = parse_nav_cdr(data)
            poses.append(NavPose(
                timestamp_ns=ts_ns,
                lat=lat,
                lon=lon,
                alt=alt,
                roll=roll,
                pitch=pitch,
                yaw=yaw,
            ))

    poses.sort(key=lambda p: p.timestamp_ns)
    return poses


# ---------------------------------------------------------------------------
# Timestamp matching
# ---------------------------------------------------------------------------

def find_closest_pose(
    image_ts_ns: int,
    poses: List[NavPose],
    timestamps: List[int],
) -> Optional[NavPose]:
    if not poses:
        return None
    idx = bisect.bisect_left(timestamps, image_ts_ns)
    candidates: List[NavPose] = []
    if idx < len(poses):
        candidates.append(poses[idx])
    if idx > 0:
        candidates.append(poses[idx - 1])
    return min(candidates, key=lambda p: abs(p.timestamp_ns - image_ts_ns))


# ---------------------------------------------------------------------------
# Core session processor
# ---------------------------------------------------------------------------

def parse_storage_id(metadata_path: Path) -> str:
    try:
        for line in metadata_path.read_text(encoding="utf-8", errors="ignore").splitlines():
            stripped = line.strip()
            if stripped.startswith("storage_identifier:"):
                value = stripped.split(":", 1)[1].strip()
                return value if value else "mcap"
    except OSError:
        pass
    return "mcap"


def process_session(
    ego_dir: Path,
    samples_dir: Path,
    date: str,
    cameras: Optional[List[str]],
    intrinsics_map: Dict[str, List[List[float]]],
    rosbag2_py,
) -> Dict[str, List[dict]]:
    print(f"\nProcessing session: {samples_dir.name}")
    print(f"  ego: {ego_dir}")

    # Load extrinsics for this session
    ext_yaml = ego_dir / "calibrations" / "l2c_extrinsic.yaml"
    if not ext_yaml.exists():
        print(f"  [warn] extrinsics not found: {ext_yaml}")
        extrinsics_map: Dict[str, List[List[float]]] = {}
    else:
        extrinsics_map = load_extrinsics(ext_yaml)

    # Read nav_fusion from MCAP
    storage_id = parse_storage_id(ego_dir / "metadata.yaml")
    poses = read_nav_fusion(ego_dir, storage_id, rosbag2_py)
    if not poses:
        print("  [warn] no nav_fusion messages found, skipping session")
        return {}
    timestamps = [p.timestamp_ns for p in poses]
    nav_start_ns = timestamps[0]
    nav_end_ns = timestamps[-1]
    print(f"  nav_fusion messages: {len(poses)}  range: {nav_start_ns/1e9:.3f}s ~ {nav_end_ns/1e9:.3f}s")

    # Auto-discover cameras from samples session folder if not specified
    if cameras is None:
        resolved_cameras = sorted(
            d.name for d in samples_dir.iterdir() if d.is_dir()
        )
        print(f"  auto cameras: {resolved_cameras}")
    else:
        resolved_cameras = cameras

    entries_by_camera: Dict[str, List[dict]] = {}
    scene = samples_dir.name

    for camera in resolved_cameras:
        cam_dir = samples_dir / camera
        if not cam_dir.exists():
            print(f"  [skip] camera folder not found: {cam_dir}")
            continue

        image_files = sorted(cam_dir.glob("*.jpg")) + sorted(cam_dir.glob("*.png"))
        if not image_files:
            print(f"  [skip] no images in {cam_dir}")
            continue

        matched = 0
        warn_count = 0
        cam_entries: List[dict] = []
        for img_path in image_files:
            try:
                img_ts_ns = int(img_path.stem)
            except ValueError:
                continue

            pose = find_closest_pose(img_ts_ns, poses, timestamps)
            gap_ms = abs(pose.timestamp_ns - img_ts_ns) / 1_000_000
            if gap_ms > 200.0:
                if img_ts_ns < nav_start_ns:
                    boundary = f"BEFORE nav start by {(nav_start_ns - img_ts_ns)/1e6:.1f}ms"
                elif img_ts_ns > nav_end_ns:
                    boundary = f"AFTER nav end by {(img_ts_ns - nav_end_ns)/1e6:.1f}ms"
                else:
                    boundary = "mid-session gap"
                print(f"  [warn] {camera}/{img_path.name}  matched with gap={gap_ms:.1f}ms  ({boundary})")
                warn_count += 1

            token = img_ts_ns // 1_000_000_000
            image_rel = f"{date}/{scene}/{camera}/{img_path.name}"

            entry: dict = {
                "token": token,
                "scene": scene,
                "pose": [
                    pose.lat,
                    pose.lon,
                    pose.alt,
                    pose.roll,
                    pose.pitch,
                    pose.yaw,
                ],
                "images": image_rel,
            }

            if camera in intrinsics_map:
                entry["intrinsics"] = [intrinsics_map[camera]]
            if camera in extrinsics_map:
                entry["extrinsics"] = [extrinsics_map[camera]]

            cam_entries.append(entry)
            matched += 1

        warn_str = f"  ({warn_count} matched with gap >200ms)" if warn_count else ""
        print(f"  [{camera}] matched={matched}{warn_str}")
        if cam_entries:
            entries_by_camera[camera] = cam_entries

    return entries_by_camera


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Extract ego pose synced with sample images from ROS2 MCAP."
    )
    parser.add_argument(
        "--ego-root",
        default="data/icn/ego",
        help="Root directory containing ego MCAP sessions (default: data/icn/ego).",
    )
    parser.add_argument(
        "--samples-root",
        default="data/icn/samples",
        help="Root directory containing sample images (default: data/icn/samples).",
    )
    parser.add_argument(
        "--intrinsics",
        default="data/icn/ego/cam_intrinsic.yaml",
        help="Path to cam_intrinsic.yaml (default: data/icn/ego/cam_intrinsic.yaml).",
    )
    parser.add_argument(
        "--output-dir",
        default="output/icn",
        help=(
            "Output root directory. Creates the same tree structure as samples/: "
            "{output_dir}/{date}/{scene}/{camera}/gt_meta.json (default: output/icn)."
        ),
    )
    parser.add_argument(
        "--camera",
        default=None,
        help=(
            "Camera(s) to process. Comma-separated (e.g. front,tele) or 'all' for all 8. "
            "If omitted, auto-discovers cameras from the samples session folder."
        ),
    )
    parser.add_argument(
        "--session-gap-sec",
        type=int,
        default=60,
        help="Max seconds difference for session folder name matching (default: 60).",
    )
    return parser.parse_args()


ALL_CAMERAS = ["front", "tele", "front_left", "left", "rear_left", "front_right", "right", "rear_right"]


def main() -> int:
    args = parse_args()

    ego_root = Path(args.ego_root).resolve()
    samples_root = Path(args.samples_root).resolve()
    intrinsics_path = Path(args.intrinsics).resolve()
    output_dir = Path(args.output_dir).resolve()

    if args.camera is None:
        cameras = None  # auto-discover per session
    elif args.camera.lower() == "all":
        cameras = ALL_CAMERAS
    else:
        cameras = [c.strip() for c in args.camera.split(",")]

    for path, label in [(ego_root, "ego-root"), (samples_root, "samples-root")]:
        if not path.exists():
            print(f"[ERROR] {label} does not exist: {path}", file=sys.stderr)
            return 2

    if not intrinsics_path.exists():
        print(f"[ERROR] intrinsics file not found: {intrinsics_path}", file=sys.stderr)
        return 2

    try:
        import rosbag2_py
    except ImportError as exc:
        print(
            "[ERROR] Missing ROS2/Python dependencies. "
            "Source ROS environment first: source /opt/ros/humble/setup.bash",
            file=sys.stderr,
        )
        print(f"detail: {exc}", file=sys.stderr)
        return 2

    print("Loading intrinsics...")
    intrinsics_map = load_intrinsics(intrinsics_path)
    print(f"  cameras with intrinsics: {sorted(intrinsics_map.keys())}")

    print("\nMatching sessions...")
    session_pairs = match_sessions(ego_root, samples_root, args.session_gap_sec)
    if not session_pairs:
        print("No session pairs found. Check --ego-root and --samples-root.")
        return 1

    total_entries = 0
    total_gt_files = 0
    for ego_dir, samples_dir, date in session_pairs:
        entries_by_camera = process_session(
            ego_dir=ego_dir,
            samples_dir=samples_dir,
            date=date,
            cameras=cameras,
            intrinsics_map=intrinsics_map,
            rosbag2_py=rosbag2_py,
        )
        if entries_by_camera:
            scene = samples_dir.name
            for camera, entries in entries_by_camera.items():
                out_path = output_dir / date / scene / camera / "gt_meta.json"
                out_path.parent.mkdir(parents=True, exist_ok=True)
                with out_path.open("w", encoding="utf-8") as f:
                    json.dump(entries, f, indent=4, ensure_ascii=False)
                print(f"  -> {out_path}  ({len(entries)} entries)")
                total_entries += len(entries)
                total_gt_files += 1

    print(f"\n=== Done ===")
    print(f"Total gt files: {total_gt_files}")
    print(f"Total entries: {total_entries}")
    print(f"Output dir:    {output_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
