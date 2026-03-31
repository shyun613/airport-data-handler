#!/usr/bin/env python3
"""Extract image topics from ROS2 bag sessions into JPG files.

Features:
- Recursively discovers bag sessions under --bags-root by locating metadata.yaml.
- Mirrors the same relative folder structure under --images-root.
- Saves images into camera/topic-specific folders (e.g., front, right).
- Supports per-topic time-based sampling with --target-hz.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List


SUPPORTED_IMAGE_TYPES = {
    "sensor_msgs/msg/CompressedImage",
    "sensor_msgs/msg/Image",
}

CAMERA_NAME_PATTERN = re.compile(r"(?:^|/)camera/([^/]+)(?:/|$)")
SAFE_NAME_PATTERN = re.compile(r"[^A-Za-z0-9._-]+")


@dataclass
class TopicStats:
    read: int = 0
    saved: int = 0
    sampling_skipped: int = 0
    decode_failed: int = 0
    write_failed: int = 0


@dataclass
class BagStats:
    bag_dir: Path
    output_root: Path
    topic_stats: Dict[str, TopicStats] = field(default_factory=dict)

    def get_topic(self, topic_name: str) -> TopicStats:
        if topic_name not in self.topic_stats:
            self.topic_stats[topic_name] = TopicStats()
        return self.topic_stats[topic_name]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Extract ROS2 bag image topics to JPG files."
    )
    parser.add_argument(
        "--bags-root",
        default="/data/bags",
        help="Root directory that contains ROS2 bag sessions (default: /data/bags).",
    )
    parser.add_argument(
        "--images-root",
        default="/data/images",
        help="Root directory to save extracted JPG files (default: /data/images).",
    )
    parser.add_argument(
        "--target-hz",
        type=float,
        default=1.0,
        help=(
            "Per-topic sampling rate in Hz. "
            "<=0 disables sampling and saves all frames (default: 1.0)."
        ),
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Overwrite existing files if the same timestamp filename already exists.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Do not write files; only print what would be processed/saved.",
    )
    return parser.parse_args()


def discover_bag_sessions(bags_root: Path) -> List[Path]:
    metadata_files = sorted(bags_root.rglob("metadata.yaml"))
    return [path.parent for path in metadata_files if path.is_file()]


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


def sanitize_name(raw: str) -> str:
    name = SAFE_NAME_PATTERN.sub("_", raw).strip("._")
    return name or "unknown_topic"


def topic_to_camera_name(topic: str) -> str:
    match = CAMERA_NAME_PATTERN.search(topic)
    if match:
        return sanitize_name(match.group(1))

    parts = [part for part in topic.split("/") if part]
    ignore = {
        "camera",
        "sensor",
        "sensors",
        "image",
        "images",
        "compressed",
        "raw",
        "color",
        "mono",
        "rect",
    }
    candidates = [part for part in parts if part.lower() not in ignore]
    if candidates:
        return sanitize_name(candidates[-1])
    return sanitize_name(topic.replace("/", "_"))


def resolve_output_path(camera_dir: Path, timestamp_ns: int, overwrite: bool) -> Path:
    base = camera_dir / f"{timestamp_ns}.jpg"
    if overwrite or not base.exists():
        return base

    idx = 1
    while True:
        candidate = camera_dir / f"{timestamp_ns}_{idx}.jpg"
        if not candidate.exists():
            return candidate
        idx += 1


def ensure_storage_plugin_available(rosbag2_py, bag_dir: Path, storage_id: str) -> None:
    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(
            rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
            rosbag2_py.ConverterOptions(
                input_serialization_format="cdr",
                output_serialization_format="cdr",
            ),
        )
    except RuntimeError as exc:
        if storage_id == "mcap":
            raise RuntimeError(
                "MCAP storage plugin is not available. "
                "Install with: sudo apt-get update && "
                "sudo apt-get install -y ros-humble-rosbag2-storage-mcap"
            ) from exc
        raise RuntimeError(
            f"Storage plugin '{storage_id}' is not available or bag open failed for: {bag_dir}"
        ) from exc


def process_bag_session(
    bag_dir: Path,
    output_root: Path,
    storage_id: str,
    target_hz: float,
    overwrite: bool,
    dry_run: bool,
    rosbag2_py,
    cv2,
    np,
    deserialize_message,
    get_message,
    bridge,
) -> BagStats:
    stats = BagStats(bag_dir=bag_dir, output_root=output_root)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )

    topic_types = {meta.name: meta.type for meta in reader.get_all_topics_and_types()}
    image_topics = {
        topic_name: topic_type
        for topic_name, topic_type in topic_types.items()
        if topic_type in SUPPORTED_IMAGE_TYPES
    }

    if not image_topics:
        return stats

    topic_message_classes = {
        topic_name: get_message(topic_type) for topic_name, topic_type in image_topics.items()
    }
    camera_dirs = {
        topic_name: output_root / topic_to_camera_name(topic_name)
        for topic_name in image_topics
    }

    if not dry_run:
        for camera_dir in camera_dirs.values():
            camera_dir.mkdir(parents=True, exist_ok=True)

    min_interval_ns = int(1e9 / target_hz) if target_hz > 0 else 0
    last_saved_ns: Dict[str, int] = {}

    while reader.has_next():
        topic_name, serialized_data, timestamp_ns = reader.read_next()
        if topic_name not in image_topics:
            continue

        topic_stats = stats.get_topic(topic_name)
        topic_stats.read += 1

        if min_interval_ns > 0 and topic_name in last_saved_ns:
            if (timestamp_ns - last_saved_ns[topic_name]) < min_interval_ns:
                topic_stats.sampling_skipped += 1
                continue

        if dry_run:
            topic_stats.saved += 1
            last_saved_ns[topic_name] = timestamp_ns
            continue

        try:
            msg = deserialize_message(serialized_data, topic_message_classes[topic_name])
            if image_topics[topic_name] == "sensor_msgs/msg/CompressedImage":
                np_data = np.frombuffer(msg.data, dtype=np.uint8)
                image = cv2.imdecode(np_data, cv2.IMREAD_COLOR)
            else:
                image = bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
                if image is not None and image.dtype != np.uint8:
                    image = cv2.convertScaleAbs(image)
        except Exception:
            topic_stats.decode_failed += 1
            continue

        if image is None:
            topic_stats.decode_failed += 1
            continue

        if len(image.shape) == 3 and image.shape[2] == 4:
            image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)

        output_path = resolve_output_path(
            camera_dir=camera_dirs[topic_name],
            timestamp_ns=timestamp_ns,
            overwrite=overwrite,
        )
        if cv2.imwrite(str(output_path), image):
            topic_stats.saved += 1
            last_saved_ns[topic_name] = timestamp_ns
        else:
            topic_stats.write_failed += 1

    return stats


def print_summary(all_stats: Iterable[BagStats], dry_run: bool) -> None:
    mode = "DRY-RUN" if dry_run else "WRITE"
    print(f"\n=== Extraction Summary ({mode}) ===")

    total_topics = 0
    total_read = 0
    total_saved = 0
    total_sampling_skipped = 0
    total_decode_failed = 0
    total_write_failed = 0

    for bag_stats in all_stats:
        print(f"\nBag: {bag_stats.bag_dir}")
        print(f"Output root: {bag_stats.output_root}")
        if not bag_stats.topic_stats:
            print("  - No supported image topics found.")
            continue

        for topic_name, topic_stats in sorted(bag_stats.topic_stats.items()):
            total_topics += 1
            total_read += topic_stats.read
            total_saved += topic_stats.saved
            total_sampling_skipped += topic_stats.sampling_skipped
            total_decode_failed += topic_stats.decode_failed
            total_write_failed += topic_stats.write_failed

            camera_name = topic_to_camera_name(topic_name)
            print(
                f"  - {topic_name} ({camera_name}) | "
                f"read={topic_stats.read}, saved={topic_stats.saved}, "
                f"sampling_skipped={topic_stats.sampling_skipped}, "
                f"decode_failed={topic_stats.decode_failed}, "
                f"write_failed={topic_stats.write_failed}"
            )

    print("\n--- Totals ---")
    print(f"topics: {total_topics}")
    print(f"messages_read: {total_read}")
    print(f"messages_saved: {total_saved}")
    print(f"sampling_skipped: {total_sampling_skipped}")
    print(f"decode_failed: {total_decode_failed}")
    print(f"write_failed: {total_write_failed}")


def main() -> int:
    args = parse_args()

    bags_root = Path(args.bags_root).resolve()
    images_root = Path(args.images_root).resolve()
    target_hz = float(args.target_hz)

    if not bags_root.exists():
        print(f"[ERROR] bags root does not exist: {bags_root}", file=sys.stderr)
        return 2

    if target_hz < 0:
        print("[WARN] target-hz is negative. Sampling will be disabled.")

    bag_sessions = discover_bag_sessions(bags_root)
    if not bag_sessions:
        print(f"No bag sessions found under: {bags_root}")
        return 0

    try:
        import cv2
        import numpy as np
        import rosbag2_py
        from cv_bridge import CvBridge
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        print(
            "[ERROR] Missing ROS2/Python dependencies. "
            "Please source ROS environment first, e.g.: "
            "source /opt/ros/humble/setup.bash",
            file=sys.stderr,
        )
        print(f"detail: {exc}", file=sys.stderr)
        return 2

    storage_map: Dict[Path, str] = {}
    for bag_dir in bag_sessions:
        storage_map[bag_dir] = parse_storage_id(bag_dir / "metadata.yaml")

    checked_storage_ids = set()
    for bag_dir, storage_id in storage_map.items():
        if storage_id in checked_storage_ids:
            continue
        try:
            ensure_storage_plugin_available(rosbag2_py, bag_dir, storage_id)
        except RuntimeError as exc:
            print(f"[ERROR] {exc}", file=sys.stderr)
            return 2
        checked_storage_ids.add(storage_id)

    if not args.dry_run:
        images_root.mkdir(parents=True, exist_ok=True)

    bridge = CvBridge()
    all_stats: List[BagStats] = []
    for bag_dir in bag_sessions:
        rel_path = bag_dir.relative_to(bags_root)
        output_root = images_root / rel_path
        storage_id = storage_map[bag_dir]

        print(f"Processing: {bag_dir}")
        print(f"  storage: {storage_id}")
        print(f"  output:  {output_root}")

        try:
            bag_stats = process_bag_session(
                bag_dir=bag_dir,
                output_root=output_root,
                storage_id=storage_id,
                target_hz=target_hz,
                overwrite=args.overwrite,
                dry_run=args.dry_run,
                rosbag2_py=rosbag2_py,
                cv2=cv2,
                np=np,
                deserialize_message=deserialize_message,
                get_message=get_message,
                bridge=bridge,
            )
            all_stats.append(bag_stats)
        except RuntimeError as exc:
            print(f"[ERROR] Failed to process bag '{bag_dir}': {exc}", file=sys.stderr)
            return 2

    print_summary(all_stats, dry_run=args.dry_run)
    return 0


if __name__ == "__main__":
    sys.exit(main())
