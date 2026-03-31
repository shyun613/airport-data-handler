#!/usr/bin/env python3
"""Check nav_fusion timestamp gaps in ROS2 MCAP bags.

Reports any consecutive message gap exceeding --min-gap-ms (default: 100ms).
Processes all sessions under --ego-root, or a single bag dir via --bag-dir.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import List, Tuple


NAV_FUSION_TOPIC = "/thor/sensor/nav/nav_fusion"
NAV_FUSION_TYPE = "custom_msgs/msg/Nav"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Check nav_fusion timestamp gaps in ROS2 MCAP sessions."
    )
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        "--ego-root",
        help="Root directory containing ego sessions (scans all sessions recursively).",
    )
    group.add_argument(
        "--bag-dir",
        help="Single bag session directory (contains metadata.yaml).",
    )
    parser.add_argument(
        "--min-gap-ms",
        type=float,
        default=100.0,
        help="Report gaps larger than this value in ms (default: 100).",
    )
    return parser.parse_args()


def discover_bag_sessions(root: Path) -> List[Path]:
    return sorted(p.parent for p in root.rglob("metadata.yaml") if p.is_file())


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


def check_session(
    bag_dir: Path,
    min_gap_ns: int,
    rosbag2_py,
    deserialize_message,
    get_message,
) -> Tuple[int, List[Tuple[float, float, float]]]:
    """Return (msg_count, [(ts_sec, gap_ms, prev_ts_sec), ...]) for gaps > min_gap_ns."""
    storage_id = parse_storage_id(bag_dir / "metadata.yaml")

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )

    topic_types = {m.name: m.type for m in reader.get_all_topics_and_types()}
    if NAV_FUSION_TOPIC not in topic_types:
        print(f"  [warn] {NAV_FUSION_TOPIC} not found")
        return 0, []

    msg_count = 0
    prev_ts_ns: int | None = None
    gaps: List[Tuple[float, float, float]] = []

    while reader.has_next():
        topic, _, ts_ns = reader.read_next()
        if topic != NAV_FUSION_TOPIC:
            continue

        msg_count += 1
        if prev_ts_ns is not None:
            diff_ns = ts_ns - prev_ts_ns
            if diff_ns > min_gap_ns:
                gaps.append((
                    prev_ts_ns / 1e9,       # prev timestamp (sec)
                    diff_ns / 1_000_000,    # gap (ms)
                    ts_ns / 1e9,            # current timestamp (sec)
                ))
        prev_ts_ns = ts_ns

    return msg_count, gaps


def main() -> int:
    args = parse_args()
    min_gap_ns = int(args.min_gap_ms * 1_000_000)

    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        print(
            "[ERROR] Missing ROS2/Python dependencies. "
            "Source ROS environment first: source /opt/ros/humble/setup.bash",
            file=sys.stderr,
        )
        print(f"detail: {exc}", file=sys.stderr)
        return 2

    if args.bag_dir:
        sessions = [Path(args.bag_dir).resolve()]
    else:
        sessions = discover_bag_sessions(Path(args.ego_root).resolve())

    total_gaps = 0
    for bag_dir in sessions:
        print(f"\n[session] {bag_dir.parent.name}/{bag_dir.name}")
        msg_count, gaps = check_session(bag_dir, min_gap_ns, rosbag2_py, deserialize_message, get_message)
        print(f"  nav_fusion messages: {msg_count}")

        if not gaps:
            print(f"  no gaps > {args.min_gap_ms:.0f}ms")
        else:
            print(f"  gaps > {args.min_gap_ms:.0f}ms: {len(gaps)}")
            for prev_sec, gap_ms, cur_sec in gaps:
                print(f"    {prev_sec:.3f}s -> {cur_sec:.3f}s  gap={gap_ms:.1f}ms")
            total_gaps += len(gaps)

    print(f"\n=== Total gaps > {args.min_gap_ms:.0f}ms across all sessions: {total_gaps} ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
