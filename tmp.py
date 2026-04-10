#!/usr/bin/env python3
"""One-off intrinsics fixer for annos JSON files.

Default behavior is dry-run (no writes). Use --apply to write changes.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

TARGET_CAMERAS = {"front", "tele"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Recursively scan annos JSON files and fix intrinsics for "
            "front/tele camera folders."
        )
    )
    parser.add_argument(
        "--annos-root",
        default="~/data/icn/annos",
        help="Root directory to scan recursively (default: ~/data/icn/annos)",
    )
    parser.add_argument(
        "--intrinsic-yaml",
        default="~/data/icn/ego/cam_intrinsic.yaml",
        help="cam_intrinsic.yaml path (default: ~/data/icn/ego/cam_intrinsic.yaml)",
    )
    parser.add_argument(
        "--apply",
        action="store_true",
        help="Write changes in-place. If omitted, runs in dry-run mode.",
    )
    return parser.parse_args()


def to_k_matrix(vals: List[float], cam_name: str) -> List[List[float]]:
    if not isinstance(vals, list) or len(vals) < 5:
        raise ValueError(f"cam_int_pinhole[{cam_name}] must be [fx, fy, cx, cy, skew]")

    fx, fy, cx, cy, skew = vals[:5]
    return [
        [float(fx), float(skew), float(cx)],
        [0.0, float(fy), float(cy)],
        [0.0, 0.0, 1.0],
    ]


def parse_cam_int_pinhole(text: str) -> Dict[str, List[float]]:
    """Parse cam_int_pinhole section from simple calibration YAML text."""
    lines = text.replace("\t", " ").splitlines()
    in_pinhole = False
    pinhole: Dict[str, List[float]] = {}

    row_pattern = re.compile(r"^\s*([A-Za-z0-9_]+)\s*:\s*\[(.*?)\]\s*$")

    for line in lines:
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue

        if not in_pinhole:
            if stripped == "cam_int_pinhole:":
                in_pinhole = True
            continue

        # Next top-level section reached.
        if not line.startswith(" "):
            break

        match = row_pattern.match(line)
        if not match:
            continue

        cam = match.group(1)
        raw_vals = [x.strip() for x in match.group(2).split(",")]
        vals = [float(x) for x in raw_vals if x]
        pinhole[cam] = vals

    return pinhole


def load_target_intrinsics(yaml_path: Path) -> Dict[str, List[List[float]]]:
    text = yaml_path.read_text(encoding="utf-8")
    pinhole = parse_cam_int_pinhole(text)
    if not pinhole:
        raise ValueError("Failed to parse 'cam_int_pinhole' section from YAML")

    result: Dict[str, List[List[float]]] = {}
    for cam in TARGET_CAMERAS:
        if cam not in pinhole:
            raise ValueError(f"Missing camera in YAML: {cam}")
        result[cam] = to_k_matrix(pinhole[cam], cam)
    return result


def update_intrinsics_in_payload(
    payload: Any,
    expected_k: List[List[float]],
) -> Tuple[Any, int, int]:
    """Return (updated_payload, changed_entries, found_intrinsics_entries)."""
    target_value = [expected_k]

    if isinstance(payload, list):
        changed_entries = 0
        found_entries = 0
        for idx, item in enumerate(payload):
            if not isinstance(item, dict):
                continue
            if "intrinsics" not in item:
                continue
            found_entries += 1
            if item.get("intrinsics") != target_value:
                payload[idx]["intrinsics"] = target_value
                changed_entries += 1
        return payload, changed_entries, found_entries

    if isinstance(payload, dict) and "intrinsics" in payload:
        found_entries = 1
        changed_entries = 0
        if payload.get("intrinsics") != target_value:
            payload["intrinsics"] = target_value
            changed_entries = 1
        return payload, changed_entries, found_entries

    return payload, 0, 0


def main() -> int:
    args = parse_args()

    annos_root = Path(args.annos_root).expanduser().resolve()
    intrinsic_yaml = Path(args.intrinsic_yaml).expanduser().resolve()

    if not annos_root.exists() or not annos_root.is_dir():
        print(f"[ERROR] annos root not found or not a directory: {annos_root}", file=sys.stderr)
        return 1
    if not intrinsic_yaml.exists() or not intrinsic_yaml.is_file():
        print(f"[ERROR] intrinsic yaml not found: {intrinsic_yaml}", file=sys.stderr)
        return 1

    try:
        target_intrinsics = load_target_intrinsics(intrinsic_yaml)
    except Exception as exc:  # one-off script: explicit failure message is enough
        print(f"[ERROR] failed to load intrinsics yaml: {exc}", file=sys.stderr)
        return 1

    scanned_files = 0
    target_files = 0
    changed_files = 0
    changed_entries = 0
    skipped_files = 0
    error_files = 0

    mode = "APPLY" if args.apply else "DRY-RUN"
    print(f"mode: {mode}")
    print(f"annos_root: {annos_root}")
    print(f"intrinsic_yaml: {intrinsic_yaml}")

    for json_path in sorted(annos_root.rglob("*.json")):
        scanned_files += 1

        camera = json_path.parent.name
        if camera not in TARGET_CAMERAS:
            continue

        target_files += 1
        expected_k = target_intrinsics[camera]

        try:
            payload = json.loads(json_path.read_text(encoding="utf-8"))
        except Exception as exc:
            error_files += 1
            print(f"[error] parse failed: {json_path} ({exc})")
            continue

        updated_payload, file_changed_entries, found_intrinsics_entries = update_intrinsics_in_payload(
            payload,
            expected_k,
        )

        if found_intrinsics_entries == 0:
            skipped_files += 1
            continue

        if file_changed_entries == 0:
            continue

        changed_files += 1
        changed_entries += file_changed_entries

        if args.apply:
            try:
                json_path.write_text(
                    json.dumps(updated_payload, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8",
                )
            except Exception as exc:
                error_files += 1
                changed_files -= 1
                changed_entries -= file_changed_entries
                print(f"[error] write failed: {json_path} ({exc})")
                continue
            print(f"[changed] {json_path} (entries={file_changed_entries})")
        else:
            print(f"[would change] {json_path} (entries={file_changed_entries})")

    print("\nsummary")
    print(f"  scanned_files: {scanned_files}")
    print(f"  target_files: {target_files}")
    print(f"  changed_files: {changed_files}")
    print(f"  changed_entries: {changed_entries}")
    print(f"  skipped_files: {skipped_files}")
    print(f"  error_files: {error_files}")

    if not args.apply:
        print("\nNo files were modified. Re-run with --apply to write changes.")

    return 0 if error_files == 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
