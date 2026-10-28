#!/usr/bin/env python3
"""Offline migration to frame-forward scene usage. Stop the editor before running.

Every original labels file is backed up byte-for-byte and verified before any
labels are replaced. Existing schema-v2 labels are backed up but left unchanged.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import tempfile

try:
    from .core import EditorError, PoseStore, atomic_json, normalize_labels, safe_path
except ImportError:
    from core import EditorError, PoseStore, atomic_json, normalize_labels, safe_path


def digest(content):
    return hashlib.sha256(content).hexdigest()


def backup_bytes(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile("wb", dir=path.parent, delete=False) as handle:
            temporary = Path(handle.name)
            handle.write(content)
            handle.flush()
            os.fsync(handle.fileno())
        temporary.replace(path)
        temporary = None
        if hasattr(os, "O_DIRECTORY"):
            descriptor = os.open(str(path.parent), os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def migrate(data_dir, backup_dir):
    """Migrate an offline bundle; return the durable provenance manifest.

    A new backup directory is mandatory. A failed or interrupted migration keeps
    its backups and manifest; never rerun using that same backup directory.
    """
    root, backup = Path(data_dir).resolve(), Path(backup_dir).resolve()
    if backup == root or backup.is_relative_to(root) or root.is_relative_to(backup):
        raise ValueError("Backup and data directories must not contain one another")
    if backup.exists():
        raise ValueError("Backup directory must not exist; choose a new directory")
    store = PoseStore(root)
    snapshots = []
    # Validate all scenes and preserve full source bytes before creating backups.
    for scene in store.scenes.values():
        path = safe_path(root, scene["labels_file"])
        content = path.read_bytes()
        original = json.loads(content)
        store.get_scene(scene["id"])
        upgraded = normalize_labels(original)
        needs_upgrade = original["schema_version"] == 1
        if needs_upgrade:
            upgraded["revision"] += 1  # Existing browser revisions become stale.
        snapshots.append((path, content, upgraded, needs_upgrade))
    backup.mkdir(parents=True)
    manifest = {"migration": "labels_v1_to_v2_frame_forward", "status": "backing_up",
                "created_at_utc": datetime.now(timezone.utc).isoformat(),
                "data_dir": str(root), "backup_dir": str(backup),
                "source_policy": "v1 global scene_use inherited by all frames; no initial keyframes",
                "files": []}
    manifest_path = backup / "manifest.json"
    atomic_json(manifest_path, manifest)
    try:
        for path, content, upgraded, needs_upgrade in snapshots:
            relative = path.relative_to(root)
            destination = backup / "originals" / relative
            backup_bytes(destination, content)
            if destination.read_bytes() != content:
                raise OSError("Backup verification failed: " + str(relative))
            original = json.loads(content)
            manifest["files"].append({"scene_id": original["scene_id"],
                                      "labels_file": relative.as_posix(),
                                      "backup_file": destination.relative_to(backup).as_posix(),
                                      "original_sha256": digest(content),
                                      "backup_sha256": digest(destination.read_bytes()),
                                      "original_revision": original["revision"],
                                      "new_revision": upgraded["revision"],
                                      "upgrade_required": needs_upgrade, "written": False})
        manifest["status"] = "backed_up"
        atomic_json(manifest_path, manifest)
        # Detect edits during backup before replacing the first label.
        for path, content, _, _ in snapshots:
            if path.read_bytes() != content:
                raise OSError("Labels changed during migration; stop the editor: " + str(path))
        manifest["status"] = "migrating"
        atomic_json(manifest_path, manifest)
        for entry, (path, content, upgraded, needs_upgrade) in zip(manifest["files"], snapshots):
            if needs_upgrade:
                if path.read_bytes() != content:
                    raise OSError("Labels changed during migration: " + str(path))
                atomic_json(path, upgraded)
                if json.loads(path.read_bytes()) != upgraded:
                    raise OSError("Migrated label verification failed: " + str(path))
                entry["written"] = True
            entry["result_sha256"] = digest(path.read_bytes())
            atomic_json(manifest_path, manifest)
        manifest["status"] = "complete"
        atomic_json(manifest_path, manifest)
    except Exception as exc:
        manifest["status"] = "failed"
        manifest["error"] = str(exc)
        atomic_json(manifest_path, manifest)
        raise
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, required=True)
    parser.add_argument("--backup-dir", type=Path, required=True)
    args = parser.parse_args()
    try:
        result = migrate(args.data_dir, args.backup_dir)
    except (EditorError, ValueError, OSError, KeyError) as exc:
        parser.exit(1, f"Migration failed: {exc}\n")
    print(json.dumps({"status": result["status"], "backed_up": len(result["files"]),
                      "upgraded": sum(entry["written"] for entry in result["files"]),
                      "manifest": str(args.backup_dir / "manifest.json")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
