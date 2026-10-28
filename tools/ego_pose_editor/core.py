"""Persistence and interpolation for the local ego-pose editor (stdlib only)."""

import copy
import json
import math
import os
from pathlib import Path
import tempfile
import threading


class EditorError(Exception):
    def __init__(self, message, status=400):
        super().__init__(message)
        self.status = status


def safe_path(root, relative):
    """Resolve a bundle/web path, rejecting absolute paths and symlink escapes."""
    if not isinstance(relative, str) or not relative or "\x00" in relative:
        raise EditorError("Invalid file path")
    candidate = Path(relative)
    if candidate.is_absolute() or ".." in candidate.parts:
        raise EditorError("Path escapes the data directory", 403)
    root = Path(root).resolve()
    path = (root / candidate).resolve()
    if not path.is_relative_to(root):
        raise EditorError("Path escapes the data directory", 403)
    return path


def finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def validate_pose(pose):
    if pose is None:
        return None
    if not isinstance(pose, list) or len(pose) != 3 or not all(finite_number(v) for v in pose):
        raise EditorError("pose must be null or [latitude, longitude, heading] with finite numbers")
    lat, lon, heading = pose
    if not -90 <= lat <= 90 or not -180 <= lon <= 180:
        raise EditorError("Latitude/longitude must be within WGS84 bounds")
    return [float(lat), float(lon), float(heading) % 360.0]


def interpolate_pose(a, b, ratio):
    """Interpolate normalized Web Mercator coordinates and the shortest heading arc."""
    max_lat = 85.0511287798066

    def project(pose):
        lat = max(-max_lat, min(max_lat, pose[0]))
        return pose[1] / 360.0, math.asinh(math.tan(math.radians(lat))) / (2 * math.pi)

    ax, ay = project(a)
    bx, by = project(b)
    # The longitude wrap also takes the short path across the date line.
    dx = (bx - ax + 0.5) % 1.0 - 0.5
    x = ax + dx * ratio
    y = ay + (by - ay) * ratio
    lat = math.degrees(math.atan(math.sinh(y * 2 * math.pi)))
    lon = (x * 360.0 + 180.0) % 360.0 - 180.0
    delta = (b[2] - a[2] + 180.0) % 360.0 - 180.0
    return [lat, lon, (a[2] + delta * ratio) % 360.0]


def atomic_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, prefix=".pose-", suffix=".tmp", delete=False) as handle:
            temporary = handle.name
            json.dump(value, handle, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
        temporary = None
        if hasattr(os, "O_DIRECTORY"):
            descriptor = os.open(str(path.parent), os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
    finally:
        if temporary is not None:
            try:
                os.unlink(temporary)
            except FileNotFoundError:
                pass


def _read_json(path):
    try:
        with Path(path).open(encoding="utf-8") as handle:
            return json.load(handle)
    except FileNotFoundError as exc:
        raise EditorError("File not found: " + Path(path).name, 404) from exc
    except (ValueError, OSError) as exc:
        raise EditorError("Cannot read JSON: " + Path(path).name, 500) from exc


def normalize_labels(document):
    """Return schema-v2 labels without modifying the input or writing to disk.

    The top-level scene_use is only an aggregate for consumers listing scenes;
    frame rows are authoritative. Legacy global selections apply to every row.
    Undo history is retained verbatim and interpreted by its patch version.
    """
    if (not isinstance(document, dict) or type(document.get("schema_version")) is not int
            or document["schema_version"] not in (1, 2)):
        raise EditorError("Unsupported labels schema", 500)
    if type(document.get("scene_use")) is not bool or not isinstance(document.get("frames"), list):
        raise EditorError("Invalid labels document", 500)
    result = copy.deepcopy(document)
    legacy = document["schema_version"] == 1
    if not legacy and document.get("scene_use_scope") != "frame_forward":
        raise EditorError("Invalid scene_use scope", 500)
    for row in result["frames"]:
        if not isinstance(row, dict):
            raise EditorError("Invalid frame labels", 500)
        if legacy:
            row["scene_use"] = document["scene_use"]
            row["scene_use_keyframe"] = False
        elif type(row.get("scene_use")) is not bool or type(row.get("scene_use_keyframe")) is not bool:
            raise EditorError("Invalid frame scene_use flags", 500)
    result["schema_version"] = 2
    result["scene_use_scope"] = "frame_forward"
    result["scene_use"] = any(row["scene_use"] for row in result["frames"])
    return result


class PoseStore:
    """One-process, thread-safe store; labels and bounded undo are one atomic file."""

    def __init__(self, data_dir):
        self.root = Path(data_dir).resolve()
        self.lock = threading.RLock()
        self.dataset = _read_json(self.root / "dataset.json")
        if not isinstance(self.dataset, dict) or self.dataset.get("schema_version") != 1:
            raise EditorError("Unsupported dataset schema")
        self.scenes = {}
        label_paths = set()
        for scene in self.dataset.get("scenes", []):
            if not isinstance(scene, dict) or not isinstance(scene.get("id"), str) or not scene["id"]:
                raise EditorError("Invalid scene entry")
            if scene["id"] in self.scenes:
                raise EditorError("Duplicate scene ID")
            frames_path = safe_path(self.root, scene.get("frames_file"))
            label_path = safe_path(self.root, scene.get("labels_file"))
            if label_path == frames_path or label_path == self.root / "dataset.json" or label_path in label_paths:
                raise EditorError("Each scene needs a distinct labels file")
            label_paths.add(label_path)
            self.scenes[scene["id"]] = scene
        frame_paths = {safe_path(self.root, scene["frames_file"]) for scene in self.scenes.values()}
        if frame_paths & label_paths:
            raise EditorError("Labels cannot overwrite any original frame manifest")

    def _scene(self, scene_id):
        if not isinstance(scene_id, str) or scene_id not in self.scenes:
            raise EditorError("Unknown scene", 404)
        return self.scenes[scene_id]

    def _frames(self, scene):
        frames = _read_json(safe_path(self.root, scene["frames_file"]))
        if not isinstance(frames, list):
            raise EditorError("Frame manifest must be a list", 500)
        identifiers = set()
        previous = -math.inf
        for frame in frames:
            if not isinstance(frame, dict) or not isinstance(frame.get("id"), (str, int)) or isinstance(frame.get("id"), bool):
                raise EditorError("Invalid frame ID", 500)
            identifier = str(frame["id"])
            if identifier in identifiers:
                raise EditorError("Duplicate frame ID", 500)
            identifiers.add(identifier)
            time = frame.get("time_s")
            if not finite_number(time) or time < previous:
                raise EditorError("Frame times must be finite and ordered", 500)
            previous = time
        return frames

    def _load(self, scene):
        frames = self._frames(scene)
        document = _read_json(safe_path(self.root, scene["labels_file"]))
        if not isinstance(document, dict) or document.get("scene_id") != scene["id"]:
            raise EditorError("Labels do not match scene", 500)
        if type(document.get("revision")) is not int or document["revision"] < 0:
            raise EditorError("Invalid label revision", 500)
        document = normalize_labels(document)
        label_ids = [str(frame.get("id")) for frame in document["frames"] if isinstance(frame, dict)]
        if label_ids != [str(frame["id"]) for frame in frames]:
            raise EditorError("Labels must preserve the original frame order and IDs", 500)
        history = document.get("_undo_history", [])
        if not isinstance(history, list):
            raise EditorError("Invalid undo history", 500)
        return frames, document

    @staticmethod
    def public(document):
        return copy.deepcopy({key: value for key, value in document.items() if key != "_undo_history"})

    def get_dataset(self):
        return copy.deepcopy(self.dataset)

    def get_scene(self, scene_id):
        with self.lock:
            scene = self._scene(scene_id)
            frames, document = self._load(scene)
            return {"scene": copy.deepcopy(scene), "frames": frames, "labels": self.public(document)}

    def media_path(self, scene_id, frame_id):
        with self.lock:
            scene = self._scene(scene_id)
            for frame in self._frames(scene):
                if str(frame["id"]) == str(frame_id):
                    image = frame.get("image")
                    if not isinstance(image, str) or "\x00" in image:
                        raise EditorError("Invalid image path", 500)
                    # Only explicit image entries may point outside the bundle (link mode).
                    path = Path(image)
                    if path.is_absolute():
                        return path.resolve()
                    if ".." in path.parts:
                        raise EditorError("Invalid image path", 403)
                    return (self.root / path).resolve()
            raise EditorError("Unknown frame", 404)

    def mutate(self, operation, payload):
        if not isinstance(payload, dict):
            raise EditorError("Request must be a JSON object")
        with self.lock:
            scene = self._scene(payload.get("scene_id"))
            frames, before = self._load(scene)
            revision = payload.get("revision")
            if type(revision) is not int or revision < 0:
                raise EditorError("revision must be a nonnegative integer")
            if revision != before["revision"]:
                raise EditorError("Revision conflict; reload the scene before editing", 409)
            document = self.public(before)
            history = before.get("_undo_history", [])[-50:]
            changed = 0
            if operation == "edit":
                frame_id = payload.get("frame_id")
                if not isinstance(frame_id, (str, int)) or isinstance(frame_id, bool):
                    raise EditorError("frame_id is required")
                if "pose" not in payload:
                    raise EditorError("pose is required")
                pose = validate_pose(payload["pose"])
                target = next((f for f in document["frames"] if str(f["id"]) == str(frame_id)), None)
                if target is None:
                    raise EditorError("Unknown frame", 404)
                updates = {"pose": pose, "pose_source": "manual" if pose is not None else None, "manual_keyframe": pose is not None}
                if any(target.get(key) != value for key, value in updates.items()):
                    target.update(updates)
                    changed = 1
            elif operation == "scene-use":
                frame_id = payload.get("frame_id")
                if not isinstance(frame_id, (str, int)) or isinstance(frame_id, bool):
                    raise EditorError("frame_id is required")
                if type(payload.get("scene_use")) is not bool:
                    raise EditorError("scene_use must be a boolean")
                index = next((i for i, row in enumerate(document["frames"])
                              if str(row["id"]) == str(frame_id)), None)
                if index is None:
                    raise EditorError("Unknown frame", 404)
                for position in range(index, len(document["frames"])):
                    row = document["frames"][position]
                    if position > index and row["scene_use_keyframe"]:
                        break
                    updates = {"scene_use": payload["scene_use"]}
                    if position == index:
                        updates["scene_use_keyframe"] = True
                    if any(row[key] != value for key, value in updates.items()):
                        row.update(updates)
                        changed += 1
            elif operation == "interpolate":
                anchors = [i for i, f in enumerate(document["frames"]) if f.get("manual_keyframe") and f.get("pose") is not None]
                for first, last in zip(anchors, anchors[1:]):
                    start, end = frames[first]["time_s"], frames[last]["time_s"]
                    if end <= start:
                        raise EditorError("Manual keyframes must have distinct increasing times")
                    a = validate_pose(document["frames"][first]["pose"])
                    b = validate_pose(document["frames"][last]["pose"])
                    for index in range(first + 1, last):
                        pose = interpolate_pose(a, b, (frames[index]["time_s"] - start) / (end - start))
                        target = document["frames"][index]
                        updates = {"pose": pose, "pose_source": "interpolated", "manual_keyframe": False}
                        if any(target.get(key) != value for key, value in updates.items()):
                            target.update(updates)
                            changed += 1
            elif operation == "undo":
                if history:
                    patch = history[-1]
                    for row in patch.get("frames", []):
                        current = document["frames"][row["index"]]
                        restored = copy.deepcopy(row["previous"])
                        # Legacy pose history predates frame usage flags.
                        for key in ("scene_use", "scene_use_keyframe"):
                            if key not in restored:
                                restored[key] = current[key]
                        document["frames"][row["index"]] = restored
                    if patch.get("patch_version") != 2 and "scene_use" in patch:
                        for row in document["frames"]:
                            row["scene_use"] = patch["scene_use"]
                            row["scene_use_keyframe"] = False
                    history = history[:-1]
                    changed = 1
            else:
                raise EditorError("Unknown operation", 404)
            document["scene_use"] = any(row["scene_use"] for row in document["frames"])
            if changed:
                if operation != "undo":
                    # Small point edits store one previous row, not a full-scene snapshot.
                    patch = {"patch_version": 2, "frames": [{"index": index, "previous": old} for index, (old, new) in enumerate(zip(before["frames"], document["frames"])) if old != new]}
                    history = (history + [patch])[-50:]
                document["revision"] = before["revision"] + 1
                document["_undo_history"] = history
                atomic_json(safe_path(self.root, scene["labels_file"]), document)
            return {"labels": self.public(document), "changed": changed}
