"""Backend regression tests: python3 -m unittest discover -s tools/ego_pose_editor."""

import copy
from concurrent.futures import ThreadPoolExecutor
import http.client
import json
import math
from pathlib import Path
import tempfile
import threading
import unittest
from unittest import mock

try:
    from .core import EditorError, PoseStore, atomic_json, interpolate_pose, normalize_labels, safe_path
    from .server import make_server
    from . import migrate_frame_use
except ImportError:
    from core import EditorError, PoseStore, atomic_json, interpolate_pose, normalize_labels, safe_path
    from server import make_server
    import migrate_frame_use


class BundleCase(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.frames = [{"id": "f%d" % i, "image": "images/%d.jpg" % i, "time_s": time,
                        "timestamp_ns": str(1000000000 + int(time * 1e9)),
                        "original_pose": [37.4, 126.4, 90] if i != 2 else None,
                        "original_pose_source": "nav_fusion" if i != 2 else None,
                        "original_pose_status": "valid" if i != 2 else "missing"}
                       for i, time in enumerate([0, 1, 2, 4, 5])]
        self.labels = {"schema_version": 1, "scene_id": "sample", "scene_use": False, "revision": 0,
                       "frames": [{"id": f["id"], "images": f["image"], "time_s": f["time_s"],
                                   "timestamp_ns": f["timestamp_ns"], "pose": f["original_pose"],
                                   "pose_source": f["original_pose_source"], "manual_keyframe": False}
                                  for f in self.frames]}
        self.dataset = {"schema_version": 1, "satellite": {"image": "map/icn.jpg", "bounds_world": [0, 0, 1, 1], "zoom": 19},
                        "scenes": [{"id": "sample", "name": "Example", "source": "260112", "frame_count": 5,
                                    "frames_file": "scenes/sample/frames.json", "labels_file": "labels/sample.json"}]}
        atomic_json(self.root / "dataset.json", self.dataset)
        atomic_json(self.root / "scenes/sample/frames.json", self.frames)
        atomic_json(self.root / "labels/sample.json", self.labels)
        (self.root / "images").mkdir()
        for i in range(5):
            (self.root / "images" / ("%d.jpg" % i)).write_bytes(b"jpeg-test")
        (self.root / "map").mkdir()
        (self.root / "map/icn.jpg").write_bytes(b"map-test")
        self.store = PoseStore(self.root)

    def tearDown(self):
        self.directory.cleanup()

    def mutate(self, operation, **fields):
        revision = self.store.get_scene("sample")["labels"]["revision"]
        return self.store.mutate(operation, {"scene_id": "sample", "revision": revision, **fields})


class CoreTests(BundleCase):
    def test_original_pose_and_schema_preserved(self):
        self.assertEqual(self.store.get_dataset(), self.dataset)
        loaded = self.store.get_scene("sample")
        self.assertEqual(loaded["frames"], self.frames)
        self.assertEqual(loaded["labels"], normalize_labels(self.labels))
        before = (self.root / "scenes/sample/frames.json").read_bytes()
        result = self.mutate("edit", frame_id="f1", pose=[37.45, 126.43, 370])
        self.assertEqual(result["labels"]["frames"][1]["pose"], [37.45, 126.43, 10.0])
        self.assertTrue(result["labels"]["frames"][1]["manual_keyframe"])
        self.assertEqual(before, (self.root / "scenes/sample/frames.json").read_bytes())

    def test_time_weighted_mercator_heading_wrap_and_no_extrapolation(self):
        self.mutate("edit", frame_id="f1", pose=[37, 126, 350])
        self.mutate("edit", frame_id="f3", pose=[38, 127, 10])
        before = self.store.get_scene("sample")["labels"]
        result = self.mutate("interpolate")
        rows = result["labels"]["frames"]
        self.assertEqual(result["changed"], 1)
        self.assertEqual(rows[0], before["frames"][0])
        self.assertEqual(rows[4], before["frames"][4])
        self.assertEqual(rows[1], before["frames"][1])
        self.assertEqual(rows[3], before["frames"][3])
        self.assertAlmostEqual(rows[2]["pose"][1], 126 + 1 / 3, places=10)
        self.assertAlmostEqual(rows[2]["pose"][2], 350 + 20 / 3, places=10)
        y = lambda lat: math.asinh(math.tan(math.radians(lat)))
        expected = math.degrees(math.atan(math.sinh(y(37) + (y(38) - y(37)) / 3)))
        self.assertAlmostEqual(rows[2]["pose"][0], expected, places=10)
        self.assertFalse(rows[2]["manual_keyframe"])
        self.assertEqual(rows[2]["pose_source"], "interpolated")
        self.assertEqual(self.mutate("interpolate")["changed"], 0)

    def test_imported_nav_never_becomes_automatic_anchor_and_clear(self):
        self.assertEqual(self.mutate("interpolate")["changed"], 0)
        self.mutate("edit", frame_id="f1", pose=[37, 126, 350])
        self.assertEqual(self.mutate("interpolate")["changed"], 0)
        result = self.mutate("edit", frame_id="f1", pose=None)
        self.assertIsNone(result["labels"]["frames"][1]["pose"])
        self.assertFalse(result["labels"]["frames"][1]["manual_keyframe"])
        self.assertIsNone(result["labels"]["frames"][1]["pose_source"])
        restored = self.mutate("undo")["labels"]["frames"][1]
        self.assertEqual(restored["pose"], [37.0, 126.0, 350.0])
        self.assertTrue(restored["manual_keyframe"])

    def test_interpolation_undo_restores_nav_and_null_after_restart(self):
        self.mutate("edit", frame_id="f0", pose=[37, 126, 350])
        self.mutate("edit", frame_id="f4", pose=[38, 127, 10])
        before = self.store.get_scene("sample")["labels"]
        self.assertEqual(self.mutate("interpolate")["changed"], 3)
        self.store = PoseStore(self.root)
        undone = self.mutate("undo")["labels"]
        self.assertEqual(undone["frames"], before["frames"])
        self.assertEqual(undone["revision"], before["revision"] + 2)
        self.assertEqual(undone["frames"][1]["pose_source"], "nav_fusion")
        self.assertIsNone(undone["frames"][2]["pose"])
        self.assertNotIn("_undo_history", undone)

    def test_scene_use_undo_persisted_and_compact(self):
        self.mutate("scene-use", frame_id="f1", scene_use=True)
        disk = json.loads((self.root / "labels/sample.json").read_text())
        self.assertEqual(disk["_undo_history"][0]["patch_version"], 2)
        self.assertEqual(len(disk["_undo_history"][0]["frames"]), 4)
        self.store = PoseStore(self.root)
        self.assertTrue(self.store.get_scene("sample")["labels"]["scene_use"])
        self.assertFalse(self.mutate("undo")["labels"]["scene_use"])
        self.assertEqual(self.mutate("undo")["changed"], 0)

    def test_frame_usage_forward_boundaries_and_back_in_time_edit(self):
        self.mutate("scene-use", frame_id="f1", scene_use=True)
        rows = self.mutate("scene-use", frame_id="f3", scene_use=False)["labels"]["frames"]
        self.assertEqual([row["scene_use"] for row in rows], [False, True, True, False, False])
        before = self.store.get_scene("sample")["labels"]
        rows = self.mutate("scene-use", frame_id="f0", scene_use=True)["labels"]["frames"]
        self.assertEqual([row["scene_use"] for row in rows], [True, True, True, False, False])
        self.assertEqual(rows[1:], before["frames"][1:])
        self.mutate("scene-use", frame_id="f2", scene_use=False)
        rows = self.store.get_scene("sample")["labels"]["frames"]
        self.assertEqual([row["scene_use"] for row in rows], [True, True, False, False, False])
        self.assertEqual([row["scene_use_keyframe"] for row in rows], [True, True, True, True, False])

    def test_equal_value_creates_boundary_and_undo_restores_all_flags(self):
        initial = self.store.get_scene("sample")["labels"]
        result = self.mutate("scene-use", frame_id="f3", scene_use=False)
        self.assertEqual(result["changed"], 1)
        self.assertTrue(result["labels"]["frames"][3]["scene_use_keyframe"])
        self.assertEqual(self.mutate("scene-use", frame_id="f3", scene_use=False)["changed"], 0)
        self.mutate("scene-use", frame_id="f1", scene_use=True)
        self.store = PoseStore(self.root)
        rows = self.mutate("undo")["labels"]["frames"]
        self.assertTrue(rows[3]["scene_use_keyframe"])
        self.assertTrue(all(not row["scene_use"] for row in rows))
        self.assertEqual(self.mutate("undo")["labels"]["frames"], initial["frames"])

    def test_read_only_navigation_does_not_migrate_or_change_labels(self):
        original = (self.root / "labels/sample.json").read_bytes()
        for index in [4, 3, 1, 0, 2, 4]:
            loaded = self.store.get_scene("sample")
            self.store.media_path("sample", loaded["frames"][index]["id"])
            self.assertEqual(loaded["labels"]["schema_version"], 2)
        self.assertEqual((self.root / "labels/sample.json").read_bytes(), original)

    def test_usage_isolated_between_scenes(self):
        second = {**self.dataset["scenes"][0], "id": "other", "labels_file": "labels/other.json"}
        self.dataset["scenes"].append(second)
        atomic_json(self.root / "dataset.json", self.dataset)
        atomic_json(self.root / "labels/other.json", {**self.labels, "scene_id": "other"})
        self.store = PoseStore(self.root)
        original = (self.root / "labels/other.json").read_bytes()
        self.mutate("scene-use", frame_id="f0", scene_use=True)
        self.assertFalse(self.store.get_scene("other")["labels"]["scene_use"])
        self.assertEqual((self.root / "labels/other.json").read_bytes(), original)

    def test_pose_changes_and_interpolation_preserve_usage(self):
        self.mutate("scene-use", frame_id="f1", scene_use=True)
        self.mutate("scene-use", frame_id="f3", scene_use=False)
        keys = lambda rows: [(row["scene_use"], row["scene_use_keyframe"]) for row in rows]
        before = keys(self.store.get_scene("sample")["labels"]["frames"])
        self.mutate("edit", frame_id="f0", pose=[37, 126, 0])
        self.mutate("edit", frame_id="f4", pose=[38, 127, 90])
        self.mutate("interpolate")
        self.assertEqual(keys(self.store.get_scene("sample")["labels"]["frames"]), before)
        self.assertEqual(keys(self.mutate("undo")["labels"]["frames"]), before)

    def test_legacy_true_normalization_preserves_source_fields_and_history(self):
        legacy = copy.deepcopy(self.labels)
        legacy["scene_use"] = True
        legacy["custom_provenance"] = {"intrinsics": [1, 2, 3]}
        legacy["_undo_history"] = [{"frames": [], "scene_use": False}]
        original = copy.deepcopy(legacy)
        upgraded = normalize_labels(legacy)
        self.assertEqual(legacy, original)
        self.assertEqual(upgraded["revision"], 0)
        self.assertTrue(all(row["scene_use"] and not row["scene_use_keyframe"] for row in upgraded["frames"]))
        self.assertEqual(upgraded["custom_provenance"], legacy["custom_provenance"])
        self.assertEqual(upgraded["_undo_history"], legacy["_undo_history"])
        self.assertEqual(normalize_labels(upgraded), upgraded)

    def test_legacy_global_and_pose_undo_interleaved_with_new_edits(self):
        legacy = copy.deepcopy(self.labels)
        old_row = copy.deepcopy(legacy["frames"][0])
        legacy["frames"][0].update(pose=[38, 127, 123], pose_source="manual", manual_keyframe=True)
        legacy["scene_use"] = True
        legacy["revision"] = 2
        legacy["_undo_history"] = [{"frames": [{"index": 0, "previous": old_row}]},
                                    {"frames": [], "scene_use": False}]
        atomic_json(self.root / "labels/sample.json", legacy)
        self.mutate("scene-use", frame_id="f2", scene_use=False)
        self.mutate("edit", frame_id="f4", pose=[37, 126, 23])
        self.mutate("undo")  # New pose edit preserves usage markers.
        rows = self.store.get_scene("sample")["labels"]["frames"]
        self.assertEqual([row["scene_use"] for row in rows], [True, True, False, False, False])
        self.mutate("undo")  # New usage edit restores the inherited true values.
        rows = self.mutate("undo")["labels"]["frames"]  # Legacy global false.
        self.assertTrue(all(not row["scene_use"] and not row["scene_use_keyframe"] for row in rows))
        restored = self.mutate("undo")["labels"]["frames"]
        self.assertEqual(restored[0]["pose"], old_row["pose"])
        self.assertTrue(all(not row["scene_use"] and not row["scene_use_keyframe"] for row in restored))

    def test_legacy_pose_undo_preserves_missing_usage_flags(self):
        legacy = copy.deepcopy(self.labels)
        previous = copy.deepcopy(legacy["frames"][0])
        legacy["scene_use"] = True
        legacy["frames"][0]["pose"] = [38, 127, 0]
        legacy["_undo_history"] = [{"frames": [{"index": 0, "previous": previous}]}]
        atomic_json(self.root / "labels/sample.json", legacy)
        rows = self.mutate("undo")["labels"]["frames"]
        self.assertTrue(all(row["scene_use"] for row in rows))
        self.assertEqual(rows[0]["pose"], previous["pose"])

    def test_scene_use_invalid_or_conflicting_requests_never_write(self):
        original = (self.root / "labels/sample.json").read_bytes()
        for fields, status in [({"scene_use": True}, 400),
                               ({"scene_use": True, "frame_id": None}, 400),
                               ({"scene_use": True, "frame_id": True}, 400),
                               ({"scene_use": True, "frame_id": "missing"}, 404),
                               ({"scene_use": 1, "frame_id": "f0"}, 400)]:
            with self.subTest(fields=fields), self.assertRaises(EditorError) as caught:
                self.mutate("scene-use", **fields)
            self.assertEqual(caught.exception.status, status)
        with self.assertRaises(EditorError) as caught:
            self.store.mutate("scene-use", {"scene_id": "sample", "revision": 10, "frame_id": "f0", "scene_use": True})
        self.assertEqual(caught.exception.status, 409)
        self.assertEqual((self.root / "labels/sample.json").read_bytes(), original)

    def test_undo_bounded_and_point_edits_store_one_row(self):
        for heading in range(55):
            self.mutate("edit", frame_id="f0", pose=[37, 126, heading])
        disk = json.loads((self.root / "labels/sample.json").read_text())
        self.assertEqual(len(disk["_undo_history"]), 50)
        self.assertTrue(all(len(patch["frames"]) == 1 for patch in disk["_undo_history"]))
        for _ in range(50):
            self.assertEqual(self.mutate("undo")["changed"], 1)
        self.assertEqual(self.mutate("undo")["changed"], 0)

    def test_conflict_and_concurrent_same_revision(self):
        payload = {"scene_id": "sample", "revision": 0, "frame_id": "f1", "pose": [37, 126, 0]}
        def edit():
            try:
                self.store.mutate("edit", payload)
                return 200
            except EditorError as exc:
                return exc.status
        with ThreadPoolExecutor(max_workers=2) as pool:
            self.assertEqual(sorted(pool.map(lambda _: edit(), range(2))), [200, 409])

    def test_bad_inputs_do_not_change_file(self):
        original = (self.root / "labels/sample.json").read_bytes()
        poses = [[91, 0, 0], [0, 181, 0], [True, 0, 0], [0, 0, float("nan")], [0, 0, float("inf")], [0, 0], "bad"]
        for pose in poses:
            with self.subTest(pose=pose), self.assertRaises(EditorError):
                self.mutate("edit", frame_id="f0", pose=pose)
        for operation, fields in [("edit", {"frame_id": "missing", "pose": None}), ("scene-use", {"scene_use": 1}), ("edit", {"frame_id": "f0"})]:
            with self.assertRaises(EditorError):
                self.mutate(operation, **fields)
        for revision in [-1, True, "0", None]:
            with self.assertRaises(EditorError):
                self.store.mutate("undo", {"scene_id": "sample", "revision": revision})
        with self.assertRaises(EditorError) as context:
            self.store.get_scene("unknown")
        self.assertEqual(context.exception.status, 404)
        self.assertEqual(original, (self.root / "labels/sample.json").read_bytes())

    def test_atomic_replace_failure_retains_labels_and_history(self):
        original = (self.root / "labels/sample.json").read_bytes()
        with mock.patch("os.replace", side_effect=OSError("disk failure")):
            with self.assertRaises(OSError):
                self.mutate("edit", frame_id="f0", pose=[37, 126, 90])
        self.assertEqual(original, (self.root / "labels/sample.json").read_bytes())
        self.assertEqual(list((self.root / "labels").glob(".pose-*")), [])

    def test_usage_atomic_failure_retains_entire_propagation_and_history(self):
        self.mutate("scene-use", frame_id="f3", scene_use=False)
        original = (self.root / "labels/sample.json").read_bytes()
        with mock.patch("os.replace", side_effect=OSError("disk failure")):
            with self.assertRaises(OSError):
                self.mutate("scene-use", frame_id="f1", scene_use=True)
        self.assertEqual((self.root / "labels/sample.json").read_bytes(), original)
        self.assertEqual(list((self.root / "labels").glob(".pose-*")), [])

    def test_paths_and_explicit_external_media(self):
        for path in ["../secret", "/etc/passwd", "map/../../secret", ""]:
            with self.assertRaises(EditorError):
                safe_path(self.root, path)
        with tempfile.TemporaryDirectory() as external:
            image = Path(external) / "external.jpg"
            image.write_bytes(b"external-image")
            (self.root / "images/linked.jpg").symlink_to(image)
            with self.assertRaises(EditorError):
                safe_path(self.root, "images/linked.jpg")
            for image_path in [str(image), "images/linked.jpg"]:
                self.frames[0]["image"] = image_path
                atomic_json(self.root / "scenes/sample/frames.json", self.frames)
                self.assertEqual(self.store.media_path("sample", "f0").read_bytes(), b"external-image")
        self.frames[0]["image"] = "../not-explicitly-allowed"
        atomic_json(self.root / "scenes/sample/frames.json", self.frames)
        with self.assertRaises(EditorError):
            self.store.media_path("sample", "f0")

    def test_date_line_and_heading_reverse_wrap(self):
        pose = interpolate_pose([0, 179, 10], [0, -179, 350], .5)
        self.assertAlmostEqual(abs(pose[1]), 180)
        self.assertAlmostEqual(pose[2], 0)


class MigrationTests(BundleCase):
    def add_second_scene(self):
        second = {**self.dataset["scenes"][0], "id": "other", "labels_file": "labels/other.json"}
        self.dataset["scenes"].append(second)
        atomic_json(self.root / "dataset.json", self.dataset)
        document = copy.deepcopy(self.labels)
        document.update(scene_id="other", scene_use=True, revision=34,
                        custom={"source": "unchanged", "intrinsics": [[1, 0], [0, 1]]},
                        _undo_history=[{"frames": [], "scene_use": False}])
        document["frames"][0].update(pose=[37.5, 126.4, 10], manual_keyframe=True)
        atomic_json(self.root / "labels/other.json", document)

    def test_migration_backs_up_all_before_writes_and_preserves_fields(self):
        self.add_second_scene()
        originals = {scene["labels_file"]: (self.root / scene["labels_file"]).read_bytes()
                     for scene in self.dataset["scenes"]}
        frame_original = (self.root / "scenes/sample/frames.json").read_bytes()
        with tempfile.TemporaryDirectory() as external:
            backup = Path(external) / "backup"
            real_atomic = migrate_frame_use.atomic_json
            def checked_write(path, value):
                if Path(path).parent == self.root / "labels":
                    for relative, content in originals.items():
                        self.assertEqual((backup / "originals" / relative).read_bytes(), content)
                return real_atomic(path, value)
            with mock.patch.object(migrate_frame_use, "atomic_json", side_effect=checked_write):
                manifest = migrate_frame_use.migrate(self.root, backup)
            self.assertEqual(manifest["status"], "complete")
            self.assertEqual(sum(row["written"] for row in manifest["files"]), 2)
            for relative, content in originals.items():
                document = json.loads(content)
                expected = normalize_labels(document)
                expected["revision"] += 1
                self.assertEqual(json.loads((self.root / relative).read_bytes()), expected)
                self.assertEqual((backup / "originals" / relative).read_bytes(), content)
            self.assertEqual((self.root / "scenes/sample/frames.json").read_bytes(), frame_original)
            with self.assertRaises(ValueError):
                migrate_frame_use.migrate(self.root, backup)
            second_backup = Path(external) / "second-backup"
            manifest = migrate_frame_use.migrate(self.root, second_backup)
            self.assertTrue(all(not row["written"] for row in manifest["files"]))
            self.store = PoseStore(self.root)
            self.assertEqual(self.store.get_scene("sample")["labels"]["revision"], 1)
            with self.assertRaises(EditorError) as caught:
                self.store.mutate("scene-use", {"scene_id": "sample", "revision": 0,
                                                 "frame_id": "f0", "scene_use": True})
            self.assertEqual(caught.exception.status, 409)

    def test_backup_failure_never_changes_any_original(self):
        self.add_second_scene()
        originals = {scene["labels_file"]: (self.root / scene["labels_file"]).read_bytes()
                     for scene in self.dataset["scenes"]}
        with tempfile.TemporaryDirectory() as external:
            backup = Path(external) / "backup"
            real_backup = migrate_frame_use.backup_bytes
            def fail_second(path, content):
                if Path(path).name == "other.json":
                    raise OSError("backup storage unavailable")
                real_backup(path, content)
            with mock.patch.object(migrate_frame_use, "backup_bytes", side_effect=fail_second):
                with self.assertRaises(OSError):
                    migrate_frame_use.migrate(self.root, backup)
            self.assertEqual(json.loads((backup / "manifest.json").read_bytes())["status"], "failed")
        for relative, content in originals.items():
            self.assertEqual((self.root / relative).read_bytes(), content)

    def test_concurrent_change_detected_before_first_write(self):
        original = (self.root / "labels/sample.json").read_bytes()
        with tempfile.TemporaryDirectory() as external:
            backup = Path(external) / "backup"
            real_backup = migrate_frame_use.backup_bytes
            def concurrent_change(path, content):
                real_backup(path, content)
                changed = json.loads(content)
                changed["revision"] = 9
                atomic_json(self.root / "labels/sample.json", changed)
            with mock.patch.object(migrate_frame_use, "backup_bytes", side_effect=concurrent_change):
                with self.assertRaisesRegex(OSError, "changed during migration"):
                    migrate_frame_use.migrate(self.root, backup)
            self.assertEqual((backup / "originals/labels/sample.json").read_bytes(), original)
        current = json.loads((self.root / "labels/sample.json").read_bytes())
        self.assertEqual(current["revision"], 9)
        self.assertEqual(current["schema_version"], 1)


class HTTPTests(BundleCase):
    def setUp(self):
        super().setUp()
        self.web = self.root / "web"
        self.web.mkdir()
        (self.web / "index.html").write_text("<html>editor</html>")
        self.server = make_server(self.root, 0, self.web)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
        super().tearDown()

    def request(self, method, path, value=None, headers=None):
        connection = http.client.HTTPConnection("127.0.0.1", self.server.server_port, timeout=5)
        request_headers = {"Content-Type": "application/json"}
        request_headers.update(headers or {})
        body = json.dumps(value) if value is not None else None
        connection.request(method, path, body, request_headers)
        response = connection.getresponse()
        status, content = response.status, response.read()
        connection.close()
        return status, content

    def test_roundtrip_and_revision_conflict(self):
        self.assertEqual(self.request("GET", "/")[0], 200)
        self.assertEqual(self.request("GET", "/api/dataset")[0], 200)
        status, body = self.request("GET", "/api/scene?id=sample")
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(body)["labels"]["revision"], 0)
        self.assertEqual(self.request("GET", "/media?scene=sample&frame=f0"), (200, b"jpeg-test"))
        self.assertEqual(self.request("GET", "/data/map/icn.jpg"), (200, b"map-test"))
        payload = {"scene_id": "sample", "revision": 0, "frame_id": "f0", "pose": [37, 126, 90]}
        origin = "http://127.0.0.1:%d" % self.server.server_port
        self.assertEqual(self.request("POST", "/api/edit", payload, {"Origin": origin})[0], 200)
        self.assertEqual(self.request("POST", "/api/edit", payload)[0], 409)
        self.assertEqual(self.request("POST", "/api/scene-use", {"scene_id": "sample", "revision": 1, "frame_id": "f0", "scene_use": True})[0], 200)
        self.assertEqual(self.request("POST", "/api/undo", {"scene_id": "sample", "revision": 2})[0], 200)

    def test_cross_origin_content_type_host_and_path_rejections(self):
        payload = {"scene_id": "sample", "revision": 0, "frame_id": "f0", "scene_use": True}
        for headers in [{"Origin": "https://evil.invalid"}, {"Origin": "null"}, {"Sec-Fetch-Site": "cross-site"}, {"Host": "evil.invalid:%d" % self.server.server_port}]:
            with self.subTest(headers=headers):
                self.assertEqual(self.request("POST", "/api/scene-use", payload, headers)[0], 403)
        self.assertEqual(self.request("POST", "/api/scene-use", payload, {"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(self.request("GET", "/api/dataset", headers={"Host": "evil.invalid"})[0], 403)
        for path in ["/data/%2e%2e/dataset.json", "/data//etc/passwd", "/%2e%2e/core.py", "/api/scene?id=unknown", "/media?scene=sample&frame=unknown"]:
            with self.subTest(path=path):
                self.assertTrue(400 <= self.request("GET", path)[0] < 500)
        self.assertEqual(self.request("POST", "/api/scene-use", [1, 2])[0], 400)
        self.assertEqual(self.store.get_scene("sample")["labels"]["revision"], 0)

    def test_usage_requires_explicit_frame_and_roundtrips_per_frame(self):
        original = (self.root / "labels/sample.json").read_bytes()
        base = {"scene_id": "sample", "revision": 0, "scene_use": True}
        self.assertEqual(self.request("POST", "/api/scene-use", base)[0], 400)
        self.assertEqual(self.request("POST", "/api/scene-use", {**base, "frame_id": "missing"})[0], 404)
        self.assertEqual((self.root / "labels/sample.json").read_bytes(), original)
        status, body = self.request("POST", "/api/scene-use", {**base, "frame_id": "f2"})
        self.assertEqual(status, 200)
        labels = json.loads(body)["labels"]
        self.assertEqual([row["scene_use"] for row in labels["frames"]], [False, False, True, True, True])
        self.assertEqual(labels["schema_version"], 2)
        self.assertEqual(labels["scene_use_scope"], "frame_forward")
        self.assertTrue(labels["scene_use"])
        self.assertEqual(self.request("POST", "/api/scene-use", {**base, "frame_id": "f2"})[0], 409)

    def test_lan_binding_requires_explicit_host_and_same_origin(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
        self.server = make_server(self.root, 0, self.web, host="0.0.0.0",
                                  allowed_hosts=["192.168.0.19", "albert-srv"])
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        port = self.server.server_port
        self.assertEqual(self.server.server_address[0], "0.0.0.0")
        for name in ["127.0.0.1", "localhost", "[::1]", "192.168.0.19", "albert-srv"]:
            with self.subTest(name=name):
                self.assertEqual(self.request("GET", "/api/dataset", headers={"Host": "%s:%d" % (name, port)})[0], 200)
        for host in ["evil.invalid:%d" % port, "192.168.0.22:%d" % port, "192.168.0.19", "192.168.0.19:%d" % (port + 1), "albert-srv:%d?bad" % port]:
            with self.subTest(host=host):
                self.assertEqual(self.request("GET", "/api/dataset", headers={"Host": host})[0], 403)
        host = "192.168.0.19:%d" % port
        payload = {"scene_id": "sample", "revision": 0, "frame_id": "f0", "scene_use": True}
        for origin in ["http://evil.invalid", "http://albert-srv:%d" % port, "https://" + host]:
            with self.subTest(origin=origin):
                self.assertEqual(self.request("POST", "/api/scene-use", payload, {"Host": host, "Origin": origin})[0], 403)
        self.assertEqual(self.request("POST", "/api/scene-use", payload,
                                      {"Host": "evil.invalid:%d" % port, "Origin": "http://evil.invalid:%d" % port})[0], 403)
        self.assertEqual(self.request("POST", "/api/scene-use", payload,
                                      {"Host": host, "Origin": "http://" + host})[0], 200)


if __name__ == "__main__":
    unittest.main()
