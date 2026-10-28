"""Small real-image fixtures verify portable preparation and coordinate/time contracts."""

import json
import math
from pathlib import Path
import tempfile
import unittest

from PIL import Image

try:
    from . import prepare
except ImportError:
    import prepare


class PrepareTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)

    def tearDown(self):
        self.temporary.cleanup()

    def image(self, path, color="red", size=(16, 16)):
        path.parent.mkdir(parents=True, exist_ok=True)
        Image.new("RGB", size, color).save(path)
        return path

    def test_numeric_order_and_legacy_cadence(self):
        folder = self.root / "legacy"
        for name in ("000000010.jpg", "000000002.jpg", "000000001.jpg"):
            self.image(folder / name)
        images = prepare.discover_images(folder)
        self.assertEqual([path.name for path in images], ["000000001.jpg", "000000002.jpg", "000000010.jpg"])
        times, stamps, source = prepare.frame_times(images)
        self.assertEqual(times, [0, 1, 2])
        self.assertEqual(stamps, [None] * 3)
        self.assertEqual(source, "user_confirmed_1s_nominal")

    def test_epoch_precision_retains_nanoseconds(self):
        paths = [Path("1768196860640677776.jpeg"), Path("1768196860640677787.jpeg")]
        times, stamps, source = prepare.frame_times(paths)
        self.assertEqual(times, [0, 11 / 1_000_000_000])
        self.assertEqual(stamps[0], "1768196860640677776")
        self.assertEqual(source, "epoch_ns_filename")

    def test_projection_and_satellite_overview_bounds(self):
        size = 256 * 2 ** 19
        self.assertEqual(prepare.world_pixel(0, 0), (size / 2, size / 2))
        x, y = prepare.world_pixel(37.46, 126.44)
        self.assertAlmostEqual(math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / size)))), 37.46)
        satellite = self.root / "satellite"
        self.image(satellite / "satellite_0_0.png", "red")
        longitude = 8 / size * 360
        self.image(satellite / f"satellite_0_{longitude}.png", "blue")
        output = self.root / "bundle"
        result = prepare.prepare_satellite(satellite, output, overview_size=64)
        self.assertEqual(result["overview_size"], [24, 16])
        self.assertEqual(result["bounds_world"], [size / 2 - 8, size / 2 - 8, size / 2 + 16, size / 2 + 8])
        with Image.open(output / result["image"]) as image:
            self.assertGreater(image.getpixel((2, 8))[0], 240)
            self.assertGreater(image.getpixel((21, 8))[2], 240)
        self.assertEqual(len(result["tiles"]), 2)
        for tile in result["tiles"]:
            self.assertTrue((output / tile["image"]).is_file())

    def fixture(self):
        thorlane = self.root / "thorlane"
        self.image(thorlane / "legacy scene" / "images/front_1/000000001.jpg")
        self.image(thorlane / "legacy scene" / "images/front_2/000000002.jpg")
        icn = self.root / "icn"
        front = icn / "samples/260112" / prepare.NEW_SCENE / "front"
        names = ["1768196860640677776.jpg", "1768196861640677787.jpg"]
        for name in names:
            self.image(front / name, "green")
        annotation_file = icn / "annos/dcv/260112" / prepare.NEW_SCENE / "front/gt_meta.json"
        records = [{"images": f"260112/{prepare.NEW_SCENE}/front/{names[0]}", "pose": None,
                    "pose_source": None, "pose_status": "outside_nav_recording"},
                   {"images": f"260112/{prepare.NEW_SCENE}/front/{names[1]}", "pose": [37.46, 126.44, 359],
                    "pose_source": "/thor/sensor/nav/nav_fusion", "pose_status": "valid"}]
        prepare.write_json(annotation_file, records)
        satellite = self.root / "satellite"
        self.image(satellite / "satellite_37.46_126.44.png")
        return thorlane, icn, satellite, annotation_file

    def test_full_portable_bundle_preserves_null_and_original_sources(self):
        thorlane, icn, satellite, annotation = self.fixture()
        original = annotation.read_bytes()
        output = self.root / "portable"
        manifest = prepare.prepare(thorlane, icn, satellite, output, overview_size=64)
        self.assertEqual([scene["frame_count"] for scene in manifest["scenes"]], [2, 2])
        scene = manifest["scenes"][-1]
        frames = json.loads((output / scene["frames_file"]).read_text())
        labels = json.loads((output / scene["labels_file"]).read_text())
        self.assertFalse(labels["scene_use"])
        self.assertEqual(labels["schema_version"], 2)
        self.assertEqual(labels["scene_use_scope"], "frame_forward")
        self.assertTrue(all(row["scene_use"] is False and row["scene_use_keyframe"] is False
                            for row in labels["frames"]))
        self.assertEqual(labels["revision"], 0)
        self.assertIsNone(labels["frames"][0]["pose"])
        self.assertEqual(frames[0]["original_pose_status"], "outside_nav_recording")
        self.assertEqual(labels["frames"][1]["pose"], [37.46, 126.44, 359])
        self.assertEqual(labels["frames"][1]["pose_source"], "nav_fusion")
        self.assertEqual(frames[1]["original_pose_source"], "/thor/sensor/nav/nav_fusion")
        self.assertEqual(labels["frames"][0]["timestamp_ns"], "1768196860640677776")
        for scene in manifest["scenes"]:
            for frame in json.loads((output / scene["frames_file"]).read_text()):
                self.assertFalse(Path(frame["image"]).is_absolute())
                self.assertTrue((output / frame["image"]).is_file())
        self.assertEqual(annotation.read_bytes(), original)
        with self.assertRaisesRegex(ValueError, "preserve edits"):
            prepare.prepare(thorlane, icn, satellite, output)

    def test_link_mode_does_not_copy_front_images(self):
        folder = self.root / "source"
        image = self.image(folder / "000000001.jpg")
        output = self.root / "linked"
        scene = prepare.prepare_scene(folder, "thorlane", "same name", output, "link")
        frames = json.loads((output / scene["frames_file"]).read_text())
        self.assertEqual(frames[0]["image"], str(image.resolve()))
        self.assertFalse((output / "images").exists())
        self.assertNotEqual(prepare.scene_id("thorlane", "same name"), prepare.scene_id("thorlane", "same/name"))


if __name__ == "__main__":
    unittest.main()
