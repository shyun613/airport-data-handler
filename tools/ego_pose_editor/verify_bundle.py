#!/usr/bin/env python3
"""Read-only verification of a complete, standalone annotation bundle.

Checks portable file paths, every initial pose against frame imports, media
decoding samples, HTTP serving and real-data browser rendering. This program
never submits edits. Developer-only dependencies: Pillow and Playwright.
"""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time
import urllib.request

from PIL import Image
from playwright.sync_api import sync_playwright

from core import atomic_json, safe_path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(bundle, output):
    bundle, output = bundle.resolve(), output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    root = bundle / "data"
    dataset = json.loads((root / "dataset.json").read_text())
    assert dataset["image_mode"] == "copy"
    label_hashes, samples, counts = {}, [], {}
    total, with_pose = 0, 0
    for scene in dataset["scenes"]:
        frames = json.loads(safe_path(root, scene["frames_file"]).read_text())
        label_file = safe_path(root, scene["labels_file"])
        label_hashes[str(label_file)] = digest(label_file)
        labels = json.loads(label_file.read_text())
        assert labels["revision"] == 0 and labels["scene_use"] is False
        assert len(frames) == len(labels["frames"]) == scene["frame_count"]
        counts[scene["source"]] = counts.get(scene["source"], 0) + len(frames)
        for frame, label in zip(frames, labels["frames"]):
            image_path = safe_path(root, frame["image"])
            assert image_path.is_file() and not image_path.is_symlink()
            assert image_path.stat().st_size > 0
            assert label["id"] == frame["id"] and label["pose"] == frame["original_pose"]
            assert label["manual_keyframe"] is False
            if label["pose"]:
                with_pose += 1
                assert label["pose_source"] == "nav_fusion"
            if frame["timestamp_ns"] is not None:
                assert isinstance(frame["timestamp_ns"], str)
        # Decode endpoints of every scene; invalid original files are a real blocker.
        for frame in (frames[0], frames[-1]):
            with Image.open(root / frame["image"]) as image:
                image.load()
                samples.append({"scene": scene["id"], "frame": frame["id"], "size": list(image.size)})
        total += len(frames)
    for tile in dataset["satellite"]["tiles"]:
        assert safe_path(root, tile["image"]).is_file()
    assert (bundle / "start.command").is_file()
    assert subprocess.run(["bash", "-n", str(bundle / "start.command")]).returncode == 0
    # Launch packaged code from a different cwd, without third-party site packages.
    server_log = output / "standalone_server.log"
    with server_log.open("w+") as log:
        process = subprocess.Popen([sys.executable, "-S", str(bundle / "app/server.py"),
                                    "--data-dir", str(root), "--port", "0"], cwd="/tmp",
                                   stdout=subprocess.PIPE, stderr=log, text=True)
        try:
            first_line = process.stdout.readline()
            assert "http://127.0.0.1:" in first_line, first_line
            url = first_line.split()[3]
            payload = json.load(urllib.request.urlopen(url + "/api/dataset"))
            assert len(payload["scenes"]) == len(dataset["scenes"])
            with sync_playwright() as p:
                browser = p.chromium.launch(headless=True)
                page = browser.new_page(viewport={"width": 1600, "height": 1000})
                errors, failed = [], []
                page.on("pageerror", lambda error: errors.append(str(error)))
                page.on("response", lambda response: failed.append({"url": response.url, "status": response.status}) if response.status >= 400 else None)
                page.goto(url)
                page.wait_for_function("window.poseEditor && poseEditor.getState().loaded && poseEditor.getState().map.ready")
                assert page.locator(".scene-item").count() == len(dataset["scenes"])
                page.screenshot(path=str(output / "real_thorlane.png"), full_page=True)
                nav = next(scene for scene in dataset["scenes"] if scene["source"] == "260112")
                page.locator(f'[data-scene-id="{nav["id"]}"]').click()
                page.wait_for_function("id=>poseEditor.getState().sceneId === id && poseEditor.getState().loaded", arg=nav["id"])
                assert page.evaluate("poseEditor.getState().currentPose") is None
                nav_frames = json.loads((root / nav["frames_file"]).read_text())
                index = next(i for i, frame in enumerate(nav_frames) if frame["original_pose"] and i >= 400)
                page.locator("#frame-slider").evaluate("(el,i)=>{el.value=i;el.dispatchEvent(new Event('change',{bubbles:true}))}", index)
                page.wait_for_function("i=>poseEditor.getState().index===i && poseEditor.getState().loaded", arg=index)
                assert page.evaluate("poseEditor.getState().currentPose") == nav_frames[index]["original_pose"]
                for _ in range(9):
                    page.locator("#zoom-in").click()
                page.wait_for_function("performance.getEntriesByType('resource').some(e=>e.name.includes('/data/map/tiles/'))")
                page.wait_for_timeout(900)
                assert page.evaluate("document.querySelector('#camera-image').naturalWidth") > 0
                page.screenshot(path=str(output / "real_260112.png"), full_page=True)
                night = next(scene for scene in dataset["scenes"] if "20251112_185653" in scene["name"])
                page.locator(f'[data-scene-id="{night["id"]}"]').click()
                page.wait_for_function("id=>poseEditor.getState().sceneId===id && poseEditor.getState().loaded", arg=night["id"])
                caption = page.locator("#frame-name").bounding_box()
                caption_time = page.locator("#frame-time").bounding_box()
                assert caption["x"] + caption["width"] < caption_time["x"]
                assert page.locator("#frame-name").get_attribute("title")
                page.screenshot(path=str(output / "real_thorlane_night.png"), full_page=True)
                assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
                assert not errors and not failed, (errors, failed)
                browser.close()
            assert all(digest(Path(path)) == expected for path, expected in label_hashes.items())
        finally:
            process.terminate()
            process.wait(timeout=10)
            # Distinguish process exit from a request that merely timed out.
            assert process.poll() is not None
            time.sleep(3)
            assert process.poll() is not None
    result = dict(passed=True, scenes=len(dataset["scenes"]), frames=total,
                  frames_by_source=counts, imported_valid_pose=with_pose,
                  satellite_tiles=len(dataset["satellite"]["tiles"]), decoded_endpoint_samples=samples,
                  standalone_without_site_packages=True, labels_unchanged=True,
                  chromium_real_data=True, mac_hardware_tested=False)
    atomic_json(output / "bundle_verification.json", result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    result = verify(args.bundle, args.output)
    print(json.dumps({k: v for k, v in result.items() if k != "decoded_endpoint_samples"}, indent=2))
