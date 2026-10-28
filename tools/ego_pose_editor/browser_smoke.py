#!/usr/bin/env python3
"""Exercise actual pointer, save, interpolation, undo and playback in Chromium.

Optional developer dependencies: pillow, playwright; playwright install chromium.
All mutations target a temporary fixture, never the user's annotations.
"""

import argparse
import json
import math
from pathlib import Path
import tempfile
import threading

from PIL import Image, ImageDraw
from playwright.sync_api import sync_playwright

from core import atomic_json
from server import make_server


def fixture(root):
    world = 256 * 2 ** 19
    x = (126.44 + 180) / 360 * world
    y = (1 - math.asinh(math.tan(math.radians(37.46))) / math.pi) / 2 * world
    image = Image.new("RGB", (640, 640), "#405866")
    draw = ImageDraw.Draw(image)
    for i in range(0, 640, 40):
        draw.line((0, i, 640, i), fill="#71838d")
        draw.line((i, 0, i, 640), fill="#71838d")
    (root / "map").mkdir()
    image.save(root / "map/icn.jpg")
    scenes = []
    for sid, source in (("manual", "thorlane"), ("nav", "260112")):
        frames, labels = [], []
        for i, time in enumerate([0, 1, 2, 4, 5]):
            relative = f"images/{sid}/{i}.jpg"
            path = root / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            camera = Image.new("RGB", (960, 540), (45 + i * 20, 65, 85))
            ImageDraw.Draw(camera).text((50, 50), f"{sid} CAMERA FRAME {i}", fill="white")
            camera.save(path)
            pose = [37.46, 126.44 + i * .00001, 90] if source == "260112" and i else None
            frame = dict(id=str(i), image=relative, time_s=time, timestamp_ns=None,
                         original_pose=pose, original_pose_source="/thor/sensor/nav/nav_fusion" if pose else None)
            frames.append(frame)
            labels.append(dict(id=str(i), images=relative, time_s=time, timestamp_ns=None,
                               pose=pose, pose_source="nav_fusion" if pose else None, manual_keyframe=False))
        entry = dict(id=sid, name=f"{source} test scene", source=source, frame_count=5,
                     frames_file=f"scenes/{sid}/frames.json", labels_file=f"labels/{sid}.json")
        scenes.append(entry)
        atomic_json(root / entry["frames_file"], frames)
        atomic_json(root / entry["labels_file"], dict(schema_version=1, scene_id=sid, scene_use=False, revision=0, frames=labels))
    atomic_json(root / "dataset.json", dict(schema_version=1, satellite=dict(image="map/icn.jpg",
                bounds_world=[x - 2000, y - 2000, x + 2000, y + 2000], zoom=19), scenes=scenes))


def exercise(page, root, output):
    checks, errors = [], []
    page.on("pageerror", lambda error: errors.append(str(error)))
    state = lambda: page.evaluate("poseEditor.getState()")

    def ready():
        page.wait_for_function("window.poseEditor && poseEditor.getState().loaded && poseEditor.getState().map.ready")

    def saved():
        page.wait_for_function("!poseEditor.getState().dirty && !poseEditor.getState().saving")

    def navigate(index):
        page.locator("#frame-slider").evaluate("(el, i) => {el.value=i;el.dispatchEvent(new Event('change',{bubbles:true}));}", index)
        page.wait_for_function("i => poseEditor.getState().index === i && poseEditor.getState().loaded", arg=index)

    def map_click(x, y):
        box = page.locator("#map-canvas").bounding_box()
        page.mouse.click(box["x"] + x, box["y"] + y)

    def center():
        return page.evaluate("poseEditor.worldToScreen(...poseEditor.project(poseEditor.getState().currentPose))")

    def drag(a, b):
        box = page.locator("#map-canvas").bounding_box()
        page.mouse.move(box["x"] + a[0], box["y"] + a[1])
        page.mouse.down()
        page.mouse.move(box["x"] + b[0], box["y"] + b[1], steps=8)
        page.mouse.up()
        saved()

    def set_pose(pose):
        for name, value in zip(("latitude", "longitude", "heading"), pose):
            page.locator("#" + name).fill(str(value))
        page.locator("#apply-pose").click()
        saved()

    ready()
    assert state()["labels"]["scene_use"] is False
    m = state()["map"]
    x, y = m["width"] * .4, m["height"] * .55
    expected = page.evaluate("([x,y])=>poseEditor.unproject(...poseEditor.screenToWorld(x,y))", [x, y])
    map_click(x, y)
    saved()
    pose = state()["currentPose"]
    assert max(abs(a-b) for a, b in zip(pose, expected)) < 1e-8
    assert state()["labels"]["frames"][0]["manual_keyframe"]
    checks.append("map_click_geographic_position_autosave")
    p = center()
    drag(p, [p[0] + 20, p[1] + 10])
    moved = state()["currentPose"]
    assert moved[1] > pose[1] and moved[0] < pose[0] and moved[2] == pose[2]
    checks.append("center_drag_moves_position_only")
    revision = state()["labels"]["revision"]
    p = center()
    drag([p[0] + 35, p[1]], [p[0], p[1] - 35])
    assert state()["labels"]["revision"] == revision
    page.locator('[data-mode="heading"]').click()
    drag(p, [p[0]+20, p[1]])
    assert state()["labels"]["revision"] == revision
    drag([p[0], p[1]-35], [p[0]+35, p[1]])
    turned = state()["currentPose"]
    assert turned[:2] == moved[:2] and abs(turned[2]-90) < 1e-5
    checks.append("ring_drag_compass_east_and_mode_isolation")
    set_pose([37.46, 126.44, 350])
    navigate(3)
    set_pose([37.4604, 126.4404, 10])
    page.locator("#interpolate").click()
    page.wait_for_function("poseEditor.getState().labels.frames[1].pose_source === 'interpolated'")
    rows = state()["labels"]["frames"]
    assert rows[0]["manual_keyframe"] and rows[3]["manual_keyframe"] and rows[4]["pose"] is None
    assert abs(rows[1]["pose"][2]-355) < 1e-6 and abs(rows[2]["pose"][2]) < 1e-6
    assert abs(rows[1]["pose"][1]-126.4401) < 1e-8
    navigate(2)
    assert "보간" in page.locator("#pose-overlay-source").inner_text()
    checks.append("button_interpolation_time_heading_wrap_no_extrapolation_camera_overlay")
    page.locator(".scene-use-label").click()
    page.wait_for_function("poseEditor.getState().labels.scene_use === true")
    assert json.loads((root / "labels/manual.json").read_text())["scene_use"]
    page.reload()
    ready()
    assert state()["labels"]["scene_use"]
    page.locator("#undo").click()
    page.wait_for_function("poseEditor.getState().labels.scene_use === false")
    page.locator("#undo").click()
    page.wait_for_function("poseEditor.getState().labels.frames[1].pose === null")
    checks.append("scene_use_disk_persistence_reload_and_persistent_undo")
    before = state()["map"]["scale"]
    page.locator("#zoom-in").click()
    assert state()["map"]["scale"] > before
    page.locator("#overview-canvas").click(position={"x": 30, "y": 80})
    assert state()["map"]["x"] != m["x"]
    page.locator("#fit-map").click()
    checks.append("zoom_and_overview_click_navigation")
    page.locator("#playback-speed").select_option("10")
    page.locator("#play-forward").click()
    page.wait_for_function("poseEditor.getState().index === 4 && !poseEditor.getState().playback")
    page.locator("#play-reverse").click()
    page.wait_for_function("poseEditor.getState().index === 0 && !poseEditor.getState().playback")
    ready()
    checks.append("forward_reverse_autoplay_stops_at_ends")
    page.locator('[data-mode="position"]').click()
    page.route("**/api/edit", lambda route: route.fulfill(status=500, content_type="application/json", body='{"error":"test disk failure"}'))
    m = state()["map"]
    map_click(m["width"] * .3, m["height"] * .65)
    page.wait_for_function("document.querySelector('#save-status').textContent === '저장 실패'")
    page.locator("#next-frame").click()
    assert state()["index"] == 0 and state()["dirty"]
    assert page.locator("#notice").is_visible()
    page.unroute("**/api/edit")
    page.locator("#retry-save").click()
    saved()
    page.locator("#next-frame").click()
    page.wait_for_function("poseEditor.getState().index === 1")
    checks.append("failed_save_blocks_navigation_retains_draft_retry_succeeds")
    page.locator('[data-scene-id="nav"]').click()
    ready()
    page.wait_for_function("poseEditor.getState().sceneId === 'nav'")
    assert state()["currentPose"] is None
    navigate(1)
    assert state()["currentPose"] == [37.46, 126.44001, 90]
    assert "nav_fusion" in page.locator("#frame-source").inner_text()
    set_pose([37.461, 126.441, 180])
    assert state()["labels"]["frames"][1]["pose_source"] == "manual"
    page.locator("#undo").click()
    page.wait_for_function("poseEditor.getState().labels.frames[1].pose_source === 'nav_fusion'")
    assert state()["currentPose"] == [37.46, 126.44001, 90]
    checks.append("imported_nav_and_null_frames_edit_undo_restore")
    page.locator("#map-canvas").focus()
    page.keyboard.press("d")
    page.wait_for_function("poseEditor.getState().labels.scene_use === true && !document.querySelector('#scene-use').disabled")
    assert json.loads((root / "labels/nav.json").read_text())["scene_use"] is True
    page.keyboard.press("d")
    page.wait_for_function("poseEditor.getState().labels.scene_use === false && !document.querySelector('#scene-use').disabled")
    revision = state()["labels"]["revision"]
    page.evaluate("document.querySelector('#map-canvas').dispatchEvent(new KeyboardEvent('keydown',{key:'d',code:'KeyD',repeat:true,bubbles:true}))")
    assert state()["labels"]["revision"] == revision
    # Checkbox focus supports the new shortcut, alongside its native Space key.
    page.locator("#scene-use").focus()
    page.keyboard.press("d")
    page.wait_for_function("poseEditor.getState().labels.scene_use === true && !document.querySelector('#scene-use').disabled")
    page.keyboard.press("d")
    page.wait_for_function("poseEditor.getState().labels.scene_use === false && !document.querySelector('#scene-use').disabled")
    checks.append("d_toggles_scene_use_persists_ignores_repeat_supports_checkbox_focus")
    page.locator("#map-canvas").focus()
    for expected_mode in ("heading", "pan", "position"):
        page.keyboard.press("c")
        assert state()["mode"] == expected_mode
        assert page.locator(f'[data-mode="{expected_mode}"]').get_attribute("aria-pressed") == "true"
    for key, expected_mode in (("h", "heading"), ("m", "pan"), ("p", "position")):
        page.keyboard.press(key)
        assert state()["mode"] == expected_mode
    page.locator("#scene-search").focus()
    page.keyboard.type("dc")
    assert state()["labels"]["scene_use"] is False and state()["mode"] == "position"
    page.locator("#scene-search").fill("")
    page.locator("#help-button").click()
    page.keyboard.press("d")
    page.keyboard.press("c")
    assert state()["labels"]["scene_use"] is False and state()["mode"] == "position"
    page.locator("#close-help").click()
    page.locator("#map-canvas").focus()
    page.evaluate("document.querySelector('#map-canvas').dispatchEvent(new KeyboardEvent('keydown',{key:'c',code:'KeyC',repeat:true,bubbles:true}))")
    page.evaluate("document.querySelector('#map-canvas').dispatchEvent(new KeyboardEvent('keydown',{key:'d',code:'KeyD',ctrlKey:true,bubbles:true}))")
    assert state()["labels"]["scene_use"] is False and state()["mode"] == "position"
    checks.append("c_cycles_modes_keeps_p_h_m_and_shortcuts_ignore_typing_help_modifiers")
    assert not errors, errors
    if output:
        output.mkdir(parents=True, exist_ok=True)
        page.screenshot(path=str(output / "browser_fixture.png"), full_page=True)
        atomic_json(output / "browser_smoke.json", dict(passed=True, checks=checks, page_errors=errors))
    return checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--browser", choices=("chromium", "webkit"), default="chromium")
    parser.add_argument("--web-dir", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="icn-browser-test-") as directory:
        root = Path(directory)
        fixture(root)
        server = make_server(root, 0, web_dir=args.web_dir)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with sync_playwright() as p:
                browser = getattr(p, args.browser).launch(headless=True)
                page = browser.new_page(viewport={"width": 1600, "height": 1000})
                page.goto(f"http://127.0.0.1:{server.server_port}")
                checks = exercise(page, root, args.output)
                browser.close()
                print(json.dumps({"passed": True, "checks": checks}, ensure_ascii=False, indent=2))
        finally:
            server.shutdown()
            server.server_close()
            thread.join()


if __name__ == "__main__":
    main()
