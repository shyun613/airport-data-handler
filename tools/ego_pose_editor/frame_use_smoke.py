#!/usr/bin/env python3
"""Browser regression for forward-inherited frame selection; temporary data only."""

import argparse
import json
from pathlib import Path
import tempfile
import threading

from playwright.sync_api import sync_playwright

from browser_smoke import fixture
from core import atomic_json
from server import make_server


def exercise(page, root, output):
    checks, errors = [], []
    page.on("pageerror", lambda error: errors.append(str(error)))
    state = lambda: page.evaluate("poseEditor.getState()")
    page.wait_for_function("window.poseEditor && poseEditor.getState().loaded && poseEditor.getState().map.ready")

    def navigate(index):
        page.locator("#frame-slider").evaluate("(el,i)=>{el.value=i;el.dispatchEvent(new Event('change',{bubbles:true}))}", index)
        page.wait_for_function("i=>poseEditor.getState().index===i && poseEditor.getState().loaded", arg=index)

    def flags():
        return [frame["scene_use"] for frame in state()["labels"]["frames"]]

    def toggle():
        revision = state()["labels"]["revision"]
        page.locator("#map-canvas").focus()
        page.keyboard.press("d")
        page.wait_for_function("r=>poseEditor.getState().labels.revision>r && !document.querySelector('#scene-use').disabled", arg=revision)
        disk = json.loads((root / state()["scene"]["labels_file"]).read_text())
        assert [frame["scene_use"] for frame in disk["frames"]] == flags()
        assert disk["scene_use"] == any(flags())

    def undo():
        revision = state()["labels"]["revision"]
        page.locator("#undo").click()
        page.wait_for_function("r=>poseEditor.getState().labels.revision>r && !document.querySelector('#scene-use').disabled", arg=revision)

    assert flags() == [False] * 5
    navigate(1)
    toggle()
    assert flags() == [False, True, True, True, True]
    assert state()["labels"]["frames"][1]["scene_use_keyframe"] is True
    assert page.locator("#scene-use").is_checked()
    navigate(0)
    assert not page.locator("#scene-use").is_checked()
    navigate(4)
    assert page.locator("#scene-use").is_checked()
    revision = state()["labels"]["revision"]
    page.locator("#playback-speed").select_option("10")
    page.locator("#play-reverse").click()
    page.wait_for_function("poseEditor.getState().index===0 && !poseEditor.getState().playback && poseEditor.getState().loaded")
    assert state()["labels"]["revision"] == revision
    assert flags() == [False, True, True, True, True]
    assert not page.locator("#scene-use").is_checked()
    checks.append("toggle_applies_from_current_frame_and_reverse_navigation_preserves_flags")
    navigate(3)
    toggle()
    assert flags() == [False, True, True, False, False]
    navigate(2)
    assert page.locator("#scene-use").is_checked()
    navigate(4)
    assert not page.locator("#scene-use").is_checked()
    page.reload()
    page.wait_for_function("window.poseEditor && poseEditor.getState().loaded")
    assert flags() == [False, True, True, False, False]
    assert state()["labels"]["scene_use_scope"] == "frame_forward"
    assert state()["labels"]["schema_version"] == 2
    assert not page.locator("#scene-use").is_checked()  # frame 0, aggregate is True
    checks.append("on_off_ranges_persist_reload_and_toggle_shows_current_frame")
    toggle()
    assert flags() == [True, True, True, False, False]  # stop at existing frame 1 boundary
    toggle()
    assert flags() == [False, True, True, False, False]
    assert state()["labels"]["scene_use"] is True
    toggle()
    assert flags() == [True, True, True, False, False]  # D reads current False, not aggregate True
    navigate(1)
    toggle()
    assert flags() == [True, False, False, False, False]  # do not erase frame 3 boundary
    assert state()["labels"]["frames"][3]["scene_use_keyframe"]
    undo()
    assert flags() == [True, True, True, False, False]
    checks.append("editing_earlier_ranges_preserves_later_boundaries_and_undo_restores_range")
    navigate(4)
    toggle()
    assert flags() == [True, True, True, False, True]
    page.reload()
    page.wait_for_function("window.poseEditor && poseEditor.getState().loaded")
    undo()
    assert flags() == [True, True, True, False, False]
    assert not state()["labels"]["frames"][4]["scene_use_keyframe"]
    assert all(frame["pose"] is None for frame in state()["labels"]["frames"])
    checks.append("undo_after_reload_restores_selection_boundary_without_pose_changes")
    manual_flags = flags()
    page.locator('[data-scene-id="nav"]').click()
    page.wait_for_function("poseEditor.getState().sceneId==='nav' && poseEditor.getState().loaded")
    assert flags() == [False] * 5
    page.route("**/api/scene-use", lambda route: route.fulfill(status=500, content_type="application/json", body='{"error":"test save failure"}'))
    page.locator("#map-canvas").focus()
    page.keyboard.press("d")
    page.wait_for_function("document.querySelector('#save-status').textContent==='작업 실패'")
    assert flags() == [False] * 5
    assert not page.locator("#scene-use").is_checked()
    page.unroute("**/api/scene-use")
    toggle()
    assert flags() == [True] * 5
    assert state()["labels"]["frames"][1]["pose_source"] == "nav_fusion"
    page.locator('[data-scene-id="manual"]').click()
    page.wait_for_function("poseEditor.getState().sceneId==='manual' && poseEditor.getState().loaded")
    assert flags() == manual_flags
    checks.append("scene_selection_is_independent_and_failed_save_rolls_back_toggle")
    assert not errors, errors
    output.mkdir(parents=True, exist_ok=True)
    page.screenshot(path=str(output / "frame_use_fixture.png"), full_page=True)
    report = {"passed": True, "checks": checks, "page_errors": errors}
    atomic_json(output / "frame_use_browser_verification.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--web-dir", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="icn-frame-use-browser-") as directory:
        root = Path(directory)
        fixture(root)
        for sid in ("manual", "nav"):
            path = root / f"labels/{sid}.json"
            labels = json.loads(path.read_text())
            labels.update(schema_version=2, scene_use_scope="frame_forward")
            for frame in labels["frames"]:
                frame.update(scene_use=False, scene_use_keyframe=False)
            atomic_json(path, labels)
        server = make_server(root, 0, web_dir=args.web_dir)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with sync_playwright() as p:
                browser = p.chromium.launch(headless=True)
                page = browser.new_page(viewport={"width": 1600, "height": 1000})
                page.goto(f"http://127.0.0.1:{server.server_port}")
                print(json.dumps(exercise(page, root, args.output), indent=2))
                browser.close()
        finally:
            server.shutdown()
            server.server_close()
            thread.join()


if __name__ == "__main__":
    main()
