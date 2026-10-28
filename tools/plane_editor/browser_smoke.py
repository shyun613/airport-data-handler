#!/usr/bin/env python3
"""Exercise browser editing against a disposable synthetic dataset."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import threading

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.plane_editor.fixture import create
from tools.plane_editor.server import make_server


def main():
    from playwright.sync_api import sync_playwright
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--browser',default='/home/albert/.cache/ms-playwright/chromium-1248/chrome-linux64/chrome')
    parser.add_argument('--screenshot',type=Path);args=parser.parse_args()
    with tempfile.TemporaryDirectory() as temp:
        root=create(Path(temp)/'fixture');server=make_server(root,port=0)
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        try:
            with sync_playwright() as p:
                browser=p.chromium.launch(executable_path=args.browser,headless=True,args=['--disable-gpu'])
                page=browser.new_page(viewport={'width':1680,'height':1150});errors=[]
                page.on('pageerror',lambda error:errors.append(str(error)))
                page.goto(f'http://127.0.0.1:{server.server_port}');page.wait_for_function('window.planeEditor?.getState().loaded')
                page.locator('#map-canvas').click(position={'x':330,'y':220})
                page.wait_for_function('window.planeEditor.getState().labels.revision === 1')
                assert page.evaluate('window.planeEditor.getState().points.length')==1
                page.keyboard.press('ArrowRight');page.wait_for_function('window.planeEditor.getState().index === 1 && !window.planeEditor.getState().busy')
                assert page.evaluate('window.planeEditor.getState().points.length')==1
                page.locator('#readonly').click();page.wait_for_function('window.planeEditor.getState().readOnly')
                before=(root/'labels/fixture.json').read_bytes();page.locator('#map-canvas').click(position={'x':450,'y':280})
                page.keyboard.press('ArrowRight');page.wait_for_function('window.planeEditor.getState().index === 2')
                assert (root/'labels/fixture.json').read_bytes()==before
                assert page.evaluate('window.planeEditor.getState().points.length')==0
                page.locator('#readonly').click();page.wait_for_function('!window.planeEditor.getState().readOnly')
                page.keyboard.press('ArrowLeft');page.wait_for_function('window.planeEditor.getState().index === 1 && window.planeEditor.getState().loaded && !window.planeEditor.getState().busy')
                page.locator('#selected-plane').select_option('1')
                revision=page.evaluate('window.planeEditor.getState().labels.revision')
                page.route('**/api/point',lambda route:route.fulfill(status=500,content_type='application/json',body='{"error":"fixture save failure"}'))
                box=page.locator('#camera-canvas').bounding_box()
                page.mouse.move(box['x']+box['width']/2,box['y']+box['height']/2)
                page.mouse.down();page.keyboard.press('ArrowRight')
                assert page.evaluate('window.planeEditor.getState().index')==1
                page.mouse.up()
                page.wait_for_function('window.planeEditor.getState().pending && !window.planeEditor.getState().busy')
                page.keyboard.press('ArrowRight');page.wait_for_timeout(150)
                assert page.evaluate('window.planeEditor.getState().index')==1
                assert page.evaluate('window.planeEditor.getState().labels.revision')==revision
                page.unroute('**/api/point');page.locator('#retry-save').click()
                page.wait_for_function('!window.planeEditor.getState().pending && !window.planeEditor.getState().busy')
                assert page.evaluate('window.planeEditor.getState().points[0].pixel_override !== null')
                uv=page.evaluate('window.planeEditor.getState().points[0].pixel_override')
                assert abs(uv[0]-320)<.5 and abs(uv[1]-240)<.5,uv
                if args.screenshot:
                    args.screenshot.parent.mkdir(parents=True,exist_ok=True);page.screenshot(path=str(args.screenshot),full_page=True)
                assert not errors,errors
                browser.close()
                print(json.dumps({'status':'PASS','checks':['map_add','forward_carry','read_only_no_write','camera_drag_navigation_lock','save_failure_blocks_navigation','retry_preserves_pixel','camera_object_fit_pixel_alignment','no_browser_errors']},ensure_ascii=False))
        finally:server.shutdown();server.server_close();thread.join()


if __name__=='__main__':main()
