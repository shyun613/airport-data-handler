#!/usr/bin/env python3
"""Add a standalone application to an already prepared portable data bundle."""

import argparse
from pathlib import Path
import shutil


def package(output):
    output = Path(output).resolve()
    if not (output / "data" / "dataset.json").is_file():
        raise ValueError("Prepare OUTPUT/data first")
    source = Path(__file__).resolve().parent
    app = output / "app"
    app.mkdir(exist_ok=True)
    for name in ("core.py", "server.py"):
        shutil.copy2(source / name, app / name)
    shutil.copytree(source / "web", app / "web", dirs_exist_ok=True)
    launcher = output / "start.command"
    launcher.write_text('''#!/bin/bash
set -eu
EDITOR_ROOT="$(cd -- "$(dirname -- "$0")" && pwd)"
cd "$EDITOR_ROOT"
if ! command -v python3 >/dev/null 2>&1; then
  echo "Python 3.10 이상을 설치한 뒤 다시 실행하세요."
  read -r -p "Enter를 누르면 닫힙니다. " _reply
  exit 1
fi
echo "브라우저에서 http://127.0.0.1:8765 를 여세요. 종료: Ctrl-C"
exec python3 "$EDITOR_ROOT/app/server.py" --data-dir "$EDITOR_ROOT/data" --port 8765
''', encoding="utf-8")
    launcher.chmod(0o755)
    (output / "사용방법.txt").write_text('''ICN 자차 위치 편집기

이 폴더 전체를 맥으로 복사하세요. Python 3.10 이상이 필요합니다.
start.command를 실행하고 http://127.0.0.1:8765 를 브라우저로 여세요.
터미널에서도 실행할 수 있습니다:
  python3 app/server.py --data-dir data --port 8765

왼쪽에서 구간을 고르고 전방 사진을 보며 위성지도에 위치를 입력합니다.
위치 모드: 클릭으로 위치 지정, 중심점 드래그로 세부 이동.
방향 모드: 포인트 바깥 고리를 드래그해 방향각 지정.
지도 이동 모드: 드래그로 지도 이동. 휠 또는 +/-로 확대/축소.
작은 공항 전체지도를 클릭하면 원하는 지역으로 이동합니다.

직접 지정한 기준점 둘 이상을 만든 뒤 '위치·방향 보간'을 누르면
그 사이 프레임을 채웁니다. 기준점 바깥은 그대로 유지합니다.
수정은 즉시 자동 저장하며 저장이 끝난 뒤 프레임이 이동합니다.
실행 취소(⌘Z)는 구간별 최근 50개 작업을 복원합니다.
'시나리오 사용'은 구간의 scene_use를 True/False로 저장합니다.

저장 위치: data/labels/*.json
pose: [WGS84 위도, 경도, 북쪽0°/동쪽90°인 시계방향 방향각]
pose_source: manual / interpolated / nav_fusion / null
manual_keyframe: 직접 입력한 보간 기준점 여부
scene_use: 구간 전체의 track 실험 사용 여부, 기본 false
원본 이미지와 원본 nav_fusion 라벨은 변경하지 않습니다.
thorlane의 위치는 수동 근사치입니다. 보간은 실제 위치 GT를 보증하지 않습니다.
260112의 기존 위치가 비어 있는 프레임도 직접 입력할 수 있습니다.

작업을 옮기거나 백업하려면 data/labels 폴더를 보관하세요.
종료는 서버를 띄운 터미널에서 Ctrl-C를 누릅니다.
''', encoding="utf-8")
    if (source / "README.md").is_file():
        shutil.copy2(source / "README.md", output / "README.md")
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    print(package(parser.parse_args().output))
