# ICN 비행기 위치 웹 편집기

카메라 영상과 위성지도를 보며 비행기 위치·ID를 입력합니다. 서버에서 실행하고 같은 LAN 또는 Tailscale에 연결된 브라우저로 접속합니다. ROS, OpenCV GUI, GPU가 필요하지 않습니다. 원래 데스크톱 도구 `annotate_planes.py`는 그대로 보존합니다.

## 데이터 준비

현재 작업 범위는 자차 도구에서 사용 ON으로 고른 **58개 원본 폴더·14,905프레임**입니다. 다음 명령은 원본 이미지·지도·자차 라벨을 복사하거나 수정하지 않고 참조하며, 별도 디렉터리에 비행기 라벨을 생성합니다. 기존 출력 디렉터리가 있으면 덮어쓰지 않습니다.

```bash
python3 tools/plane_editor/prepare.py \
  --pose-data-dir /data/local/icn_pose_editor_20261020/data \
  --selection-manifest /mnt/archive/checkpoints/cvf/outputs/ICN_ACCEPT_SCENARIOS_20261028/scenarios.json \
  --output-dir /data/local/icn_plane_editor_20261028/data
```

기존 `gt_meta.json` 자료는 다음처럼 별도 사본으로 가져올 수 있습니다. 기존 `gt_meta_plane.json`과 ID sidecar가 있으면 함께 읽습니다. 원본 `pose`의 RPY·`token`·기타 메타데이터를 보존합니다.

```bash
python3 tools/plane_editor/prepare.py \
  --gt-root /data/icn/annos/dcv \
  --samples-root /data/icn/samples \
  --map-data-dir /data/local/icn_pose_editor_20261020/data \
  --cam-intrinsic-yaml /data/icn/calibrations/cam_intrinsic.yaml \
  --output-dir /data/local/icn_plane_editor_native/data
```

카메라 보정값과 실제 RPY가 있는 프레임만 자동 영상 투영·FOV를 표시합니다. 새 bag은 수정된 자차 위치·compass 방향각과 기존 nav RPY·카메라 보정값을 연결합니다. Thorlane처럼 보정 정보가 없는 경우 자동 영상 좌표를 만들지 않으며, 비행기 ID를 선택하고 영상에서 클릭해 좌표를 수동 지정할 수 있습니다.

## 실행

```bash
python3 -B tools/plane_editor/server.py \
  --data-dir /data/local/icn_plane_editor_20261028/data \
  --host 0.0.0.0 --port 8766 \
  --allowed-host 100.123.17.16 \
  --allowed-host 192.168.0.19 \
  --allowed-host albert-srv.tail2277d7.ts.net
```

Tailscale: **http://100.123.17.16:8766** · 자차 도구: **http://100.123.17.16:8765**

`icn-plane-editor.service`는 이 저장소에서 실행하는 사용자 서비스 템플릿입니다. 전체 서버를 읽기 전용으로 띄우려면 `--read-only`를 추가합니다. 사용하지 않는 주소는 allowlist에 추가하지 않으며, 다른 웹사이트의 쓰기 요청은 거부합니다.

## 조작

| 조작 | 기능 |
|---|---|
| 지도 클릭 | 새 비행기 ID와 위치 추가 |
| 지도 포인트 드래그 | 해당 ID의 위경도 수정 |
| 비행기 ID 선택 후 영상 클릭 | 원본 영상 픽셀 좌표 수동 지정 |
| 우클릭 또는 Del | 현재·이후 프레임에서 해당 ID 삭제 |
| Shift+우클릭 / ‘현재 프레임만’ | 현재 프레임만 삭제 |
| 기존 ID 선택 → 재사용 → 지도 클릭 | 같은 ID를 명시적으로 다시 시작 |
| P / M / C | 비행기 편집 / 지도 이동 / 모드 순환 |
| ← / → · ↑ / ↓ | 1프레임 · 10프레임 이동 |
| [ / ] | 이전 · 다음 폴더 |
| V | 선택 ID의 수동 기준점 사이를 실제 시간 비율로 보간 |
| R | 읽기 전용 모드 전환 |
| Z · Space · Ctrl/⌘ Z | 전체 지도 토글 · 재생/정지 · 마지막 저장 취소 |

다음 프레임으로 이동하면 현재 포인트를 같은 ID로 유지합니다. 다음 프레임에 이미 있는 포인트를 덮어쓰지 않으며, 60초를 넘는 시간 공백이나 폴더 경계를 넘어 자동 전파하지 않습니다. 삭제한 ID는 차단 구간을 기록해 다시 나타나지 않도록 합니다. 보간은 수동 기준점 사이에만 적용하며 긴 공백·삭제 구간을 건너뛰지 않습니다.

수정은 원자적으로 저장됩니다. 저장 실패 시 초안과 현재 프레임을 유지하고, ‘저장 재시도’ 성공 후 이동합니다. 두 브라우저가 같은 라벨을 동시에 수정하면 revision 충돌을 알리고 오래된 변경을 덮어쓰지 않습니다. 읽기 전용 모드의 이동·지도 보기에는 라벨 쓰기가 없습니다.

현재 웹 버전은 **front→tele 자동 전이를 제공하지 않습니다.** 기본 선택 자료는 전방 카메라만 있으며, native import의 카메라도 각각 독립적으로 편집합니다. 데스크톱 도구의 tele 전이 옵션은 원본 코드에서 계속 사용할 수 있습니다.

## 저장과 내보내기

- 저장 정본: `<data-dir>/labels/<scene_id>.json` — revision, 프레임별 포인트, ID 상태, 삭제 차단, bounded undo를 한 파일에 저장합니다.
- 원본 참조: `<data-dir>/scenes/<scene_id>/frames.json` — 원래 frame ID·인덱스, 초 단위 시간, ns 문자열, 원본 이미지 경로, 자차 위치를 보존합니다.
- **좌표 + ID 상태 ZIP**: 같은 revision의 `gt_meta_plane.json`과 `gt_meta_plane_state.json`을 함께 다운로드합니다. 호환 파일은 정본에서 요청 시 생성하며 원본 GT에 덮어쓰지 않습니다.
- 개별 JSON 다운로드도 지원합니다. 별도로 다운로드한 파일은 `web_revision`이 같은지 확인합니다.

`gt_meta_plane.json`에는 `planes_latlon`, `planes_pixel`을, ID sidecar에는 원래 도구와 같은 `next_plane_id`, `frame_point_ids`, `id_block_intervals`, `id_last_latlon`, `id_manual_keyframes`를 제공합니다. sidecar 인덱스는 내보낸 선택 프레임 목록의 0부터 시작하는 행 번호이며 원본 인덱스는 각 엔트리의 `source_frame_1based`에 별도로 남습니다. 사용하지 않은 프레임이나 추론 결과를 GT로 자동 추가하지 않습니다.

## 검증

```bash
python3 -B -m unittest tools.plane_editor.test_core -v
python3 -B tools/plane_editor/browser_smoke.py --browser /path/to/chrome
```

브라우저 검증은 임시 합성 데이터에만 추가·삭제·이동을 수행합니다. 실제 준비된 라벨에는 테스트 쓰기를 하지 않습니다.
