# ROS Bag Parser — 사용 가이드

이 저장소는 ROS2 MCAP 백에서 ego pose / 이미지를 추출하고, 어노테이션·시각화를 수행하는 툴 모음입니다.

## 웹 라벨링 도구 — Tailscale 접속

서버에서 Python HTTP 서비스를 실행하고 Mac 등의 웹브라우저로 접속합니다. 화면은 카메라 영상과 위성지도를 함께 보여주며, 편집 결과를 서버에 자동 저장합니다.

| 도구 | 코드 | 이 서버의 접속 주소 |
|---|---|---|
| 자차 위치·방향·사용 프레임 | `tools/ego_pose_editor/` | http://100.123.17.16:8765 |
| 비행기 위치·ID·영상 좌표 | `tools/plane_editor/` | http://100.123.17.16:8766 |

두 화면의 링크로 다른 도구를 새 탭에서 열 수 있습니다. 서비스와 이후 개발의 기준 저장소는 `airport-data-handler`이며, 기존 자차 데이터는 `/data/local/icn_pose_editor_20261020/data`를 그대로 사용합니다.

비행기 편집기의 기본 데이터는 자차 편집기에서 사용 ON으로 선정한 **58개 폴더·14,905프레임**입니다. 이미지와 지도는 기존 SSD 자료를 참조하고, 비행기 라벨은 `/data/local/icn_plane_editor_20261028/data`에 별도로 저장합니다. 추론 결과를 GT로 자동 등록하지 않습니다.

```bash
# 처음 한 번만: 선택 프레임과 자차 위치를 읽어 독립적인 비행기 작업 자료 준비
python3 tools/plane_editor/prepare.py \
  --pose-data-dir /data/local/icn_pose_editor_20261020/data \
  --selection-manifest /mnt/archive/checkpoints/cvf/outputs/ICN_ACCEPT_SCENARIOS_20261028/scenarios.json \
  --output-dir /data/local/icn_plane_editor_20261028/data

# 서버 실행 예: Tailscale 주소를 Host 허용 목록에 등록
python3 tools/plane_editor/server.py \
  --data-dir /data/local/icn_plane_editor_20261028/data \
  --host 0.0.0.0 --port 8766 --allowed-host 100.123.17.16
```

준비 도구는 기존 출력 폴더를 덮어쓰지 않습니다. 서비스로 등록한 서버는 `systemctl --user status icn-pose-editor.service icn-plane-editor.service`로 확인합니다. 상세 조작·저장 형식은 각 도구의 README를 참고하세요.

비행기 위치는 위성지도에서 추가·이동하고 ID를 유지할 수 있습니다. 카메라 보정 정보가 있으면 영상에 자동 투영하며, 보정 정보가 없는 thorlane에서는 영상 좌표를 수동 지정합니다. 원본 데스크톱 도구 `annotate_planes.py`도 보존되어 있습니다.

## 데이터 구조

```
data/icn/
├── ego/
│   ├── cam_intrinsic.yaml                        # 카메라 내부 파라미터
│   └── {date}/{session}/
│       ├── metadata.yaml                         # ROS2 bag 메타데이터
│       ├── *.mcap                                # ROS2 MCAP bag 파일
│       └── calibrations/
│           └── l2c_extrinsic.yaml                # Lidar→Camera 외부 파라미터
└── samples/
    └── {date}/{session}/{camera}/
        └── {timestamp_ns}.jpg                    # 샘플 이미지

data/icn/annos/dcv/{date}/{session}/{camera}/
├── gt_meta.json                                  # extract_ego_pose.py 출력
├── gt_meta_plane.json                            # annotate_planes.py 출력 (planes_latlon, planes_pixel)
└── gt_meta_plane_state.json                      # annotate_planes.py 상태(sidecar: plane id 관리)
```

---

## 스크립트 목록

| 스크립트 | 역할 | ROS2 필요 |
|----------|------|-----------|
| `extract_ego_pose.py` | MCAP에서 ego pose 추출 → `gt_meta.json` 생성 | ✅ |
| `check_nav_gaps.py` | nav_fusion 타임스탬프 갭 검사 | ✅ |
| `extract_ros2_images.py` | MCAP에서 이미지 추출 → JPG 저장 | ✅ |
| `visualize_ego_pose.py` | 이미지 + 위성사진 합성 시각화 → JPEG 저장 | ❌ |
| `annotate_planes.py` | 위성사진 위 ground plane 포인트 인터랙티브 어노테이션 | ❌ |

> ROS2가 필요한 스크립트는 실행 전 `source /opt/ros/humble/setup.bash` 필요.

---

## 1. `extract_ego_pose.py` — Ego Pose 추출

ROS2 MCAP 백에서 `nav_fusion` 메시지를 읽어 샘플 이미지와 타임스탬프 매칭 후 `gt_meta.json` 생성.

**출력 포맷** (`gt_meta.json` 엔트리):
```json
{
  "token": 1764138454,
  "scene": "_20251126_152732_20hz",
  "pose": [lat, lon, alt, roll, pitch, yaw],
  "images": "251126/_20251126_152732_20hz/front/1764138454330327245.jpg",
  "intrinsics": [[[fx, 0, cx], [0, fy, cy], [0, 0, 1]]],
  "extrinsics": [[[...4x4 L2C matrix...]]]
}
```

```bash
python extract_ego_pose.py \
  --ego-root      data/icn/ego \
  --samples-root  data/icn/samples \
  --intrinsics    data/icn/ego/cam_intrinsic.yaml \
  --output-dir    data/icn/annos/dcv

# 특정 카메라만 처리
python extract_ego_pose.py \
  --ego-root     data/icn/ego \
  --samples-root data/icn/samples \
  --camera       front,tele \
  --output-dir   data/icn/annos/dcv

# 모든 카메라 (8개)
python extract_ego_pose.py ... --camera all
```

| 옵션 | 기본값 | 설명 |
|------|--------|------|
| `--ego-root` | `data/icn/ego` | MCAP 세션 루트 디렉토리 |
| `--samples-root` | `data/icn/samples` | 샘플 이미지 루트 |
| `--intrinsics` | `data/icn/ego/cam_intrinsic.yaml` | 카메라 내부 파라미터 YAML |
| `--output-dir` | `output/icn` | 출력 루트 (`{dir}/{date}/{scene}/{camera}/gt_meta.json`) |
| `--camera` | *(자동 탐색)* | 처리할 카메라 (쉼표 구분 또는 `all`) |
| `--session-gap-sec` | `60` | 세션 폴더명 타임스탬프 매칭 허용 오차(초) |

---

## 2. `check_nav_gaps.py` — Nav Fusion 갭 검사

MCAP 백의 `nav_fusion` 토픽에서 연속 메시지 간 타임스탬프 갭을 검사해 보고.

```bash
# 전체 세션 스캔
python check_nav_gaps.py \
  --ego-root data/icn/ego

# 단일 세션
python check_nav_gaps.py \
  --bag-dir data/icn/ego/251126/_20251126_152732_20hz

# 기준값 변경 (200ms 초과만 보고)
python check_nav_gaps.py \
  --ego-root data/icn/ego \
  --min-gap-ms 200
```

| 옵션 | 기본값 | 설명 |
|------|--------|------|
| `--ego-root` | *(필수)* | 세션 루트 (재귀 탐색) |
| `--bag-dir` | *(필수)* | 단일 백 디렉토리 (`--ego-root`와 택1) |
| `--min-gap-ms` | `100` | 이 값(ms) 초과 갭만 보고 |

---

## 3. `extract_ros2_images.py` — 이미지 추출

MCAP 백에서 이미지 토픽(`sensor_msgs/msg/Image`, `CompressedImage`)을 찾아 JPG로 저장.

```bash
# 기본 실행 (1 Hz 샘플링)
python extract_ros2_images.py \
  --bags-root  /data/bags \
  --images-root /data/images

# 모든 프레임 저장 (샘플링 비활성화)
python extract_ros2_images.py \
  --bags-root  /data/bags \
  --images-root /data/images \
  --target-hz 0

# 실제 저장 없이 처리 목록만 확인
python extract_ros2_images.py \
  --bags-root /data/bags \
  --images-root /data/images \
  --dry-run
```

| 옵션 | 기본값 | 설명 |
|------|--------|------|
| `--bags-root` | `/data/bags` | ROS2 백 세션 루트 |
| `--images-root` | `/data/images` | 이미지 저장 루트 |
| `--target-hz` | `1.0` | 샘플링 주파수 (≤0 이면 전체 저장) |
| `--overwrite` | `False` | 동일 타임스탬프 파일 덮어쓰기 |
| `--dry-run` | `False` | 실제 저장 없이 결과 예측만 출력 |

출력 구조: `{images-root}/{bag_rel_path}/{camera_name}/{timestamp_ns}.jpg`

---

## 4. `visualize_ego_pose.py` — Ego Pose 시각화

`gt_meta.json`을 이용해 ego pose 시각화 이미지를 저장.

- `--mode normal` (기본): **카메라 이미지(위) + 위성사진(아래)**
- `--mode pano`: **상단 tele + 하단(left | satellite(ego) | right)**
  - 기준 타임스탬프는 `tele`
  - `left/right/ego`는 tele 기준 최근접 매칭
  - 출력 경로: `{output-dir}/{date}/{scene}/pano/{tele_timestamp}.jpg`

```bash
# 단일 파일
python visualize_ego_pose.py \
  --gt-json    data/icn/annos/dcv/251126/_20251126_152732_20hz/front/gt_meta.json \
  --samples-root data/icn/samples \
  --output-dir output/viz

# 전체 재귀 처리
python visualize_ego_pose.py \
  --gt-root    data/icn/annos/dcv \
  --samples-root data/icn/samples \
  --output-dir output/viz

# 빠른 샘플링 (50개마다 1개, 최대 10개)
python visualize_ego_pose.py \
  --gt-json    data/icn/annos/dcv/251126/_20251126_152732_20hz/front/gt_meta.json \
  --samples-root data/icn/samples \
  --output-dir /tmp/viz_test \
  --every-n 50 --max-count 10

# Pano 모드 (tele 기준 최근접 매칭)
python visualize_ego_pose.py \
  --gt-root    data/icn/annos/dcv \
  --samples-root data/icn/samples \
  --output-dir output/viz \
  --mode pano
```

| 옵션 | 기본값 | 설명 |
|------|--------|------|
| `--gt-json` | *(필수)* | 단일 `gt_meta.json` 경로 |
| `--gt-root` | *(필수)* | 재귀 탐색 루트 (`--gt-json`과 택1) |
| `--samples-root` | `data/icn/samples` | 카메라 이미지 루트 |
| `--output-dir` | *(필수)* | 출력 루트 (samples 폴더 구조 미러링) |
| `--mode` | `normal` | 시각화 모드 (`normal` 또는 `pano`) |
| `--width` | `960` | 출력 이미지 폭 (px) |
| `--map-height` | `480` | 위성사진 높이 (px) |
| `--zoom` | `18` | 위성사진 줌 레벨 |
| `--every-n` | `1` | N번째 엔트리마다 처리 (1=전체) |
| `--max-count` | `0` | 파일당 최대 처리 수 (0=무제한) |

---

## 5. `annotate_planes.py` — Ground Plane 어노테이션

인터랙티브 GUI로 위성사진에서 마우스 클릭으로 `planes_latlon` 좌표를 어노테이션합니다.
결과는 `gt_meta_plane.json`에 저장되며 **원본 `gt_meta.json`은 변경되지 않음**.
삭제 전파/복원 방지 상태는 `gt_meta_plane_state.json`에 저장됩니다.

추가로 다음이 반영되어 있습니다.
- `--mode label`(기본) / `--mode viz`(읽기 전용 경량 확인) / `--mode save`(viz 화면 JPG 배치 저장) 지원
- 이미지 투영(`project_to_camera`)은 왜곡 계수(`cam_int_distortion`)를 사용합니다.
- 위성 패널의 FOV 경계선도 왜곡 계수 기반 ray로 계산합니다.
- `front→tele` 전이는 기본 OFF이며, 옵션/단축키로 켜고 끌 수 있습니다.
- 위성 미리보기 창은 `z` 키로 ON/OFF 토글합니다.

```bash
# 단일 파일 (카메라별로 실행)
python annotate_planes.py \
  --gt-json    data/icn/annos/dcv/251126/_20251126_152732_20hz/front/gt_meta.json \
  --samples-root data/icn/samples \
  --cam-intrinsic-yaml /Users/albert/data/icn/ego/cam_intrinsic.yaml

# 전체 재귀 처리 (세션을 순서대로 진행)
python annotate_planes.py \
  --gt-root    data/icn/annos/dcv \
  --samples-root data/icn/samples

# front→tele 전이를 켠 상태로 시작
python annotate_planes.py \
  --gt-json    data/icn/annos/dcv/251126/_20251126_152732_20hz/front/gt_meta.json \
  --samples-root data/icn/samples \
  --front-tele-propagation

# 결과 확인 전용 경량 모드 (read-only)
python annotate_planes.py \
  --gt-json    data/icn/annos/dcv/251126/_20251126_152732_20hz/front/gt_meta.json \
  --samples-root data/icn/samples \
  --mode viz

# viz와 동일한 화면을 JPG로 배치 저장 (GUI 없음)
python annotate_planes.py \
  --gt-root    data/icn/annos/dcv \
  --samples-root data/icn/samples \
  --mode save \
  --out-dir output/plane_viz
```

| 옵션 | 기본값 | 설명 |
|------|--------|------|
| `--gt-json` | *(필수)* | 단일 `gt_meta.json` 경로 |
| `--gt-root` | *(필수)* | 재귀 탐색 루트 (`--gt-json`과 택1) |
| `--samples-root` | `data/icn/samples` | 카메라 이미지 루트 |
| `--cam-intrinsic-yaml` | `/Users/albert/data/icn/ego/cam_intrinsic.yaml` | 왜곡 계수(`cam_int_distortion`)를 읽을 YAML 경로 |
| `--width` | `800` | 창 너비 (px) |
| `--map-height` | `400` | 위성사진 높이 (px) |
| `--zoom` | `18` | 위성사진 줌 레벨 |
| `--mode` | `label` | 실행 모드 (`label`: 전체 라벨링, `viz`: 읽기 전용 경량 확인, `save`: viz 화면 JPG 배치 저장) |
| `--out-dir` | *(선택)* | `save` 모드 출력 루트 (`save` 모드에서는 필수) |
| `--front-tele-propagation` / `--no-front-tele-propagation` | `OFF` | front 라벨의 tele 전이 초기 상태 |

### 창 레이아웃

```
┌──────────────────────────────────┐
│  [상태바] Scene | Entry N/M | ...│
├──────────────────────────────────┤
│                                  │
│   카메라 이미지                   │  ← 투영된 녹색 점 표시
│                                  │
├──────────────────────────────────┤
│                                  │
│   위성사진                        │  ← 빨간 점(자차) + 녹색 점(어노테이션)
│                                  │
└──────────────────────────────────┘
```

### 마우스 조작 (`--mode label` 전용)

| 조작 | 동작 |
|------|------|
| 위성사진 **클릭** | 녹색 포인트 추가 |
| **Shift** + 클릭 | 가장 가까운 포인트 드래그 시작 |
| **Ctrl** + 클릭 | 가장 가까운 포인트 삭제 (현재+이후 프레임 전파 삭제) |
| **Ctrl+Shift** + 클릭 | 가장 가까운 포인트 삭제 (현재 프레임만) |
| 위성사진 **우클릭** | 가장 가까운 포인트 삭제 (현재+이후 프레임 전파, macOS 친화) |
| **Shift** + 위성사진 우클릭 | 가장 가까운 포인트 삭제 (현재 프레임만) |

### 키보드 단축키

`--mode label`:

| 키 | 동작 |
|----|------|
| `n` 또는 `→` | 다음 엔트리 (자동 저장) |
| `p` 또는 `←` | 이전 엔트리 (자동 저장) |
| `↑` | 10프레임 앞으로 이동 (자동 저장) |
| `↓` | 10프레임 뒤로 이동 (자동 저장) |
| `]` | 다음 scene/folder로 이동 |
| `[` | 이전 scene/folder로 이동 |
| `+` / `-` | 위성 줌 인/아웃 |
| `r` | `label` ↔ `viz` 모드 전환 (`label → viz` 시 현재 프레임 즉시 저장) |
| `z` | 위성 미리보기 창 ON/OFF 토글 (기본 OFF) |
| `t` | front session에서만 `front→tele` 전이 ON/OFF 토글 |
| `q` 또는 `Esc` | 종료 (자동 저장) |

`--mode viz`:

| 키 | 동작 |
|----|------|
| `n` 또는 `→` | 다음 엔트리 |
| `p` 또는 `←` | 이전 엔트리 |
| `↑` | 10프레임 앞으로 이동 |
| `↓` | 10프레임 뒤로 이동 |
| `]` | 다음 scene/folder로 이동 |
| `[` | 이전 scene/folder로 이동 |
| `+` / `-` | 위성 줌 인/아웃 |
| `r` | `viz` ↔ `label` 모드 전환 |
| `q` 또는 `Esc` | 종료 |

`viz` 모드에서는 마우스 편집, `z`(위성 미리보기), `t`(front→tele 토글)가 비활성화되며 포인트 ID 텍스트는 숨김 처리됩니다.
`r`로 바꾼 모드는 같은 실행 세션에서 scene 이동(`]`/`[`) 후에도 유지됩니다.

`--mode save`:

- GUI를 띄우지 않고 프레임 전체를 배치 처리해 JPG 저장
- 렌더는 `viz`와 동일한 읽기 전용 화면(상태바+카메라+위성, 포인트 ID 숨김)
- 출력 경로: `{out-dir}/{date}/{scene}/{camera}/{timestamp}.jpg`
- 기존 파일이 있으면 덮어쓰기

### 전이/미리보기 동작 (`--mode label`)

- `front→tele` 전이:
  - 기본값 OFF
  - ON일 때만 front 저장 시 timestamp 매칭된 tele 프레임으로 라벨이 전이됨
  - `tele` 또는 기타 카메라 세션에서는 전이되지 않음
- 위성 미리보기:
  - `z`를 눌러 ON으로 만들면, 위성 패널 위 마우스 위치를 기준으로 별도 창 표시
  - 미리보기 줌은 세션 시작 `--zoom` 값을 사용
- 삭제 동작:
  - `Ctrl+클릭` / 우클릭: 현재 프레임 + 이후 프레임에서 해당 ID 제거
  - `Ctrl+Shift+클릭` 또는 `Shift+우클릭`: 현재 프레임에서만 제거 (이후 프레임 유지)

### 저장 동작

- `label` 모드:
  - 클릭·드래그·삭제 즉시 `gt_meta_plane.json`에 저장
  - ID 상태(`next_plane_id`, 삭제 block interval, frame별 point id 매핑, 마지막 좌표)는 `gt_meta_plane_state.json`에 저장
  - 이미 `gt_meta_plane.json`이 존재하면 해당 파일에서 기존 어노테이션 불러옴
  - `gt_meta.json`은 절대 수정되지 않음
- `viz` 모드:
  - `gt_meta_plane.json` / `gt_meta_plane_state.json`을 **수정하지 않음** (read-only)
- `save` 모드:
  - `gt_meta_plane.json` / `gt_meta_plane_state.json`을 **수정하지 않음**
  - 렌더 결과만 `--out-dir`에 JPG로 저장

### 출력 포맷 (`gt_meta_plane.json` 추가 필드)

```json
{
  "token": 1764138454,
  "pose": [...],
  "images": "...",
  "planes_latlon": [
    [37.4615, 126.4403],
    [37.4618, 126.4407]
  ]
}
```

`gt_meta_plane_state.json` 예시:
```json
{
  "next_plane_id": 123,
  "id_block_intervals": {
    "102": [[35, null]],
    "118": [[20, 24]]
  },
  "id_last_latlon": {
    "102": [37.4618, 126.4407],
    "118": [37.4621, 126.4412]
  },
  "frame_point_ids": {
    "120": [101, 102],
    "121": [101]
  }
}
```

---

## 일반적인 워크플로우

```
1. extract_ros2_images.py   MCAP → JPG 이미지 추출
          ↓
2. check_nav_gaps.py        nav_fusion 갭 검사 (품질 확인)
          ↓
3. extract_ego_pose.py      MCAP + 이미지 → gt_meta.json 생성
          ↓
4. visualize_ego_pose.py    gt_meta.json → 합성 이미지 (검수)
          ↓
5. annotate_planes.py       gt_meta.json → gt_meta_plane.json (어노테이션)
```

---

## 의존성

```bash
# ROS2 불필요 스크립트
python3 -m pip install Pillow staticmap tqdm opencv-python numpy

# ROS2 필요 스크립트 (ROS2 Humble 환경)
source /opt/ros/humble/setup.bash
# rosbag2_py, rclpy, cv_bridge, rosidl_runtime_py 는 ROS2와 함께 설치됨
```
