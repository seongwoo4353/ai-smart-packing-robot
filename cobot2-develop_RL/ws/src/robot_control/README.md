# robot_control — ⑤ 동작 제어

Doosan M0609 + OnRobot RG2 로 작업대 위 과자를 집어 상자에 넣는 ROS 2 (Jazzy) 패키지입니다.
계획(④)이 "무엇을 · 상자 안 어디에 · 어느 변을 쥘지 · 순서" 를 정하면, 제어는 **TCP 자세 · 경로 · 실행** 을 맡습니다.

> 기준: 2026-11-27, develop `411aa43` 병합 후.
> 표시: [확인됨] 직접 실행해 확인 · [추정] 계산 · 가정 · [제안] 팀 확정 전 · [미정] 아직 안 정함
>
> **계획 파트 · 다른 파트용 요약 (띄우는 법 · goal 값 · 거절 조건 · 카메라 인식 시험)**: [`docs/계획파트_연결안내.md`](docs/계획파트_연결안내.md) (2026-11-29)

---

## 한눈에 보기

| 구분 | 상태 |
|---|---|
| 자세 계산 · 안전 검사 · 그리퍼 · 두산 이동 | 완료 [확인됨] |
| 에뮬레이터 (가상 그리퍼, 힘 제어 끔) | 오레오 · 빼빼로 · 마이쮸 3종을 상자에 넣기 성공 (약 110초) [확인됨] |
| 인지 데이터로 집기 + 손목 카메라 보정 | 코드 완료, pytest 통과 (합성 깊이 영상 · 통합 mock 데이터). 에뮬레이터 · 실물 시험 전 |
| 실제 로봇 | 아직 안 함 |
| 계획 `/pack` 액션 서버 (작업 순서대로 실행) | 코드 완료, pytest 통과 · 로봇 없이 ROS 액션 주고받기 확인. 에뮬레이터 · 계획 노드 연결 시험 전 |
| 몽쉘 (모서리 밀어 세우기) · 안전 · 상자 접기 | 나중 |

---

## 1. 지금까지 한 것

### 1-1. 이동 구조: 거점 + 접근점 + 수직 통로

```mermaid
graph LR
    H1[작업대 거점<br/>table_hub] -- movejx --> A1[집기 접근점<br/>물건 바로 위]
    A1 -- movel 수직 --> G[잡기]
    G -- movel 수직 --> A1
    A1 -- movej --> H1
    H1 -- movej --> H2[상자 거점<br/>box_hub]
    H2 -- movejx --> A2[놓기 접근점<br/>놓을 자리 바로 위]
    A2 -- movel 수직 --> P[놓기]
    P -- movel 수직 --> A2
    A2 -- movej --> H2
```

- **거점**: 사람이 TP 로 기록한 관절 자세입니다 (`robot.yaml waypoints`). 거점으로 갈 때는 `movej` 를 씁니다.
- **접근점**: 물건이나 놓을 자리 바로 위로, 매번 계산합니다. 거점에서 접근점으로는 `movejx` (자세를 주면 관절 보간 이동) 로 갑니다.
- 집는 거점과 놓는 거점이 같으면 거점을 거치지 않고, 들어 올린 뒤 놓기 접근점으로 바로 `movejx` 합니다.
- **물건 근처**: 수직 `movel` 로만 움직여 옆 물건이나 상자 벽에 닿지 않게 합니다.
- **접근점 높이**: 쥔 물건 바닥이 넘어야 할 것보다 30 mm 위에 오게 합니다.
  - 집는 쪽은 60 mm 안에 있는 옆 물건만 넘습니다.
  - 놓는 쪽은 상자 벽을 넘습니다.
- **팔 높이 한도**: 멀리 뻗을수록 높이 올릴 수 없습니다.
  - URDF 치수로 `z_max(r)` 를 계산해 안전 검사에 넣었습니다 (`reach.py`).
  - 예: TCP 206 · 여유 30 일 때 r 650 mm 에서 약 207 mm, r 700 mm 에서 약 119 mm.

### 1-2. 모듈 구성

계산 모듈은 ROS · 두산을 import 하지 않아 로봇 없이 pytest 로 시험할 수 있습니다.
`DSR_ROBOT2` 를 import 하는 곳은 `robot.py` 하나뿐입니다.

| 파일 | 하는 일 |
|---|---|
| `config/robot.yaml` | 모든 실측값 · 설정 (코드 수정 없이 이 파일만 고침) |
| `config.py` · `task.py` | 설정 읽기, `ItemSpec` (물건) · `PlaceTarget` (놓을 곳) · `PickPlaceTask` (자세 6개) |
| `transforms.py` | 두산 posx (ZYZ, mm/deg) ↔ 회전행렬 · 쿼터니언. 아래 방향 TCP 의 손목각 = A − C |
| `grasp_geometry.py` | 물건 → 자세 6개 (pre_grasp · grasp · lift · pre_place · place · retreat), 벌림 폭 |
| `reach.py` | M0609 팔 높이 한도 |
| `dsr_safe.py` | 안전 검사 (작업 범위 · 도달 · 작업대 높이 · 아래 방향), `ikin` → `fkin` 왕복 확인 |
| `box_layout.py` | 상자 안 자리 → BASE 좌표 |
| `motion_steps.py` | 자세 → 이동 단계 목록 (MOVE_HUB · MOVE_JOINT · MOVE_LINE · GRIPPER_* · PLACE_BY_CONTACT) |
| `executor.py` | 단계 실행, 쥔 뒤 폭으로 집기 성공 확인 |
| `gripper.py` | RG2: `virtual` (에뮬레이터) · `digital` (디지털 출력) · `modbus` (두산 Modbus 함수) |
| `robot.py` | 두산 API 연결 (`DR_init` → `DSR_ROBOT2`), 서비스 준비 대기, 정지 (`motion/move_stop`) |
| `perception_adapter.py` | 인지 `SceneObject` (m, 쿼터니언) → `ItemSpec` (mm, yaw). 상품 이름 · 별칭 찾기, 기울어짐 · 신뢰도 · 좌표계 검사 |
| `vision_refine.py` | 손목 카메라 깊이 영상 → 물건 실제 중심 · yaw. 촬영 자세 계산 |
| `wrist_camera.py` | RealSense 깊이 · camera_info 구독, 촬영 1장 받기 (ROS) |
| `perception_client.py` | `/perception/objects` 서비스 부르기 (ROS) |
| `pick_test.py` | 노드: 집기 시험 · 상자에 넣기 시험 (`source` · `vision` 파라미터) |
| `pack_plan.py` | `/pack` goal (`PackingPlan`) → 실행 계획. 계획이 고른 쥐는 변 · 상자 안 방향을 따름, 미리 검사 |
| `pack_result.py` | `/pack` result 만들기 (계획 `motion_tasks.make_result` 와 같은 규칙), 제어 오류 코드 → 계획 reason_code |
| `pack_server.py` | 노드: `/pack` 액션 서버 (feedback · 취소 · 280 초 시간 한도 · 쥔 채 실패하면 내려놓기) |
| `camera_scan.py` | 관찰 사진 1장 → 물건 위치: YOLO 마스크 안 깊이 점(포인트클라우드) → 중심 · 방향 · 크기 · 윗면 높이, robot.yaml 크기와 비교 |
| `scan_runner.py` | 노드 쪽: 관찰 자세로 이동 → 컬러 · 깊이 → YOLO → "모든 물건이 화면 안 · 5 장 연속 같음" 확인 → 측정 · 사진 저장 |
| `run_log.py` | 실행 기록: `pick_test` 1회 · `pack_server` goal 1개마다 날짜별 파일에 한 줄 (robot.yaml `run_log.dir`, 부모 폴더가 없으면 `~/.ros/robot_control_runs`) |
| `tools.py` | 노드: `go_home`, `ik_check` (자세마다 해 공간 0~7 역기구학 표, 로봇 안 움직임) |

### 1-3. 정한 것 (제어 내부)

- 좌표는 BASE 기준이고, 두산 사용자 좌표계는 만들지 않습니다. 인터페이스의 `shelf` 좌표계 = BASE 로 가정합니다 [제안].
- 잡을 때는 위치 제어만 씁니다. 놓을 때만 순응 + 힘 제어로 닿으면 멈춥니다 (`check_force_condition == 0`). 에뮬레이터에서는 끕니다.
- 쥐는 힘은 물건별 고정값입니다: 오레오 10, 빼빼로 6, 마이쮸 8 N [추정]. 나중에 무게 · 파손 정보로 바꿉니다.
- `product_id` 는 상품 DB 이름을 씁니다: `OREO_original` · `pepero_almond` · `jelly_red` (마이쮸) · `pie` (몽쉘).

### 1-4. 실측값 (`config/robot.yaml`)

| 항목 | 값 |
|---|---|
| TCP | `GripperDA_v1`, Z 206 mm (나머지 0 가정) |
| home | `[0, 0, 90, 0, 90, 0]` |
| 작업대 윗면 Z | 34.5 mm |
| 상자 (2-1호) | 내부 340 × 245 × 100, 내부 모서리 (333.65, 74.22), 바닥 Z 35.5, 긴 변 +X |
| 과자 (긴 변 × 짧은 변 × 높이) | 몽쉘 230 × 200 × 55 · 오레오 220 × 50 × 50 · 빼빼로 160 × 85 × 20 · 마이쮸 125 × 30 × 10 |
| 상자 안 자리 [추정] | 몽쉘 (사람이 먼저 넣음, 로봇 쪽 벽) → 오레오 → 빼빼로 · 마이쮸 (몽쉘 위) |

### 1-5. 에뮬레이터에서 겪은 문제와 해결

| 증상 | 원인 | 해결 |
|---|---|---|
| `set_tcp` 가 −1 을 돌려줌 | 에뮬레이터에 TCP 가 없음, 같은 TCP 를 다시 설정해도 −1 | 현재 TCP 가 같으면 건너뜀, `tcp:=none` 옵션 |
| `set_tcp` 에서 멈춤 | 서비스를 찾기 전에 요청을 보냄 | `wait_for_services` 로 서비스 준비를 기다림 |
| Ctrl+C 로 안 멈춤 | 종료된 컨텍스트로 정지 서비스 호출 | 새 컨텍스트로 `move_stop` 호출 |
| 높은 자세 역기구학 실패 | 멀리서 높이 올리면 팔이 닿지 않음 | 거점 + 접근점 구조, 팔 높이 한도 검사 |

---

## 2. 실행 방법

빌드는 사람이 직접 합니다.

```bash
cd ~/ws_cobot2_pjt/cobot2/ws        # 각자 워크스페이스
colcon build --symlink-install --packages-select packing_interfaces packing_planner robot_control
source install/setup.bash
```

```bash
# 시험 (로봇 필요 없음)
cd src/robot_control && python3 -m pytest -q test

# 1) 계획만 출력 (기본 dry_run=true, 로봇 안 움직임)
ros2 run robot_control pick_test --ros-args -p item:=oreo

# 2) 에뮬레이터 (sodvir 실행 후): 상자에 3종 넣기
ros2 run robot_control pick_test --ros-args -p target:=box -p dry_run:=false

# 3) 실제 로봇 (sodreal 실행 후): Modbus 그리퍼 + 닿음 감지
ros2 run robot_control pick_test --ros-args -p target:=box -p dry_run:=false \
    -p gripper_mode:=modbus -p place_force:=true

# 4) 인지 결과로 집기 (인지 노드가 없으면 통합 파트 가짜 인지 노드를 먼저 띄움)
ros2 run integration_mock mock_perception
ros2 run robot_control pick_test --ros-args -p source:=perception               # 계획만
ros2 run robot_control pick_test --ros-args -p source:=perception -p dry_run:=false

# 5) 인지 + 손목 카메라 보정 (실제 로봇 + RealSense 노드 실행 후)
ros2 run robot_control pick_test --ros-args -p source:=perception -p vision:=on \
    -p dry_run:=false -p gripper_mode:=modbus -p place_force:=true

# 5-1) 카메라로 인식해서 집기 (인지 노드 없이, YOLO 직접) — 아래 "카메라로 집기" 참고
~/.venvs/yolo/bin/python -m robot_control.pick_test --ros-args -p source:=camera -p target:=box

# 6) 계획 /pack 액션 서버 (통합 mock 의 mock_control 은 띄우지 않음: 같은 /pack 이름)
ros2 run robot_control pack_server                          # 로봇 없이 (기본 dry_run=true)
ros2 run robot_control pack_server --ros-args -p dry_run:=false     # 에뮬레이터
ros2 run robot_control pack_server --ros-args -p dry_run:=false \
    -p gripper_mode:=modbus -p place_force:=true -p vision:=on      # 실제 로봇

# 도구
ros2 run robot_control go_home     # home 으로 이동
ros2 run robot_control ik_check    # 자세별 역기구학 표
```

실행할 때마다 기록이 한 줄씩 남습니다 (일일정리에서 횟수 · 성공 / 실패를 셀 때 씀):
```
2026-11-27 16:57:44 | pick_test | source=config target=box item=all dry_run=true ... | 계획만 (통과 3 · 거절 0) | 0.0 s
```

| `pick_test` 파라미터 | 값 |
|---|---|
| `source` | `config` (robot.yaml 고정 위치, 기본) · `perception` (인지 `/perception/objects`) · `camera` (관찰 자세에서 YOLO 로 직접) |
| `scan_pose` | `config` (robot.yaml `camera_scan.observe_posx` 로 이동, 기본) · `current` (지금 자세에서 찍음, 안 움직임) |
| `show` · `rviz` | 카메라 스캔 화면 (OpenCV 창) · RViz 토픽. 기본 둘 다 `true` |
| `vision` | `on` · `off` (빈 값이면 robot.yaml `vision.enabled`, 기본 false) |
| `target` | `table` (제자리에 다시 놓기, 기본) · `box` (상자 안 정해진 자리) |
| `item` | `oreo` · `pepero` · `mychew` · `all` (기본). `perception` 이면 그 종류만 고름 |
| `dry_run` | `true` (기본) 면 계획 · 안전 검사만 |
| `gripper_mode` | `virtual` · `digital` · `modbus` (빈 값이면 robot.yaml) |
| `place_force` | `true` · `false` (빈 값이면 robot.yaml) |
| `tcp` | `none` 이면 `set_tcp` 건너뜀 (TCP 없는 에뮬레이터용) |

---

## 3. 앞으로 할 것

### 3-1. 인지 데이터로 집기 + 손목 카메라 보정 (코드 완료, 2026-11-27)

인지가 물건 위치를 보내면 로봇이 그 물건 위로 가서, 손목 카메라로 위치를 한 번 더 맞춘 뒤 집습니다.

```mermaid
graph TD
    P["인지 /perception/objects<br/>SceneObject[] (m, 쿼터니언, shelf)"] --> A["perception_adapter<br/>→ ItemSpec (mm, yaw, BASE)"]
    A --> M["거점 → 촬영 자세 (물건 위, movejx)"]
    M --> C["wrist_camera<br/>깊이 영상 1장 + camera_info"]
    C --> B["vision_refine<br/>실제 중심 · yaw"]
    B --> S["자세 6개 다시 계산 → 안전 검사 → ikin"]
    S --> G["보정된 접근점 (movel) → 수직으로 잡기 → 놓기"]
```

**인지 결과 바꾸기** (`perception_adapter.py`)
- 위치: m → mm로 바꿉니다. `shelf` = BASE로 봅니다 [제안].
- 회전: 위를 보는 로컬 축이 높이, 남은 두 축 중 긴 쪽이 긴 변입니다. yaw = 긴 변이 BASE X축과 이루는 각입니다.
- 크기: `dimensions_m`이 0이면 robot.yaml `items`의 크기를 씁니다.
- 상품 이름: `product_id`로 찾고, 없으면 `robot.yaml perception.product_aliases`, 그다음 `class_name`으로 찾습니다.
  - YOLO 이름(`peppero_almond`)과 통합 mock의 옛 ID(`pepero_box`)도 받습니다.
- 집지 않는 경우:
  - `UNKNOWN_PRODUCT`: 모르는 상품
  - `LOW_CONFIDENCE`: 신뢰도 0.5 미만
  - `BAD_FRAME`: BASE로 볼 수 없는 좌표계
  - `BAD_POSE`: 15° 넘게 기울어짐

**손목 카메라 보정** (`vision_refine.py`)
- 촬영 자세: 카메라가 물건 중심 바로 위, 작업면에서 330 mm 높이에 오게 합니다.
  - 팔 높이 한도를 넘으면 한도까지만 올립니다. 카메라와 물건 윗면 사이가 180 mm보다 가까우면 촬영하지 않습니다.
  - 손목은 물건 긴 변이 영상 가로를 따라가게 돌립니다. D435i 세로 시야가 좁아서, 오레오 220 mm가 세로로 들어가면 양 끝이 잘리기 때문입니다.
  - 카메라가 손끝 옆(약 32, 77 mm)에 있어서, 멀리 있는 물건은 카메라를 맞추면 손끝이 도달 범위를 넘을 수 있습니다.
    그래서 손목 yaw → yaw + 180°(카메라가 반대편) → 손끝을 물건 바로 위 순서로 시도합니다. 실제 배치의 오레오(x 684)는 180°로 촬영합니다.
- 보정 계산:
  1. 깊이 픽셀을 BASE 점으로 바꿉니다.
  2. 작업면 + 6 mm보다 높은 점만 남깁니다.
  3. 위에서 본 높이 지도(2 mm 한 칸)로 만들어 인지 위치에 가장 가까운 덩어리를 고릅니다.
  4. `cv2.minAreaRect`로 감싸 중심과 yaw를 얻습니다.
- 인지 값과 차이가 크면 집지 않고(`VISION_MISMATCH`) 그리퍼를 연 채 위로 빠집니다.
  - 기준: 위치 30 mm, 회전 20°, 크기 25 mm [추정]
- Hand-Eye는 팀 `ws/src/test/common/T_gripper2camera.npy`(11-24 보정) 값을 robot.yaml `vision.T_gripper2camera`에 옮겨 적었습니다.
  - 카메라가 손끝보다 약 177 mm 위에 있습니다.
- 크기와 높이는 인지·DB 값을 그대로 쓰고, 중심과 yaw만 바꿉니다.

**확인한 것** [확인됨, pytest]
- 합성 깊이 영상에서 실제 위치를 ±3 mm, ±2° 안으로 찾습니다.
- 16 mm 옆에 빼빼로가 있어도 오레오만 골라냅니다.
- 50 mm 넘게 다르면 거부하고, 물건이 없으면 실패로 처리합니다.
- 통합 `mock_seed.json` 데이터로 계획까지 됩니다.

**아직 확인 안 한 것**
- 실제 RealSense 토픽 이름: ROS 2 realsense 기본은 `/camera/camera/...`일 수 있습니다. 다르면 robot.yaml `vision.depth_topic`을 고칩니다.
- 실물 깊이 잡음, 상자 옆면이 보일 때의 정확도
- Hand-Eye 보정할 때 TCP가 설정돼 있었는지: `hand_eye_frame: tcp`로 가정했습니다 [추정].

### 카메라로 집기 (`source:=camera`, 2026-11-28)

인지 노드가 생기기 전까지 제어가 직접 YOLO 로 인식해서 집는 방법입니다.

**준비 (한 번만)**
```bash
# YOLO 가상환경 (시스템 파이썬과 분리, numpy 1.26 고정) — 이미 있으면 건너뜀
python3 -m venv --system-site-packages ~/.venvs/yolo
~/.venvs/yolo/bin/pip install "numpy==1.26.4" torch torchvision --index-url https://download.pytorch.org/whl/cpu --extra-index-url https://pypi.org/simple
~/.venvs/yolo/bin/pip install ultralytics "numpy==1.26.4"
# 모델 (인지 파트 train_v11 = 최종, 8종 — 12-02 v8 → v11. robot.yaml camera_scan.model_path 와 같은 경로)
# zip 은 저장소에 없음: 인지 파트가 12-02 에 공유한 train_v11-*.zip 을 받아서 풀기
mkdir -p ~/yolo_models/v11
unzip -o -j <받은 위치>/train_v11-*.zip train_v11/weights/best.pt -d ~/yolo_models/v11
```

**실행 순서** (터미널마다 `source /opt/ros/jazzy/setup.bash` · 두산 · `ws/install/setup.bash`)
```bash
# 터미널 1: 로봇 (실물 sodreal)       터미널 2: 카메라 (realsense-viewer 는 끈 상태로)
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
# 터미널 3: 화면 확인 (관찰 자세에서 과자 3개가 다 보이는지)
ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw
# 터미널 4: ① 인식만 (관찰 자세로 가서 찍고, 계획을 출력하고 home 으로. 집지 않음)
~/.venvs/yolo/bin/python -m robot_control.pick_test --ros-args -p source:=camera -p target:=box
# ② 1개만 집기 (TP 속도 낮게)
~/.venvs/yolo/bin/python -m robot_control.pick_test --ros-args -p source:=camera -p target:=box \
    -p item:=oreo -p dry_run:=false -p gripper_mode:=modbus -p place_force:=true
# ③ 3종 (오레오 → 빼빼로 → 마이쮸, 몽쉘은 사람이 먼저 상자에)
~/.venvs/yolo/bin/python -m robot_control.pick_test --ros-args -p source:=camera -p target:=box \
    -p dry_run:=false -p gripper_mode:=modbus -p place_force:=true
```
**인식 결과 눈으로 보기**
- OpenCV 창 (`-p show:=true`, 기본): 찍는 동안 YOLO 바운딩박스 · 마스크, 끝나면 물건마다 잰 크기 · 방향 · 통과(초록) / 제외(빨강, 이유). `dry_run` 이면 창에서 아무 키나 누를 때까지 기다림
- RViz (`-p rviz:=true`, 기본): 물건마다 색이 다른 포인트클라우드 + 잰 상자 · 이름표 + 작업대 높이 판(회색)
  ```bash
  rviz2 -d ~/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/scan.rviz --ros-args -r /tf:=/dsr01/tf
  ```
  점들이 회색 판(robot.yaml 작업대 높이) 위에 앉아 있으면 높이가 맞는 것. 판 아래로 내려가 있으면 Hand-Eye · TCP 높이가 틀린 것
- 로그 첫 줄 `📷 작업대 높이: 카메라로 잰 값 … · 설정 34.5 → 차이 …` 가 5 mm 넘게 다르면, 원인을 찾기 전 임시로 `robot.yaml vision.z_correction_mm` 에 안내된 값을 넣으면 맞춰짐 (11-28 첫 시험: 물건 높이가 약 28 mm 낮게 나옴)
- `dry_run:=true` (기본) 여도 **관찰 자세까지는 움직입니다** (찍는 순간 로봇 자세가 필요). 안 움직이려면 TP 로 관찰 자세에 두고 `-p scan_pose:=current`
- 로그 `📷 OREO_original(0.95): 중심 (…) · yaw … · 윤곽 223×53 (robot.yaml 220×50) · 높이 …` 로 잰 값을 확인. 크기 · 높이가 robot.yaml 과 많이 다르면 그 물건은 집지 않습니다 (`[카메라] … 제외`)
- 인식 사진: `<실행 기록 폴더>/scan/<시각>.jpg` (윤곽 + 이름)
- 관찰 자세 `camera_scan.observe_posx` (568.2, −108.3, 287.6, 180, 180, 0) 는 계산값 [추정]. 실물에서 세 개가 화면 안에 다 들어오는지 확인하고, 아니면 TP 로 맞춘 TCP 값으로 바꾸세요
- 집는 높이 = 작업대 + (물건 높이 − 파지 깊이) → 물건 옆면 가운데쯤. 쥐는 힘 · 폭은 robot.yaml `items`

### 3-2. 계획 `/pack` 액션 서버 (코드 완료, 2026-11-27)

계획이 보낸 적재 계획을 **배열 순서대로** 실행합니다. 통신은 계획 노드가 이미 쓰는 `/pack` Action입니다.

| 통신 방법 | 쓰는 곳 | 이유 |
|---|---|---|
| **Action** `/pack` | 계획 → 제어 적재 계획 | 오래 걸림, 진행 상황(feedback), 도중 취소(음성 정지), 결과(실패 이유 → 부분 재계획) |
| Service | 인지 `/perception/objects` | 요청 1번에 응답 1번, 짧음 |
| Topic | 계획 → UI `/plan/preview` | 보내고 끝, 결과가 필요 없음 |

```mermaid
sequenceDiagram
    participant P as 계획 (packing_planner)
    participant C as 제어 (pack_server)
    P->>C: goal PackingPlan (items = 넣는 순서)
    C-->>P: 수락 (거부하지 않음)
    Note over C: 미리 검사: 변환 · 폭 · 안전 · 촬영 자세<br/>처음 안 되는 물건 k 앞까지만 실행
    loop 물건마다
        C-->>P: feedback (instance_id, 완료 수, 단계)
        Note over C: 집기 → (카메라 보정) → 상자에 놓기
    end
    C->>P: result (성공 목록, 실패 물건 · 단계 · 이유, 쥐고 있는지)
```

**PackingItem → 제어** (`pack_plan.py`)
- `pick_pose` → 집는 위치와 물건 방향을 얻습니다. 크기는 robot.yaml `items`에서, 상품 이름은 인지와 같은 규칙으로 찾습니다.
- `grip_axis_on_object` → 쥐는 변을 정합니다 (`length` = 긴 변, `width` = 짧은 변). **바꾸지 않습니다.**
- `place_center_mm`, `grip_axis_in_box` → 상자 안 놓을 자리와, 놓을 때 손가락이 닫히는 방향(상자 x 또는 y)을 정합니다.
- 상자 위치는 robot.yaml `pack.box_frame`으로 고릅니다.
  - 기본은 `config`(사용자 실측)입니다. 계획 `box_pose`가 아직 임시값(0.45, −0.30)이기 때문입니다.
  - 두 값이 10 mm 넘게 다르면 경고를 냅니다.
- 계획 쥐는 폭과 robot.yaml 크기가 3 mm 넘게 다르면 경고만 내고, 제어 값으로 실행합니다.
- `tipped=true`(밀어서 세우기)는 동작이 아직 없어 `ABORTED`로 보고합니다. message에 `UNSUPPORTED`를 남깁니다.

**실패 보고** (`pack_result.py`)
- 제어 오류 코드를 계획 `REASONS`로 바꿉니다:
  - `UNSAFE_POSE` → `IK_FAILED`
  - `VISION_*` → `GRASP_FAILED`
  - `GRIP_WIDTH_EXCEEDED` → `ABORTED`
  - 닿음 감지 실패(`PLACE_OFFSET`, 실제 위치를 못 잼) → `GRASP_FAILED`
  - 원래 코드는 message에 남깁니다.
- `failed_stage`는 단계마다 붙인 6개 이름(`Step.stage`)으로 보냅니다.
- 쥔 채 실패하면 집은 자리에 다시 내려놓고 `holding_item=false`로 보고합니다. 내려놓기도 실패하면 `true`입니다.
- 취소가 오면 정지 서비스로 지금 동작을 멈추고, 그 자리에서 보고합니다(움직이지 않음).
- 280초가 넘으면 `TIMEOUT`으로 보고합니다. 계획은 300초를 기다립니다.
- 계획 `motion_tasks.make_result`·`interpret_result`와 같은 결과가 나오는지 pytest로 비교합니다 [확인됨].

**계획과 맞출 것** [제안]
- 미리 검사에서 k번째 물건이 안 되면, 제어는 0 ~ k−1번째까지 넣고 k번째를 실패로 보고합니다.
  - `Pack.action` 주석은 "수락 후 바로 abort, completed 0"이지만, 그러면 `make_result` 규칙(실패 물건 = 성공한 다음 물건)과 맞지 않습니다.

### 3-3. 나중

- 몽쉘 (230 × 200, RG2 최대 벌림 110 이라 위에서 못 집음)
  - 순서: 모서리로 밀기 → 옆으로 잡기 → 세우기 → 상자 먼 쪽에 세워 넣기 → 로봇 쪽으로 밀어 눕히기
  - `PackingItem.tipped` · `tip_axis` (밀어서 세우기, 계획 기본 on) 와 연결
- 실패 시 재시도, `/alert`, `/perception/check` (놓은 뒤 결과 확인)
- 상자 접기, 속도 올리기, 역기구학 검사를 직전 거점의 해 공간 기준으로 하기

---

## 4. 다른 파트에 알릴 것 · 부탁

| 파트 | 내용 |
|---|---|
| 계획 | 실측값 (위 1-4) 반영, 팔 높이 한도 (상자 안 먼 쪽 높은 배치 피하기), 큰 것 먼저 순서. 자세한 내용은 `history/history_제어/2026-11-27/계획파트_전달사항.md` |
| 계획 · 통합 | `motion_tasks.py` `REASONS` 에 `UNSAFE_POSE` · `GRIP_WIDTH_EXCEEDED` 추가 요청 |
| 통합 | `integration_mock/config/mock_seed.json` 이 아직 옛 상품 ID (`pepero_box` 등) 를 쓰고, 물체 중심 Z 를 0 으로 보냄. 제어는 옛 ID 를 받고 Z 는 경고만 냄. 빼빼로 크기도 옛 값 (90, 실측 85) |
| 인지 | `SceneObject.pose` 는 m · 쿼터니언, `frame_id` = `shelf` (= 로봇 BASE 로 가정), `position.z` 는 물체 **중심** 높이 (작업면 위면 작업면 + 높이/2) 로 보내 주세요. 오레오 · 몽쉘 · 마이쮸의 YOLO 클래스 이름이 정해지면 robot.yaml `product_aliases` 에 넣겠습니다 [미정] |
| 공통 | TP 로 좌표를 잴 때는 TCP 설정을 확인해 주세요 (TCP 가 없으면 Z 가 약 200 mm 다르게 나옴) |

---

## 5. 아직 모르는 것 (실제 로봇에서 확인)

- RG2 Modbus 연결과 폭 읽기 (`actual_width_reg_type`)
- 닿음 감지 힘 값 (목표 5 N, 닿음 3 N)
- Ctrl+C 정지
- `movej` 곡선이 옆 물건 · 상자 벽을 스치는지 (에뮬레이터에는 작업대 · 상자가 없음)
- 상자 벽 윗면 높이 (134.5 추정), TCP 오프셋 X · Y
- 손목 카메라 Hand-Eye 값이 지금 그리퍼 장착 상태와 맞는지

---

## 6. 관련 문서

- `docs/제어_0-5단계_자세계산_안전검사.md` — 0 ~ 9단계 상세 (계산식 · 안전 검사 · reason_code · 단계별 dry run)
- `history/history_제어/` — 작업 기록 (일시별)
- `ws/src/packing_planner/docs/계획-제어_분담_및_주고받는_데이터.md` — 계획 · 제어 역할 분담
- `ws/src/packing_interfaces/README.md` — 통신 이름 · 타입
