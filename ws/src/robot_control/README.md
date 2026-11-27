# robot_control — ⑤ 동작 제어

Doosan M0609 + OnRobot RG2 로 작업대 위 과자를 집어 상자에 넣는 ROS 2 (Jazzy) 패키지입니다.
계획(④)이 "무엇을 · 상자 안 어디에 · 어느 변을 쥘지 · 순서" 를 정하면, 제어는 **TCP 자세 · 경로 · 실행** 을 맡습니다.

> 기준: 2026-11-27, develop `411aa43` 병합 후.
> 표시: [확인됨] 직접 실행해 확인 · [추정] 계산 · 가정 · [제안] 팀 확정 전 · [미정] 아직 안 정함

---

## 한눈에 보기

| 구분 | 상태 |
|---|---|
| 자세 계산 · 안전 검사 · 그리퍼 · 두산 이동 | 완료, pytest 55개 통과 [확인됨] |
| 에뮬레이터 (가상 그리퍼, 힘 제어 끔) | 오레오 · 빼빼로 · 마이쮸 3종을 상자에 넣기 성공 (약 110초) [확인됨] |
| 실제 로봇 | 아직 안 함 |
| 인지 데이터로 집기 (손목 카메라 보정) | **다음 작업** (설계 아래 참고) |
| 계획 `/pack` 액션 서버 | 그다음 작업 |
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
| `pick_test.py` | 노드: 집기 시험 · 상자에 넣기 시험 |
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

# 도구
ros2 run robot_control go_home     # home 으로 이동
ros2 run robot_control ik_check    # 자세별 역기구학 표
```

| `pick_test` 파라미터 | 값 |
|---|---|
| `target` | `table` (제자리에 다시 놓기, 기본) · `box` (상자 안 정해진 자리) |
| `item` | `oreo` · `pepero` · `mychew` · `all` (기본) |
| `dry_run` | `true` (기본) 면 계획 · 안전 검사만 |
| `gripper_mode` | `virtual` · `digital` · `modbus` (빈 값이면 robot.yaml) |
| `place_force` | `true` · `false` (빈 값이면 robot.yaml) |
| `tcp` | `none` 이면 `set_tcp` 건너뜀 (TCP 없는 에뮬레이터용) |

---

## 3. 앞으로 할 것

### 3-1. 다음 작업: 인지 데이터로 집기 + 손목 카메라 보정

목표는 인지가 물건 위치를 보내기만 하면 로봇이 그 물건 위로 가서, 손목 카메라로 위치를 한 번 더 맞춘 뒤 집는 것입니다.

```mermaid
graph TD
    P["인지 /perception/objects<br/>SceneObject[] (m, 쿼터니언, shelf)"] --> A["A. perception_adapter<br/>→ ItemSpec (mm, yaw, BASE)"]
    A --> M["거점 → 접근점 (물건 위)"]
    M --> C["C. wrist_camera<br/>깊이 · 컬러 · camera_info 1장"]
    C --> B["B. vision_refine<br/>실제 중심 · yaw · 윗면 높이"]
    B --> S["자세 다시 계산 → 안전 검사"]
    S --> G["수직 movel 로 집기 → 놓기"]
```

| 순서 | 파일 (예정) | 내용 |
|---|---|---|
| A | `perception_adapter.py` | `SceneObject` → `ItemSpec`. m → mm, 쿼터니언 → yaw. 크기가 0 이면 robot.yaml 값. `product_id` 가 없거나 모르는 이름이면 `class_name` 으로 찾음 |
| B | `vision_refine.py` | 깊이 영상에서 작업대보다 높은 덩어리 → `minAreaRect` → 픽셀 → 카메라 → 그리퍼 → BASE. Hand-Eye 는 `ws/src/test/common/T_gripper2camera.npy`. 인지 값과 차이가 크면 집지 않고 `GRASP_FAILED` |
| C | `wrist_camera.py` | RealSense 토픽 구독 (`ws/src/test/common/realsense.py` 와 같은 토픽) |
| D | `pick_test` 에 `source:=perception` · `vision:=on/off` | `/perception/objects` 호출 → A → (B · C) → 집기 |

시험 순서:
1. pytest 로 A, B 를 시험합니다. B 는 합성 깊이 영상으로 확인합니다.
2. 통합 파트 `integration_mock` 의 `mock_perception` 과 에뮬레이터로 `vision:=off` 를 돌립니다.
3. 실제 로봇과 카메라로 `vision:=on` 을 돌립니다.

손목 카메라 보정은 제어가 깊이 영상 + OpenCV 로 직접 하는 안입니다 [제안].
인지 학습이 빼빼로 1종만 끝났고, 집기 직전 보정은 빨라야 하기 때문입니다.

### 3-2. 그다음: 계획 `/pack` 액션 서버

- `PackingPlan.items` 를 배열 순서대로 실행합니다. `place_center_mm` (상자 좌표계) 는 `box_pose` 로 BASE 로 바꿉니다.
- `grip_axis_on_object` · `grip_axis_in_box` 를 따르고 바꾸지 않습니다. 지금 코드는 항상 짧은 변을 쥐므로 이 부분을 고쳐야 합니다.
- 계획 부탁을 반영합니다:
  - goal 을 수락한 뒤 문제가 있으면 abort + result 를 채웁니다 (거부하지 않음).
  - 실패하면 쥔 물건을 내려놓고 `holding_item` 을 채운 뒤 보고합니다.
  - 300초 안에 result 를 보냅니다.
- `motion_tasks.py` 의 `make_result` 를 함께 씁니다.
- 실행할 때는 통합 mock 의 `mock_control` (같은 `/pack` 이름) 을 띄우지 않습니다.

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
| 인지 | `SceneObject.pose` 는 m · 쿼터니언, `frame_id` = `shelf` (= 로봇 BASE 로 가정) 로 보내 주세요. 오레오 · 몽쉘 · 마이쮸의 YOLO 클래스 이름이 정해지면 알려 주세요 [미정] |
| 계획 | 실측값 (위 1-4) 반영, 팔 높이 한도 (상자 안 먼 쪽 높은 배치 피하기), 큰 것 먼저 순서. 자세한 내용은 `history/history_제어/2026-11-27/계획파트_전달사항.md` |
| 계획 · 통합 | `motion_tasks.py` `REASONS` 에 `UNSAFE_POSE` · `GRIP_WIDTH_EXCEEDED` 추가 요청 |
| 통합 | `integration_mock/config/mock_seed.json` 이 아직 옛 상품 ID (`pepero_box` 등) 를 씀. 제어 어댑터는 옛 ID 도 받게 할 예정 |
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
