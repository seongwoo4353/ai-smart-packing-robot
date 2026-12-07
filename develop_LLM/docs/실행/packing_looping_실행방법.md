# packing_looping 실행 방법

> 통합 파트 관리. 작성 2026-12-03 (HOTEASIK).
> 대상: `ws/src/packing_looping` (지금 쓰는 실시간 적재 루프). 예전 구조(`cobot2_bringup system.launch.py`)는 `docs/실행/실행방법.md`.
> 인자와 기본값의 기준은 코드입니다: `launch/bringup.launch.py`(`ARGS`), `launch/real.launch.py`, `packing_looping/ros/node.py`, `config/robot.yaml`.
> 이 문서가 코드와 다르면 코드를 따르고, 이 문서를 고칩니다.

---

## 0. 빌드와 source

### 빌드
빌드는 사람이 직접 합니다. 반드시 `ws/src`가 아니라 `ws`에서 합니다.
```bash
cd ~/Desktop/claude/cobot2/ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select packing_looping
```

### 새 터미널마다 source
순서가 중요합니다. 이 저장소를 반드시 마지막에 source 합니다.
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot2_ws/install/setup.bash                  # 두산 패키지 (robot:=real | virtual 일 때)
source ~/Desktop/claude/cobot2/ws/install/setup.bash   # 이 저장소 — 마지막
```

> **주의:** `ws/src` 안에서 빌드하면 `ws/src/build`, `ws/src/install`, `ws/src/log`가 생깁니다.
> 그 `install`을 source 하면 예전 코드가 돕니다. 이 폴더들은 지우고 `ws`에서만 빌드합니다.

### 준비물
- **검출 모델용 가상환경:** RF-DETR · torch는 `~/.venvs/yolo`에만 있습니다. launch가 노드를 이 python으로 띄웁니다 (인자 `python`).
- **MongoDB 주소:** `ws/src/packing_looping/resource/.env`에 한 줄 넣습니다 (git에 안 올라감).
  ```
  MONGO_URI=mongodb+srv://...
  ```
  - 2026-12-03부터는 이 파일만 읽습니다. 저장소의 `db/.env`는 더 이상 안 읽습니다.
  - 환경변수 `MONGO_URI`가 있으면 그것이 먼저입니다.
  - 주소가 없어도 동작은 계속되고, 기록만 화면 메모리에 남습니다.

---

## 1. 실행 방법 한눈에

| 상황                      | 명령                                                                      |
| ----------------------- | ----------------------------------------------------------------------- |
| 실물, 움직이지 않음 (시험)        | `ros2 launch packing_looping bringup.launch.py`                         |
| 실물, 실제로 움직임             | `ros2 launch packing_looping bringup.launch.py armed:=true`             |
| 두산 에뮬레이터 팔 + 실제 카메라     | `ros2 launch packing_looping bringup.launch.py robot:=virtual`          |
| 두산 · 카메라를 이미 따로 띄움      | `ros2 launch packing_looping bringup.launch.py robot:=none camera:=off` |
| 노드 · 화면만 (두산 · 카메라는 따로) | `ros2 launch packing_looping real.launch.py [armed:=true]`              |
| 시뮬 (로봇 · 카메라 없이)        | 아래 4장                                                                   |

화면 주소는 **http://localhost:8100** 입니다.

> **`armed:=true` 전에 확인할 것:**
> - 비상정지 장치를 손에 듭니다.
> - 작업 영역을 비웁니다.
> - 처음엔 느리게 시작합니다.
>
> `armed`가 `true`/`false`가 아닌 값(오타)이면 `false`로 보고 경고를 띄웁니다.

---

## 2. bringup.launch.py 인자

| 인자 | 기본 | 뜻 |
|---|---|---|
| `robot` | `real` | `real` = 실제 로봇(`host`), `virtual` = 두산 에뮬레이터, `none` = 띄우지 않음 |
| `camera` | `on` | `on` = RealSense `rs_launch.py` (align_depth), `off` = 띄우지 않음 |
| `armed` | `false` | `true`여야 speedl을 실제로 보냄 |
| `gripper` | `""` | `virtual` · `digital` · `modbus`. 비우면 real → `modbus`, 그 밖 → `virtual` |
| `host` | `192.168.1.100` | 실제 로봇 주소 |
| `ui` | `on` | 화면 (8100) |
| `node_delay` | `5` | 두산 · 카메라가 뜰 시간(초). 그 뒤에 노드 시작 |
| `python` | `~/.venvs/yolo/bin/python` | 노드를 띄울 python |
| `vision` | `on` | 화면에 손목 카메라 · 포인트클라우드 (제어에는 안 씀) |
| `voice` | `off` | `on` = 음성 주문 노드도 띄움. "포장 진행해 줘" = 작업대에 보이는 물건 전부 |
| `speak` | `on` | 알림을 말하는 노드 (`tts`: `auto` · `edge` · `console`) |
| `model_path` | `""` | 비우면 robot.yaml 기본. `.pth` = RF-DETR, `.pt` = YOLO |
| `config` | `""` | 비우면 설치된 `config/robot.yaml` |
| `look_before_order` | `true` | 주문 전에 관찰 자세로 이동 |
| `policy` | `false` | 실패 처리 정책 사용 |
| `robot_ns` | `/dsr01` | 두산 이름공간 |
| `box_locate` | `true` | 상자 찾기 · 따라가기 (실물만). `false`면 예전 상자 확인만 |

예시:
```bash
ros2 launch packing_looping bringup.launch.py armed:=true voice:=on
ros2 launch packing_looping bringup.launch.py box_locate:=false     # 상자 찾기 끄고 비교할 때
```

---

## 3. 실물에서 자동으로 켜지는 확인

아래 확인은 모두 **실물(world=real)에서만** 켜집니다. 값은 `config/robot.yaml`에 있고, 모두 튜닝이 필요한 값입니다.

| 기능 | 노드 파라미터 | robot.yaml 묶음 | 하는 일 |
|---|---|---|---|
| 집기 전 위치 확인 | `check_before_pick` | `pick_check` | 집기 전에 물건이 아직 그 자리인지 다시 봄 |
| 집기 직전 확인 | `precheck` | — | 접근점에서 멈춰 새 관측으로만 내려감 |
| 상자 확인 | `box_check` | `box_check` | 놓은 뒤 상자 안 물건이 제자리인지 확인 |
| 내려놓기 직전 확인 | `hover_check` | `box_check` | 든 채로 상자 위에서 멈춰 상자 안을 봄 |
| 상자 찾기 · 따라가기 | `box_locate` | `box_locate` | 깊이로 상자 벽을 찾아, 밀린 만큼 따라가서 넣음 |

### 상자 찾기 · 따라가기 (2026-12-03)
켜지는 조건 네 가지가 모두 참이어야 합니다:
- 실물이다.
- `box_check`가 켜져 있다.
- launch 인자 `box_locate:=true`이다 (기본).
- robot.yaml `box_locate.enabled: true`이다.

상자가 얼마나 밀렸는지에 따라 이렇게 합니다:

| 밀린 정도 | 동작 |
|---|---|
| 10 mm · 4° 이내 | 그대로 |
| 60 mm · 10° 이내 | 따라감 → 다시 계획 → 다시 확인 |
| 그 이상 · 못 찾음 · 기울어짐 · 놓을 자리가 범위 밖 · 다른 상자 | 사람 호출 |

- 첫 물건 전에 빈 상자를 확인합니다 (`on_order_start`).
- 화면 "상자 이동" 로그와 MongoDB `LoopingBoxEvent`에 매번 기록됩니다.

---

## 4. 시뮬 (로봇 · 카메라 없이)

노드는 `world` 파라미터 기본값이 `sim`입니다. 이때는 가상 팔(KinSim)과 가상 물건으로 돕니다. 위 3장의 실물 확인은 모두 꺼집니다.

```bash
# 터미널 1: 노드
ros2 run packing_looping node
# 물건 고르기 (쉼표로, mongo_seed.json 상품 이름. 비우면 앞의 두 개):
#   ros2 run packing_looping node --ros-args -p sim_objects:="OREO_original,jelly_red"

# 터미널 2: 화면
ros2 run packing_looping ui          # http://localhost:8100  (--port 8100 · --host 0.0.0.0)
```

---

## 5. 화면과 토픽

### 화면 (http://localhost:8100)
- 탭은 세 개입니다: 작업 · 구조 · 개발자.
- 작업 탭에서 주문 → 계획 확인(네) → 진행 순서로 씁니다. 상자 계획 옆에 "상자 이동" 로그가 보입니다.
- 개발자 탭은 PIN으로 잠글 수 있습니다. 환경변수 `UI_DEV_PIN`을 두면 PIN을 묻고, 없으면 그냥 통과합니다.
- 개발자 API:
  - `GET /api/dev/diag`
  - `GET /api/dev/incidents`
  - `GET /api/dev/box_events`

### 토픽 (모두 `std_msgs/String` JSON)

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/looping/order` | → 노드 | 주문 (`order_topic` 파라미터로 변경 가능, 음성은 `/order`) |
| `/looping/confirm` | → 노드 | 계획 확인 |
| `/looping/resume` | → 노드 | 사람 확인 뒤 다시 진행 |
| `/looping/safety` | → 노드 | 안전 정지 · 해제 |
| `/looping/event` | 노드 → | 단계 · 판정 · 상자 기록 등 모든 사건 |
| `/looping/preview` | 노드 → | 계획 미리보기 (latched) |
| `/looping/info` | 노드 → | 노드 정보 · 주문 토픽 (latched) |
| `/looping/mode` | 노드 → | 동작 모드 |
| `/looping/say` | 노드 → | 말하기 노드용 문장 |
| `/looping/vision/image/compressed`, `/looping/vision/cloud` | 노드 → | 화면용 카메라 · 클라우드 |

확인 예:
```bash
ros2 topic echo /looping/event
```

---

## 6. 시험 (ROS 없이)

```bash
cd ~/Desktop/claude/cobot2/ws/src/packing_looping
python3 -m pytest -q -p no:cacheprovider test/
```

2026-12-03 기준으로 515개 통과, 4개 실패입니다. 실패 4개는 이번 작업 전부터 실패하던 시험입니다:
- `test_flow::test_persistent_uncertainty_waits_for_human`
- `test_parts::test_grasp_failed_policy_code_rule_then_safe_default`
- `test_parts::test_drop_without_gripper_signal_is_caught_by_vision`
- `test_relocate::test_relocate_skips_avoid_old_and_held_tracks`

---

## 7. 문제가 생기면

| 증상 | 확인 |
|---|---|
| 예전 화면 · 예전 동작 | `ws/src/install`을 source 했는지 (0장 주의) |
| 노드 시작 실패 (torch 없음) | `python` 인자 경로, `~/.venvs/yolo` 존재 |
| `model_path 파일 없음` 경고 | 모델 경로 |
| 주문이 "카메라 영상 없음"으로 거절됨 | `camera:=off`인데 카메라를 따로 안 띄움 |
| 두산 서비스 없음 | `~/cobot2_ws/install` source, `node_delay` 늘리기 (노드는 20초까지 기다림) |
| 화면 DB 저장 ✗ | `resource/.env`의 `MONGO_URI`, 네트워크 (동작은 계속됨) |
| robot.yaml 경고 "모르는 키 무시" | `pick_check` · `box_check` · `box_locate` 키 이름 오타 |
| 상자 찾기가 안 도는 것 같음 | 실물인지, `box_check` · `box_locate` 인자, yaml `enabled` |
