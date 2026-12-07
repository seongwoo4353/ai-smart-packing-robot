# launch 운영 규칙

> 통합 파트 관리. 2026-11-29 통합 (HOTEASIK) 제안 → 사용자 승인. 케이스별 실행 명령은 `docs/실행/실행방법.md`.
> 패키지별 역할은 `docs/규약/패키지별_기능.md`, 통신 이름은 `docs/규약/인터페이스.md`.

## 1. 실행 입구는 하나
```bash
ros2 launch cobot2_bringup system.launch.py                 # mode:=mock (기본)
ros2 launch cobot2_bringup system.launch.py mode:=sim        # 두산 에뮬레이터
ros2 launch cobot2_bringup system.launch.py mode:=real host:=192.168.1.100 arm:=true
```
- 시연 · 통합 시험은 **이 launch 하나**로 한다.
- `pack_control_sim robot_test.launch.py`, `integration_mock mock_all.launch.py`, `packing_planner planner_sim.launch.py` 는 **각 파트 단독 시험용**으로만 쓴다.

## 2. 노드 설정은 그 노드를 만든 파트가 가진다
- 각 패키지는 `config/*.yaml`(파라미터)을 갖는다. bringup 은 그 파일을 넘기기만 하고, 다른 파트 노드의 파라미터 값을 bringup 안에 직접 쓰지 않는다.
- 예외: 여러 파트가 같은 값을 써야 하는 것(저장소 위치, ROS 네임스페이스, 안전 스위치)은 bringup 인자로 받아 넘긴다.

## 3. 층마다 스위치 하나, 같은 단어
| 인자 | 값 | 그 값으로 뜨는 것 (서버 이름) |
|---|---|---|
| `robot` | `none` · `virtual` · `real` | 두산 bringup (`/dsr01/...`) |
| `camera` | `off` · `on` | RealSense `rs_launch.py` (`align_depth.enable:=true`, 토픽 `/camera/camera/...`) |
| `perception` | `mock` · `fake` · `mongo` · `real` | `/perception/objects` (mock = `integration_mock mock_perception`, fake = `packing_planner fake_perception`(작업대 실측 자리), mongo = 계획이 DB 최근 인식 직접 읽기, real = `perception perception_node`: 손목 RealSense + YOLO v6, 관찰 자세로 이동해 촬영 (2026-11-29 추가, 실물 미실행)) |
| `db` | `mock` · `real` | `/db/*` · `/ontology/dict` (mock = `mock_db`, real = `db_server`) |
| `control` | `mock` · `sim` · `robot` | `/pack` (mock = `mock_control`, sim = `pack_sim_server`, robot = `robot_control pack_server`) |
| `confirm` | `ui` · `popup` · `auto` | `/plan/confirm` (ui = 웹 화면 계획 카드의 네/아니오, popup = tkinter 3D 창 `confirm_popup` (화면 버튼도 됨), auto = 계획 `confirm.required: false` 로 바로 시작) |
| `voice` · `ui` · `check` | `on` · `off` | `voice_order` · `web_ui` · `system_check` |
| `announce` | `off` · `auto` · `edge` · `openai` · `console` | 안내 방송 `ui announcer` (auto = edge-tts → openai → 로그만). `/response` 는 음성 노드가 말하므로 듣지 않음 |

**층 스위치 말고 다른 인자** (2026-11-30 코드 기준: `system.launch.py` `ARGS`)

| 인자 | 기본 | 뜻 |
|---|---|---|
| `arm` | `false` | `true` 여야 제어가 실제로 움직임 (6장) |
| `host` | `192.168.1.100` | 로봇 IP (`robot:=real`) |
| `vel` · `acc` | `30` | 제어 속도 상한 |
| `repo_root` | `""` | 저장소 위치 (5장) |
| `port` · `ui_host` | `8000` · `127.0.0.1` | 웹 화면 주소 |
| `dev_pin` · `gate` | `""` · `true` | 개발자 모드 PIN, 점검 게이트 |
| `fail_at` | `0` | `control:=mock` 에서 k 번째 물건을 일부러 실패 (재계획 시험) |
| `yolo_python` · `model_path` | `~/.venvs/yolo/bin/python` · `""` | `perception:=real` 파이썬 · YOLO 모델 (`""` = robot.yaml `camera_scan.model_path`) |
| `gripper` | `""` | 그리퍼 모드 `virtual` · `digital` · `modbus`. `""` 이면 `robot:=real` 일 때 `modbus`, 아니면 robot.yaml 값 |
| `finger_push` | `off` | 계획 `tool_push` 를 손가락으로 밀어 넣기 `off` · `line` · `force` (`robot_control finger_push.py`) |

`mode` 는 위 값의 **기본 묶음**이다. 각 인자로 따로 바꿀 수 있다.

| mode | robot | camera | perception | db | control | confirm | voice | announce |
|---|---|---|---|---|---|---|---|---|
| `mock` | none | off | mock | mock | mock | auto | off | off |
| `sim` | virtual | off | fake | real | robot | ui | off | auto |
| `real` | real | on | real | real | robot | ui | on | auto |

- 정의는 코드 한 곳: `ws/src/cobot2_bringup/cobot2_bringup/profiles.py` (`PROFILES` · `CHOICES`). 이 표와 다르면 코드가 기준이고 이 표를 고친다.
- db mock 이면 계획은 `db.source: service`(mock_db 서비스), real 이면 `db.source: mongo`(MongoDB 직접 읽기) + `db_server`(저장).

## 4. 이름 하나에 서버 하나
- `/pack`, `/perception/objects`, `/db/*`, `/ontology/dict` 서버는 **언제나 하나만** 띄운다. 위 표의 스위치로만 고르므로 두 개가 같이 뜨지 않는다.

## 5. 경로를 코드에 박지 않는다
- 저장소 위치: `repo_root` 인자 (기본 = 환경 변수 `COBOT2_ROOT`, 없으면 bringup 설치 위치에서 위로 찾기). `db/.env` · `data/ontology/packing.ttl` 은 여기서 찾아 각 노드에 넘긴다.
- 비밀 값(MongoDB 주소 · API 키)은 `db/.env` · 환경 변수에만 둔다. `.env.example` 에는 예시 값만.

## 6. 안전 기본값
- `robot:=real` 이어도 **`arm:=true` 를 따로 주지 않으면 `dry_run=true`** (계획 · 검사만, 로봇은 안 움직임).
- 속도 상한 `vel` · `acc` 를 launch 인자로 둔다 (real 기본 30).
- 실제 안전은 팬던트 · 비상정지 버튼이 맡는다. `system_check` 는 편의 기능.

## 7. 점검 설정도 같은 인자에서
- `system_check` 의 기다리는 노드 · 토픽 · 필수 항목은 같은 launch 인자로 정한다 (예: `perception:=fake` 면 카메라는 필수가 아님).
- 카메라 토픽은 실물에서 확인된 `/camera/camera/...` (RealSense Jazzy 기본)로 맞춘다.

## 8. launch 도 시험한다
- mode 마다 `_setup` 을 실제로 돌려 어떤 노드가 뜨는지 확인하는 pytest 를 `cobot2_bringup/test/` 에 둔다.
- e2e 시험(`ws/src/test/e2e`)에는 UI(`web_ui`)까지 넣어 화면 API → 음성 → 계획 → `/pack` → `/alert` → 화면 상태를 확인한다.

## 9. 바꾸면 기록한다
- launch 인자 · 기본 묶음이 바뀌면 이 문서와 `docs/규약/인터페이스.md` 노드 표를 고치고 `history/history_통합/` 에 기록한다.
- 사람마다 `ROS_DOMAIN_ID` 를 다르게 써서 같은 네트워크에서 서로의 노드가 섞이지 않게 한다.

## 10. (제안) 설정값은 DB 에서 · 회차별 기록 → 최적점 찾기
사용자 방향 (2026-11-29): 설정값을 DB 에서 가져오고, 회차별로 기록해 그래프를 그려 최적점을 찾는다.
- MongoDB 에 `Config` 컬렉션을 둔다: `{config_id, node, params{...}, created_at, note, active}`. 노드 하나(`planner`, `pack_server` …)당 `active: true` 는 하나.
- launch 는 `config:=active|<config_id>|file` 인자를 받는다. `active`(기본)면 노드가 시작할 때 DB 의 `active` 설정을 읽어 yaml 기본값 위에 덮어쓴다. DB 를 못 읽으면 yaml 값으로 돌고 경고한다 (DB 가 꺼져도 로봇은 돈다).
- 회차 기록: `PackingResult` 에 `config_id` 와 결과 지표(성공 여부 · 소요 시간 · 재계획 횟수 · 공간 활용률 · 실패 이유)를 같이 저장한다.
- 그래프 · 최적점: `config_id` 별로 지표를 모아 그래프를 그리고, 좋은 설정을 `active` 로 바꾼다. 지표 · 그릴 값은 아직 미정.
- 범위 · 컬렉션 이름 · 어떤 파라미터를 DB 로 옮길지는 DB · 계획 · 제어 파트와 정한다 (지금은 제안).
