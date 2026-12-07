# packing_looping: 화면(UI) · 일시 정지 · 집기 직후 확인 · 운반 중 놓침 · 사람 확인 · 실시간 구조(사건 우선 · 새 관측 · 속도 벡터)

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-12-01 17:20 (약 17:20 ~ 18:30)
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
1. 새 구조에 맞는 화면을 만든다. 기존 `ui` 화면을 참고한다.
2. 설계(`docs/설계/새구조.html`)와 코드가 다른 점을 확인하고 고친다.
   - 일반 일시 정지를 취소와 분리
   - 집기 직후 확인
   - 운반 중 놓침 감지
   - 배치 · 회수가 불가능하면 바로 FAILED로 끝내지 말고 사람에게 확인 받기
3. 정상일 때는 계획을 유지하고, 사건은 우선 처리한다.
   - 재관측은 새 프레임을 받는다.
   - 인식 · 계획 계산은 제어 주기를 막지 않는다.
   - 속도 벡터는 안전하게 갱신한다.

## 한 일
- **화면 (`packing_looping/ui/`)**
  - 노드와는 토픽으로만 연결한다.
  - 화면 구성:
    - 주문 넣기 (상품 수량을 골라 주문)
    - 계획 확인 · 취소
    - 단계 줄 (예외 단계 표시)
    - 상자를 위에서 본 배치와 물건별 상태
    - 감시 모드 (신호가 1초 넘게 끊기면 '정지'로 표시)
    - 안전 정지 · 해제 · 재개 승인
    - 기록
  - 지휘가 받지 않을 상황에서는 버튼을 끄고, 서버도 409로 거절한다.
  - 노드가 보내는 것을 추가했다.
    - `/looping/info`: 래치, 시작 때 한 번 (실행 환경 · 상품 · 상자)
    - `/looping/preview`: 래치, 상자 안 자리 포함
- **일시 정지와 취소 분리** (설계 1장 · 5장)
  - 새 사건 `PAUSE`: 속도 0 → PAUSED에서 사람 재개 승인 → 재관측 → 계획이 유효하면 그대로 이어 감
  - `/voice/command`의 `stop` · `cancel`은 팀 인터페이스대로 "주문 중단"으로 둠
  - 일시 정지 입력은 새로 둠
    - 토픽 `/looping/pause`
    - `/voice/command`의 `pause` 값
- **집기 직후 확인** (2장 '단계별 확인')
  - 흐름: 동작이 집어 들면 `PICKED` → 확인 작업자가 잡은 폭을 봄 → `GRASP_OK` / `GRASP_BAD`
  - 실패하면: 정지 → 사람 확인 → 재개할 때 그리퍼를 열고(`RELEASE_HELD`) 재관측 · 재계획
- **운반 중 놓침 감지** (3장 '물체를 놓침')
  - ① 그리퍼 잡힘 신호
    - 0.2 s마다 봄. 실물은 RG2 `grip_detected`
    - 놓쳤으면 `DROPPED`로 끝내고 재관측 · 재계획
  - ② 신호가 없는 그리퍼: 시야로 보조 판정
    - 들고 있는 것과 같은 물건이 작업대에 새로 보이면 `DROP_SUSPECT` → 사람 확인
- **사람 확인 경로 하나로** (`_ask_human`)
  - 다음 경우 모두 FAILED로 끝내지 않고 PAUSED에서 재개 승인 또는 취소를 기다린다.
    - 계획 실패 · 재계획 상한 초과
    - 집기 확인 실패 · 놓침 의심
    - 재관측 실패 (새 관측 없음)
  - FAILED는 정책이 abort를 고를 때만 쓴다.
- **사건 우선 (`ros/bus.py` pump)**
  - 안전 정지 · 해제 · 취소 · 일시 정지를 먼저 처리하고, 절대 버리지 않는다.
  - 같은 묶음 안 중복된 확인 · 재개 · 일시 정지는 하나로 합친다.
  - 바깥 사건이 100개 넘게 밀리면 오래된 것부터 버린다. 작업 결과와 안전 사건은 버리지 않는다.
- **계획을 제어 주기 밖에서 (`jobs.py`, `PlannerWorker`)**
  - 노드는 `ThreadRunner`(작업 스레드 하나)를 쓴다. 결과는 `post_fn`으로 지휘 스레드에서 적용한다.
  - 늦게 온 옛 버전 결과는 버린다.
  - 배치는 지휘 스레드에서만 갈아 끼운다(`PackingPlanner.adopt`).
  - 가상 · 시험은 그 자리에서 계산한다(`InlineRunner`, 재현 가능).
- **재관측이 새 관측을 기다림 (`PerceptionWorker`)**
  - 요청한 뒤 `settle_s`(0.5 s)가 지나서 찍힌 장면만 받는다.
  - `timeout_s`(3 s) 안에 새 장면이 없으면 `SCENE_STALE` → 사람 확인.
- **실물 검출 스레드 (`ros/node.py`)**
  - YOLO 검출을 지휘 타이머에서 빼 따로 스레드로 옮겼다. 최신 프레임 하나만 처리한다.
  - 추적기 갱신은 지휘 스레드에서 한다.
  - 장면 시각을 프레임 받은 시각으로 바꿨다. 그래서 처리 지연까지 장면 나이에 들어간다.
- **속도 벡터 (`motion/vector.py`)**
  - 변화율 제한 (보통 300 mm/s², 정지 600 mm/s², 손목 180°/s²), 속도 상한 250 mm/s
  - 동작이 멈추면 0까지 감속해 0을 실제로 보냄
  - 안전 정지는 감속 없이 바로 0
- **동작 쪽 관측 나이 검사**
  - 감시와 따로 한 번 더 본다. 장면이 `stale_s`보다 오래되면 속도 0.
  - 새 단계가 오면 지금 단계를 먼저 끊는다.
- **버그 2개 고침**
  - 정지 · 일시 정지 뒤 가상 로봇이 마지막 속도로 계속 움직였다 (0.5 s 동안 181 mm 내려감).
    - 정지할 때 0을 보내지 않았기 때문이다.
    - 실물은 speedl `time`과 watchdog으로 멈추지만, 이제 0을 명시적으로 보낸다.
  - 스킬 실행기 `_send`가 손목 회전 `wz`에는 게이트 비율을 곱하지 않았다. 그래서 정지 중에도 손목이 돌 수 있었다.
- **시험**
  - 249 통과 · 3 건너뜀 (torch CUDA)
  - 새로 추가: `test/test_ui.py`, `test/test_realtime.py`, `test_flow` · `test_parts` 보강
  - 실제 ROS로 노드(`world:=sim`) + 화면을 띄워 확인한 흐름: 주문 → 확인 → 일시 정지 → 재개 → 완료
  - 실물(`world:=real`)은 실행하지 않았다.

## 결정한 것
- (사용자 결정) 집기 직후 확인 · 일시 정지 분리 · 놓침 감지 · 배치/회수 불가 시 사람 확인
- (제안) 새 입력·출력 토픽 (팀 인터페이스 확정 전, `docs/규약/인터페이스.md`는 고치지 않음)
  - 입력: `/looping/pause`, `/voice/command`의 `"pause"`
  - 출력: `/looping/info` · `/looping/preview`의 형식
- (제안) 동작 모드별 행동

  | 모드 | 동작 |
  |---|---|
  | CONTINUE | 1.0 |
  | SLOW | `max_speed` |
  | PAUSE_AND_OBSERVE · REPLAN | 600 mm/s²로 감속해 0 |
  | SAFETY_STOP | 즉시 0, 래치 |

  - 래치는 `SAFETY_RELEASE` 사건(`/looping/safety release`)으로만 풀린다.
  - 정책(LLM) 판단 · 모드 명령 · RESUME으로는 풀 수 없다.
- 수치는 전부 코드 기본값이고 팀 확정값이 아니다.
  - settle 0.5 s · timeout 3 s
  - 가감속 300 / 600 mm/s²
  - 잡기 폭 허용오차 15 mm
  - 그리퍼 확인 주기 0.2 s

## 산출물
- `ws/src/packing_looping/`
  - 새 파일: `ui/{__init__,payload,view,server}.py`, `ui/web/{index.html,app.js,style.css}`, `jobs.py`, `motion/vector.py`
  - 수정: `contracts.py`, `conductor.py`, `judge.py`, `monitor.py`, `workers.py`, `ports.py`, `system.py`, `adapters.py`, `fakes.py`, `ros/node.py`, `ros/bus.py`, `ros/robot_io.py`, `motion/skills.py`(`_send` 한 줄), `setup.py`, `package.xml`
  - 시험: `test/test_ui.py`, `test/test_realtime.py` (새 파일), `test_flow.py` · `test_parts.py` · `test_ros_layer.py` (수정)
- 실행: `ros2 run packing_looping node --ros-args -p world:=sim` + `ros2 run packing_looping ui` → http://localhost:8100

## 참고 자료
- `ws/src/ui/ui/web_ui.py` · `static/index.html`: 색표 · 머리줄 · 카드 모양만 참고하고 코드는 새로 썼다.
- `ws/src/pack_ui/pack_ui/server.py`: 참고만 했다 (실제 uvicorn으로 하는 시험 방식).
- `docs/규약/인터페이스.md`: `/voice/command`의 stop · cancel 뜻을 확인했고, 고치지 않았다.
- `docs/설계/새구조.html`, `docs/설계/결정사항.md`: 기준 자료

## 다른 파트 영향
- **통합 · 음성 확인 요청:**
  - `/voice/command`에 `pause` 값을 더할지
  - `/looping/*` 토픽을 기존 `/plan/*`과 맞출지
- **제어 확인 요청:**
  - 실물 RG2 `grip_detected`를 0.2 s마다 읽는 것이 괜찮은지. Modbus 읽기가 지휘 스레드에서 막힌다.
  - 가감속 값을 실측해 달라.
- **계획 확인 요청 (축 불일치 발견, 고치지 않음):**
  - 계획은 잡는 축(`grip_axis_local`)을 정한다.
  - 그런데 스킬 실행기는 집을 때 물건 yaw에만 맞추고 그 축으로 돌지 않는다.
  - 가상 결과: B 물건을 계획은 80 mm 쪽으로, 실제로는 60 mm 쪽으로 잡음.
  - 그래서 집기 확인은 "물건의 한 변과 맞는가"로 본다.

## 미해결 · 질문
- **놓임 확인 시점이 설계와 다름:**
  - 설계: 다음 물체에 접근하는 동안 확인, 마지막만 따로 확인
  - 지금: 놓을 때마다 VERIFY에서 바로 확인 (놓은 물건의 위치 감시는 다음 접근 중에도 계속 돎)
- **재관측 동작:** 새 프레임은 기다리지만 look 자세로 옮겨 다시 보지는 않는다.
  - 관측 자세와 REOBSERVE 중 이동 허용은 팀 결정이 필요하다.
- **놓임 확인이 임시:** `TrackVerifier`는 트랙 위치만 비교한다. 상자 안 깊이 확인은 아직 연결하지 않았다.
- **실물 미실행:** `world:=real`의 검출 스레드 · 그리퍼 신호 · 속도 다듬기는 실물에서 확인하지 않았다.
- **DSR speedl 단위:** `[mm/s, deg/s]`, acc `[mm/s², deg/s²]`, `time`은 기존 코드 주석 기준이다. 공식 문서에서 확인하지 않았다.
- **사람 안전 정지 장치:** 소프트웨어 입력은 비상정지 장치를 대신하지 않는다. 장치 결정이 필요하다.

## 추가 (17:45 ~) world:=real 실행 맞춤
- **위험 버그 고침 (실물에서 그대로 돌렸다면):**
  - 쥐는 축: 실행기는 손목을 물건 yaw(긴 변)에 맞추는데, 실물 손가락은 손목 0°에서 BASE X로 닫힘 → 긴 변을 쥐러 감 (오레오 220 > 최대 110).
    `RosRobot.yaw()`를 "닫힘 방향 − 90°"로 알려 짧은 변을 쥐게 함. `grasp_geometry.wrist_deg_for_item`(실물 검증된 값)과 같은지 시험으로 확인.
  - 쥐는 폭 · 힘: 폭 0 · 20 N으로 닫았음 → 짧은 변 − squeeze, 힘은 robot.yaml `items.*.grip_force_n` (오레오 6 N), 접근 벌림은 짧은 변 + 30.
  - 팔 높이 한도: 이동 높이(작업대 + 250)가 먼 자리에서는 닿지 않음 (반경 700에서 TCP 최대 약 119). 실행기 목표 높이를 `reach.py` 한도로 자르고, SpeedlGuard도 한도 위에서 위 · 바깥 성분을 0으로.
  - 손끝 높이: RG2는 벌릴수록 손끝이 올라감 (110에서 39 mm) → `RosRobot.tcp()` z를 실제 손끝 높이로 (pick_compensation open과 같은 규칙).
  - 상자 자리: `box_x · box_y` 파라미터 하나였음 → 상자마다 DB 실측 꼭짓점 (B001 · B002 · B003). 자리를 모르는 상자는 고르지 않음.
  - 검출 이름: 모델 `peppero_almond` ≠ DB `pepero_almond` → robot.yaml `product_aliases` 적용 (DB에 있는 것만).
- **제어 주기를 막던 것:** 그리퍼(RG2 Modbus, 1 ~ 9 s 막힘)를 따로 스레드로. 실행기는 `gripper_busy · grip_begin · grip_result`로 0 속도로 기다림. 운반 중 잡힘 비트도 그 스레드가 0.2 s마다 읽음.
- **작업 공간:** SpeedlGuard 범위를 robot.yaml `safety`(x 250 ~ 720, y −330 ~ 330, 도달 200 ~ 730)로. 전에는 코드에 박힌 넓은 값.
- **주문 전 관찰 자세:** `camera_scan.observe_posx`로 손끝을 옮긴 뒤(속도 비율 0.5, 60 s 제한) 주문 시작. armed:=false면 건너뜀. 정지 · 취소 · 안전 정지면 이동 취소.
- **시작 확인:** 주문 받을 때 로봇 자세 · 카메라 영상이 1 s 안에 들어오는지, 안전 정지가 걸려 있지 않은지.
- **실행:** `launch/real.launch.py` (노드를 `~/.venvs/yolo/bin/python`으로 — torch · rfdetr가 거기에만 있음). 두산 DR_init 설정 순서 고침 (virtual 그리퍼면 DSR 안 씀). 모델 첫 검출을 시작 때 미리 돌림.
- **확인한 것:** 시험 262 통과 · 3 건너뜀. 가상환경에서 RF-DETR 불러와 저장 사진 검출 (1장 25 ~ 30 ms, 첫 장 1.5 s).
  격리된 ROS_DOMAIN_ID에서 가짜 두산(get_current_posx) + 가짜 카메라로 `world:=real armed:=false` 노드 시작 → 주문 → 일시 정지 → 취소까지 오류 없음.
- **못 한 것:** 에뮬레이터 · 실물 bringup과 실제 움직임 (armed:=true 실행 안 함), 실제 카메라 깊이로 인식 · 집기.
- **미정:** speedl 단위 (dsr_msgs2 메시지는 vel[6] · acc[2] · time만, 단위는 기존 코드 주석 기준), 검출 클래스 Diget · chocob · chocopick · chocoss ↔ DB 이름 (인지 미정이라 넣지 않음), 상자 기울기 (계획은 0°로 봄, B001 −0.28°).

## 추가 (18:10 ~) 실물 실행 launch
- `launch/bringup.launch.py`: 두산 bringup(`dsr_bringup2_rviz`, port 12345 명시) + RealSense(`rs_launch` align_depth) + 노드(5 s 뒤, `~/.venvs/yolo` python) + 화면.
  스위치 `robot(real|virtual|none) camera(on|off) armed(false) gripper(비우면 real → modbus, 그 밖 → virtual) host ui node_delay`.
  다른 패키지는 include만 (cobot2_bringup `system.launch.py`의 두산 · 카메라 인자를 그대로 따름).
- 노드: 파라미터 `gripper` 추가, modbus · digital이면 두산 서비스를 20 s까지 기다린 뒤 그리퍼 준비 (bringup이 늦게 떠도 멈추지 않게).
- `real.launch.py`는 노드 · 화면만 (두산 · 카메라를 따로 띄울 때).
- 확인: `test/test_launch.py` (스위치 해석 · 확장), 세 조합 확장 결과 확인. 실제 실행은 안 함.

## 추가 (18:10 ~) 실물 첫 실행에서 본 것 · 화면에 카메라 · 포인트클라우드
- 실물 첫 실행 (robot:=real, armed:=false, 도메인 11): 계획 실패 반복. 원인 = 홈 자세 카메라가 상자 자리 테이프만 봄 (armed:=false 라 관찰 자세 이동 건너뜀).
  오레오 하나만 화면 가장자리라 뺌. 카메라가 USB 2 (480 Mbps, 640 × 480) 로 붙어 있음 → USB 3 포트 권장.
  - 계획 실패 이유를 구체적으로: `작업대에서 못 찾음: <상품> n개 (보이는 것: …)` · 상품 정보 없음 · 상자에 안 들어감 (PlanError).
- **인식 보기 모듈 `packing_looping/vision/`** (제어에는 안 씀):
  - `overlay.py`: 검출 마스크 · 상자 · 이름 · 점수, 추적에 넣는지(초록) · 뺀 이유(빨강: 점수 낮음 · 가장자리), JPEG.
  - `cloud.py`: 깊이 → BASE 포인트클라우드 (`depth_to_base_points` 와 같은 식: Hand-Eye · z 보정), 4 픽셀 간격 · 8000 점 (검출 점은 다 남김), 10 byte/점 base64.
  - 노드: 검출 스레드에서 `/looping/vision/image/compressed` (5 Hz) · `/looping/vision/cloud` (1 Hz). 파라미터 `vision`, `vision_image_hz`, `vision_cloud_hz`. 로봇 자세가 없어도 영상은 보냄.
  - 화면: `/api/camera.mjpg` · `/api/camera.jpg` · `/api/cloud` · `/api/vision`, 카드 2개 (카메라, 끌어서 돌리는 3D 클라우드: 영상색 · 검출색 · 높이색, 위 · 옆 · 비스듬히, 작업대 판 · BASE 축 · 손끝).
  - launch `bringup.launch.py`: `vision:=on|off`, `model_path` 없는 파일 경고.
- 확인: 시험 274 통과. 격리 도메인에서 실제 카메라 한 장(저장) + 가짜 자세로 노드 → 화면 API 까지 영상 · 클라우드(8000 점) 받음.
  같은 장면: RF-DETR(.pth) 오레오 0.90 (가장자리라 뺌), YOLO camera_test/best.pt 는 검출 없음.

## 추가 (19:00 ~) 관찰 자세 · 이동 중 인식 (방안 3: 관찰은 멈춰서 정확히, 이동 중엔 보이면 갱신)
- 사용자 실물 관찰: 관찰 자세로 갔지만 J6가 안 돌아 물건 자리를 못 봄, 이동 중 인식 실패. (실행 로그는 저장소에 없음 → "몇 초 뒤 OREO 불확실" 재현은 확인 못 함)
- 코드에서 확인한 원인:
  - ① 주문 전 관찰이 `observe_posx[:3]` 만 써서 speedl look 스킬로 감 → 손목(A − C) 목표 없음, 실행기는 yaw 를 180° 로 접음 (그리퍼 기준). 카메라는 TCP 옆 ~83 mm → 180° 차이 = 다른 시야.
  - ② 검출은 가장자리 10 px 를 빼는데 추적기는 중심 2 px 로 '보임' → 미검출이 부재 증거로 쌓임.
  - ③ 실물 경로가 `cam_speed` 를 안 넘김.
  - ④ 컬러 · 깊이를 최신끼리 짝짓고, 시각은 받은 시각(header.stamp 아님).
- 바꾼 것 (`ws/src/packing_looping/`):
  - `motion/observe_move.py` (새): 카메라 시야 → TCP 자세 (`tcp_for_camera_view`).
    - 움직이기 전 검사: 작업 공간 · 반경 · 천장, ikin → fkin 되돌림, 관절 한계 (m0609 urdf J3 ±150°, 나머지 ±360°), 관절별 한 번 회전량, 관절 보간 경로 샘플의 손끝 높이.
    - `ObserveMover` 는 별도 스레드에서 movejx 를 하고 결과는 post 로 돌려줌. armed=false 면 검사만.
  - `ros/robot_io.py` SpeedlGuard 제어권:
    - `acquire('movejx')` 가 speedl 0 을 보내고 speedl · watchdog 송신을 막음. `release` 는 finally 에서.
    - `PoseBuffer.gap_at` 추가.
  - `hw/robot.py` DoosanRobot: `current_posj · ikin_posj · fkin_posx · solution_space_or_none · movejx_once` (DSR_ROBOT2 / MoveJointx 정의 확인: vel deg/s, acc deg/s², sync).
  - 노드:
    - 관찰 목표는 posx 6개 전체 (`camera_scan.observe_view` 가 있으면 계산).
    - 도착 뒤 `look_settle_s` (0.6 s) 멈춘 다음 ORDER.
    - 일시정지 · 취소 · 안전 정지면 move_stop (DR_QSTOP).
    - DSR 호출은 그리퍼 스레드와 같은 잠금. 두산 연결은 그리퍼가 virtual 이어도 함.
  - 프레임 시각 · 짝 (`ros/observe.py`, `ros/real.py`):
    - header.stamp → monotonic, `FramePairer` (±20 ms).
    - 찍은 시각으로 자세 보간. 카메라 원점 차분으로 선속도 · 회전 속도 (손목 회전 기여 포함).
    - `Observation` 진단: 촬영 · 수신 · 처리 시각, 프레임 번호, 컬러-깊이 차, 자세 시각, 속도, 깊이 비율.
  - 품질 3단계:
    - bad (자세 없음 · 짝 안 맞음 · 깊이 부족 · 시각 이상) → 추적에 안 넣음.
    - fast (>120 mm/s 또는 >30 °/s · 속도 모름) → 검출만 갱신 (R = R0 + k v²), 미검출은 UNKNOWN.
    - good → 렌더 판정. 검출 여백 띠에 닿거나 뺀 검출 상자 안 트랙은 UNKNOWN.
  - 추적기: `Vis.UNKNOWN` (존재 확률 · 상태 그대로), 트랙에 `t_meas` · `meas_speed` (마지막 실제 검출 시각 · 그때 속도).
  - 집기 직전 확인: pick 의 TRANSIT 도착 뒤 `CHECK` 단계.
    - 속도 0 으로 0.4 s settle 한 뒤, 그 뒤에 찍힌 (≤15 mm/s) 관측만 받음.
    - 2 s 안에 없으면 `PRECHECK_NO_FRAME`, 25 mm 넘게 달라졌으면 `PRECHECK_MOVED` → 중단 → 재관측 · 재계획 (정책 켜면 사람 확인).
    - 실물만 켬 (`precheck` 파라미터).
  - 실패 사유 코드(TARGET_GONE · PRECHECK_*)가 지휘까지 그대로 감 (전엔 ABORTED 로 뭉개짐).
- 그대로 둔 것 (이미 구현 · 시험 있음): 사건 우선 · 합치기 · 구버전 결과 폐기 · 계획 스레드 · 감속 법칙 v = min(v_seg, √(2ad), d/dt) · 방향 회전 한도 · 변화율 제한 · 관측 나이 정지 · 안전 정지 래치.
- 확인: 시험 299 통과 (새 `test/test_observe_track.py` 25개). 실물 · 에뮬레이터 실행 안 함.
- 미정 · 실측 필요 (전부 코드 기본값):
  - fast 문턱 120 mm/s · 30 °/s, 짝 허용 20 ms
  - settle 0.6 s / 0.4 s, 집기 직전 이동 허용 25 mm
  - movejx 20 °/s · 40 °/s², 관절 1회 회전 200°, 경로 여유 60 mm
  - speedl 0 뒤 movejx 까지 0.15 s: 두산이 스트림 끝을 어떻게 보는지 미확인
  - 경로 검사는 관절 선형 보간 가정 [추정] — 충돌 없음 보장 아님
  - 손목 카메라는 사람을 다 못 봄 → 독립 비상정지 · 안전 입력은 그대로 필요

## 추가 (12-02) "손목 카메라 영상이 1 초 넘게 없음" 수정
- 원인: 새 FramePairer 가 깊이가 올 때만 컬러를 찾았는데, 실측하니 aligned 깊이가 같은 stamp 컬러보다 약 2 ms 먼저 옴 → 매번 이전 컬러(67 ms 차)와 비교 → 전부 버림 → _frame_t 가 안 바뀜.
- 수정: `ros/observe.py` FramePairer 를 양쪽 버퍼로 바꿈 (나중에 온 쪽이 짝을 찾음). `ros/node.py` 콜백 정리. 시험 1개 추가.
- 실측 (D435, 15 fps): 3 s 동안 짝 45, 못 짝지음 0. 받은 시각 - stamp ≈ 70 ms.

## 다음 할 일
- 놓임 확인을 다음 접근 중에 하도록 바꿀지 결정 · 구현
- look 자세 재관측 (관측 자세 결정 뒤)
- 에뮬레이터에서 관찰 movejx 검사 결과 · 경로 확인 (armed:=false 는 검사만) → 실물 저속
- fast · settle · 집기 직전 문턱 실측
- 계획의 잡는 축과 스킬 실행기 yaw 맞추기 (계획 · 제어 협의) — 실물은 짧은 변으로 통일함. 계획이 긴 변을 고르면 아직 어긋남
- 에뮬레이터 bringup + `real.launch.py armed:=false`로 자세 읽기 확인 → 에뮬레이터 armed:=true → 저속 · 감독 실물
- 검출 클래스 이름 4개 인지 파트와 확정
