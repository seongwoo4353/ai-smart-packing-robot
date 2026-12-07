# packing_looping 탐색 정책: 파지 ~ 놓임 확인 탐색 잠금 · 다음 집기 전 조건부 재확인

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-12-02 10:30
- 사용 AI: Claude Opus 5.5 (claude-opus-5-5)

## 목표
- 물체를 집은 순간부터 놓임 확인까지는 카메라 시점을 바꾸는 능동 탐색을 하지 않는다.
- 놓임 확인 뒤 다음 물체를 집기 전에는 불확실할 때만 그 물체를 다시 본다. 무한 왕복은 없게 한다.
- "3 초 동안 재인식 없음 → 사람 확인" 정지를 뺀다 (사용자 요청).

## 한 일
- 오전 앞부분 (같은 세션):
  - 컬러·깊이 짝짓기를 도착 순서와 무관하게 고침. 실측하니 aligned 깊이가 같은 stamp 의 컬러보다 약 2 ms 먼저 와서, 깊이 기준으로만 짝을 찾으면 모든 프레임을 버렸음.
  - `get_current_posx` 를 제어 틱에서 떼어 전용 50 Hz 타이머로 옮김 (`NO POSE` 프레임 원인 추정).
  - UI 영상이 빈 채로 남으면 5 s 마다 다시 연결.
- 바꾸기 전 흐름 (코드 기준):
  - 단계 하나 = `EXEC_STEP`(pick → place) → `VERIFY` → `VERIFY_OK` → 바로 다음 `EXEC_STEP`.
  - 들고 가는 중에도 감시 판정 '새 물체' → PAUSE → REOBSERVE 가 날 수 있었음.
  - REOBSERVE 에서 3 s 안에 새 관측이 없으면 `SCENE_STALE` → 사람 재개 승인이 필요했음.
- 바꾼 뒤 상태 전이:
  - `… WAIT_CONFIRM → CHECK_NEXT → EXECUTE(pick → carrying) → VERIFY(place_verify) → CHECK_NEXT → …`
  - GRASP_OK: `held` 설정 + `SEARCH_LOCK{locked}`. 들고 있는 동안 CHECK_REQ · 시점 이동 없음. 감시의 '새 물체' 판정은 놓은 뒤로 미룸.
  - VERIFY_OK 뒤에만 `SEARCH_LOCK{unlocked}`. DROPPED · GRASP_FAILED · 사람 확인 뒤 그리퍼 열기 때도 해제.
  - CHECK_NEXT 판정 (`PickCheckWorker` + `TrackerPerception.pick_status`):
    - ok: 최근(`fresh_age_s`) 정지 상태 실제 검출 + 보임 + 존재 확률 + 작업 영역 + 위치 변화 허용 안 → 이동 없이 EXECUTE.
    - wait: 판정할 새 정지 프레임이 모자람. 프레임이 아예 없으면 고장 알림 한 번만 하고 계속 기다림.
    - suspect: 그 물체만 시점 이동(`look_at` → 실물 `ObserveMover` movejx, 사전 검사 · 제어권 · 취소 그대로). 도착 + settle 뒤 프레임만 씀.
    - 물건당 2번 · 주문당 6번까지. 이동 거부도 한 번으로 셈. 정지 · 일시 정지로 이동이 취소되면 다른 시점으로 다시 가지 않음.
  - CHECK_FAIL: 1번째 → 재관측 · 재계획 (트랙 id 가 바뀌었을 수 있음). 2번째 → 그 물건을 '위치 확인 불가'로 빼고 다음 물체. 남은 게 없으면 DONE "부분 완료 — 위치 확인 불가: …".
  - `SCENE_STALE`: 사람 확인 없이 알림만. 프레임이 다시 오면 그대로 이어감.
- UI:
  - 흐름에 '위치 확인' 단계를 넣음.
  - 세부 단계 표시: 물체를 적재 중 · 놓임 확인 중 · 다음 물체 위치 확인 중.
  - 로그: 탐색 잠금 · 해제, 위치 확인됨 · 불가.
  - 부분 완료 화면에 빠진 물건과 사유를 보여 줌.
- 시험 `test/test_search_policy.py` 18개를 작성함. 요청대로 실행하지 않음.

## 결정한 것
- (제안) 들고 있는 동안 '새 물체' 판정은 놓은 뒤로 미룸. 운반 중 놓침 의심 · 놓은 물건 이동 · 관측 공백 · 사람 근접 · 안전 정지는 그대로 즉시 처리.
- (제안) CHECK_NEXT 는 실물 노드에서만 기본으로 켬 (`check_before_pick:=true`). 시뮬 · 기존 시험은 `ConductorConfig.check_next=False` 라 흐름이 그대로.
- (제안) 확인 못 한 물건은 바로 빼지 않고, 재관측 · 재계획을 한 번 거친 뒤에 뺌.
- 임계값은 전부 튜닝 필요 값 (`PickCheckConfig`, robot.yaml `pick_check` 주석 예시).

## 산출물
- `ws/src/packing_looping/packing_looping/contracts.py`: `Stage.CHECK_NEXT`, `Ev.SEARCH_LOCK · CHECK_REQ · CHECK_OK · CHECK_FAIL · CHECK_NOTE`.
- `ws/src/packing_looping/packing_looping/conductor.py`: held · 탐색 잠금, CHECK_NEXT, 확인 실패 처리, 부분 완료, SCENE_STALE 알림만, phase.
- `ws/src/packing_looping/packing_looping/workers.py`: `PickCheckWorker`, `PerceptionWorker` (타임아웃은 알림만).
- `ws/src/packing_looping/packing_looping/system.py`: `PickCheckConfig`, 작업자 연결.
- `ws/src/packing_looping/packing_looping/adapters.py`: `pick_status`, 정지 프레임 기록, `SkillMotion.look_at` · `view_pose` · `look_cancelled`.
- `ws/src/packing_looping/packing_looping/judge.py`, `monitor.py`: 들고 있는 동안 '새 물체' 판정 미룸, 잠금 해제 반영.
- `ws/src/packing_looping/packing_looping/ros/node.py`: 설정 · 재확인 시점 함수 · UI 사건 · CHECK_NEXT 에서 guard resume.
- `ws/src/packing_looping/packing_looping/ui/view.py`, `ui/web/app.js`: 화면.
- `ws/src/packing_looping/config/robot.yaml`: `pick_check` · `check_view` 예시 (주석만).
- `ws/src/packing_looping/test/test_search_policy.py`

## 참고 자료
- 이 저장소 코드만 참고함 (`docs/설계/결정사항.md`, `docs/규약/인터페이스.md` 확인).

## 다른 파트 영향
- 없음. `/looping/event` 에 사건 종류 3개(`search_lock` · `check_ok` · `check_fail`)와 단계 `CHECK_NEXT` 가 늘었지만, 이 토픽은 packing_looping UI 만 받는다. 공용 인터페이스(`/pack` 등)는 바뀌지 않음.

## 미해결 · 질문
- 시험을 실행하지 않음 (요청). 문법 · import 검사만 함.
- 실물 · 에뮬레이터 확인 안 함: 재확인 시점의 도달 · 관절 한계, 대안 손목 +90° 가 실제로 다른 시야를 주는지.
- 새 주문 때 지휘의 held 는 비우지만, 그리퍼에 물건이 남아 있으면 SkillMotion 은 그대로 들고 있음 (기존 동작). 이때 재확인 이동은 거부되어 '확인 불가'로 끝남.
- 집기 직전 확인(접근점 CHECK 세그먼트)은 그대로 둠. CHECK_NEXT 와 겹치지만 마지막 안전 확인이라 남김.

## 추가 (10:40) 실물: 주문이 PERCEIVE 에 멈춤 → 의심 물체 확인 단계까지 못 감
- 원인 (로그 확인): `검출 오류: 'Detection' object has no attribute 'box'` 가 매 프레임 남. 지난번 넣은 '뺀 검출 상자' 코드가 비전 검출의 `bbox` 를 `box` 로 읽음 → 화면 가장자리 · 점수 낮은 검출이 하나라도 있으면 그 프레임 전체가 예외 → 추적기에 아무것도 안 들어감.
- 수정: `ros/observe.py` 3곳, `ros/real.py` 1곳을 `bbox` 로. 실제 비전 Detection 으로 도는 회귀 시험 2개 추가 (`test_observe_track.py` 끝).
- 화면 글자 `????` = cv2 가 한글 사유를 못 그린 것 → `EDGE` · `LOW SCORE` 로 표시 (`vision/overlay.py`).
- 남은 점: 가장자리에 걸린 검출은 트랙이 되지 않음 → 계획에 들어가지 못해 집기 전 확인(CHECK_NEXT) 대상도 아님. 이런 물체를 보러 가는 동작(PERCEIVE 단계 탐색)은 아직 없음.

## 추가 (10:50) 실물: 다이제를 인식했는데 움직이지 않음
- 원인 (로그): 계획 실패 "작업대에서 못 찾음: 다이제 1개 (보이는 것: Diget 1)" 이 반복됨. 검출 클래스 `Diget` 과 DB 이름 `다이제` 를 잇는 별칭이 없어 계획이 안 섬 → CHECK_NEXT · 집기까지 못 감.
- 수정: `config/robot.yaml` perception.product_aliases 에 RF-DETR 클래스 추가: Diget → 다이제 (실물 확인), chocoss → 초코송이 · chocob → 초코비 · chocopick → 초코픽 (이름으로 짝지은 추정, 확인 필요).

## 추가 (11:10) 실물: 집으러 가며 손목이 빙글빙글 돎 (41 s 뒤 안전 정지) · 가장자리 물체 보러 가기
- 로그: CHECK_NEXT 는 이동 없이 통과("최근 관측으로 확인") → EXECUTE 에서 41 s 동안 다음 로그 없이 돌다가 안전 정지.
- 원인 (코드 확인, 실물 재현 아님):
  - 측정 yaw = 점 구름 `minAreaRect` 긴 변 방향. 다이제처럼 바닥이 70×70 (정사각 · 원통) 이면 긴 변이 프레임마다 바뀌어 yaw 가 90° 뒤집히거나 무작위로 나옴.
  - 추적기 yaw 대칭은 180° 라 이걸 흡수하지 못해 트랙 yaw 가 튐.
  - 집기 TRANSIT 은 매 틱 트랙 yaw 를 쫓고, 0.5° 안 + 1 mm 안에 들어야 내려감 → 계속 돌고, 손목이 돌면 카메라도 돌아 측정이 또 흔들림.
  - [추정] 접근점 xy 도 매 틱 살아 있는 측정을 쫓아 1 mm 도착 조건을 못 채울 수 있음.
- 고침:
  - `world/track.py`: 바닥 짧은 변 / 긴 변 ≥ 0.85 면 yaw 대칭 90° (`yaw_period_of`, `Tracker.period`).
  - `adapters.TrackerPerception.target`: 6번째 값으로 대칭 주기를 넘김.
  - `motion/skills.py`:
    - 집을 때 손목 목표 각 고정 (15° 넘게 바뀔 때만, 최대 2번 갱신).
    - 접근점 xy 고정 (10 mm 넘게 옮겨질 때만 갱신).
    - 접근점 20 s 안에 못 맞추면 `TRANSIT_TIMEOUT` 으로 중단 → 재관측 · 재계획.
    - 하강(DESCEND)은 지금처럼 살아 있는 목표를 따라감.
  - 회전 부호 확인: speedl rz(BASE) 와 yaw = A − C 는 같은 방향 (B = 180° 에서 R = Rz(A − C)·Ry(180°)).
- 가장자리 물체 보러 가기:
  - 뺀 검출(가장자리 · 점수 낮음 · 측정 실패)의 상자 가운데를 작업대 + 30 mm 평면에 투영해 후보로 기록 (`ros/observe.note_edge_candidates`, `TrackerPerception.note_edge`).
  - 계획 실패 → 주문에 모자란 상품의 후보가 있으면 REOBSERVE 에서 `SEARCH_REQ` → `look_at` 으로 그쪽을 봄 → 정지 프레임 3장 → 재관측 · 재계획.
  - 주문당 2번 (`max_edge_searches`), 시점 이동 주문당 상한(`max_looks_order`)도 같이 씀. 후보가 없거나 상한이면 지금처럼 사람 확인.
- 시험 `test/test_search_edge.py` 10개를 작성함. 실행은 권한 검사에서 막혀 하지 못함 (문법 검사만).

## 추가 (오후) 잡으러 가다 잃으면 다시 찾기 — 언제 보고 언제 움직이나
- 사용자 결정:
  - 보는 것은 늘 돈다. 처음 탐색이 잘되면 바로 잡으러 가고, 가는 도중 인식값 흔들림은 무시한다.
  - 일정 기준 아래거나 없으면 다시 찾는다: 마지막 본 자리 바로 위 → 작업대 전체 → 가장자리. 찾으면 다시 잡으러 간다.
  - 운반 중 그리퍼가 변하면 다시 탐색한다.
  - 방식 B(지휘 쪽 사다리)를 골랐다.
- 설계 · 계획: `ws/src/packing_looping/docs/2026-12-02-다시찾기-설계.md`, `…-다시찾기-계획.md`
- 바꾼 것:
  - `judge.py`: '안 보임' · '추정 불확실(0.6)' 즉시 정지를 없앴다.
    - 대상 트랙 없음 또는 존재 확률 < 0.5 가 1 s 이어지면 `TARGET_LOST`.
    - 하강 중 · 든 채는 판정하지 않는다.
  - 하강 알림:
    - `contracts.Ev.DESCENDING` 추가.
    - `adapters.SkillMotion` 이 pick DESCEND 진입 때 한 번 알리고, `workers.MotionWorker` 가 전달한다.
    - `monitor.ctx.descending` 으로 받는다.
  - `ros/robot_io.py`: 운반 중 실제 폭이 잡은 폭에서 5 mm 넘게 바뀌면 `grip_held()` False → `DROPPED`.
  - `workers.PickCheckWorker` 사다리: 0 바로 위(`look_at k=0`) → 1 작업대 전체(`look_home` = 관찰 자세 movejx) → 2 가장자리 후보 → 3.. 다른 손목 시점.
    - 작업대 전체를 본 뒤에는 같은 상품 다른 트랙(`TrackerPerception.relocate`, 다른 단계 트랙 avoid)도 받는다.
  - `conductor.py`:
    - `TARGET_LOST` · 집기 중단(TARGET_GONE · PRECHECK_NO_FRAME · PRECHECK_MOVED · TRANSIT_TIMEOUT) → `_relocate(start=0)`.
    - 운반 중 놓침 → 잠금 해제 뒤 `_relocate(start=1)`.
    - CHECK_OK 의 `track_id` 로 단계 · pick 스킬 트랙을 바꿔 잡는다 (놓을 자리는 그대로).
    - 못 찾으면 기존 규칙: 1번째 재관측 · 재계획, 2번째 위치 확인 불가.
  - 화면: 세부 단계 `relocate` = "다시 찾는 중".
  - `system.PickCheckConfig.max_looks_item` 2 → 3 (사다리 3단).
  - `ros/node.py`: `motion.home_pose = observe_posx`.
- 시험:
  - `test/test_relocate.py` 새로 만듦.
  - `test_real.py` 에 그리퍼 폭 시험 2개.
  - `test_flow.py` 의 '점수 낮으면 바로 멈춤' 시험을 '짧은 흔들림은 그대로 감' 으로 바꿈.
  - 실행하지 않음 (pyflakes · py_compile · import 만).
- 미확인 · 위험:
  - 실물 동작 전부.
  - 잃음 판정 직후 아직 감속 중일 때 관찰 이동(movejx)이 시작되는 경우.
  - `read_width_mm` 실측 흔들림 (5 mm 기준).
  - SkillMotion 하강 알림 단위 시험은 없음.
- 튜닝 값: `lost_p_min` 0.5 · `lost_hold_s` 1.0 · `drop_width_mm` 5 · `max_looks_item` 3 · `max_looks_order` 6

## 추가 (11:30) 실물: 잡은 뒤 상자로 안 감 — 원인 조사 (수정 없음) · 진단 로그
- 로그 · 화면 사건 · 현재 자세 · 카메라로 본 사실:
  - 다이제를 인식 → 집기 전 확인 즉시 통과 → 집으러 감. 회전 중단(접근 시간 초과) 기록은 없음.
  - 그리퍼 닫힘: 목표 68 → 폭 81.8 mm · 잡힘 비트 True.
  - 그 뒤 11 s 동안 PICKED 가 없음. 즉 집기가 LIFT 에서 끝나지 못하고 안전 정지에 이름.
  - 정지 때 TCP z 305.6. LIFT 목표는 TCP 약 268.7 이라 37 mm 넘었고, 감시 높이 상한 305.4 (팔 한도 290.4 + 15) 와 같음.
- 가설:
  - (1) 잡은 뒤 자세 응답 지연 · 정지 → 실행기가 넘쳐 올림 [추정]. 그리퍼 Modbus 읽기(비트 + 오늘 추가한 폭)가 같은 두산 컨트롤러 서비스를 씀.
  - (2) 팔 끝 근처에서 컨트롤러가 스스로 멈춤.
- 진단 로그 추가 (`[진단]`, 0.5 s, 단계 · 관찰 이동 중에만, `diag:=false` 로 끔, 값은 읽기만):
  - `ros/node.py`: `_diag` 타이머, 자세 응답 시간 · 재요청 수.
  - `ros/robot_io.py`: 실행기 요청 속도(`last_in`), 높이 상한 · 상자 경계 개입 수, 운반 중 그리퍼 읽기 시간.

## 추가 (12:00) 원으로 도는 원인 확정 · 수정 3건
- 진단 로그 결과 (잡으러 가는 중 다이제를 옮긴 실행):
  - 자세 나이 15~17 ms, 응답 ≤ 6 ms, 재요청 0. 자세 지연 가설은 이번 실행에서 아님.
  - 목표는 고정인데 손끝이 z 135 ↔ 350 · x 420 ↔ 610 을 5 s 주기로 돎. 남은 거리 10 ↔ 170 mm 반복.
  - 접근 20 s 시간 초과 뒤 대기 자세(WAIT)에서도 같은 고리로 26 s 돌다가 안전 정지.
- 원인: `_goto` 의 이동 방향 회전 한도(90°/s)가 꺾는 동안 속도를 줄이지 않음 → 회전 반경(v/ω, 120 mm/s 면 76 mm)이 남은 거리보다 커서 목표를 지나친 뒤 영원히 못 맞춤.
  - 시뮬레이션으로 재현함 (150 mm/s 중 목표가 옆 60 mm 로 바뀜, 지연 100 ms): 10 s 동안 도착 못 함.
- 수정:
  1. `motion/skills.py _goto`: 사용자 제안대로 속도 벡터 = 목표 방향 × min(구간 속도, √(2·a·d), k_pos·d). 방향 회전 한도(omega_max) 삭제, `k_pos` 4.0 [튜닝].
     - 시뮬레이션: k_pos 2.5 에서 1.52 s 도착.
     - 4.0 은 계산으로만 확인 (시험 실행 거부됨).
  2. 대기 자세 시간 제한: `wait_timeout_s` 10 s → `WAIT_TIMEOUT` → 지휘가 사람 확인 (다시 찾기 안 함).
  3. 정지 때 그리퍼 닫기 취소: `RosRobot.cancel_grip` 이 시작 전 닫기는 버리고, 닫는 중이면 끝난 뒤 결과를 버리고 잡혔으면 그 자리에서 다시 엶.
     - `SkillMotion.stop` 이 CLOSE 중일 때 부름.
     - 확인 작업자는 그리퍼가 끝날 때까지 시점 이동을 미룸 (횟수 안 셈).
- 시험 (실행 안 함):
  - `test_skills.py` 원 돌기 · 대기 자세 시간 제한
  - `test_relocate.py` WAIT_TIMEOUT 사람 확인 · 그리퍼 바쁠 때 미룸
  - `test_real.py` 닫기 취소 2개

## 추가 (12:20) 주문 3번째(오레오) 멈춤 · 다이제 실패 원인 조사 · 완료 뒤 대기 자세
- 실행 로그 (11:42 ~ 11:50):
  - 주문 1 (다이제): 집기 직전 `PRECHECK_NO_FRAME` 2번 + 바로 위 시점이 천장 위(TCP z 288 > 268)라 못 감 → 위치 확인 불가로 끝남.
  - 주문 2 (다이제): 닫기가 목표 68 mm 까지 다 닫힘(67.5, 비트 False) 2번 = 손가락 사이에 물건 없음 → 세 번째에 잡음(81.8) → 완료.
  - 주문 3 (오레오): EXECUTE 들어가자마자 '관측 공백' → 재관측이 4 ~ 25 s 걸림을 반복.
- 확인한 것 (살아 있는 노드):
  - 카메라 15 Hz, 화면 영상 나이 0.12 s, 검출 2개, 처리지연 0.1 s → 검출 스레드는 돎.
  - 감시 상태 `NO_SIGNAL`, 장면이 갱신 안 됨. 깊이 stamp 가 시스템 시각보다 0.29 s 늦음.
  - 결론: 검출 결과가 추적기(장면)에 거의 안 들어감. 어디서 버려지는지는 아직 못 가림 [미확인].
    - 후보: 프레임 품질 'bad'(찍은 순간 자세 없음 등, 로그가 5 s 에 한 번만 찍혀 가려짐) · 옛 순서 버림(조용히 버림).
  - 다이제 1 · 3 번 실패도 같은 원인(새 관측 부족)으로 보임 [추정]. 2번 빈손은 집는 자리 · 방향 어긋남 [추정].
- 넣은 것:
  - `[관측진단]` 2 s 마다 한 줄: 받은 수 · good/fast/skipped/옛순서 · 마지막 프레임 이유 · 장면 나이 · 자세 버퍼 범위.
  - 주문 완료(DONE) 뒤 대기 자세(= 관찰 자세 observe_posx)로 movejx. 실패 · 취소 · 사람 확인 · 들고 있음 · 안전 정지면 안 감.
    끄기 `home_after_done:=false`. 새 주문이 오면 그 관찰 이동이 이어받음.

## 추가 (12:40) 관측 공백 · 모드 신호 끊김 원인 확정
- `[관측진단]` (12:xx 실행): 2 s 에 good 24 ~ 33 장을 넣는데 장면 나이 10 → 18 s 로 계속 늘어남.
  - 마지막 넣은 찍은 시각이 지금보다 10 → 18 s 뒤. 검출 쪽 처리지연은 0.1 s.
  - = 검출은 제때 끝나는데, 지휘 스레드가 관측을 넣는 줄(버스 post_fn)이 밀려 17 s 늦게 넣음. 줄은 버리지 않아서 계속 쌓임.
  - 같은 스레드가 감시 모드도 보내므로 화면에 '모드 신호 끊김'.
- 수정 (`ros/node.py`): 아직 안 넣은 관측은 최신 하나만 남김 (`_obs_next`, 밀리면 덮음). 줄에는 한 번만 올림 (`_feed_latest`).
  - `[관측진단]` 에 '밀려서덮음' 수 · '넣기최대' ms 추가 → 한 장 넣는 데 걸리는 시간 확인용.
- 화면 `???`: 검출 이름 별칭이 한글(다이제)이라 cv2 가 못 그림 → 영상 위에는 모델 클래스 이름(Diget) 표시. 검출 자체는 정상이었음.

## 추가 (13:00) 관측 밀림 해결 확인 · 접근 ↔ 다시 찾기 왕복
- `[관측진단]`: 장면 나이 0.2 ~ 0.3 s 유지 (전 17 s), 넣기 84 ~ 100 ms, 2 s 에 3 ~ 7 장 덮음 → 밀림 해결 [확인됨].
- 새 문제: 접근점에서 멈춰 good 26 장을 받는데도 `PRECHECK_NO_FRAME` → 다시 찾기(위에서 보면 찾음) → 다시 접근 → 또 실패, 3번 반복 후 위치 확인 불가.
  - 원인 [계산]: 카메라가 TCP 에서 옆으로 83 mm (31.8, 76.7) 떨어져 있음. 접근점(TCP z 268)에서 물체 중심이 영상 중심에서 약 150 px 어긋남.
    오레오 긴 변 190 mm ≈ 350 px → 화면 끝에 걸려 '가장자리 → 뺌' → 그 트랙은 새로 안 잼.
  - `[관측진단]` 에 '뺀 검출' 이유를 붙여 실물로 확인 예정.
- 수정 (`motion/skills.py`): `precheck_no_frame_go` (기본 켬). 접근점에서 새 관측이 없어도 대상 트랙이 살아 있으면 정한 물체 위치로 그대로 내려감.
  - 새 관측이 '움직였다'고 하면 여전히 멈춤 (PRECHECK_MOVED).
  - 설계서 '확인 안 된 위치로 집기' 금지와의 관계: 위치는 집으러 가기 직전 CHECK_NEXT(멈춘 프레임)에서 확인된 것.
  - 시험: 옛 동작 시험은 `precheck_no_frame_go=False` 로, 새 시험 `test_precheck_without_new_frame_keeps_chosen_target`.

## 추가 (13:30) 끝까지 집기 (설계 · 계획 · 구현)
- 실물: 접근점 바로 내려감은 됨 (`뺀 검출: OREO 화면 가장자리` 확인 → 계산 맞음). 오레오를 잡음(61.1, 비트 True).
  - 그러나 닫는 중 1 s 멈춤(자세 응답 1044 ms · 넣기 1126 ms) → 관측 공백 → 정지 → 잡은 것을 다시 엶.
  - 정지 뒤 손끝 68 mm 에 갇힘 → 다시 찾기 · 대기 자세 이동이 '작업대 + 60 아래' 로 전부 거부 → 부분 완료.
- 사용자 결정 '나': 내려간 뒤에는 사람 입력 + 로봇 자세 끊김만 멈춤.
- 설계 `docs/2026-12-02-끝까지집기-설계.md` (승인) · 계획 `docs/2026-12-02-끝까지집기-계획.md`.
- 구현:
  1. `judge.py`: descending 이면 관측 공백 대신 자세 나이 > 1.0 s 만 멈춤 (`pose_stale_s` [튜닝]). `monitor.pose_age` ← node 자세 버퍼.
  2. `adapters.py go_pose`: 손끝 < 작업대 + 60 이면 먼저 수직 상승(look 스킬) 뒤 movejx. 상승 중 정지면 취소.
  3. 진단: `[느린호출]` 두산 호출 0.2 s 초과 (`hw/gripper.call_dsr`) · `[느린주기]` 지휘 주기 0.2 s 초과 (버스 · 안전 · 작업 나눠서).
- 시험 (실행 안 함): `test_relocate.py` 4개, `test_observe_track.py` 3개.

## 추가 (14:30) 화면 3탭 (작업 · 구조 · 개발자) — 설계 · 계획 · 구현
- 설계 `docs/2026-12-02-화면3탭-설계.md` (승인), 계획 `docs/2026-12-02-화면3탭-계획.md`.
- 노드: `/looping/diag` (0.5 s, String JSON, `ros/diag.py`) — 이미 재는 값만 읽어 보냄 (인식 · 상황판단 · 계획 · 동작 · 루프). 화면용 장면 넣기 최대는 `feed_max_ui_s` 로 따로 잼 (`[관측진단]` 초기화와 안 섞임).
- 노드: `/looping/manual` {"cmd": home | teach_on | teach_off} (`ros/manual.py` manual_gate — 주문 끝난 단계 · 안 듦 · 교시 아님일 때만).
  - 홈 = 관절 `manual_home_j` [0, 0, 90, 0, 90, 0] movej. `SkillMotion.go_joint` → 손끝 낮으면 먼저 수직 상승 → `ObserveMover.start_joint` (관찰 이동과 같은 스레드 · 제어권 · 취소 경로, `DsrKin.movej` → `DoosanRobot.movej_once`). 설계의 `DoosanRobot.home()` 대신 이 경로를 씀 (취소 · 제어권 넘김을 같이 쓰려고).
  - 직접교시 켜기 = 잠금 → guard.stop · 관찰 이동 취소 · move_stop → set_robot_mode 0. 교시 중 주문 · 재개 · 단계 진입 resume 거부. 끄기 = set_robot_mode 1 → 새 자세 1 s 안 확인 → 잠금 해제 · guard.resume.
- 화면 서버: `ui/diag_store.py` (30 s 쌓기 · 멈춤 사건 직전 5 s · 2 s 안 묶음 · 원인 순위 = 처음 기준 넘은 순), `ui/incident_db.py` (MongoDB `AI_Smart_Packing_Robot.LoopingIncident`, 따로 스레드 · 3번 재시도 · 실패면 메모리, 주소는 남기지 않음), `ui/resources.py` (psutil · nvidia-smi 1 s), `ui/flow.py` (구조 흐름도). 음성 `/stt/text` · `/response` 구독. API `/api/flow` · `/api/dev/*`. PIN 은 환경변수 `UI_DEV_PIN` (없으면 열림).
- 웹: 탭 3개 · 작업 = 카메라 | 3D 나란히 + 음성 대화 · 구조 = SVG 흐름도 + 사다리 · 개발자 = 원인 카드 · 부분 탭 숫자 타일 + 60 s 그래프 · 수동 조작. 기존 `.right` 가 열 배치와 머리 정렬 두 뜻으로 겹쳐 버튼이 늘어나던 것 고침 (`main > .right`), `[hidden]` 이 칩 display 에 덮이던 것 고침.
- 확인: pyflakes · py_compile, 화면 서버만 따로 띄워 (가짜 자료) 헤드리스 크롬으로 세 탭 열어 JS 오류 없음 · 화면 캡처 확인. `_publish_diag` 를 가짜 객체로 한 번 불러 JSON 모양 확인. pytest · 빌드 · 실물은 안 함.
- 시험 추가: `test_diag.py`, `test_ui_diag.py`, `test_ui_flow.py`, `test_manual.py`, `test_ui.py` 5개.
- 남은 것: 실물에서 set_robot_mode 응답 · 교시 중 자세 읽기 · 홈 movej 속도(관찰 이동 20°/s) 확인. 원인 규칙 기준(0.5 s · 0.2 s · 67 ms · 200 ms)은 튜닝 값.

## 추가 (15:30) 상자 확인 1 · 2단계 (설계 · 계획 · 구현)
- 요청: 물건을 상자에 넣은 뒤 누가 상자를 건드려 계획과 달라진 경우. 들고 볼 때 가림 · 밀기 중 · 올라가는 중 변경 · 상자 자체 이동도 고려.
  사용자 결정: 방식 A(지휘 단계 추가), 상자는 벽 밀기(최대 거리 · 내용물 무게 한도), 내용물 이동부터 구현 + 2단계도.
- 설계 `docs/2026-12-02-상자확인-설계.md` (v2), 계획 `docs/2026-12-02-상자확인-계획.md`. 3단계(상자 위치 추정 · BOX_FIX 벽 밀기)는 계획만.
- 조사로 찾은 것: 상자 안 검출은 `TrackerPerception.feed` 에서 수령 구역 밖이라 버려지고, IN_BOX 트랙은 연관에서 빠짐 →
  지금 놓임 확인 · 감시 15 mm 규칙은 사실상 '계획 = 계획' 비교. 상자 안 검출을 따로 모으는 길을 새로 둠.
- 구현:
  - 새 `box_check.py` (순수): measure(같은 상품 가까운 쌍, 중앙값) · judge(ok · shift · bad · unseen, 가려짐은 판정 뺌) · 가림 투영 · view_xy.
  - `adapters.py`: 상자 구역 안 검출 → `box_frames` (추적기 안 넣음), `box_expects` · `set_box_pose`, assemble 이 `box_region` 연결,
    재계획 잠금이 실제 yaw 만큼 차지 자리 넓힘, `SkillMotion._hover` (내려놓기 직전 확인).
  - `ros/observe.py`: `perc.intr` · `perc.last_view` 넣음.
  - `contracts.py` Stage.BOX_CHECK · Ev.BOX_CHECK_REQ/BOX_RESULT, `conductor.py` VERIFY_OK → BOX_CHECK → (ok 다음 · shift 재계획 · bad/unseen 사람 → 재개하면 상자 확인부터),
    PLACE_CHECK_SHIFT → 든 채 재관측 · 재계획, PLACE_CHECK_BAD → 든 채 사람 (그리퍼 안 엶).
  - `workers.py` BoxCheckWorker (시점 이동 → settle → 정지 프레임 → 판정, 안 보이면 1번 더, 시간 한도 → 사람, 정지 · 안전 · 새 주문이면 버림), `system.py` 연결.
  - `motion/skills.py` place: TRANSIT → HOVER_CHECK (→ 한 번 HOVER_MOVE) → DESCEND.
  - `ros/node.py` 파라미터 `box_check` · `hover_check` (실물 기본 켬, robot.yaml `box_check:` 로 수치 덮어쓰기), 화면 단계 줄 · 구조 흐름도에 '상자 확인'.
  - 시험: `test/test_box_check.py`, 새 `test/test_box_flow.py`.
- 확인: pyflakes · py_compile 통과, 독립 점검 스크립트로 지휘 · 일꾼 · HOVER_CHECK 시나리오 18가지 기대대로. pytest · 빌드 · 실물은 사용자.
- 수치(15/40 mm, 10/20°, 높이 15/20 mm, 시간 한도 4 s 등)는 전부 튜닝 값. 실물 확인 필요: 검출 yaw 기준이 slot_yaw(물건 x축) 와 같은지,
  상자 안 물건이 실제로 검출되는지 (벽 가림 · 깊이), 첫 시점 높이에서 상자 전체가 화면에 들어오는지.

## 추가 (16:10) 실물 첫 시험 로그 분석 · 상자 확인 고침
- 로그: `~/.ros/log/python_897247_1796193825207.log` (15:43 bringup armed:=true).
  - 주문 1: 초코비 잡힘 비트가 들어 올리는 중 False → 운반 중 놓침. 사용자: 초코비 윗면이 뜯어져 있어 당연 → 놓침이면 그리퍼를 크게 열기로.
  - 주문 3: OREO 놓은 뒤 상자 확인 '밀림 21 mm · 6°' → 재계획이 **옛 장면**(PlannerWorker.scene)으로 옛 자리에 잠금 → 다이제 집으러
    가자마자 감시 '놓은 OREO 이동' → 재관측 재계획은 돌아간 만큼 넓힌 칸(220 mm 6° → 폭 75) 때문에 '상자에 다 안 들어감' → 사람 반복.
    첫 시점 이동 실패 이유가 안 남음.
  - 주문 4: 취소된 주문의 OREO 가 IN_BOX 트랙으로 남아 새 계획이 그것을 짝지음 → 위치 확인 불가 · 부분 완료.
- 사용자 결정: 새 주문은 새로(상자 안 트랙 정리), 넣은 물건이 계획과 크게 다르면 밀지 말고 다시 집어 놓기,
  '크게 다름'은 가상 상자를 그려 그 차이를 돌려줌.
- 고침: 판정을 가상 상자 꼭짓점 차이로 · bad → 다시 집어 놓기(max_refix 1) · shift → 재관측 뒤 재계획 · 잠금 넓히기 뺌 + 상자 안 자르기 ·
  새 주문 첫 관측 때 IN_BOX 트랙 지움 · 놓침 때 그리퍼 엶 · 상자 안 트랙 집기 높이(BASE 절대 바닥) · 시점 이동 실패 알림.
  설계 문서에 '변경 (12-02 16시)' 절.
- 확인: pyflakes · py_compile, 독립 점검 스크립트로 흐름 확인. pytest · 빌드 · 실물은 사용자.
- 실물 확인 필요: 상자 안에서 다시 집을 때 옆 물건 · 벽과 손가락 간섭 (계획이 검사하지 않음), 21 mm 가 실제 밀림인지 측정 오차인지.

## 추가 (16:50) 보이는 물건으로 주문 · 음성 주문 연결 · 알림 말하기
- 사용자: 화면에서 물건을 골라 주문하는 대신 **로봇이 작업대를 보고 있는 물건을 주문으로 넣기**, 음성 주문은 계획 확인 없이 바로 시작(A),
  알림을 말하는 작은 노드. (새 물건이 들어올 때 다시 계획은 다음 주제)
- 짧은 설계 `docs/2026-12-02-보이는물건주문-음성-설계.md`.
- 조사: 음성 노드는 "포장 진행해 줘" 를 items=[] 로 보냄, 토픽은 `/order` (포장 노드는 `/looping/order`) → 연결 안 돼 있었음.
  한글 이름은 `NAME_ALIAS_DEFAULT` 가 이미 바꿔 줌 (앞서 '모르는 상품' 이 될 거라고 한 것은 틀림). 음성 노드는 `/alert` 의 모르는 code 를 주문 끝으로 봄.
- 구현:
  - 새 `scene_order.py`: 세는 동안 실제 검출된 작업대 트랙(보임 · 가려짐 · 임시, 확률 ≥ 0.8)을 상품별로 셈, 한글 이름 · 음성 노드 inventory 형식.
  - `ros/node.py`: 빈 주문 → 관찰 자세에서 멈춘 뒤 1 s 세고 주문 (없으면 NO_ITEMS), `voice` 파라미터 → `/order` 도 받고 미리 보기에서 바로 CONFIRM,
    쉴 때 `/perception/inventory`, 음성 home · teach → 화면 수동 조작, `/looping/say` (보이는 물건 · 사람 확인 · 안전 정지).
  - 새 `speech.py` (알림 → 짧은 말, edge-tts 엔진은 voice_processing/tts.py 복사) · 새 `ros/speaker.py` (실행 파일 `speaker`).
  - bringup: `voice:=on` (음성 노드 같이 띄움, item_names 7종) · `speak:=on` 기본 · `tts:=auto`.
  - 화면: 주문 칸에 '보이는 물건 포장' 버튼 (`POST /api/order_scene`). 화면 주문은 계획 확인 그대로.
  - 시험: 새 `test/test_scene_order.py`, `test_ui.py` 1개, `test_launch.py` (노드 목록에 speaker).
- 확인: pyflakes · py_compile, 독립 점검으로 세기 · 말 문장 · 줄 세우기, headless Chrome 으로 app.js 문법. 실제 노드 · 음성 · 소리는 사용자.
- 남은 것: 음성 노드와 말하기 노드가 같은 스피커로 동시에 말할 수 있음. 세는 시간 · 확률은 튜닝 값.

## 추가 (17:00) '헬로 로키' 안 뜸 — 옛 음성 노드가 떴음
- 로그(`~/.ros/log/python3_904996_*.log`): 준비 줄 형식이 소스와 다름 (STT=gpt-4o-mini-transcribe, '호출어=사용') →
  `~/cobot2_ws/install/voice_processing` (11-26 빌드, auto_listen 없음 → '/voice/order' 서비스를 불러야 들음)이 떴음.
  cobot2/ws/install 의 것(11-30, auto_listen)은 source 순서에서 밀림.
- 고침: bringup `voice:=on` 이 packing_looping 과 같은 작업 공간의 voice_order 실행 파일 · PYTHONPATH 를 직접 지정해 띄움 (ExecuteProcess).

## 추가 (17:20) 화면 음성 대화에 음성 노드 로그 · 호출어 점검
- 화면: UI 노드가 `/rosout` 에서 `voice_order` 로그를 받아 음성 대화 칸에 표시. '듣는 중 … 소리 크기 · 호출어 점수' 는 칸 위 한 줄로 덮어씀
  (점수가 기준의 절반 넘으면 초록, 6 s 넘게 안 오면 '멈춤?'), 나머지(호출어 감지 · 해석 · 오류)는 작은 글씨 줄. STT · 수량 갱신 줄은 뺌.
  `ui/view.py on_voice_log`, `ui/server.py`, `index.html`, `app.js`, `style.css`, 시험 `test_ui.py` 1개.
- 호출어 안 됨 조사: 새 음성 노드는 떴고(16:42) 마이크 소리는 들어옴(RMS 900~6000), 점수는 계속 0.00~0.02 (기준 0.3).
  코드는 참고 원본(`~/cobot2_ws/src/cobot2/voice_processing/wakeup_word.py`)과 같음. 모델은 정상: edge-tts 'Hello Rokey'(영어 두 목소리) 0.99,
  한국어 여자 0.96, 한국어 남자 0.06 → 발음에 민감. 마이크 = 노트북 내장 Digital Microphone, 증폭 최대(Dmic0 70/70),
  조용할 때도 RMS ~1000~6800 (100~1000 Hz 잡음 · 주변 말소리) → 잡음 · 거리 때문으로 추정 (확인 안 됨).
  점검 스크립트(scratchpad ww/mic_test.py)로 실제 '헬로 로키' 녹음 점수를 사용자가 확인.

## 추가 (17:30) 개발자 페이지 '홈으로' 안 됨
- 로그(`python_908963_*.log`): 16:58:09 안전 정지 → 16:58:16 취소(SAFETY_STOP → CANCELLED) → 16:58:23 홈 →
  `[수동 조작] home: 안전 정지 걸림 — 해제 뒤에`. 취소해도 안전 래치는 남음(의도: 해제는 사람이 따로). 홈 버튼은 켜져 있어 눌렸고 거절 이유는 작은 글씨뿐.
- 고침: 안전 정지 입력이 남아 있으면 홈 버튼 끔 (`ui/view.py _actions`), 개발자 페이지 수동 조작 칸에 "작업 탭 '안전' 칸의 해제를 먼저" 표시 (`dev.js`).
  시험 `test_ui.py test_home_off_while_safety_latched`.

## 추가 (17:45) 17:03 주문 로그 분석 (python_911704_*.log) — 고치기 전
- 문제 1 (오레오 자리에 다이제): 상자 확인 '크게 다름'(꼭짓점 44 mm) → 다시 집어 놓기가 놓은 목록에서 OREO 를 뺌 → 바로 '새 물체 T4' 로 멈춤 →
  재관측 '계획 유효 → 재개' 가 다시 집기 단계를 **작업대 물건 위치 확인**으로 돌림 → 트랙이 상자 안이라 3번 실패 → OREO 를 건너뜀 →
  재계획 v3 에 잠금(OREO) 없음 → 다이제가 OREO 자리로. 부분 완료로 끝남 (OREO 는 실제로 상자 안).
- 문제 2 (새 물체 → 재계획 안 함): 새 물체 T4 는 주문에 없는 물건이라 '계획 유효 → 재개'. 지금 설계 그대로 (다음 주제 5번). 로그에 T4 상품 이름은 안 남음.
- 그 밖: (3) 관찰 자세 movejx 동안 로봇 자세 읽기 9 s 멈춤 → 도착 오차 239.5 mm 로 찍히고 0.6 s 뒤 셈 → 첫 셈에서 오레오 빠짐 ('다이제 1개' → 사용자 취소).
  (4) 상자 보러 가기 · 다시 집기 시점 이동이 J6 258~264° 로 막힘. (5) 다시 집기 중 새 물체 감시가 끼어듦.

## 추가 (18:10) 17:03 주문 문제 고침 (1 · 3 · 4 · 5) · 새 물건 주문에 더하기 (③)
- 1 · 5 다시 집기: `PlanStep.refix` · 지휘 `_refixing`. 다시 집기 단계는 재개 때도 작업대 위치 확인 없이 바로 EXECUTE,
  재계획이면 상자 확인이 잰 자리로 잠금(빈 칸으로 안 봄), 감시(judge)는 다시 집는 동안 새 물체로 끊지 않음 (놓은 뒤 판정).
- 3 관찰 자세 도착: 이동 뒤 '새로 읽은' 자세로만 판정 (`ObserveMover._arrived`, 3 s 기다림, 15 mm · 5° 안) — 아니면 실패로 알림.
  보이는 물건 세기는 새 프레임 10장 이상 (`SceneOrderConfig.min_frames`, 최대 4 s), `TrackerPerception.n_feed`.
- 4 J6: 한 번에 200° 넘으면 J6 ±360° (같은 자세) 중 덜 도는 쪽이 한계 안이면 그 관절값으로 movej (`ObservePlan.joint`).
- ③ 새 물건: 보이는 물건 주문만, 재관측 때 `scene_order.extra_items` (작업대 수 > 안 놓은 주문 수) → 주문에 더하고 재계획.
  ORDER 에 `scene: True`, 지휘 `scene_extras` 를 노드가 채움. 상자 안 꺼내기는 안 함 (안 들어가면 계획 실패 → 사람).
- 시험: test_box_flow 5개, test_observe_track 2개, test_scene_order 1개 추가. 독립 점검(scratchpad fix1745.py)으로 확인, pytest 는 사용자.
- 남은 위험: 같은 물건이 트랙 두 개로 잡히면 '새 물건' 으로 더해짐 → 계획이 못 찾아 사람 확인. 마지막 물건 뒤에 새로 놓인 물건은 못 셈.
  movejx 동안 자세 읽기가 끊기는 근본 원인(두산 서비스 막힘 추정)은 안 고침 — 끊기면 도착 실패로 알림.

## 추가 (18:40) 마이쮸 집기에서 멈춤 (python_914097_*.log, 17:22 주문)
- 새 물건 더하기(③)는 실물에서 됨: '새 물체 T5' → 작업대 {jelly_red 1, 다이제 1} · 남은 {다이제 1} → jelly_red 1 더함 → 재계획 v2 → v3 에서 집으러 감.
- 멈춘 원인: 마이쮸 높이 10 mm → 목표 손끝 40.4 (작업대 34.5). 폭 61 mm 에서 손끝이 TCP 보다 7.8 mm 높은데, 안전 바닥(작업대 + 3 mm)을
  **TCP** 로 봐서 TCP 34.5 에서 내려가기를 0 으로 자름 (상자개입 수 계속 증가) → 손끝 42.3, 목표까지 1.9 mm > 도착 1 mm →
  COMMIT 에 시간 제한이 없어 무한 대기.
- 고침: (1) 안전 바닥은 **손끝** 높이로 판정 (`SpeedlGuard.clip/command tip_z`, `RealRobot.speedl` 이 폭 보정 손끝을 넘김 —
  robot.yaml 주석 '손끝이 작업면보다 위' 와 같게). (2) COMMIT 4 s 안에 안 끝나면 목표와 4 mm 안이면 그 자리에서 쥐고, 아니면 중단(COMMIT_STALL → 재관측 · 재계획).
- 시험: test_skills 2개, test_ros_robot_io 1개. 독립 점검 통과.
- 가정: 손가락 끝이 그리퍼에서 가장 낮은 점 (tip_offset 모델). 아니면 바닥 여유를 늘려야 함.

## 추가 (19:00) 화면 상자 배치 3D · 재계획 때 최신화
- 원인: 노드가 /looping/preview 를 첫 계획(미리 보기)에서만 보냄 → 재계획(v2 · v3)은 화면 상자 배치에 안 나옴.
- 고침: 노드가 PLAN_READY(재계획 포함)마다 같은 형식으로 /looping/preview 를 보냄 (`_publish_plan`, 같은 계획 두 번 안 보냄).
- 화면: 상자 배치를 캔버스 3D 로 (라이브러리 없이 투영 · 보이는 면 음영 · 먼 것부터). 끌어서 돌리기, '위에서' · '비스듬히' 버튼.
  색은 상태 그대로 (대기 회색 · 집으러 감 주황 · 확인 파랑 · 놓임/잠금 초록 · 실패 빨강). `app.js box/draw3d`, `index.html`, `style.css`.
- 확인: 가짜 계획 v3 (오레오 · 다이제 잠금 + 마이쮸 대기)로 headless Chrome 화면 캡처 — 비스듬히 · 위에서 둘 다 그려짐, JS 오류 없음.

## 추가 (19:20) 마이쮸 못 잡았는데 잡음으로 판단 (python_918233_*.log) — 분석만
- 닫기: 목표 29 mm · 8 N → **폭 44.1 · 잡힘 비트 True → 잡음**. 마이쮸 짧은 변 30 mm 보다 14 mm 넓은 데서 멈춤.
- 손끝 모형(RG2 링크): 손가락이 닫히며 손끝이 내려감. 폭 61 → 손끝 작업대 + 6.1 mm, 44 → +2.0, 30 → −0.2 (TCP 32.9 그대로).
  목표 손끝을 '벌린 폭' 기준으로 잡아서 닫는 동안 손끝이 작업대까지 내려감 → 작업대에 닿아 44 mm 에서 멈춘 것으로 추정 (모형 오차 ~2 mm).
- 판단 구멍: (1) `_judge` 는 비트 True 면 폭과 상관없이 잡음. (2) 집기 직후 폭 확인 허용 15 mm → 차이 14.1 통과.
  (3) 운반 중엔 폭 변화 · 비트만 봄 → 폭 43.9 그대로라 놓침 감지 없음. (4) 놓임 확인(TrackVerifier)은 코드가 트랙을 목표 자리에
  IN_BOX 로 옮겨 둔 것을 봄 → 늘 통과, 마지막 물건은 상자 확인도 건너뜀 → DONE.
- 고칠 방향(사용자 확인 전): 닫힌 폭에서의 손끝 높이로 집기 높이 정하기 · 폭이 예상보다 크게 넓으면 빈손 · 허용 줄이기 · 마지막 물건도 상자 확인.

## 추가 (19:40) 못 잡았는데 잡음 판단 — 1 ~ 4 고침
1. 집기 높이: `RosRobot.tip_width()` — 집으러 가는 동안(빈손 · prepare_pick 뒤) 손끝 높이 · 바닥 한계를 '닫을 폭'의 손끝으로 봄.
   실물 경우: 목표 손끝 40.6 → TCP 32.9 → 39.4 (닫힌 손끝 40.6 = 작업대 + 6.1). 바닥 한계(손끝 ≥ 작업대 + 3, robot.yaml)도 닫힌 손끝 기준.
2. 폭으로 빈손: `_judge` — 닫힌 폭 > 목표 + 8 mm 면 잡힘 비트가 켜져도 빈손 (`gripper.grip_wide_tol_mm`, 기본 8 · 튜닝). 목표 모르면(0) 안 봄.
   집기 직후 폭 확인 허용 15 → 8 mm (`TrackVerifier.grasp_tol_mm`).
3. 집은 자리 확인: `TrackerPerception.under_held` — 든 물건 근처라 뺀 검출 중 바닥 높이 ≤ 15 mm(작업대 위)만 모음.
   `left_behind(product, xy)` 최근 0.8 s · 30 mm 안 · 3 프레임 이상 → 집기 직후 확인이 GRASP_BAD(code LEFT_BEHIND).
   지휘: 사람 없이 정지 → 그리퍼 열기 → 재관측 → 재계획. (폭 불일치 등 다른 집기 확인 실패는 그대로 사람)
4. 마지막 물건도 상자 확인: 노드 `box_check_last=box_on` (실물만). 못 넣었으면 '안 보임' → 사람.
- 시험 추가: test_real (닫힌 손끝 · 넓은 폭 빈손), test_units (left_behind · 허용 8), test_flow (못 잡음 → 사람 없이 재시도).
- 확인: scratchpad fix1920.py 독립 스크립트 전부 통과, pyflakes 통과 (pytest 는 사용자).
- 남은 위험: 손가락에 가려 집은 자리가 안 보이면 3 은 못 잡음 (보조). 마이쮸(높이 10)는 닫힌 손끝이 작업대 + 6 → 위 4 mm 만 쥠 → 실물 확인.

## 추가 (19:50) 2번(폭으로 빈손) 되돌림 — 잡았다가 다시 놓음 (python_920623_*.log)
- 오레오 목표 50 → 읽은 폭 61.5 · 비트 켜짐 → 새 규칙(목표 + 8)이 빈손으로 봄 → 놓고 재시도 2번 → 재계획 3번 넘어 사람.
- 지난 로그 정리: 제대로 잡아도 읽은 폭 = 목표 + 11 ~ 13 (오레오 50→60.8~62.1, 다이제 68→81~82). 못 잡은 마이쮸 28→44 (+16).
  → 폭만으로는 가를 수 없음 (내 잘못: 실물 폭 기록을 안 보고 8 mm 를 정함).
- 고침: `grip_wide_tol_mm` 기본 0 = 끔 (켜면 그 값으로만). 집기 직후 폭 허용 8 → 15 되돌림. 시험도 실물 값(61.5 = 잡음)으로 바꿈.
- 남은 것: 1(닫힌 손끝 높이 — 이번 실행에서 적용 확인: 오레오 목표 손끝 80.9) · 3(집은 자리 확인) · 4(마지막 상자 확인).

## 다음 할 일
- `python3 -m pytest -q test` 로 전체 시험 실행 (새 시험 포함).
- 화면: `ros2 run packing_looping ui` → 세 탭 · 개발자 원인 카드 · DB 저장 칩 · 홈 · 직접교시 실물 확인 (armed 는 사람이).
- 6가지 중 남은 것: 새 물체 등장 케이스 · 수식 확인 · LLM 사용처 · 첫 주문 확인을 첫 물건 위치에서 · 적재 확인 자동.
- 에뮬레이터에서 `armed:=false` 로 CHECK_NEXT 로그 확인 → 실물 저속.
- `fresh_age_s` · `min_still_frames` · `shift_tol_mm` · 시점 상한 실측 튜닝.
