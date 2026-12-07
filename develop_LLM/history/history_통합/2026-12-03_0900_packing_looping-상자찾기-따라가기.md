# packing_looping 상자 찾기 · 따라가기

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-12-03 09:00
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
적재 중 그리퍼가 상자를 건드려 상자가 밀리면, 상자를 다시 밀어 넣는 대신 깊이로 상자를 찾아 밀린 만큼 따라가서 넣는다. 많이 밀렸으면 사람을 부른다.

## 한 일
- 설계 · 계획 문서 작성 (`docs/2026-12-03-상자찾기-설계.md`, `-계획.md`).
- `box_locate/` 새 묶음:
  - `frame.py`: 상자 좌표계 (BoxPose x · y · yaw, 원점 = 안쪽 바닥 꼭짓점).
  - `locator.py`: 높이 격자에서 벽 안쪽 → 바깥으로 훑어 네 벽 찾기 (RANSAC), 크기로 상자 종류 확인, 따라감/그대로/크게 밀림 판정, 놓을 자리 도달 검사, robot.yaml 읽기.
  - `depth.py`: 깊이 프레임 → BASE 점.
  - `log.py`: 상자 찾기 기록 (주문당 이동 횟수 · 요약) → MongoDB `LoopingBoxEvent`.
- 계획 · 지휘:
  - 계획이 상자 yaw 를 반영하고, 단계에 상자 좌표 자리(`in_box`)를 실음.
  - 첫 물건 전에 빈 상자 확인.
  - 따라가면 재계획한 뒤 다시 확인.
  - 상자 문제가 생기면 사람 호출.
- 감시:
  - 넣은 물건을 상자 좌표로 비교.
  - 물건들이 같이 움직였으면 "상자 통째 이동 의심" → 상자 확인.
  - 하나만 움직였으면 다시 집어 놓기.
- 든 채 내려놓기 직전 확인에서도 상자를 찾음 (든 물건 점은 뺌).
- 화면: 상자 계획 옆에 "상자 이동" 로그 칸과 개발 API `GET /api/dev/box_events`를 추가.
- DB 주소: 이제 패키지 `ws/src/packing_looping/resource/.env` 만 읽음 (저장소 `db/.env` 안 읽음).
- launch 인자 `box_locate` (기본 true), robot.yaml `box_locate:` 묶음.
- 시험 기준: 515 통과. 실패 4개는 원래부터 실패하던 시험 (아래 미해결).

## 결정한 것
- 밀어 넣기 대신 "찾아서 맞추기 + 범위 넘으면 사람 호출".
- 그대로 범위: 10 mm · 4° 이내. 따라감 범위: 60 mm · 10° 이내. 둘 다 튜닝 필요.
- 상자 높이는 쓰지 않음 (xy · yaw 만 보정).
- 상자 찾기 켜지는 조건: 실물 · box_check 켜짐 · 인자 `box_locate` · yaml `enabled` 가 모두 참일 때만. 시뮬은 예전 동작 그대로.
- 든 채 도달 검사는 계획의 모든 자리로 함 (보수적).

## 산출물
- `ws/src/packing_looping/packing_looping/box_locate/` (frame · locator · depth · log)
- 수정한 코드 (`ws/src/packing_looping/packing_looping/` 아래):
  - adapters · workers · conductor · judge · monitor · system · contracts
  - planning/plan.py · ros/node.py · ros/observe.py
  - ui (server · view · flow · incident_db · web)
- 설정 · 실행: `config/robot.yaml`, `launch/bringup.launch.py`
- 새로 만든 시험: `test/test_box_*.py`, `test/test_judge_box.py`
- 고친 시험: `test_ui.py`, `test_ui_diag.py`, `test_ui_flow.py`, `test_launch.py`

## 참고 자료
- 기존 `box_check.py` (상자 안 물건 확인) 재사용 · 확장. 외부 코드 없음.

## 다른 파트 영향
- DB: 새 컬렉션 `LoopingBoxEvent` (상자 찾기 기록 · 주문 요약).
- DB 주소 위치가 바뀜: `ws/src/packing_looping/resource/.env` 의 `MONGO_URI` (gitignore 됨).

## 미해결 · 질문
- 실물 시험을 아직 하지 않음. 모든 튜닝 값은 미확정.
- 원래부터 실패하던 시험 4개:
  - test_flow::test_persistent_uncertainty_waits_for_human
  - test_parts 2개
  - test_relocate 1개
- robot.yaml `rigid_tol_mm` 가 감시 쪽 설정에는 전달되지 않음 (같은 값이라 지금은 차이 없음).
- 화면 JS 는 문법 검사를 못 함 (node 없음). 화면을 눈으로 확인해야 함.

## 다음 할 일
- 실물 확인:
  1. 빈 상자: 맞는 상자 / 다른 상자(B001)
  2. 상자를 2 cm 밀기 → 따라감 · 로그 · DB 문서 확인
  3. 상자 안 물건 하나만 밀기 → 다시 집어 놓기
  4. 상자를 7 cm 밀기 → 사람 호출
  5. 날개를 펼친 상자 · 세운 상자
  6. DB 주소 없이 돌려도 동작이 계속되는지
- 실물 확인 결과와 튜닝 값을 기록.
