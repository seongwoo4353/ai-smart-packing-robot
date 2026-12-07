# packing_looping: 새 구조 골격 (감시 루프 + 이벤트 기반 지휘) · 기존 코드 이식 · RosBus · 노드

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-12-01 16:20 (약 16:20 ~ 17:00)
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
`docs/설계/새구조.html`(인지 · 상황판단 · 계획 · 동작)을 새 패키지에 하향식 · 모듈 구조로 구현한다.
상황판단 뒤에 이어지는 노드는 이벤트 기반으로 할지 검토하고 적용한다.
패키지는 다른 `ws/src` 패키지를 import하지 않는 독립 패키지로 만든다 (필요한 코드는 사용자 허락을 받고 복사).

## 한 일
- **방식 검토**: 상황판단 출력을 전부 이벤트로 보내면 위험하다고 판단해 혼합형으로 정했다.
  - 인지 → 상황판단: **주기 스트림**. "변화 때만" 보내면 관측 공백과 정상을 구분할 수 없다.
  - 상황판단 → 동작: **상태 + 유효 시간(TTL)으로 주기 재발행** (데드맨). 메시지가 빠지거나 만료되면 정지.
  - 상황판단 → 지휘 · 계획 · LLM · DB · UI: **이벤트**. 판정이 바뀐 순간에만 보낸다.
  - 안전 정지: 버스와 **독립된 경로**. 래치되고, 해제와 사람 재개 승인이 모두 있어야 재개한다.
- **골격 작성 (`ws/src/packing_looping/`)**: 위 층부터 차례로 만들었다.
  - `contracts` → `bus`(InProcBus: 동기 FIFO, 재현 가능) → `conductor`(상태기계) → `monitor`(감시 루프) → `judge`(규칙 + 히스테리시스) → `gate`(데드맨) → `ports` / `workers` → `fakes` / `system`
  - 모든 메시지에 `order_id` · `plan_version`을 달아, 옛 계획 기준 결과는 무시한다.
- **멈춤 위험 3가지 수정 (시험 전 검토에서 발견)**:
  - 놓은 물건이 밀리면 옛 목표와 계속 비교해 재계획이 무한 반복됨 → 실제 위치로 잠그도록 바꿈
  - 불확실이 안 풀리면 일시 정지 → 재관측 → 재개가 무한 반복됨 → `max_reobserve`를 넘으면 사람 확인 대기
  - 주기 모드 명령이 안전 래치를 다시 걸어, 해제 뒤에도 못 움직임 → 래치는 안전 이벤트로만 걸고 풂
- **기존 코드 이식 (사용자 허락: "전부 가져와")**: 코드는 그대로 두고 import 경로만 바꿨다.
  - `pack_core/world` → `world/`
  - `pack_core/planning` → `planning/`
  - `pack_core/motion` → `motion/`
  - `orchestrator/harness.py` → `llm/harness.py`
  - `pack_ros/robot_io.py`, `observe.py`, `measure.py`, `real.py` → `ros/`
  - `robot_control` 14개 파일 + `robot.yaml` → `hw/`, `config/`
  - `packing_planner`의 ontology · db_schema · order_json · grasp · grip_point · perception_map · transforms + 시드 JSON → `seed/`, `config/`
  - 원래 시험도 함께 옮김 (`test_hw_*`, `test_ros_*`, `test_track` 등)
- **연결 (`adapters.py`, `llm/policy.py`)**:
  - `TrackerPerception`: 추적기 → 장면
  - `PackingPlanner`: EMS 배치. 놓은 물건은 실제 위치로 잠그고, 신뢰도가 낮은 트랙은 고르지 않음
  - `SkillMotion`: 스킬 실행기. 게이트 속도를 `executor.scale`로 넣음
  - `TrackVerifier`: 임시 놓임 확인
  - `PolicyWorker`: 하네스. 코드 규칙 → LLM → 안전 기본값. `ConductorConfig.policy=True`일 때만 켜짐
- **RosBus · 노드 새로 작성 (`ros/bus.py`, `ros/node.py`)**:
  - ROS 콜백은 받은편지함에 넣기만 하고, 타이머 한 스레드가 꺼내 처리한다.
  - `world:=sim`: KinSim 가상 로봇과 시드 상품으로 돈다.
  - `world:=real`: 두산 speedl · D435i · RG2를 쓴다. `armed:=false`가 기본.
- **시험**: 213 통과 · 3 건너뜀 (torch CUDA 없음). 사용자 PC에서 빌드 → `ros2 run packing_looping node --ros-args -p world:=sim` 실행까지 확인.

## 결정한 것
- 패키지 이름 `packing_looping`, 다른 `ws/src` 패키지는 import하지 않는다 (필요한 코드는 복사). — 사용자 결정
- 상황판단 하류는 이벤트 기반, 동작 모드는 상태 + TTL, 안전 정지는 독립 경로. — 이 패키지 안 설계 (팀 확정 전)
- (제안) 새 노드 토픽. 기존 계획 노드와 같은 주문을 두 번 처리하지 않도록 `/looping/*`로 따로 둔다.
  - 받음: `/looping/order`(파라미터 `order_topic`으로 바꿀 수 있음), `/voice/command`, `/looping/confirm`, `/looping/safety`, `/looping/resume`
  - 보냄: `/looping/event`, `/looping/preview`, `/looping/mode`, `/alert`(기존 형식)
- (제안) 모드 명령 `ModeCmd{mode, max_speed, order_id, plan_version, t, ttl, target_track, seq}`, 지휘 이벤트 종류는 `contracts.Ev`

## 산출물
- `ws/src/packing_looping/` (패키지 전체)
  - 핵심: `packing_looping/{contracts,bus,conductor,monitor,judge,gate,ports,workers,fakes,system,adapters}.py`
  - 이식: `world/` `planning/` `motion/` `llm/` `hw/` `seed/` `ros/`, `config/`(robot.yaml · mongo_seed.json · ontology_seed.json)
  - 새로 작성: `ros/bus.py`, `ros/node.py`, `llm/policy.py`
  - 시험: `test/test_flow.py`, `test_units.py`, `test_parts.py`, `test_ros_layer.py` + 옮겨 온 시험
- 실행:
  - `cd ws && colcon build --packages-select packing_looping && source install/setup.bash`
  - `ros2 run packing_looping node --ros-args -p world:=sim`

## 참고 자료
모두 팀 저장소 코드라 라이선스 문제는 없다.
- `ws/src/pack_core/pack_core/{world,planning,motion}/*`, `orchestrator/harness.py` — 그대로 복사 (import 경로만 수정)
  - `motion/skills.py`는 커밋 안 된 작업본 상태를 복사함
- `ws/src/pack_core/pack_core/orchestrator/conductor.py` — 참고만 (Tracker · SkillExecutor 쓰는 법, 잡은 순간 HELD 표시, 수령 공간만 추적)
- `ws/src/pack_ros/pack_ros/{robot_io,observe,measure,real}.py` — 복사 (import 수정). `node.py`는 참고만 하고 새로 작성
- `ws/src/robot_control/robot_control/*` (14개), `config/robot.yaml` — 복사 (`config.py`의 패키지 이름 · 경로 수정)
- `ws/src/packing_planner/packing_planner/{ontology,db_schema,order_json,grasp,grip_point,perception_map,transforms}.py`, `config/*_seed.json` — 복사
  - `seed_paths`의 환경 변수를 `PACKING_LOOPING_CONFIG`로 바꿈
  - `bin_packing`은 `pack_core`와 같은 파일이라 `planning/`을 씀
- `docs/설계/새구조.html` — 설계 기준

## 다른 파트 영향
- **통합**: 새 토픽 `/looping/*`과 모드 명령 · 이벤트 형식을 제안으로 검토해 주기 바람. 기존 `/plan/preview` · `/plan/confirm`(`packing_interfaces`)과 맞출지 정해야 함.
- **계획 · 제어 · 인지**: 이 패키지는 원래 코드의 **복사본**을 쓴다. 원본을 고치면 여기는 자동으로 바뀌지 않는다 (복사 날짜 2026-12-01).
- **UI**: 진행 표시는 `/looping/event`(kind = stage · verdict · decision · finished)와 `/looping/preview`로 받을 수 있음. 확인 버튼은 `/looping/confirm`.
- **안전**: `/looping/safety` stop · release는 소프트웨어 입력이다. 실제 사람 안전 정지 장치는 여전히 결정 필요 (새구조 7장).

## 미해결 · 질문
- **실물 첫 관측**: 실물에서 주문 전에 손목 카메라가 물건 구역을 봐야 한다. look 스킬로 먼저 훑는 동작이 없음.
- **놓임 확인이 임시**: `TrackVerifier`는 트랙 위치만 본다. `world/residual` · `completion`으로 상자 안 깊이를 확인하는 연결이 아직 안 됨. 그래서 상자 안 물건이 밀리는 것도 아직 감지 못 함.
- **재관측이 다시 보지 않음**: `observe()`가 추적 최신값을 돌려줄 뿐, 그 자리로 가서 다시 보지 않는다.
- **실물 경로 미실행**: `world:=real`(`_setup_real`)은 실행해 보지 않음.
- **YOLO 지연**: 검출이 지휘 타이머 스레드에서 돈다. YOLO가 50 Hz 주기를 넘길 수 있음.
- **미정 수치**: 감시 주기 · TTL · SLOW 속도 · 재관측 횟수 · 재계획 상한은 실측 전 미정 (새구조 7장).
- **확인 정책**: 재계획도 UI 확인을 받을지 (`confirm_replan`, 지금 False) — 미정.
- **복사본 동기화**: 원본 패키지가 바뀌면 복사본을 어떻게 맞출지 — 미정.

## 다음 할 일
- 실물 시작 시 look 스킬로 물건 구역 훑기 (PERCEIVE 단계)
- `TrackVerifier`를 상자 안 깊이 잔차 확인으로 교체하고, 상자 안 물건 밀림 감지 연결
- `world:=real`을 에뮬레이터에서 `armed:=false`로 먼저 확인 → 저속 · 감독 실물
- UI · 통합과 `/looping/*` 토픽 협의 (기존 `/plan/*`와 맞출지)
- LLM decider(`llm/harness.py` `openai_complete` 또는 로컬 LLM)를 노드 파라미터로 연결
