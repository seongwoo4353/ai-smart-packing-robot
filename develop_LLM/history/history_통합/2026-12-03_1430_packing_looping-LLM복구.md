# packing_looping LLM 복구 (사람 없이 끝까지)

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-12-03 14:30
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
`packing_looping` 에서 LLM 이 맡을 자리를 다시 정하고, 지휘가 사람을 부르던 곳(`_ask_human`)에서 LLM 이 복구 동작을 골라
로봇이 실제로 움직여 해결하게 한다. 못 풀면 문제 물건을 빼 두고 나머지 주문을 끝까지 마친 뒤 기록을 남긴다 (완전 자동화).

## 한 일
- **현황 조사**: `llm/harness.py` · `llm/policy.py` 의 예외 판단 경로는 있지만 실물에서는 안 불림 — `policy` 기본 false,
  켜도 `ros/node.py` 가 `decider` 를 안 넘김 → 늘 `ask_human`. `policy:=true` 를 켜면 다시 찾기 사다리가 꺼지고
  (`conductor.py` `not self.cfg.policy`), 사건 이름 대부분이 `ALLOWED` 에 없어 선택지가 `ask_human` 하나뿐, 판단이 버스 위에서
  바로 돌아 최대 8 s 지휘가 막히는 문제를 찾음.
- **설계** (`docs/2026-12-03-LLM복구-설계.md`): 사람 부르던 10곳 → 상황 8개, 상황마다 복구 메뉴 · 코드 규칙 · 안전 기본값 표.
  LLM 은 메뉴 이름 · 물건 id 만 고름 (좌표 없음). 보류 · 임시 자리 공간이 없어 **원래 집은 자리에 내려놓고 주문에서 '보류'로 뺌** (B).
- **계획** (`docs/2026-12-03-LLM복구-계획.md`) 6개 작업 → 이 세션에서 직접 구현 (TDD):
  1. `llm/recover.py`: `MENUS` · `fallback` · `escalate` · `by_code` · `RecoverHarness` (상한: LLM 6회 · 8 s · 1500 토큰 · 물건당 2 · 주문당 6)
  2. `llm/recover_worker.py`: `RECOVER_REQ` → 실행기(실물 `ThreadRunner`) → `RECOVER_DECISION`. `SystemConfig.recover`(`RecoverConfig`, 기본 끔)
  3. `conductor.py`: `_ask_human` 7곳 → `_recover_or_human` (WAIT_TIMEOUT 은 사람 그대로). `aside` · `_done_why` "부분 완료 — 보류: …" · FINISHED `aside`
  4. 복구 동작: 원래 자리 내려놓기(`stash` 기술 한 단계) · 보류 · 상자 다시 보기 · 잰 자리 믿기 · 상자 안 물건 빼기 · 주문 보류.
     보류 트랙은 `PLAN_REQ avoid` 로 계획에서 뺌, 보이는 물건 주문에서 다시 세지 않음
  5. `ros/node.py` 파라미터 `recover` · `recover_llm`, `bringup.launch.py` 인자, `robot.yaml recover` 묶음, 키는 환경변수 → `resource/.env`
  6. 효과 비교 시험 (`test/test_recover_eval.py`)
- **최종 검토**(새 검토자): Critical 2 · Important 3 를 재현 시험으로 고침 — 보류 물건을 옛 단계로 다시 상자에 넣음 /
  든 물건 보류 시 다음 집기에서 떨어뜨림 / 상한 넘어도 반복 / 늦은 답이 다른 요청에 맞음(요청 번호 추가) / 주문 보류 때 남은 물건 기록 누락.
- 시험: 전체 `pytest -q test` → **553 passed, 4 failed** (4개는 작업 전부터 실패하던 것: test_flow 1 · test_parts 2 · test_relocate 1).
  효과 비교 (가상 고장 2종): 사람 호출 수 끔 258 → 켬(규칙만) 0 · 켬(가짜 LLM) 0, 켬은 모두 DONE.

## 결정한 것
- (사용자) 접근 B: 지금 규칙 흐름은 그대로 두고 사람 부르기 직전에만 LLM. LLM 이 로봇을 움직여 해결하는 경우가 있어야 함.
- (사용자) LLM 도 못 풀면 문제 물건을 빼 두고 나머지를 마친 뒤 기록. 설계 → 계획 → 구현 순서. 접근 ① 복구 메뉴 + 기존 사다리.
- (사용자) 보류 · 임시 자리 공간 없음 → B: 원래 자리에 두고 주문에서 뺌. 직접 구현(Native).
- (내 판단) 상자 바꾸기는 메뉴에서 뺌 (물건을 놓은 뒤 상자가 잠기고, 바꾸려면 사람이 필요). 복구 · LLM 각각 따로 켬, 둘 다 기본 끔.
- (내 판단) 복구 동작(`stash` 단계) 중 감시는 '운반 중 놓침'으로 보지 않음 (사람 근접 · 관측 공백은 그대로). 끝난 stash 단계는 트랙을 작업대(VISIBLE)로.
- (내 판단) 기존 `policy` 경로 · `PolicyWorker` 는 그대로 둠.

## 산출물
- 새: `ws/src/packing_looping/packing_looping/llm/recover.py`, `llm/recover_worker.py`
- 새 시험: `ws/src/packing_looping/test/test_recover_menu.py` · `test_recover_worker.py` · `test_recover_flow.py` · `test_recover_actions.py` · `test_recover_config.py` · `test_recover_eval.py` · `test_recover_fixes.py`
- 수정: `ws/src/packing_looping/packing_looping/conductor.py` · `contracts.py` · `system.py` · `adapters.py` · `workers.py` · `judge.py` · `ros/node.py`,
  `ws/src/packing_looping/config/robot.yaml`, `ws/src/packing_looping/launch/bringup.launch.py`, `ws/src/packing_looping/test/test_launch.py`
- 문서: `ws/src/packing_looping/docs/2026-12-03-LLM복구-설계.md`, `ws/src/packing_looping/docs/2026-12-03-LLM복구-계획.md`

## 참고 자료
- `ws/src/plan-agents/test` (LLM 에이전트 시험 · 느림) — 참고만
- `history/history_통합/2026-11-30_1840_UI합치기-LLM지휘흐름도.md` (예외 판단 하네스 흐름) — 참고만
- `ws/src/packing_looping/packing_looping/llm/harness.py` — `LLMDecider.parse` · `estimate_tokens` · `openai_complete` 그대로 재사용

## 다른 파트 영향
- 제어: 복구를 켜면 로봇이 사람 없이 물건을 원래 집은 자리에 내려놓는 동작(`stash` 단계)을 함. 내려놓을 자리가 막혔는지 확인은 아직 없음.
- 음성 · UI: 완료 알림에 "부분 완료 — 보류: …" 가 나옴 (기존 부분 완료 경로 · 멈춤 사건 DB 기록 그대로 탐).
- 공통: OpenAI 키를 `ws/src/packing_looping/resource/.env` 의 `OPENAI_API_KEY` 로도 읽음 (gitignore 됨, 출력 · 기록 안 함).

## 미해결 · 질문
- 빌드 · 실물 실행 확인 안 함 (`node.py` 는 문법 확인만).
- 상자 쪽 복구(상자 안 크게 다름 · 상자 못 찾음)는 가상 끝까지 시험 안 함 (KinSim 에 상자 카메라 없음) — 규칙 단위 시험만.
- 남겨 둔 작은 지적 5개: 주문 중간 ORDER 사건에 판단기 상한이 초기화됨 / 복구 동작 중 사람 근접 · 관측 공백에도 재관측 안 함(정지는 함) /
  `refix_once_more` 가 모든 물건 횟수를 줄임 / 안 보였던 보류 물건이 보이는 물건 주문 새 물건 세기를 1 줄임 /
  판단 기록(`decisions`)을 DB · 화면 · 말하기로 따로 내보내지 않음.

## 다음 할 일
- 빌드: `cd ~/Desktop/claude/cobot2/ws && colcon build --packages-select packing_looping && source install/setup.bash`
- 실물 1차 `recover:=true` (LLM 없이): 비스듬히 잡히게 놓기 · 상자 안 물건 밀기 → 사람 손 없이 끝나는지, "부분 완료 — 보류" 알림
- 실물 2차 `recover_llm:=true` (키 필요) → 화면 판단 기록에 `by: llm`
- 위 작은 지적 5개 중 필요한 것 정리
