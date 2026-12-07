# packing_looping 관측 주기 전환 실물 반영 · 발표 교체 슬라이드 · 대본

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-12-06 13:25
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
1. 발표 34쪽 '확인 주기 전환'(가상 pack_core · pack_sim 에만 있던 것)을 실물 실행 코드(packing_looping)에 넣는다.
2. 발표 자료 중 코드 · 기록과 다른 쪽을 정직하게 고친 교체 슬라이드와 김태호 파트 대본을 만든다.

## 한 일
- **관측 주기 전환** (`packing_looping/obs_rate.py`, 새로)
  - 실물 검출 스레드(`ros/node.py` `_detect_loop`)는 새 프레임마다 쉬지 않고 YOLO 를 돌림 → 검출 전에 주기를 정해 쉼.
  - OPEN (EXECUTE · 목표에서 멂 · 판정 CONTINUE · 최근 위험 없음) `open_hz` 4 / CLOSED (목표 `near_mm` 80 안 · 카메라 못 보는 구간 · 판정 이상 · EXECUTE 아닌 단계, 끝나고 `hold_s` 2 유지) `closed_hz` 15 / FIXED (꺼짐, 기본) = 지금 동작 그대로.
  - 가상처럼 OPEN 을 '구간 끝 1번'으로 못 하는 이유: 감시(judge `stale_s` 0.5 s)가 오래된 장면을 '관측 공백'으로 멈춤 → `1/open_hz + 0.15 s ≤ stale_s` 가 아니면 시작 때 오류.
  - 실물에 고정 카메라가 없어 '사람 접근' 신호는 안 씀. 상태를 읽다 실패하면 CLOSED 로 봄 (자주 보기 = 지금과 같은 쪽).
  - 새 프레임을 실제로 검출했을 때만 횟수를 셈 (프레임 없음은 바로 다시 → 평소 주기가 느려지지 않게).
  - `[진단]` perc 에 `obs_rate` (mode · hz · 이유 · OPEN/CLOSED 검출 수) 추가 → 실물에서 34쪽 같은 비교 가능.
  - `config/robot.yaml` `obs_rate` 묶음 (enabled: false). 모르는 키는 오류.
- 시험: 새 `test/test_obs_rate.py` 11개. 전체 `pytest -q test` → **628 passed, 4 failed, 3 skipped** (4개는 12-04 기록의 예전부터 실패하던 것과 같음).
- **발표 교체 슬라이드** (`docs/발표/교체슬라이드_LLM_STT.html` · `.pptx`, 생성 `docs/발표/교체슬라이드/make_html.py` · `make_slides.py` · `stats.py`): 출발점(새 쪽) · LLM 복구 모델 표기 · 실제 gpt-4o 평가(규칙 15/24 vs 12/24, 짝 5:2, p 0.45) · STT 선정(조건과 자료) · 통계(RL 12:1, p 0.0034). 수치는 평가 json 에서 다시 계산.
- **대본**: `docs/발표/교체슬라이드_대본.md`, `docs/발표/김태호_대본.md` (20 ~ 21, 31 ~ 46쪽).
- 설계 · 계획: `docs/발표/2026-12-06-발표교체슬라이드-설계.md` · `-계획.md`.

## 결정한 것
- (사용자) 34쪽 주기 전환을 실물 코드에 반영.
- (사용자) STT 선정은 '녹음 비교' 대신 '조건과 자료로 선정'으로 표현 (녹음 결과 파일이 없어 수치는 안 씀). 가짜 결과는 만들지 않음.
- (사용자) LLM 결론: 'LLM 이 낫다는 근거 없음 → 기존 모델 개선'.
- (내 판단) 주기 전환 기본 끔, OPEN 4 Hz · near 80 mm 는 `[튜닝]`. OPEN 은 EXECUTE 단계에서만 (보이는 물건 세기 · 확인 단계는 자주 보기 그대로).

## 산출물
- 새: `ws/src/packing_looping/packing_looping/obs_rate.py`, `ws/src/packing_looping/test/test_obs_rate.py`
- 수정: `ws/src/packing_looping/packing_looping/ros/node.py` (설정 · `_detect_loop` · `_obs_rate_step` · 진단), `ws/src/packing_looping/config/robot.yaml` (`obs_rate`)
- 문서: 위 발표 파일들

## 다른 파트 영향
- 인지: 켜면 평소 이동 중 검출이 4 Hz 로 줄어 GPU · 지휘 스레드 부담이 줄어듦. 추적기(칼만)는 간격이 길어진 관측을 받음 — 실물 확인 필요.
- 없음 (꺼져 있으면 동작 변화 없음)

## 미해결 · 질문
- 빌드 · 실물 실행 안 함 (`node.py` 는 문법 확인만). `enabled: true` 로 실물에서 [진단] obs_rate 검출 수와 멈춤('관측 공백') 여부 확인 필요.
- 발표 덱에서 고칠 곳: 36쪽 '(p.35)' → p.38, 41쪽 마지막 문장, 16쪽 gpt-4o-mini, 34쪽 발표자 노트.

## 다음 할 일
- 빌드: `cd ~/Desktop/claude/cobot2/ws && colcon build --packages-select packing_looping && source install/setup.bash`
- 실물: `robot.yaml` `obs_rate.enabled: true` → 정상 주문 1건 · 상품 밀기 1건에서 [진단] `perc.obs_rate.n` 비교
- 커밋 (사람이 직접)
