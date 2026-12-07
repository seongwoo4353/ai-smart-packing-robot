# Codex 지시문: 실물 잔차 RL advisor (`real_advisor.py`) + 일치 시험

- 파트: 제어 · 작성: 2026-12-03 (노트북 Claude Code) · 대상: OpenAI Codex CLI (이 프로젝트를 처음 보는 작업자)
- 근거 표시: [확인됨] = 파일 · 명령으로 직접 확인 / [추정] = 확인 안 함, Codex 가 확인할 것

---

## A. 실행 정보 (사람용 — Codex 는 읽기만)

1. 시작 전 백업 (작업 폴더는 git 이 없음):
   ```bash
   cp -a ~/ws_cobot2_pjt/cobot2/ws/src ~/cobot2_src_before_codex_2026-12-03
   ```
2. 맥에서는 이 작업이 끝날 때까지 `cobot2_sim` 을 건드리지 않는다.
3. 실행 (codex-cli 0.172.0, `--add-dir` · `-o` 있음 [확인됨: `codex exec --help`]):
   ```bash
   cd ~/ws_cobot2_pjt/cobot2
   codex exec -m gpt-6.2-sol -c model_reasoning_effort=high \
     --sandbox workspace-write \
     -C ~/ws_cobot2_pjt/cobot2/ws/src/cobot2_sim \
     --add-dir ~/ws_cobot2_pjt/cobot2/history/history_제어 \
     -o ~/codex_real_advisor_report_2026-12-03.md \
     "~/ws_cobot2_pjt/cobot2/history/history_제어/2026-12-03_Codex지시문_real_advisor.md 를 처음부터 끝까지 읽고 그대로 작업해라." \
     2>&1 | tee ~/codex_real_advisor_2026-12-03.log
   ```
   - 같은 곳에서 두 번 막혀 멈추면 → 그 부분만 `-m gpt-6.2-astra` 로 다시.
4. 끝난 뒤 확인:
   ```bash
   diff -rq ~/cobot2_src_before_codex_2026-12-03 ~/ws_cobot2_pjt/cobot2/ws/src | grep -v __pycache__
   ```
   → 새 파일 2개 (`real_advisor.py`, `test_real_advisor.py`) 만 나와야 정상. 다른 파일이 나오면 백업에서 되돌린다.

---

## B. 배경 설명 (Codex 는 이 프로젝트가 처음이다 — 꼭 읽을 것)

### B1. 프로젝트 한 단락
협동2 = **음성으로 주문한 마트 물건을 협동로봇이 상자에 담는 시스템**.
로봇 = Doosan M0609 (6축 팔) + OnRobot RG2 (2손가락 그리퍼) + 손목 RealSense D435i 카메라. ROS 2 Jazzy, MongoDB.
흐름: 음성 주문 → 계획(planner, 어떤 물건을 상자 어디에) → `/pack` action → **제어 파트(⑤, 이 작업의 주인)** 가 집어서 상자에 놓음.
Doosan 로봇은 `DSR_ROBOT2` 의 `movel` · `movej` 등 API 로 움직인다.

### B2. 제어 파트의 한 판 (실물) — 코드: `ws/src/robot_control/robot_control/`
1. **관찰**: 관찰 자세로 가서 카메라로 찍음 → YOLO 로 물건 종류 · 위치 → 깊이로 크기 · 높이를 잼. 결과 타입 = `Measurement` (`camera_scan.py`).
2. **잡기 계획 (rule, 규칙)**: 잰 값과 DB 의 물건 정보로 "어디를 · 어느 높이에서 · 어떤 폭과 힘으로" 잡을지 계산 (`grasp_geometry.py`, `config.py` 의 `ItemSpec` · `grasp_raise_by_product` 등).
3. **파지 → 들기 → 상자에 놓기** (`motion_steps.py`, `executor.py`).
4. 시험용 진입점: `pick_test.py` (한 물건 집기 시험, ROS 파라미터로 옵션).

### B3. 시뮬 (`ws/src/cobot2_sim/`)
- MuJoCo 로 같은 로봇 · 그리퍼 · 카메라 · 물건을 흉내 낸 시뮬. 실물 코드 (`robot_control`) 의 함수를 일부 그대로 import 해서 쓴다 (예: `camera_scan.measure_detection`).
- 시뮬도 실물처럼 **잰 값 (`Measurement`) 으로 판단** 한다 (진짜 물체 위치를 몰래 보지 않음).
- 시뮬 버전 = **기준선 v1.6** (맥에서 만듦, 노트북에 덮어씀, pytest 59 passed [확인됨, 설계 메모 4장 1번]).

### B4. 잔차 RL (residual RL) — 이번 작업의 대상
- 규칙(rule)이 정한 잡기 위에 **작은 보정 4개** 를 더한다: **깊이 · 옆 · 기울기 · 힘**. (`RuleOffsets`, `gym_residual.offsets_from_action`)
- 모델은 판 시작에 **한 번** 관찰 37칸을 보고 행동 (−1~1 값들) 을 내고, 그 행동이 보정값으로 바뀐다.
- 학습은 PPO (stable_baselines3). 맥에서 학습 끝남: 시뮬 283/300 = 94 % (규칙만 = 272/300).
- 모델 파일 [확인됨]:
  `~/ws_cobot2_pjt/cobot2/cobot2_mac_results_2026-12-03/cobot2_rl_runs/2026-12-03_0023_residual7/best/best_model.zip`
  같은 폴더 `config.json` = 학습 설정 (보정 범위 `ResidualRanges`, 물건 목록 등 → **반드시 읽을 것**).

### B5. 이번 작업이 왜 필요한가
- 시뮬에서는 env 가 37칸을 자동으로 만든다. **실물에는 env 가 없고 `Measurement` 만 있다.**
- 그래서 "실물 측정값 → 37칸 → 모델 → 보정값 4개 → 안전 자르기" 를 하는 **번역기 (advisor)** 가 필요하다 (3번).
- 번역이 시뮬과 한 칸이라도 다르면 (mm/m 섞임, 칸 순서) 모델은 엉뚱한 상황으로 알아듣고, 그 보정이 실물 grasp 위치에 그대로 들어간다 → 로봇이 작업대를 누르거나 물건을 놓침.
- 그래서 **일치 시험 (4번)** 이 핵심: 시뮬 한 판의 37칸 == 같은 판 `Measurement` 로 advisor 가 만든 37칸.

### B6. 용어집
| 용어 | 뜻 |
|---|---|
| rule / 규칙 | 학습 없이 계산식으로 잡는 방법 (`approach_rule.py` · `grasp_plan.py` · `rule_tables.py`) |
| residual / 잔차 | 규칙 위에 더하는 보정 (`gym_residual.py`) |
| `Measurement` | 카메라로 잰 물건 값 (중심 · 크기 · yaw · 높이 등). 실물 · 시뮬 같은 타입 |
| 관찰 37칸 | 모델 입력 벡터 (`approach_observation.observation(StepState)`) |
| 시작 자세 | 시뮬 reset 때 팔이 가는 자세: 잰 중심 위, 손끝 = 잡는 높이 + 100 mm (평가 단계) |
| 기준선 v1.6 | 지금 시뮬 버전. 버전이 다르면 성공률 비교 안 함 |
| DB ID | 물건 ID `P001` … (P002 오레오, P004 다이제, P007 등) |
| TCP | 로봇 손끝 기준점 (Tool Center Point) |

---

## C. 읽을 파일 (이 순서로, 각 파일에서 알아낼 것)

경로는 `~/ws_cobot2_pjt/cobot2/` 기준.

1. `프롬프트.md` — 프로젝트 작업 규칙 + **history 기록 양식** (K 에서 씀).
2. `history/history_제어/2026-12-03_설계메모_A_실물잔차RL_advisor.md` — **이 작업의 설계. 전부 읽을 것.** 1장 = 37칸 표와 실물에서 만드는 법, 2장 = 구조, 3장 = 시뮬 · 실물 기준 차이, "확인 안 함" 3개.
3. `cobot2_mac_results_2026-12-03/맥_작업기록/2026-12-03_0026_실물적용_제안목록.md` — 맥이 정리한 실물 적용 주의점 (깊이 상한 등).
4. `cobot2_mac_results_2026-12-03/맥_작업기록/2026-12-03_0110_잔차RL2차_최종결과.md` — 모델 결과, 보정값 분포.
5. `history/history_제어/2026-12-02_1052_잔차RL결과-sim2real정렬-기준선v1.1-맥인수인계.md` — 잔차 RL · sim2real 배경 (훑어보기).
6. 시뮬 코드 (`ws/src/cobot2_sim/cobot2_sim/`):
   - `approach_observation.py` — `StepState`, `observation()`, `_measured()` → **37칸이 만들어지는 곳**
   - `approach_grasp_env.py` — `reset` · `_go_to_start` · `_snapshot` → **reset 때 StepState 를 어떤 값으로 채우는지**
   - `gym_residual.py` — `ResidualGraspGym`, `offsets_from_action`, `ResidualRanges` → **행동 → 보정값 변환**
   - `approach_config.py` — `ITEM_LIMITS`, 상수 (`MIN_FORCE_N` 등), 물건 목록
   - `grasp_plan.py` (`estimate_pose`), `grasp_frame.py` (`grasp_yaw`), `approach_rule.py` (`base_force_ratio`, `RuleController`)
   - `real_settings.py` — 실물 robot.yaml 값을 시뮬로 가져오는 곳
   - `tools/train_residual_ppo.py`, `tools/play_residual_policy.py` — **모델을 어떻게 만들고 불러서 쓰는지 (예시로 가장 좋음)**
7. 실물 코드 (`ws/src/robot_control/robot_control/`): `camera_scan.py` (`Measurement`, `measure_detection`), `config.py` (`ItemSpec`), `pick_test.py` (5번에서 연결할 곳 — **이번엔 읽기만**).
8. 기존 시험: `ws/src/cobot2_sim/tests/test_presets_residual.py`, `test_approach_env.py` — env 를 시험에서 어떻게 만드는지 따라 할 것.

---

## D. 목표

설계 메모 4장의 **3번 + 4번** 만 한다.
- 3번: `real_advisor.py` — 실물 `Measurement` + DB ID + 모델 경로 → 관찰 37칸 → 모델 → 보정값 4개 → 안전 자르기.
- 4번: 일치 시험 (pytest).
- 5번 (`pick_test.py` 연결 · `robot.yaml`) 은 **하지 않는다** (다음에 Claude 가 함).

---

## E. 범위 · 금지 · 스타일

- **새로 만들 파일 (이것만)**:
  - `ws/src/cobot2_sim/cobot2_sim/real_advisor.py`
  - `ws/src/cobot2_sim/tests/test_real_advisor.py`
  - history 기록 1개 (K)
- **금지**: 기존 파일 수정 (한 줄도), `cobot2_sim/` · `history/history_제어/` 밖에 쓰기, git 명령, `colcon build`, `pip install`.
  기존 코드에 버그나 고칠 점이 보이면 **고치지 말고** 기록에 적는다.
- 관찰은 **새로 짜지 말고** 시뮬 함수 (`approach_observation.observation`) 를 그대로 부른다 (설계 메모 2장). 두 번 짜면 어긋난다.
- 스타일: clean-code (작은 함수, 뜻이 드러나는 이름, 매직 넘버는 이름 붙은 상수), **주석 · docstring 은 한국어**.
- `real_advisor.py` 는 import 할 때 MuJoCo 모델을 열지 않게 한다 (실물 경로에서 불림). 무거운 것 (SB3 · 모델) 은 함수 안에서 불러도 됨.

---

## F. advisor 사용법 (5번 연결용으로 고정 — 이름은 바꿔도 되지만 기록에 적을 것)

```python
advise(product_id: str, measurement: Measurement, model_path: str | Path, ...) -> Advice
```
- `Advice` (dataclass) 에 담을 것:
  - `offsets_raw`: 모델이 낸 보정값 4개 (자르기 전, 단위 명시)
  - `offsets`: 안전 자르기 후 보정값 4개 (실물 단위: mm · deg · N 또는 비율 — 단위를 필드 이름이나 docstring 에)
  - `observation`: 37칸 (로그용)
  - `model_path`, `enabled: bool`, `reason: str` (보정 0 일 때 이유)
- 모델 경로는 인자. 기본값 상수로 B4 경로를 둬도 됨.
- 모델은 한 번만 불러서 재사용 (캐시) 해도 됨.

---

## G. 정확성 (가장 중요)

1. **관찰 일치 시험** (`test_real_advisor.py`):
   - 시뮬 env (잔차 학습과 같은 설정 — `config.json` · `train_residual_ppo.py` 참고) 를 **실제로 reset** 해서 37칸을 얻는다.
   - 그 판의 `Measurement` (env 가 reset 때 잰 값) 와 product_id 로 advisor 가 37칸을 만든다.
   - 두 벡터가 같아야 한다 (`np.testing.assert_allclose`, 허용 오차는 근거와 함께 아주 작게).
   - **여러 seed (최소 5) × 학습 물건 전부** 로 확인.
   - 기대값을 손으로 복사해 넣는 방식 금지. 반드시 env 가 만든 값과 비교.
   - 손목 힘 3칸처럼 시뮬에 잡음이 들어가는 칸은 그 이유와 처리 (예: 시험에서 잡음 0 으로 맞추기) 를 기록에 적는다.
2. **행동 → 보정 일치 시험**: 같은 행동 벡터를 `gym_residual.offsets_from_action` (학습 때 쓴 `ResidualRanges`) 과 advisor 에 넣어 같은 보정값이 나오는지.
3. **정규화**: `cobot2_sim` 안에서 `VecNormalize` grep 결과 없음 [확인됨] → 쓰지 않는 것으로 보임. 학습 코드에서 한 번 더 확인하고 기록에 적을 것.
4. **단위**: 시뮬은 m · rad, 실물은 mm · deg 일 수 있다. 변환은 **한 곳** (함수 하나) 에서만. 37칸 출처 표에 칸마다 단위.
5. **추론**: `PPO.load(path, device="cpu")`, `predict(obs, deterministic=True)`.
6. 설계 메모 1장의 "TCP 칸은 시작 자세였다면의 계산값" 규칙을 따른다 (실물 촬영 자세를 넣지 않음).

---

## H. 안전

- 아래 경우는 **보정 0 + `enabled=False` + `reason`** 을 돌려준다. 예외를 밖으로 던지지 않는다 (로봇 경로에서 불림):
  - 모델 파일 없음 / 불러오기 실패 / SB3 import 실패
  - 관찰 또는 행동에 NaN · inf
  - 학습하지 않은 물건 (`config.json` 의 물건 목록 밖) 또는 학습하지 않은 자세
  - 관찰 값이 시뮬 범위를 크게 벗어남 (기준은 근거와 함께 정하고 기록)
- **실물 안전 자르기** 상수는 파일 위쪽 한 곳에 모은다. 설계 메모 2장 · 맥 제안목록 참고:
  - 깊이: 시뮬 상한 +20 mm, 실물 상한 30 mm. 손끝 ≥ 작업대 + 3 mm (최종 확인은 5번에서 — 여기선 상수와 함수만)
  - 옆: ±5 mm
  - 힘: 물건 기준 힘 ± 30 % 이내
  - 기울기: 실물은 쓰지 않음 → 0 (원래 값은 `offsets_raw` 에 남김)

---

## I. 확인 안 함 3개 (설계 메모 끝) — 추측 금지

1. `force_shift` 를 실제 힘으로 바꾸는 시뮬 식 (`approach_rule.base_force_ratio` · `RuleController`)
2. 옆 보정 부호 (시뮬 닫는 방향 + ↔ 실물 `grip_offset_mm` 축)
3. `environment.py` 가 import 할 때 MuJoCo 모델을 여는지 (실물 venv 에 mujoco 가 필요한지)

→ 근거 (파일:줄) 를 찾으면 기록에 적고 코드에 반영. **못 찾으면 코드에 `# TODO(확인 필요): ...` 를 남기고 기록의 질문 목록에 넣는다.**

---

## J. 확인 명령 · 멈춤 조건

1. 시뮬 시험 (기존 59 + 새 시험 전부 통과해야 함). `ws/src` 에서 실행:
   ```bash
   cd ~/ws_cobot2_pjt/cobot2/ws/src
   PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=cobot2_sim:robot_control \
     ~/cobot2_sim_venv/bin/python -m pytest -q -p no:cacheprovider cobot2_sim/tests
   ```
2. 실물 venv import 확인 (실물 `pick_test` 는 이 venv 로 돈다. SB3 2.9.2 · gymnasium 1.4.0 · mujoco 3.9.0 설치됨 [확인됨, 설계 메모 4장 2번]):
   ```bash
   cd ~/ws_cobot2_pjt/cobot2/ws/src
   PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=cobot2_sim:robot_control \
     ~/.venvs/yolo/bin/python -c "from cobot2_sim.real_advisor import advise; print('ok')"
   ```
   가능하면 이 venv 에서 B4 모델로 `advise` 를 한 번 불러 보정값이 나오는지도 확인.
3. **멈춤 조건**: 일치 시험이 **같은 칸에서 두 번** 실패하면 더 고치지 말고 멈춘다 → 그 칸 번호 · 시뮬 값 · advisor 값 · 원인 추정을 기록하고 보고.
   sandbox 때문에 명령이 막히면 우회하지 말고 막힌 명령과 메시지를 보고.

---

## K. 기록 (중요 — 반드시)

**왜 중요한가**: 다음 작업자 (Claude · 맥 · 사람) 는 이 기록만 보고 이어서 일한다. 기록이 없으면 Codex 가 한 일을 처음부터 다시 조사해야 한다 (토큰 · 시간 낭비). 이 팀은 기록을 코드만큼 중요하게 본다.

- 위치: `history/history_제어/2026-12-03_HHMM_Codex_real_advisor_일치시험.md` (HHMM = 작업 시작 실제 시각)
- 양식: `프롬프트.md` 의 history 양식을 따른다.
- 반드시 넣을 것:
  - 실제 시각 (시작 · 끝 HH:MM, `date` 로 확인)
  - **실행 횟수와 성공 / 실패** (예: pytest 4회 — 1·2회 실패 (원인), 3회 통과 …)
  - 실패 원인과 고친 방법
  - 만든 파일과 각 파일의 역할
  - **37칸 출처 표**: 칸 번호 · 이름 · 단위 · 시뮬 출처 (파일:줄) · 실물에서 만드는 법
  - 행동 → 보정값 변환 표 (보정 4개: 이름 · 단위 · 범위 · 실물 자르기)
  - I 의 3개 결과 (근거 또는 TODO)
  - 기존 코드에서 발견한 문제 (고치지 않음)
  - **다음 할 일**: 5번 연결에 필요한 advisor 사용법 (F 그대로 · 실제 이름)
- 근거 표시: 문장마다 [확인됨] (파일:줄 · 명령 결과) 또는 [추정].
- **중간 기록**: 큰 단계 (파일 다 읽음 → advisor 초안 → 관찰 일치 통과 → 행동 일치 통과 → 전체 pytest) 가 끝날 때마다 기록 파일을 갱신. 중간에 끊겨도 남게.

---

## L. 최종 보고 (`-o` 파일로 저장됨)

1. 만든 파일 목록
2. 37칸 출처 표 (K 와 같음, 요약 가능)
3. pytest 결과 (마지막 실행 출력 끝부분 그대로) + yolo venv import 결과
4. TODO · 질문 목록
5. **기존 파일을 하나도 바꾸지 않았다는 확인**
6. 기록 파일 경로
