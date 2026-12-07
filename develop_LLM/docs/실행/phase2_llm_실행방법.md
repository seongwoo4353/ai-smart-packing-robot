# Phase 2 LLM 실행 방법 (LLM 지휘 화면 · 하네스 · plan-agents)

> 통합 파트 관리. 작성 2026-11-30 (HOTEASIK).
> 시스템 전체 실행(빌드 · source 순서 · mode 별 묶음 · 실물 주의)은 `docs/실행/실행방법.md` 를 먼저 본다. 이 문서는 그 위에 **Phase 2 LLM 기능만** 덧붙인다.
> 설계: `docs/설계/새구조_설계.html` 3장 '예외 사다리 · LLM 지휘'. 코드가 기준: `pack_core/orchestrator/harness.py` · `pack_ui/orchestra.py` · `cobot2_bringup/profiles.py`. 이 문서와 다르면 코드를 따르고 이 문서를 고친다.

Phase 2 에서 LLM 이 하는 일은 두 가지다.

| 이름 | 하는 일 | 코드 | 지금 상태 |
|---|---|---|---|
| **예외 판단 하네스** | 사건(못 집음 · 손 들어옴 · 물건 없어짐 …)이 생기면 **코드 규칙이 먼저** 정하고, 애매할 때만 LLM 이 **허용 행동 목록 중 하나**를 고름. LLM 이 없거나 늦거나 목록 밖 답이면 **안전 기본값 `ask_human`** | `ws/src/pack_core/pack_core/orchestrator/harness.py` | 가상 에피소드(pack_sim)에서 돎. 실물 제어(pack_server)는 아직 하네스를 안 씀 |
| **plan-agents 에이전트** | LangChain 에이전트가 tool 16개(인식 · 상자 시도 · 확정 · 놓기 · 확인 …)를 골라 부르고, `session.py` 하네스가 순서를 막음 | `ws/src/plan-agents/test` | 시험본. launch 밖. 실행 기록(`runs/`)을 화면에서 다시 봄 |

---

## 0. 처음 한 번 (준비)

### 0-1. 빌드 (Phase 2 LLM 에 필요한 패키지)
```bash
cd ~/Desktop/claude/cobot2/ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pack_core pack_sim pack_ui ui cobot2_bringup
source install/setup.bash
```
- 2026-11-30 부터 `ui`(web_ui) 가 `pack_ui` 화면을 `/flow` 에 붙인다. **다섯 개를 같이 빌드**해야 한다 (하나라도 예전 빌드면 탭이 안 뜨거나 판단이 안 보임).
- 나머지(계획 · 인지 · 제어 …)는 `docs/실행/실행방법.md` 0-1 그대로.

### 0-2. 터미널마다
`docs/실행/실행방법.md` 0-2 그대로 (`/opt/ros` → `~/cobot2_ws` → 저장소 `ws` 순서, `ROS_DOMAIN_ID`).

### 0-3. 비밀 값 (git 에 올리지 않음)
| 무엇 | 어디 | 필요한 경우 |
|---|---|---|
| `OPENAI_API_KEY` | 환경 변수 → `plan-agents/test/.env` → `voice_processing/resource/.env` (plan-agents `config.yaml env_fallback`) | plan-agents `--mode llm` · `eval.py --llm` (**요금 발생**) |
| `MONGO_URI` | `db/.env` | 조정 값을 DB 에 저장할 때 (없으면 `~/.cache` JSON 에 저장, 화면에 표시) |

LLM 지휘 화면 · 사건 넣어 보기 · 기록 재생은 **키 없이** 된다 (실제 API 를 부르지 않음).

### 0-4. 파이썬 라이브러리
- 화면: `fastapi`, `uvicorn` (`sudo apt install python3-fastapi python3-uvicorn`)
- plan-agents: `ws/src/plan-agents/test/requirements.txt` (`openai`, `langchain`, `langchain-openai`, `pyyaml` …)

---

## 1. 실행 입구는 그대로 하나
```bash
ros2 launch cobot2_bringup system.launch.py mode:=<mock|sim|real> [스위치:=값 ...]
```
화면 주소: **http://127.0.0.1:8000**

메뉴 한 줄: **작업 · 흐름도 · LLM 지휘 · 개발자** (2026-11-30 화면 개선). 머리의 모드 표시로 지금 환경을 본다:
`MOCK`(노랑, 가짜 동작) · `SIM`(파랑, 가상 로봇) · `REAL`(빨강, 실제로 움직임 / arm 꺼짐이면 "움직이지 않음").

| 주소 끝 | 열리는 화면 |
|---|---|
| (없음) · `#work` | **작업**: 5단계 표시 · 지금 할 일 카드(시작 전 확인 → 주문 → 계획 확인 → 적재 중) · 3D 계획 미리 보기 · 대화 · 기록 |
| `#flow` | **흐름도** (흐름도 위 지금 동작) |
| `#llm` (예전 `#flow-llm`) | **LLM 지휘 → 예외 판단 하네스** |
| `#flow-agent` | **LLM 지휘 → plan-agents 에이전트** |
| `#flow-dev` | 흐름도 안 **조정 값** (PIN) |
| `#dev` | **개발자** (실행 설정 · 점검 · 수동 조작 · 관절 · 사람 확인 · 노드 · 그래프 · 파라미터 · 이벤트) |

- mock · sim (음성 꺼짐) 은 작업 화면의 **글로 주문** 칸으로 주문한다 (`빼빼로 2, 젤리 2`, 비우면 선반 위 전부). `fake_order` 를 따로 칠 필요 없음.
- 사람 확인(작업 공간 · 비상정지 · 선반)은 작업 화면 카드에서 바로 체크한다. 모두 해제는 개발자 화면.
- 실물(REAL)에서는 점검 무시 · 선반 수량 직접 넣기가 숨겨진다.
- 예전 `:8090` (pack_ui 따로)은 **기본으로 안 뜬다** (`flow_ui` 기본 off). 같은 화면이 `:8000` 의 탭에 들어 있다.
- 개발자 PIN(`dev_pin:=`)은 web_ui 개발자 모드와 조정 값 화면이 같이 쓴다 (한 번 넣으면 탭끼리 공유).

---

## 2. 케이스별 실행

### 케이스 A. 장비 없이 LLM 지휘 화면 열기 (노트북 한 대)
```bash
ros2 launch cobot2_bringup system.launch.py mode:=mock host:=192.168.1.100 arm:=false \
    model_path:=$HOME/Desktop/claude/cobot2/history/history_인지/camera_test/best.pt dev_pin:=1234
```
→ **http://127.0.0.1:8000/#flow-llm**
- 시작 로그에 `흐름 · LLM 지휘 탭: /flow/ (환경 … · 저장 …)` 가 나오면 붙은 것. `없음 (이유)` 면 5장.
- `arm:=` 은 `true` / `false` 만 쓴다. 오타(`flase` 등)는 false 로 보고 경고가 뜬다.
- mock 에서는 하네스가 실제로 돌지 않으므로 **판단은 케이스 B(사건 넣어 보기)** 로 만든다. 주문 흐름(`ros2 run integration_mock fake_order --text "상자 1호에 적재 해줘"`)은 `#flow` 흐름도에 보인다.

### 케이스 B. 사건 넣어 보기 — 하네스 갈래 8개를 눈으로 확인
`#flow-llm` 오른쪽 **사건 넣어 보기** → 사건 · 경우 · LLM 자리를 고르고 **넣어 보기**.
왼쪽 흐름도에서 판단이 지나간 칸이 차례로 빛나고, 오른쪽 위에 판단(행동 · 누가 · 이유 · 토큰 · 시간)이 뜬다.
실제 API 를 부르지 않고(가짜 함수만), 로봇도 움직이지 않는다.

| 보고 싶은 갈래 (step) | 사건 | 경우 | LLM 자리 | 그 밖 | 결과 |
|---|---|---|---|---|---|
| `code` 코드 규칙이 정함 | 사람 손 (INTRUSION) | 코드가 정하는 값 | 아무거나 | | `wait` (by code) |
| `no_llm` LLM 없음 | INTRUSION | LLM 을 깨우는 값 | LLM 없음 | | `ask_human` (지금 실물과 같음) |
| `budget` 예산 초과 | INTRUSION | LLM 을 깨우는 값 | 가짜: 첫 행동 | 이미 부른 횟수 **6** | `ask_human` |
| `tokens` 입력 토큰 상한 초과 | INTRUSION | LLM 을 깨우는 값 | 가짜: 첫 행동 | **상태를 길게** 체크 | `ask_human` |
| `timeout` 시간 초과 | 못 집음 (GRASP_FAILED) | LLM 을 깨우는 값 | 가짜: 늦게 답 | (시험 한도 1 s) | `ask_human` |
| `error` 형식 오류 | GRASP_FAILED | LLM 을 깨우는 값 | 가짜: JSON 아님 | | `ask_human` |
| `not_allowed` 목록 밖 답 | GRASP_FAILED | LLM 을 깨우는 값 | 가짜: 목록 밖 답 | | `ask_human` |
| `llm` LLM 이 고름 | 물건 없어짐 (TARGET_GONE) | LLM 을 깨우는 값 | 가짜: 첫 행동 | | `skip_item` (by llm) |

- 물건 밀림(TARGET_MOVED) · 사용자 정지(USER_STOP)는 LLM 을 깨우는 경우가 없어 늘 `code` 다.
- 아래 **사건 → 누가 처리하나** 표, **예외 사다리 L0~L5**, **LLM 에 주는 지시문** 은 `harness.py` 에서 그대로 읽어 그린다 (코드를 고치면 화면도 바뀜).
- 명령줄로: `curl -s -X POST -H 'Content-Type: application/json' -d '{"kind":"GRASP_FAILED","case":"llm","llm":"bad"}' http://127.0.0.1:8000/flow/api/orchestra/try`

### 케이스 C. 가상 데모로 하네스 판단을 실시간으로 (ROS 없이)
system.launch 안의 흐름 화면은 실물 신호를 보여 주는 모드(`source ros`)라 **가상 데모 버튼이 숨겨져 있다**. 데모는 pack_ui 를 혼자 띄운다.
```bash
ros2 run pack_ui server --port 8090 --repo-root ~/Desktop/claude/cobot2        # 빌드 뒤
# 빌드 없이: cd ws/src && PYTHONPATH=pack_ui:pack_core:pack_sim python3 -m pack_ui.server --port 8090 --repo-root ~/Desktop/claude/cobot2
```
→ **http://127.0.0.1:8090** (흐름 탭)
1. 가상 주문 데모: 물건 수, 물건마다 넣을 고장(**손 들어옴 · 치움 · 옆에서 밂 …**), **예외 판단 LLM** = `가짜 LLM: 허용 목록 첫 행동`
2. **데모 시작** → 흐름도에서 집기 흐름이 돌고, 사건이 생기면 **LLM 지휘** 탭 배지에 숫자가 붙는다
3. `#llm` 탭: 판단 기록에 `코드 규칙`(예: 손 있는 동안 `기다림 ×N`)과 `LLM`(예: 같은 물건 두 번째 없어짐 → `건너뛰기`)이 섞여 나온다
- `예외 판단 LLM` = `LLM 없음` 으로 다시 돌려 보면, LLM 을 깨우는 사건이 모두 `ask_human` 으로 바뀌는 것을 비교할 수 있다.
- 데모의 판정 숫자는 **조정 값** 탭에 저장된 값을 쓴다.

### 케이스 D. plan-agents 에이전트 — 기록 다시 보기 · 새 기록 만들기
**다시 보기**: `#flow-agent` → 오른쪽 **기록** 에서 고르고 **재생 / 한 단계 / 처음으로**.
- `LLM · …` 기록 = LLM 이 실제로 부른 tool 순서 (+ 그 tool 의 session 기록). 오른쪽 아래 **에이전트 마지막 답**(상자 · 정리 방법 · 넣는 순서 · 토큰).
- `규칙 · …` 기록 = LLM 없이 규칙 정책(baseline)이 부른 순서. 같은 장면의 LLM 기록과 비교용.
- 다시 볼 때 LLM 을 부르지 않는다. 기록 위치: `ws/src/plan-agents/test/runs/*/report.json` (저장소 위치를 못 찾으면 화면에 이유가 나옴 → 5장).

**새 기록 만들기** (plan-agents 폴더에서, ROS 필요 없음):
```bash
cd ~/Desktop/claude/cobot2/ws/src/plan-agents/test
python3 run.py --scene data/scenes/s1_four.json                                   # 규칙 정책 (요금 없음)
python3 run.py --scene data/scenes/s4_pepero2_jelly2.json --mode llm              # LLM 에이전트 (요금 발생)
python3 run.py --scene data/scenes/s1_four.json --mode llm --fault 2:offset:0:14:always   # 2번째 놓기를 14 mm 어긋나게 계속
python3 eval.py --llm                                                             # 여러 장면 baseline vs LLM 비교 (요금 발생)
```
- 끝나면 `runs/<시각>_<장면>_<모드>/report.json` 이 생기고, 화면의 기록 목록에 바로 나온다 (새로고침).
- 장면: `data/scenes/s1_four.json` ~ `s26_overflow_mixed.json`. 고장: `<단계>:offset:<dx>:<dy>` · `<단계>:drop` · `<단계>:rotate` (`:always` 면 다시 놓아도 계속).
- `runs/` 는 git 에 올라가 있다. 시험으로 만든 기록을 올릴지는 커밋 때 고른다.
- 자세한 옵션 · 포장 조건: `ws/src/plan-agents/test/README.md` (README 의 `cd /home/ms-01/Desktop/claude/test` 는 예전 위치, 지금은 위 경로).

### 케이스 E. 에뮬레이터 · 실물에서
```bash
ros2 launch cobot2_bringup system.launch.py mode:=sim                          # 두산 에뮬레이터
ros2 launch cobot2_bringup system.launch.py mode:=real host:=192.168.1.100 \
    model_path:=$HOME/Desktop/claude/cobot2/history/history_인지/camera_test/best.pt   # 실물 dry_run
```
- `#flow` 흐름도: 지금 제어(pack_server)가 알려 주는 단계(주문 · 계획 · 확인 · 접근 · 집기 · 놓기)만 켜진다.
- `#flow-llm`: **지금 실물 제어는 하네스를 쓰지 않아 판단이 저절로 뜨지 않는다.** 케이스 B(사건 넣어 보기)는 그대로 된다.
- 새 구조 제어(pack_ros)가 판단마다 `/orchestrator/decision` 을 내면 실물 판단이 그대로 뜬다 [제안, 인터페이스 미확정]. 화면 연결은 이렇게 미리 확인할 수 있다:
  ```bash
  ros2 topic pub --once /orchestrator/decision std_msgs/msg/String \
    '{data: "{\"event\":\"TARGET_GONE\",\"item\":\"OREO#1\",\"attempt\":2,\"action\":\"skip_item\",\"by\":\"llm\",\"step\":\"llm\",\"reason\":\"topic test\"}"}'
  ```
  형식 = `Harness.decisions` 한 줄 (`event` · `action` · `by` · `step` 필수, 나머지 선택).
- **조정 값** 탭: 실물 환경에서는 가상 에피소드로 최적점 찾기를 막는다 (가상 값이 실물 값을 덮지 않게).

### 케이스 F. 하네스 LLM 후보 모델 평가 (요금 · 모델 정하기 전)
같은 사건 10개로 '허용 목록 안 답 비율 · 받아들일 수 있는 답 비율 · 사람에게 넘긴 비율 · 지연' 을 잰다.
```bash
cd ~/Desktop/claude/cobot2/ws/src
PYTHONPATH=pack_core:pack_ui:pack_sim python3 -c "
from pack_core.orchestrator.llm_eval import evaluate_decider, model_ok
from pack_ui.orchestra import fake_complete
for name, c in [('LLM 없음', None), ('가짜 LLM', fake_complete('fake', 0))]:
    r = evaluate_decider(c)
    print(name, {k: round(r[k], 2) for k in ('valid_rate', 'acceptable_rate', 'ask_human_rate', 'latency_p95_s')}, model_ok(r))
"
```
- 실제 모델은 `c` 자리에 `from pack_core.orchestrator.harness import openai_complete; openai_complete('gpt-4o')` (요금 · `OPENAI_API_KEY`) 또는 `local_llm.local_complete(<슬롯>)` 를 넣는다.
- 받아들이는 기준 [제안]: valid 1.0 · acceptable ≥ 0.9 · ask_human ≤ 0.3 · p95 ≤ 8 s (`llm_eval.MODEL_CONSTRAINTS`).
- 로컬 모델 자리는 비어 있다 (`local_llm.EmptySlot`). 모델 · 실행기는 미정 (`local_llm.py` 맨 아래 '끼우는 예').

---

## 3. 자주 쓰는 인자 · 주소
| 하고 싶은 것 | 붙일 것 |
|---|---|
| LLM 지휘 화면 바로 열기 | 주소 끝 `#flow-llm` · `#flow-agent` |
| 흐름 화면 빼고 web_ui 만 | web_ui 단독: `ros2 run ui web_ui --flow off` |
| 예전처럼 8090 에 따로도 | `flow_ui:=on` (`flow_port:=8090`, `port` 와 달라야 함) |
| 조정 값을 DB 대신 파일에 | web_ui 단독: `ros2 run ui web_ui --flow-json /tmp/p.json` |
| 다른 PC 에서 화면 | `ui_host:=0.0.0.0` (`port:=8000`) |
| PIN | `dev_pin:=1234` |

화면 뒤 API (web_ui 안에서는 앞에 `/flow` 를 붙임):

| 주소 | 하는 일 |
|---|---|
| `GET /api/orchestra` | 하네스 사다리 · 허용 행동 · 코드 규칙 · 에이전트 그림 정의 |
| `POST /api/orchestra/try` | 사건 하나 넣어 보기 `{"kind", "case": "code"\|"llm", "llm": "none"\|"fake"\|"bad"\|"slow"\|"broken", "used_calls", "long_state"}` |
| `GET /api/agent/runs` · `/api/agent/runs/<이름>` | plan-agents 기록 목록 · 하나 |
| `GET /api/events` | SSE: 노드 이동 · 기록 · **decision(판단)** · 튜너 소식 |
| `POST /api/sim/start` | 가상 데모 `{"items", "faults", "speed", "llm"}` (pack_ui 혼자 띄웠을 때만) |

---

## 4. 시험 (pytest, 빌드 없이)
```bash
cd ~/Desktop/claude/cobot2/ws/src
(cd pack_core && python3 -m pytest -q test)                         # 하네스 · 로컬 LLM 자리 포함
(cd pack_sim && PYTHONPATH=../pack_core:. python3 -m pytest -q test)
(cd pack_ui && python3 -m pytest -q test)                           # test_orchestra: 갈래 8개 · 기록 읽기, test_server: API
(cd ui && python3 -m pytest -q test)
(cd cobot2_bringup && python3 -m pytest -q test)                    # web_ui 에 흐름 인자 · flow_ui 기본 off · arm 오타 경고
(cd plan-agents/test && python3 -m pytest -q tests)
```
- `cobot2_bringup` 의 launch 펼치기 시험 3개는 ROS 를 source 한 터미널에서만 돈다 (아니면 skip).

---

## 5. 문제가 생기면
| 증상 | 확인 |
|---|---|
| `흐름 · LLM 지휘` 탭에 "쓸 수 없습니다: pack_ui 를 못 불러옴" | `pack_core pack_sim pack_ui` 빌드 + 새 터미널 source (0-1) |
| 탭이 아예 없음 · 시작 로그에 `흐름 · LLM 지휘 탭` 줄이 없음 | `ui` 가 예전 빌드. `ui cobot2_bringup` 다시 빌드 |
| LLM 지휘 탭에서 판단이 안 뜸 (mock · sim · real) | 정상: 지금 실물 제어는 하네스를 안 씀. 케이스 B · C 로 확인, 실물은 `/orchestrator/decision` (케이스 E) |
| 흐름 탭에 '가상 주문 데모' 가 없음 | system.launch 안 화면은 실물 신호 모드. 케이스 C 처럼 pack_ui 를 혼자 띄움 |
| 데모를 돌렸는데 판단이 모두 `ask_human` | 데모 `예외 판단 LLM` 이 `LLM 없음`. `가짜 LLM` 으로 |
| 에이전트 탭 "저장소 위치를 못 찾아 …" | launch 의 `repo_root:=~/Desktop/claude/cobot2` 또는 `export COBOT2_ROOT=~/Desktop/claude/cobot2` |
| 에이전트 기록 목록에 새 기록이 없음 | `run.py` 를 `ws/src/plan-agents/test` 에서 돌렸는지, 화면 새로고침 |
| `run.py --mode llm` 이 키 오류 | `OPENAI_API_KEY` (0-3). 키는 출력 · 기록하지 않는다 |
| 조정 값 저장 위치가 `JSON 파일 …` | `db/.env` 의 `MONGO_URI` 없음 → DB 대신 파일에 저장 중 (동작은 됨) |
| 조정 값 저장이 401 | PIN 이 다름 (`dev_pin:=` 값). web_ui 개발자 모드에서 넣은 PIN 을 같이 씀 |
| 시작 로그 `경고: arm:=… 는 true/false 가 아님` | 오타. 로봇은 움직이지 않음 (false 로 봄) |
| `fastapi 없음 → web_ui · pack_ui 가 안 뜸` 경고 | `sudo apt install python3-fastapi python3-uvicorn` |

그 밖(source 순서 · 남은 프로세스 · 카메라 · 그리퍼)은 `docs/실행/실행방법.md` 5장.
