# UI 화면 실행 방법 (작업 · 구조 · 개발자)

> 통합 파트 관리. 작성 2026-12-01 (HOTEASIK).
> 시스템 전체 실행 · 케이스별 스위치는 `docs/실행/실행방법.md`, 구조 화면 상세(데모 상황 · 실물 토픽 · 개발자 배치)는 `docs/실행/새구조_가상실행방법.md` 6장.
> 인자 · 기본값의 기준은 코드 (`ws/src/cobot2_bringup/cobot2_bringup/profiles.py`, `ws/src/ui/ui/web_ui.py`, `ws/src/pack_ui/pack_ui/server.py`). 이 문서와 다르면 코드를 따르고 이 문서를 고친다.

---

## 0. 먼저: 빌드는 `ws`에서, 실행은 새 터미널에서

```bash
cd ~/Desktop/claude/cobot2/ws          # ws/src 가 아니라 ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pack_core pack_sim pack_ui ui cobot2_bringup
```

실행할 때마다 **새 터미널**에서:
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot2_ws/install/setup.bash                  # 두산 패키지 (robot:=virtual|real 일 때만) — 먼저
source ~/Desktop/claude/cobot2/ws/install/setup.bash   # 이 저장소 — 반드시 마지막
```

> **주의 (2026-12-01 실제로 겪음):** `ws/src` 안에서 `colcon build`를 하면 `ws/src/build` · `ws/src/install` · `ws/src/log`가 생긴다.
> 그 `install`을 source 한 터미널은 **예전 화면**(흐름도 · LLM 지휘 메뉴)을 띄운다. 지우고 `ws`에서만 빌드한다.
> ```bash
> rm -rf ~/Desktop/claude/cobot2/ws/src/build ~/Desktop/claude/cobot2/ws/src/install ~/Desktop/claude/cobot2/ws/src/log
> ```
> 어느 빌드로 도는지 확인: `pgrep -af web_ui` → 경로가 `.../ws/install/ui/...` 여야 한다 (`.../ws/src/install/...`이면 예전 것).

---

## 1. 실행 방법 세 가지

|             | ① 시스템 전체 (launch)                                                                     | ② web_ui 하나만                                | ③ 구조 화면만 (pack_ui)        |
| ----------- | ------------------------------------------------------------------------------------- | ------------------------------------------- | ------------------------- |
| 명령          | `ros2 launch cobot2_bringup system.launch.py mode:=<mock\|sim\|real> …`               | `ros2 run ui web_ui --run '{"mode":"sim"}'` | `ros2 run pack_ui server` |
| 뜨는 것        | planner · manual_control · system_check · web_ui + mode별 로봇 · 카메라 · 인지 · DB · 제어 · 음성 | web_ui 프로세스 하나                              | pack_ui 서버 하나             |
| 주소          | http://127.0.0.1:8000                                                                 | http://127.0.0.1:8000                       | http://127.0.0.1:8090     |
| 메뉴          | 작업 · 구조 · 개발자                                                                         | 작업 · 구조 · 개발자                               | 구조 화면 한 장                 |
| 주문 · 로봇 버튼  | 동작                                                                                    | **동작 안 함** (받을 노드 없음)                       | 없음                        |
| 구조 화면 가상 데모 | mock · sim: 됨 / real: 꺼짐                                                              | `--run`의 mode가 mock · sim이면 됨               | 됨                         |
| 개발자 PIN     | `dev_pin:=1234`                                                                       | `UI_DEV_PIN=1234 ros2 run ui web_ui …`      | —                         |
| 쓰는 때        | 실제 운영 · 에뮬레이터 시험                                                                      | 화면만 확인                                      | 구조도 · 데모만 빠르게             |

### ① 시스템 전체
```bash
ros2 launch cobot2_bringup system.launch.py mode:=mock                       # 장비 없이 (가짜 인지 · DB · 제어)
ros2 launch cobot2_bringup system.launch.py mode:=sim                        # 두산 에뮬레이터 + 실제 DB + 제어
ros2 launch cobot2_bringup system.launch.py mode:=real host:=192.168.1.100   # 실물, 움직이지 않음 (dry_run)
ros2 launch cobot2_bringup system.launch.py mode:=real host:=192.168.1.100 arm:=true \
    model_path:=$HOME/Desktop/claude/cobot2/history/history_인지/camera_test/best.pt dev_pin:=1234   # 실물, 실제로 움직임
```
- `arm:=true`가 있어야 로봇이 실제로 움직인다. 없으면 dry_run.
- launch가 web_ui에 실행 정보(`--run` 모드 · 스위치 · 경고, `--robot` · `--arm` · `--model-path` · `--robot-yaml`)를 알아서 넘긴다.
- 포트 · 주소 바꾸기: `port:=8000` · `ui_host:=127.0.0.1` (다른 PC에서 보려면 `ui_host:=0.0.0.0`)

### ② web_ui 하나만
```bash
ros2 run ui web_ui --run '{"mode":"sim"}'
UI_DEV_PIN=1234 ros2 run ui web_ui --run '{"mode":"sim"}' --port 8000   # PIN 걸기
```
- `--run '{"mode":"sim"}'`은 **표시용**이다. 화면 머리에 SIM이 나오고 가상 데모가 허용될 뿐, 에뮬레이터를 띄우지 않는다.
- 나머지는 기본값: `--robot none` · `--arm false` · PIN 없음(화면에 경고).
- 빌드 없이 소스로 (빌드 전 확인용):
  ```bash
  source /opt/ros/jazzy/setup.bash
  cd ~/Desktop/claude/cobot2/ws/src
  PYTHONPATH=$PWD/ui:$PWD/pack_ui:$PWD/pack_core:$PWD/pack_sim:$PYTHONPATH python3 -m ui.web_ui --run '{"mode":"sim"}'
  ```

### ③ 구조 화면만
```bash
ros2 run pack_ui server                      # http://127.0.0.1:8090
# 빌드 없이 소스로 (ROS 필요 없음):
cd ~/Desktop/claude/cobot2/ws/src
PYTHONPATH=$PWD/pack_core:$PWD/pack_sim:$PWD/pack_ui python3 -m pack_ui.server --port 8090
```
- launch에서 따로 띄우려면 `flow_ui:=on` (포트 `flow_port:=8090`). 보통은 web_ui 메뉴 **구조**를 쓰면 된다.

---

## 2. 주소

| 주소 | 화면 |
|---|---|
| `http://127.0.0.1:8000/#work` | 작업 (주문 · 계획 확인 · 3D) |
| `http://127.0.0.1:8000/#struct` | 구조 (구현 구조도 · 지금 동작 칸 빛남) |
| `http://127.0.0.1:8000/#flow-agent` | 구조 → plan-agents 에이전트 기록 다시 보기 |
| `http://127.0.0.1:8000/#dev` | 개발자 (PIN 걸려 있으면 입력) |
| `http://127.0.0.1:8090/` | 구조 화면만 (③) |
| `http://127.0.0.1:8090/?open=cplan` | 그 칸의 세부 흐름도를 연 채로 시작 (칸 id: `motn` · `cplan` · `obsn` …) |
| `http://127.0.0.1:8090/?view=agent` | 구조 화면만 → 에이전트 보기 |

- 예전 주소 `#flow` · `#llm`은 **구조**로 열린다.
- 새 빌드 뒤에는 브라우저에서 `Ctrl+Shift+R` (예전 화면 캐시).

---

## 3. 구조 화면에서 할 수 있는 것
- **구현 구조 · 지금 동작**: 지금 하는 단계의 칸이 주황으로 깜박인다. 칸을 누르면 세부 흐름도가 열리고 그 안도 빛난다.
- **가상 데모** (mock · sim): 오른쪽 '가상 데모'에서 상황(정상 · 밀림 · 사라짐→LLM · 밀기 · 다시 집기 · 숨은 젤리)과 속도를 고르고 시작. 로봇은 움직이지 않는다 (pack_sim 가상 현장).
- **plan-agents 에이전트** (위쪽 버튼): 저장된 실행 기록(`ws/src/plan-agents/test/runs`)을 재생 · 한 단계 · 속도 조절로 본다. LLM · 로봇은 부르지 않는다.
- 실물(mode:=real)에서는 데모가 꺼지고, 실물 토픽(`/stt/text` · `/order` · `/plan/preview` · `/pack/_action/feedback` · `/perception/scene` · `/alert`)이 오면 칸이 빛난다.

---

## 4. 안 될 때

| 증상 | 원인 · 할 일 |
|---|---|
| 메뉴에 **구조** 대신 흐름도 · LLM 지휘가 보임 | 예전 빌드로 돌고 있음. `pgrep -af web_ui`로 경로 확인 → `ws/src/install`이면 0장 주의대로 지우고, 새 터미널에서 `ws/install` source |
| 다시 빌드했는데 그대로 | 같은 터미널에서 다시 source 해도 예전 경로가 앞에 남음 → 터미널을 닫고 새로 연다. 브라우저 `Ctrl+Shift+R` |
| 주문 · 로봇 버튼이 반응 없음 | ② web_ui 하나만 띄운 경우 (정상). ① launch로 띄운다 |
| 가상 데모 시작 버튼이 꺼짐 · 없음 | mode가 real (정상, 실물에서는 금지). 데모는 mock · sim에서 |
| 구조 화면에 "pack_ui 를 못 불러옴" | `pack_ui` · `pack_core` · `pack_sim` 빌드 안 됨 → 0장 빌드 |
| 에이전트 보기 "기록 없음" · "저장소 위치를 못 찾아" | `--repo-root ~/Desktop/claude/cobot2` 또는 `export COBOT2_ROOT=~/Desktop/claude/cobot2` |
| 개발자 CPU · 메모리가 `-` | `system_check` 노드 없음 (② 단독 실행). ①로 띄우거나 `check:=on` |
| 포트가 이미 쓰임 (`address already in use`) | 앞에 띄운 것이 남음: `pgrep -af "web_ui\|pack_ui"` → `pkill -f ui/lib/ui` |
