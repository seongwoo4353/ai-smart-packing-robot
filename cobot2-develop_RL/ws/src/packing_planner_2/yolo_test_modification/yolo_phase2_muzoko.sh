#!/usr/bin/env bash
# Phase 2 전체 동작 가상 시뮬레이션: 음성 → YOLO v11 · CV → 강화학습 계획 → 제어 → MuJoCo 로봇. 실제 로봇에는 연결하지 않는다.
# 사용법: bash yolo_phase2_muzoko.sh help
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="${PORT:-8000}"
DOMAIN="${ROS_DOMAIN_ID_SIM:-61}"                 # 실제 로봇(48)과 다른 번호 + 이 컴퓨터 안에서만 통신
MODEL="${MODEL:-$ROOT/models/best.pt}"
PPO="${PPO:-$ROOT/demo/runs/training/ppo_5mm.pt}"
VPY="$ROOT/.phase2-venv/bin/python"
YPY="$HOME/.venvs/yolo/bin/python"
SPY="${SIM_PYTHON:-$HOME/mujoco_ws/.venv/bin/python}"; [ -x "$SPY" ] || SPY="$ROOT/.sim-venv/bin/python"
SIM_FAULTS_GIVEN="${SIM_FAULTS_GIVEN-${SIM_FAULTS:-}}"   # 사람이 직접 준 값 (auto 는 비었을 때만 스스로 정함)
export SIM_FAULTS_GIVEN    # 2026-12-03: auto 가 절전 막기로 자기를 다시 실행해도 그대로 (아래 기본 real 이 넘어가 자동 설정이 꺼졌던 문제)
export SIM_FAULTS="${SIM_FAULTS:-real}"   # 시뮬 고장 주입 (인식 · 집기 · 동작 · 적재 실패). off / real / hard. mujoco_sim/faults.py
VOICE="${VOICE:-off}"; CV="${CV:-yolo}"; SPEED="${SPEED:-2.0}"; VIEW="${VIEW:-true}"; GRASP="${GRASP:-friction}"
ITEMS="${ITEMS:-P002:1,P003:1}"; SEED="${SEED:-1}"; BOX="${BOX:-auto}"; DB="${DB:-mock}"
URL="http://127.0.0.1:$PORT"
CMD="${1:-help}"; [ $# -gt 0 ] && shift

usage() { cat <<EOF
bash yolo_phase2_muzoko.sh setup      필요한 패키지 설치 (처음 한 번)
bash yolo_phase2_muzoko.sh build      빌드 (처음 한 번, 코드를 고친 뒤)
bash yolo_phase2_muzoko.sh doctor     준비 점검
bash yolo_phase2_muzoko.sh sim        터미널 1: 전체 켜기 (MuJoCo 창 + 웹 화면 + 확인 팝업)
bash yolo_phase2_muzoko.sh rl         터미널 1: 강화학습용으로 켜기 (정책이 자리를 뽑음)
bash yolo_phase2_muzoko.sh rl-best    터미널 1: 비교용 (가장 좋은 자리, 배우지 않음)
bash yolo_phase2_muzoko.sh say "오레오 하나랑 마이쮸 하나 포장해 줘"    터미널 2: 문장으로 주문
bash yolo_phase2_muzoko.sh voice      터미널 2: 마이크로 주문 (터미널 1 을 VOICE=on 으로)
bash yolo_phase2_muzoko.sh order 오레오:1 마이쮸:1    터미널 2: 골라서 주문
bash yolo_phase2_muzoko.sh put 다이제:1 마이쮸:1      터미널 2: 작업대에 물건 새로 놓기 (상자는 치움)
bash yolo_phase2_muzoko.sh loop       터미널 2: 강화학습 자동 반복 (rl 을 켠 채). EPOCHS=10 기본 (갱신 간격), BATCHES=10 이면 10 에포크 x 10번. CV 점수 반영 기본 (CVSCORE=record 면 기록만)
bash yolo_phase2_muzoko.sh auto       혼자 오래 돌리기: 켜기 + 강화학습 + 꺼지면 다시. TOTAL=800 · UNTIL=08:00 (그 시각에 멈춤). 같은 명령으로 이어짐. 에포크마다 LOCAL_OUT(기본 ~/cobot2_rl/ws/src/packing_planner_2/results/mujoco_rl_v5)에도 복사
SIM_PICK_ASSIST=on (rl 기본) 집는 동안 옆 물건과 그리퍼가 안 닿음, 평가(rl-best)는 off
auto 는 SIM_FAULTS 를 안 주면 학습 off · 평가 real (FAULTS_MODE=split, 2026-12-03). 예전 방식 FAULTS_MODE=auto: off 로 시작 → 최근 40 에포크 성공률 70% (FAULTS_UP_AT) 두 번 연속 + 엔트로피 1.0 이상이면 real. 300 에포크 지나도 꺼져 있으면 알림만 (FAULTS_NOTE_AFTER)
평가: EVAL_EVERY=200 마다, 평가 조합마다 한 번 (EVAL_EPOCHS 비우면), 집기 도움 끔, 조합 번호로 장면 고정
SIM_FAULTS=real (기본) 시뮬에서 실패도 나오게: 인식 위치 오차 · 집기 미끄러짐 · 동작 멈춤 · IK 실패 · 손끝/상자 위치 오차. off = 예전처럼 완벽, hard = 약 2배
bash yolo_phase2_muzoko.sh status     학습 기록 보기 (도는 중에도): 진행 · 최근 에포크 · 끝난 이유 · 갱신 지표 · 평가. --all · --last 30
bash yolo_phase2_muzoko.sh save       지금까지 기록 · 모델 · 보고서 + DB 내보내기(CSV)를 LOCAL_OUT 에 저장
bash yolo_phase2_muzoko.sh db         강화학습 DB(MongoDB) 요약.  db sync · db export --output 폴더 · db models
bash yolo_phase2_muzoko.sh train      가상 학습 (로봇 없이 자리만, 오래 걸림). EPOCHS=500
선택: CV=truth (YOLO 대신 시뮬 정답. 페이즈 2 상품은 이것) / SPEED=4.0 / VIEW=false (창 없이) / GRASP=assist (닿으면 물건 고정. 기본 friction = 마찰만: 놓침이 나와 배울 것이 있음)
      ITEMS=P004:1,P003:1 SEED=3 (처음 놓을 물건) / BOX=off (상자 위 촬영 끔) / VOICE=on / EVAL=before (loop) / auto: EPOCHS=10 (갱신 간격) · EVAL_EVERY=200 · EVAL_EPOCHS=(평가 조합 수) · CVSCORE=apply (기본)
      loop 조합: 자동 (에포크마다 다름). PRODUCTS=all (기본, Phase 2 7종) / MIN_ITEMS=2 · MAX_ITEMS=5 · MAX_EACH=1 (기본: 같은 상품은 1개씩만) / PARTIAL=off (상자에 다 안 들어가는 조합 뺌) / COMBOS="오레오:1 / 마이쮸:2" (직접) / RLDB=off (DB 저장 안 함) / MODEL= / PPO= / PORT=
EOF
}

run_clean() {
  env -i HOME="$HOME" USER="$USER" LANG="${LANG:-ko_KR.UTF-8}" TERM="${TERM:-xterm}" SHELL=/bin/bash \
    PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:$HOME/.local/bin" \
    DISPLAY="$DISPLAY" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" XAUTHORITY="$XAUTHORITY" XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
    DBUS_SESSION_BUS_ADDRESS="$DBUS_SESSION_BUS_ADDRESS" XDG_SESSION_TYPE="$XDG_SESSION_TYPE" \
    ROS_DOMAIN_ID="$DOMAIN" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    ${OPENAI_API_KEY:+OPENAI_API_KEY="$OPENAI_API_KEY"} ${VOICE_MIC_DEVICE:+VOICE_MIC_DEVICE="$VOICE_MIC_DEVICE"} \
    SIM_FAULTS="$SIM_FAULTS" ${SIM_FAULT_SEED:+SIM_FAULT_SEED="$SIM_FAULT_SEED"} ${SIM_PICK_ASSIST:+SIM_PICK_ASSIST="$SIM_PICK_ASSIST"} ${SIM_CV:+SIM_CV="$SIM_CV"} \
    ROBOT_CONFIG="$ROOT/ws/src/mujoco_sim/config/robot_sim.yaml" \
    ROOT="$ROOT" bash --noprofile --norc -c '
      source /opt/ros/jazzy/setup.bash && source "$HOME/cobot2_ws/install/setup.bash" && source "$ROOT/ws/install/setup.bash" || exit 1
      exec "$@"' _ "$@"
}

ok() { echo "  [됨]   $*"; }
bad() { echo "  [안됨] $*"; FAIL=1; }
doctor() {
  FAIL=0
  for p in mujoco_sim cobot2_bringup packing_planner packing_interfaces pack_control_sim robot_control perception db_server integration_mock manual_control voice_processing ui system_check; do
    [ -d "$ROOT/ws/install/$p" ] || bad "빌드 안 됨: $p → bash yolo_phase2_muzoko.sh build"
  done
  for p in mujoco_sim packing_planner perception cobot2_bringup robot_control; do
    d="$(find "$ROOT/ws/install/$p/lib" -type d -path "*site-packages/$p" 2>/dev/null | head -1)"
    [ -n "$d" ] && ! diff -rq -x __pycache__ "$ROOT/ws/src/$p/$p" "$d" >/dev/null 2>&1 && bad "빌드가 예전 코드임: $p → build"
  done
  for f in mujoco_sim/config/robot_sim.yaml robot_control/config/robot.yaml packing_planner/config/planner.yaml; do   # 설정도 (2026-12-02)
    p="${f%%/*}"; i="$ROOT/ws/install/$p/share/$p/config/${f##*/}"
    [ -f "$i" ] && ! diff -q "$ROOT/ws/src/$f" "$i" >/dev/null 2>&1 && bad "빌드가 예전 설정임: $f → build"
  done
  [ -f "$HOME/cobot2_ws/install/setup.bash" ] && ok "두산 메시지 (~/cobot2_ws)" || bad "~/cobot2_ws/install 없음 (dsr_msgs2 필요)"
  [ -x "$SPY" ] && "$SPY" -c "import mujoco, yaml" 2>/dev/null && ok "MuJoCo ($SPY)" || bad "MuJoCo 파이썬 없음 → setup"
  [ -x "$YPY" ] && "$YPY" -c "import ultralytics" 2>/dev/null && ok "YOLO 가상환경" || bad "~/.venvs/yolo 없음 → setup"
  [ -x "$VPY" ] && "$VPY" -c "import torch, shapely" 2>/dev/null && ok "강화학습 파이썬" || bad "$VPY 없음 → setup"
  [ -f "$MODEL" ] && ok "YOLO v11 $MODEL" || bad "YOLO 모델 없음: $MODEL"
  [ -f "$PPO" ] && ok "PPO 모델 $PPO" || bad "PPO 모델 없음: $PPO"
  /usr/bin/python3 -c "import fastapi, uvicorn" 2>/dev/null && ok "웹 화면" || bad "fastapi · uvicorn 없음 → setup"
  ss -ltn 2>/dev/null | grep -qE "[:.]$PORT " && bad "포트 $PORT 사용 중 → PORT=8001" || ok "포트 $PORT"
  [ "$VIEW" = true ] && [ -z "$DISPLAY$WAYLAND_DISPLAY" ] && bad "화면 없음 → VIEW=false"
  [ "$VOICE" = on ] && { "$VPY" -c "import openai, langchain_openai, sounddevice, scipy" 2>/dev/null && ok "음성 패키지" || bad "음성 패키지 없음 → setup"; }
  [ "$FAIL" = 0 ] && echo "→ 시작할 수 있습니다." || echo "→ [안됨] 을 먼저 해결하세요."
  return $FAIL
}

start() {
  # 직접 켜면(터미널) 서버 로그도 파일로 남김 (2026-12-02: 실패 원인을 나중에 보려고). auto 는 auto_server.log 로 따로 남김
  if [ -t 1 ] && [ -z "$SERVER_LOGGED" ]; then
    export SERVER_LOGGED=1; mkdir -p "$ROOT/demo/runs"
    local L="$ROOT/demo/runs/server_$(date +%m%d_%H%M%S).log"
    echo "서버 로그: $L"
    start "$@" 2>&1 | tee "$L"
    return
  fi
  doctor || exit 1
  if [ "$VOICE" = on ] && [ -z "$OPENAI_API_KEY" ]; then
    read -rsp "OpenAI 키를 붙여 넣고 Enter (화면에 안 보임, 저장 안 함): " OPENAI_API_KEY; echo
    [ -n "$OPENAI_API_KEY" ] && export OPENAI_API_KEY || { VOICE=off; echo "음성 끔"; }
  fi
  echo "가상 시뮬레이션입니다. 실제 로봇은 움직이지 않습니다. 화면: $URL   끝내기: Ctrl+C"
  local args=(ppo_checkpoint:="$PPO" ppo_grid_mm:=5 ppo_execute:=true planner_python:="$VPY")
  export SIM_CV="$CV"                     # 시뮬 서버가 실제 인식 방식을 기록에 알림 (/sim/state settings)
  export PPO_LYING="${PPO_LYING:-on}"     # 2026-12-02 A: 눕힌 배치도 PPO 후보 (제어가 상자 안 · 멈춤턱에서 밀어 눕힘). 끄기: PPO_LYING=off
  [ "$1" = rl ] && export SIM_PICK_ASSIST="${SIM_PICK_ASSIST:-on}" || export SIM_PICK_ASSIST="${SIM_PICK_ASSIST:-off}"   # 집기 도움: 학습(rl)만 기본 켬, 평가(rl-best) · sim 은 끔
  echo "집기 도움(SIM_PICK_ASSIST): $SIM_PICK_ASSIST"
  case "$1" in rl) args+=(ppo_learn_dir:="$ROOT/demo/runs/episodes");; rl-best) args+=(ppo_learn_dir:="$ROOT/demo/runs/episodes" ppo_greedy:=true);; esac
  [ "$CV" = truth ] && { args+=(detector_factory:=mujoco_sim.truth_detector:make); echo "인식: 시뮬 정답 (YOLO 안 씀)"; } || echo "인식: YOLO v11 ($MODEL)"
  [ "$BOX" = auto ] && args+=(box_view_pose:=auto)
  local confirm=popup wait=8; [ "$1" != sim ] && { confirm=ui; wait=0; }
  run_clean ros2 launch cobot2_bringup system.launch.py mode:=sim robot:=mujoco camera:=off perception:=real perception_observe:=true db:="$DB" \
    control:=robot repo_root:="$ROOT" model_path:="$MODEL" yolo_python:="$YPY" robot_config:="$ROOT/ws/src/mujoco_sim/config/robot_sim.yaml" \
    sim_python:="$SPY" sim_speed:="$SPEED" sim_view:="$VIEW" sim_grasp:="$GRASP" sim_items:="$ITEMS" sim_seed:="$SEED" confirm_wait:="$wait" \
    "${args[@]}" voice:="$VOICE" voice_python:="$VPY" voice_auto_listen:=false announce:="${ANNOUNCE:-console}" ui:=on check:=off gate:=false confirm:="$confirm" port:="$PORT"
}

last_entropy() {   # 지금 점수 규칙의 마지막 갱신 엔트로피 (갱신 후 값). 갱신 기록이 없으면 none
  /usr/bin/python3 - "$ROOT/demo/runs/update_log.jsonl" <<'PY'
import json, os, sys
f = sys.argv[1]
rows = [json.loads(x) for x in open(f) if x.strip()] if os.path.isfile(f) else []
rows = [r for r in rows if "policy_fail_rate" in r and r.get("entropy")]
print(round(rows[-1]["entropy"][1], 3) if rows else "none")
PY
}

success_rate() {   # 지금 점수 규칙으로 배운 최근 N 에포크 중 실패 없이 끝난 비율 (0 ~ 100). 에포크가 N 개보다 적으면 -1
  /usr/bin/python3 - "$ROOT/demo/runs/loop_log.jsonl" "${1:-40}" <<'PY'
import json, os, sys
f, n = sys.argv[1], int(sys.argv[2])
rows = [json.loads(x) for x in open(f) if x.strip()] if os.path.isfile(f) else []
v = max((r.get("score_version") or "" for r in rows), default="")
rows = [r for r in rows if r.get("learned") and r.get("score_version") == v][-n:]
print(-1 if len(rows) < n else round(100 * sum(min(r.get("points") or [-1]) >= 0 for r in rows) / n))
PY
}

learned() {   # 지금까지 배운 에포크 수
  /usr/bin/python3 - "$ROOT/demo/runs/loop_log.jsonl" <<'PY'
import json, os, sys
f = sys.argv[1]
print(sum(bool(json.loads(x).get("learned")) for x in open(f) if x.strip()) if os.path.isfile(f) else 0)
PY
}

[ -d "$HOME/cobot2_rl/ws/src/packing_planner_2" ] && _OUT_DEF="$HOME/cobot2_rl/ws/src/packing_planner_2/results/mujoco_rl_v5" || _OUT_DEF="$ROOT/results/mujoco_rl_v5"   # develop_rl 이 없는 컴퓨터는 이 폴더 안 (2026-12-03)
LOCAL_OUT="${LOCAL_OUT:-$_OUT_DEF}"   # develop_RL 쪽 로컬 폴더 (점수 규칙 v4 부터 새 폴더, v3 까지는 results/mujoco_rl)
save_local() {   # 학습 기록 · 모델 · 보고서를 로컬 폴더에도 복사 (바뀐 것만)
  local D="$ROOT/demo/runs"; mkdir -p "$LOCAL_OUT" || return
  for f in loop_log.jsonl update_log.jsonl auto_loop.log; do [ -f "$D/$f" ] && cp -u "$D/$f" "$LOCAL_OUT/"; done
  [ -f "$PPO" ] && cp -u "$PPO" "$LOCAL_OUT/ppo_latest.pt"
  [ -d "$D/report" ] && cp -ru "$D/report/." "$LOCAL_OUT/"
  date '+%F %T' > "$LOCAL_OUT/saved_at.txt"
}

stop_server() {
  [ -n "$SRV" ] || return
  kill -INT -- "-$SRV" 2>/dev/null; for _ in $(seq 10); do kill -0 -- "-$SRV" 2>/dev/null || break; sleep 1; done
  kill -KILL -- "-$SRV" 2>/dev/null; SRV=""; sleep 2
}

stop_loop() {
  [ -n "$LP" ] || return
  kill -INT -- "-$LP" 2>/dev/null; sleep 3; kill -KILL -- "-$LP" 2>/dev/null; wait "$LP" 2>/dev/null; LP=""
}

auto_eval() {   # 평가: 배우지 않고(rl-best) 평가 조합 · 고정 씨앗 · 고정 고장 씨앗으로 → eval_log.jsonl
  local D="$ROOT/demo/runs" ok=""
  local ef="${EVAL_FAULTS:-$SIM_FAULTS}"                               # 평가만 고장 주입 (2026-12-03 split: 학습 off · 평가 real)
  echo "평가 $1: 평가 조합 ${EVAL_EPOCHS:-전부(조합마다 한 번)} (배우지 않음, 집기 도움 끔, 고장 주입 $ef)"
  SIM_FAULTS="$ef" SIM_PICK_ASSIST=off SIM_FAULT_SEED=12345 setsid bash "$ROOT/yolo_phase2_muzoko.sh" rl-best > "$D/auto_server.log" 2>&1 < /dev/null &
  SRV=$!
  for _ in $(seq 120); do sleep 1; grep -q "MuJoCo 가상 로봇 준비됨" "$D/auto_server.log" && { ok=1; break; }; kill -0 "$SRV" 2>/dev/null || break; done
  if [ -n "$ok" ]; then
    sleep 8
    SIM_FAULTS="$ef" SIM_PICK_ASSIST=off EVAL="$1" EPOCHS="${EVAL_EPOCHS:-0}" BATCHES=1 SEED=900 setsid bash "$ROOT/yolo_phase2_muzoko.sh" loop < /dev/null &
    LP=$!; wait "$LP"; LP=""
  else echo "평가용 시뮬이 켜지지 않음 → 평가 건너뜀"; fi
  stop_server
}

auto() {
  if [ -z "$AUTO_AWAKE" ]; then       # 도는 동안 절전으로 멈추지 않게. GNOME 의 무입력 절전은 systemd-inhibit 로 안 막혀서(12-02 밤 3번 잠듦) 둘 다
    local wrap=()
    command -v gnome-session-inhibit >/dev/null && [ -n "$DISPLAY$WAYLAND_DISPLAY" ] && wrap+=(gnome-session-inhibit --inhibit idle:suspend --reason "강화학습")
    command -v systemd-inhibit >/dev/null && wrap+=(systemd-inhibit --what=idle:sleep:handle-lid-switch --who=muzoko --why="강화학습")
    [ "$(cat /sys/class/power_supply/A*/online 2>/dev/null | head -1)" = 0 ] && echo "※ 충전기가 빠져 있습니다. 배터리면 절전 설정에 따라 멈출 수 있으니 꽂아 두세요"
    [ ${#wrap[@]} -gt 0 ] && AUTO_AWAKE=1 exec "${wrap[@]}" bash "$ROOT/yolo_phase2_muzoko.sh" auto
  fi
  export VIEW="${VIEW_AUTO:-false}" SPEED="${SPEED_AUTO:-8.0}" CV="${CV_AUTO:-yolo}" GRASP PPO MODEL PORT   # 기본 YOLO v11 검출 (2026-12-03). 시뮬 정답으로: CV_AUTO=truth
  export CVSCORE="${CVSCORE:-apply}"   # 점수에 CV 결과(바닥 칸 · 평평 · 계획과 비교) 반영 (기본). 기록만: CVSCORE=record
  local D="$ROOT/demo/runs" total="${TOTAL:-800}" ep="${EPOCHS:-10}" goal before now none=0 end=0 ready next_eval
  local every="${EVAL_EVERY:-200}" n_eval=1   # 배운 에포크 every 개마다 평가 (EVAL_EVERY=0 이면 안 함). 평가 수는 EVAL_EPOCHS (비우면 평가 조합 수)
  exec > >(tee -a "$D/auto_loop.log") 2>&1                         # auto 자신의 안내도 로그에 남김 (멈춘 이유를 나중에 알 수 있게)
  mkdir -p "$D"; doctor || exit 1
  [ "$RLDB" = off ] || run_clean /usr/bin/python3 "$ROOT/demo/test/rl_db.py" check || { echo "DB 에 연결되지 않습니다. 연결하거나 RLDB=off 로 실행하세요."; exit 1; }
  now="$(learned)"; goal=$((now + total)); local start_now="$now" ok_runs rate ent
  ok_runs="$(cat "$D/auto_faults_runs" 2>/dev/null || echo 0)"      # 성공률 기준 연속 횟수 (다시 켜도 이어짐)
  [ -f "$D/auto_goal" ] && [ "$(cat "$D/auto_goal")" -gt "$now" ] && { goal="$(cat "$D/auto_goal")"; echo "이어서 합니다"; }
  echo "$goal" > "$D/auto_goal"
  if [ -n "$UNTIL" ]; then end="$(date -d "$UNTIL" +%s)"; [ "$end" -le "$(date +%s)" ] && end="$(date -d "tomorrow $UNTIL" +%s)"; fi
  echo "지금 $now 에포크 → 목표 $goal (${ep}개마다 갱신)${UNTIL:+, $(date -d "@$end" '+%m-%d %H:%M') 에 멈춤}. 쥐기 $GRASP. 로그 $D/auto_server.log · auto_loop.log. 끝내기 Ctrl+C"
  next_eval=$(( now + every )); [ "$every" -gt 0 ] && [ "$n_eval" -gt 0 ] || next_eval=999999999   # 시작부터 every 에포크마다 (2026-12-02)
  # 고장 주입 (A5, 2026-12-02): SIM_FAULTS 를 주지 않으면 off 로 시작 → 최근 40 에포크 성공률 70% 이상이면 real 로 올림 (auto_faults 에 기억)
  # 2026-12-03 (v5): 기본 FAULTS_MODE=split → 정책 학습 구간은 고장 주입 off (TRAIN_FAULTS), 평가만 real (EVAL_FAULTS).
  #   예전 자동 올림(off → 성공률 조건 → real)은 FAULTS_MODE=auto. SIM_FAULTS 를 직접 주면 학습 · 평가 모두 그 값
  local faults_auto="" check=999999999
  if [ -n "$SIM_FAULTS_GIVEN" ]; then
    export EVAL_FAULTS="${EVAL_FAULTS:-$SIM_FAULTS}"
    echo "고장 주입: 학습 $SIM_FAULTS · 평가 $EVAL_FAULTS (직접 지정)"
  elif [ "${FAULTS_MODE:-split}" = auto ]; then
    faults_auto=1; SIM_FAULTS="$(cat "$D/auto_faults" 2>/dev/null || echo off)"; export SIM_FAULTS
    [ "$SIM_FAULTS" = off ] && check=$(( now + 40 ))
    echo "고장 주입: $SIM_FAULTS (자동: 최근 40 에포크 성공률 ${FAULTS_UP_AT:-70}% 이상이면 real)"
  else
    SIM_FAULTS="${TRAIN_FAULTS:-off}"; export SIM_FAULTS; export EVAL_FAULTS="${EVAL_FAULTS:-real}"
    echo "고장 주입: 학습 $SIM_FAULTS · 평가 $EVAL_FAULTS (FAULTS_MODE=split, 예전 자동 올림은 FAULTS_MODE=auto)"
  fi
  SRV=""; LP=""; trap 'echo; echo "멈춥니다 (같은 명령으로 이어집니다)"; stop_loop; stop_server; exit 130' INT TERM; trap 'stop_loop; stop_server; save_local' EXIT
  [ "$every" -gt 0 ] && [ "$n_eval" -gt 0 ] && [ ! -s "$D/eval_log.jsonl" ] && auto_eval "start_$now"   # 시작 모델 기준
  while now="$(learned)"; [ "$now" -lt "$goal" ]; do
    [ "$end" -gt 0 ] && [ "$(date +%s)" -ge "$end" ] && break
    setsid bash "$ROOT/yolo_phase2_muzoko.sh" rl > "$D/auto_server.log" 2>&1 < /dev/null &
    SRV=$!; ready=""; before="$now"
    for _ in $(seq 120); do sleep 1; grep -q "MuJoCo 가상 로봇 준비됨" "$D/auto_server.log" && { ready=1; break; }; kill -0 "$SRV" 2>/dev/null || break; done
    if [ -n "$ready" ]; then
      sleep 8
      local upto=$(( next_eval < goal ? next_eval : goal )); upto=$(( check < upto ? check : upto ))
      EPOCHS="$ep" BATCHES=$(( (upto - now + ep - 1) / ep )) SEED=$((100 + now * 7)) setsid bash "$ROOT/yolo_phase2_muzoko.sh" loop < /dev/null &   # 출력은 auto 의 로그로 같이 감
      LP=$!
      while kill -0 "$LP" 2>/dev/null; do
        sleep 3
        [ "$D/loop_log.jsonl" -nt "$LOCAL_OUT/saved_at.txt" ] && save_local     # 에포크가 끝날 때마다
        grep -q "process has died" "$D/auto_server.log" && { echo "노드가 꺼져 다시 켭니다"; break; }
        [ "$end" -gt 0 ] && [ "$(date +%s)" -ge "$end" ] && { echo "정한 시각($UNTIL) → 멈춥니다"; break; }
      done
      stop_loop
    else echo "시뮬이 켜지지 않음"; tail -3 "$D/auto_server.log"; fi
    stop_server; now="$(learned)"
    if [ "$now" -ge "$next_eval" ] && [ "$now" -lt "$goal" ]; then auto_eval "ep$now"; next_eval=$(( now + every )); fi
    if [ -n "$faults_auto" ] && [ "$SIM_FAULTS" = off ] && [ "$now" -ge "$check" ]; then
      rate="$(success_rate 40)"; ent="$(last_entropy)"
      if [ "$rate" -ge "${FAULTS_UP_AT:-70}" ]; then ok_runs=$(( ${ok_runs:-0} + 1 )); else ok_runs=0; fi
      echo "$ok_runs" > "$D/auto_faults_runs"
      if [ "$ok_runs" -ge 2 ] && { [ "$ent" = none ] || /usr/bin/python3 -c "import sys; sys.exit(float('$ent') < 1.0)"; }; then
        SIM_FAULTS=real; export SIM_FAULTS; echo real > "$D/auto_faults"; check=999999999
        echo "성공률 ${rate}% 두 번 연속 · 엔트로피 ${ent} → 고장 주입 real 로 올림 (다음 켤 때부터)"
        [ "$every" -gt 0 ] && auto_eval "faults_on_$now"               # 고장 주입 켠 상태의 새 기준 평가 (설정이 달라 그 전 평가와는 비교 안 함)
      else
        check=$(( now + 40 ))
        echo "고장 주입 off 유지: 최근 40 에포크 성공률 ${rate}% (연속 ${ok_runs}/2, 기준 ${FAULTS_UP_AT:-70}%) · 엔트로피 ${ent} (기준 1.0)"
        [ $(( now - start_now )) -ge "${FAULTS_NOTE_AFTER:-300}" ] && \
          echo "※ 알림: ${FAULTS_NOTE_AFTER:-300} 에포크가 지났는데 고장 주입이 꺼져 있습니다. 성공률이 낮은 이유를 확인하거나, 직접 켜려면 auto 를 멈추고 echo real > $D/auto_faults" | tee -a "$D/auto_note.txt"
      fi
    fi
    [ "$now" -gt "$before" ] && none=0 || none=$((none + 1))
    [ "$none" -ge 3 ] && { echo "3번 이어서 진행되지 않아 멈춥니다 (auto_server.log · auto_loop.log 확인)"; exit 1; }
  done
  if [ "$(learned)" -ge "$goal" ]; then
    [ "$every" -gt 0 ] && [ "$n_eval" -gt 0 ] && auto_eval "ep$(learned)_end"     # 마지막 평가
    # 2026-12-03: 평가를 off 로 돌렸으면 마지막에 real 평가를 한 번 더 (실패가 섞인 환경에서 버티는지, 200 에포크 real 평가와 비교). 끄기: FINAL_REAL=off
    if [ "$every" -gt 0 ] && [ "$n_eval" -gt 0 ] && [ "${FINAL_REAL:-on}" = on ] && [ "${EVAL_FAULTS:-$SIM_FAULTS}" != real ]; then
      EVAL_FAULTS=real auto_eval "ep$(learned)_end_real"
    fi
    rm -f "$D/auto_goal"
  fi
  save_local; echo "끝: 배운 에포크 $(learned) / 목표 $goal · 로컬 저장 $LOCAL_OUT"
  [ "$RLDB" = off ] || { run_clean /usr/bin/python3 "$ROOT/demo/test/rl_db.py" sync; run_clean /usr/bin/python3 "$ROOT/demo/test/rl_db.py" summary; }
}

case "$CMD" in
  setup) cd "$ROOT" || exit 1
    MISS=""; for p in $(cat requirements/apt.txt); do dpkg -s "$p" >/dev/null 2>&1 || MISS="$MISS $p"; done
    if [ -n "$MISS" ]; then echo "설치:$MISS"; sudo apt install -y $MISS || exit 1; else echo "apt 모두 있음"; fi
    /usr/bin/python3 -c "import fastapi, uvicorn, edge_tts, openai, langchain_openai, sounddevice, dotenv" 2>/dev/null && echo "시스템 파이썬 모두 있음" ||
      /usr/bin/python3 -m pip install --user --break-system-packages -r requirements/system.txt || exit 1
    "$YPY" -c "import ultralytics, torch, cv2" 2>/dev/null && echo "YOLO 있음" ||
      { python3 -m venv --system-site-packages "$HOME/.venvs/yolo" && "$HOME/.venvs/yolo/bin/pip" install -r requirements/yolo.txt || exit 1; }
    "$SPY" -c "import mujoco, yaml" 2>/dev/null && echo "MuJoCo 있음 ($SPY)" ||
      { python3 -m venv --system-site-packages .sim-venv && .sim-venv/bin/pip install -r requirements/sim.txt || exit 1; }
    python3 -m venv --system-site-packages .phase2-venv && .phase2-venv/bin/pip install -r demo/requirements.txt || exit 1
    echo "설치 끝 → bash yolo_phase2_muzoko.sh build" ;;
  build) cd "$ROOT/ws" && env -i HOME="$HOME" USER="$USER" LANG="${LANG:-ko_KR.UTF-8}" TERM="${TERM:-xterm}" PATH="/usr/local/bin:/usr/bin:/bin:$HOME/.local/bin" \
           bash --noprofile --norc -c 'source /opt/ros/jazzy/setup.bash && source "$HOME/cobot2_ws/install/setup.bash" && colcon build' ;;
  doctor) doctor ;;
  sim|rl|rl-best) start "$CMD" ;;
  say) run_clean "$VPY" "$ROOT/demo/test/say.py" "$@" ;;
  voice) run_clean ros2 service call /voice/order std_srvs/srv/Trigger ;;
  order) run_clean ros2 run pack_control_sim send_order --items "$@" --box "" --wait 600 --until-done ;;
  put) J="$(/usr/bin/python3 - "$@" <<'PY'
import json, sys, time
P = {"빼빼로": "P001", "오레오": "P002", "마이쮸": "P003", "다이제": "P004", "초코송이": "P005", "초코비": "P006", "초코픽": "P007"}
print(json.dumps({"items": {P.get(k, k): int(v) for k, v in (a.split(":") for a in sys.argv[1:])}, "seed": int(time.time())}))
PY
)" && run_clean ros2 topic pub --once /sim/spawn std_msgs/msg/String "data: '$J'" ;;
  loop) run_clean python3 "${LOOP_PY:-$ROOT/demo/test/yolo_final_loop.py}" ${LOOP_ARGS} --python "$VPY" --checkpoint "$PPO" --sim --epochs "${EPOCHS:-10}" --batches "${BATCHES:-1}" --sim-seed "${SEED:-100}" \
          --settings "cv=${CV},faults=${SIM_FAULTS},assist=${SIM_PICK_ASSIST:-on},gap=15" \
          $([ "$VOICE" = on ] && echo --voice) $([ "${CVSCORE:-apply}" = apply ] && echo --cv-apply) ${COMBOS:+--combos "$COMBOS"} ${EVAL:+--eval "$EVAL"} \
          --products "${PRODUCTS:-all}" --min-items "${MIN_ITEMS:-2}" --max-items "${MAX_ITEMS:-5}" --max-each "${MAX_EACH:-1}" $([ "$PARTIAL" = off ] && echo --no-partial) $([ "$RLDB" = off ] && echo --no-db) ;;
  auto) auto ;;
  status) /usr/bin/python3 "$ROOT/demo/test/status.py" "$@" ;;
  save) save_local; run_clean /usr/bin/python3 "$ROOT/demo/test/rl_db.py" export --output "$LOCAL_OUT/db_export"; ls -la "$LOCAL_OUT" ;;
  db) run_clean python3 "$ROOT/demo/test/rl_db.py" "${@:-summary}" ;;
  train) cd "$ROOT/ws/src/packing_planner" && PYTHONPATH="$PWD" "$VPY" -m packing_planner.phase2_cli --train-only --output "$ROOT/demo/runs/training_new" \
           --updates "${EPOCHS:-500}" --batch "${BATCH:-32}" --train-orders "$ROOT/demo/orders_train.jsonl" ;;
  *) usage ;;
esac
