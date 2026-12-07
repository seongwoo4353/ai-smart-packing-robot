#!/usr/bin/env bash
# Phase 2 (PPO) 시연: 두산 손목 카메라 + YOLO → PPO 적재 계획 → 3D 팝업 · 웹 UI → 제어.  사용법: bash yolo_test_modification.sh help
# 이 폴더의 빌드만 쓴다. 다른 작업 공간을 source 한 터미널에서 실행해도 섞이지 않게 환경을 새로 만든다.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROBOT_IP="${ROBOT_IP:-192.168.1.100}"
PORT="${PORT:-8000}"
DOMAIN="${ROS_DOMAIN_ID_TEST:-48}"
MODEL="${MODEL:-$ROOT/models/best.pt}"
GRID="${GRID:-5}"
PPO="${PPO:-$ROOT/demo/runs/training/ppo_${GRID}mm.pt}"
VPY="$ROOT/.phase2-venv/bin/python"
YPY="$HOME/.venvs/yolo/bin/python"
VOICE="${VOICE:-off}"
ALGO="${ALGO:-ppo}"          # ppo = 강화학습 / exact = 기존 알고리즘
BOX_POSE="${BOX_POSE:-}"    # 상자 위 촬영 자세. auto = 상자 좌표로 자동 계산, "x,y,z,a,b,c" = 직접. 비면 상자 보기 끔
URL="http://127.0.0.1:$PORT"
CMD="${1:-help}"; [ $# -gt 0 ] && shift

usage() {
  cat <<EOF
bash yolo_test_modification.sh setup     필요한 패키지 한 번에 설치 (UI · 음성 · CV · YOLO · 강화학습 · DB 파일)
bash yolo_test_modification.sh build     빌드 (처음 한 번, 코드를 고친 뒤)
bash yolo_test_modification.sh train     강화학습 (실제 과자 크기, 로봇 안 움직임). 에포크 기본 500 · 배치 32 (여러 시간), 줄이기: EPOCHS=100
bash yolo_test_modification.sh doctor    준비 점검 (로봇은 안 움직임)
bash yolo_test_modification.sh ui        화면만 켜 보기 (로봇 · 카메라 연결 안 함)
bash yolo_test_modification.sh preview   카메라 + YOLO + PPO 미리보기 (관찰 자세로 움직임, 물건은 안 집음)
bash yolo_test_modification.sh dry       확인 [네] → 제어 점검까지 (관찰 자세로 움직임, 물건은 안 집음)
bash yolo_test_modification.sh live      실제 적재: 물건 하나씩 → CV 로 확인 → 안 담기면 인식 · 강화학습부터 다시
bash yolo_test_modification.sh yolo      다른 터미널 (preview 켜 둔 채): YOLO 검출 데이터 받기 → 그 데이터로 강화학습 → 적재 계획 비교
bash yolo_test_modification.sh yolo-plan 저장한 YOLO 검출 데이터로 계획만 다시 (로봇 없이)
bash yolo_test_modification.sh control   저장한 YOLO 검출 → 강화학습 계획 → 제어 검사 · 모의 실행 (로봇 안 움직임)
bash yolo_test_modification.sh rl        실제 로봇 강화학습용으로 켜기 (로봇이 집음, 정책이 자리를 뽑음)
bash yolo_test_modification.sh rl-best   비교용: 뽑지 않고 가장 좋은 자리로 (배우지 않음). 터미널 2: EVAL=before (갱신 뒤엔 after) ... loop
bash yolo_test_modification.sh loop      다른 터미널 (rl 켜 둔 채): 실제 로봇 강화학습 10 에포크, 반복. EPOCHS=
bash yolo_test_modification.sh view      상자 위 촬영 자세 자동 계산 값 보기 (로봇 연결 안 함)
bash yolo_test_modification.sh order                    다른 터미널: 보이는 물건 전부 주문
bash yolo_test_modification.sh order 오레오:1 마이쮸:1   다른 터미널: 골라서 주문
선택: CV=apply (상자 사진 점수 반영, 기본은 기록만) / STUCK=auto (걸림을 힘 센서로) / COMBOS="오레오:1 / 마이쮸:2" / BOX_POSE=auto (상자 위 자동 촬영) / VOICE=on (마이크) / ALGO=exact (기존 알고리즘) / PORT=8001 / ROBOT_IP / MODEL=/경로/best.pt / GRID=10
EOF
}

run_clean() {
  env -i HOME="$HOME" USER="$USER" LANG="${LANG:-ko_KR.UTF-8}" TERM="${TERM:-xterm}" SHELL=/bin/bash \
    PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:$HOME/.local/bin" \
    DISPLAY="$DISPLAY" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" XAUTHORITY="$XAUTHORITY" \
    XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" DBUS_SESSION_BUS_ADDRESS="$DBUS_SESSION_BUS_ADDRESS" \
    XDG_SESSION_TYPE="$XDG_SESSION_TYPE" ROS_DOMAIN_ID="$DOMAIN" \
    ${RMW_IMPLEMENTATION:+RMW_IMPLEMENTATION="$RMW_IMPLEMENTATION"} ${CYCLONEDDS_URI:+CYCLONEDDS_URI="$CYCLONEDDS_URI"} \
    ${OPENAI_API_KEY:+OPENAI_API_KEY="$OPENAI_API_KEY"} ${VOICE_MIC_DEVICE:+VOICE_MIC_DEVICE="$VOICE_MIC_DEVICE"} \
    ROOT="$ROOT" bash --noprofile --norc -c '
      source /opt/ros/jazzy/setup.bash && source "$HOME/cobot2_ws/install/setup.bash" && source "$ROOT/ws/install/setup.bash" || exit 1
      exec "$@"' _ "$@"
}

ok()   { echo "  [됨]   $*"; }
bad()  { echo "  [안됨] $*"; FAIL=1; }
warn() { echo "  [주의] $*"; }
port_busy() { ss -ltn 2>/dev/null | grep -qE "[:.]$PORT "; }

ui_checks() {
  python3 -c "import fastapi, uvicorn" 2>/dev/null && ok "fastapi · uvicorn" || bad "pip install --user --break-system-packages fastapi uvicorn"
  [ -f "$ROOT/ws/install/ui/share/ui/static/index.html" ] && ok "UI 화면 파일" || bad "UI 빌드 안 됨 → cd $ROOT/ws && colcon build"
  port_busy && bad "포트 $PORT 를 다른 프로그램이 쓰는 중 → 끄거나 PORT=8001 을 앞에 붙이기" || ok "포트 $PORT"
}

doctor() {
  FAIL=0
  echo "== 빌드 · 강화학습"
  for p in cobot2_bringup packing_planner packing_interfaces pack_control_sim robot_control perception db_server manual_control voice_processing ui system_check; do
    [ -d "$ROOT/ws/install/$p" ] || bad "빌드 안 됨: $p → cd $ROOT/ws && colcon build"
  done
  for p in packing_planner perception ui cobot2_bringup pack_control_sim robot_control; do
    d="$(find "$ROOT/ws/install/$p/lib" -type d -path "*site-packages/$p" 2>/dev/null | head -1)"
    [ -n "$d" ] && ! diff -rq -x __pycache__ -x static "$ROOT/ws/src/$p/$p" "$d" >/dev/null 2>&1 && bad "빌드가 예전 코드임: $p → bash yolo_test_modification.sh build"
  done
  diff -q "$ROOT/ws/src/packing_planner/config/planner.yaml" "$ROOT/ws/install/packing_planner/share/packing_planner/config/planner.yaml" >/dev/null 2>&1 || bad "빌드가 예전 설정임 → bash yolo_test_modification.sh build"
  diff -q "$ROOT/ws/src/cobot2_bringup/launch/system.launch.py" "$ROOT/ws/install/cobot2_bringup/share/cobot2_bringup/launch/system.launch.py" >/dev/null 2>&1 || bad "빌드가 예전 launch 임 → bash yolo_test_modification.sh build"
  [ -f "$HOME/cobot2_ws/install/setup.bash" ] && ok "두산 패키지" || bad "~/cobot2_ws/install 없음"
  [ -f "$PPO" ] && ok "PPO 모델 $PPO" || bad "PPO 모델 없음 → bash yolo_test_modification.sh train"
  [ -x "$VPY" ] && "$VPY" -c "import torch, shapely" 2>/dev/null && ok "PPO 파이썬 (torch · shapely)" || bad "$VPY 또는 torch · shapely 없음"
  [ -f "$ROOT/db/.env" ] && ok "DB 접속 파일" || warn "DB 접속 파일 없음 → 시드 값 사용"
  R="$(pgrep -af 'system.launch.py|ros2_control_node|/pack_server|pack_sim_server' | grep -v yolo_final)"
  [ -n "$R" ] && { bad "다른 로봇 실행이 떠 있음 (그 터미널에서 Ctrl+C):"; echo "$R" | cut -c1-110 | sed 's/^/           /'; } || ok "다른 로봇 실행 없음"
  echo "== 화면 (UI)"; ui_checks
  python3 -c "import tkinter, matplotlib" 2>/dev/null && ok "3D 팝업 (tkinter · matplotlib)" || bad "python3-tk · python3-matplotlib 설치"
  [ -n "$DISPLAY$WAYLAND_DISPLAY" ] && ok "모니터 화면" || bad "화면(DISPLAY) 없음 → 노트북 터미널에서 실행"
  echo "== 로봇 · 카메라 · YOLO"
  ping -c1 -W1 "$ROBOT_IP" >/dev/null 2>&1 && ok "로봇 $ROBOT_IP 응답" || bad "로봇 $ROBOT_IP 응답 없음"
  timeout 2 bash -c "</dev/tcp/$ROBOT_IP/12345" 2>/dev/null && ok "두산 포트 12345" || bad "두산 포트 12345 안 열림"
  lsusb 2>/dev/null | grep -q "8086:0b" && ok "RealSense (USB)" || bad "RealSense 가 USB 에 안 보임"
  [ -f "$MODEL" ] && ok "YOLO 모델 $MODEL" || bad "YOLO 모델 없음: $MODEL"
  [ -x "$YPY" ] && "$YPY" -c "import ultralytics" 2>/dev/null && ok "YOLO 가상환경" || bad "~/.venvs/yolo 또는 ultralytics 없음"
  if [ "$VOICE" = on ]; then
    echo "== 음성"
    "$VPY" -c "import openai, langchain_openai, sounddevice, scipy" 2>/dev/null && ok "음성 패키지" || bad "음성 패키지 없음 → bash yolo_test_modification.sh setup"
    "$VPY" -c "import sounddevice as s; s.query_devices(kind='input')" 2>/dev/null && ok "마이크" || bad "마이크가 없음"
    [ -n "$OPENAI_API_KEY" ] && ok "OpenAI 키" || warn "OpenAI 키 없음 → 시작할 때 물어봄"
  fi
  echo "  [사람] 펜던트: 서보 켜짐 · 자동(원격) · TCP GripperDA_v1 · Tool Weight, 비상정지 옆에 사람"
  echo; [ "$FAIL" = 0 ] && echo "→ 시작할 수 있습니다." || echo "→ [안됨] 을 먼저 해결하세요."
  return $FAIL
}

# 화면이 실제로 응답할 때까지 보고 브라우저를 연다. 안 뜨면 이유를 크게 알린다.
watch_ui() {
  for _ in $(seq 60); do
    sleep 1
    if curl -fs -o /dev/null --max-time 2 "$URL/api/state"; then
      echo; echo ">>> UI 준비됨: $URL"; echo
      xdg-open "$URL" >/dev/null 2>&1 || echo ">>> 브라우저가 안 열리면 주소창에 $URL"
      return
    fi
  done
  echo; echo "!!! UI 가 60초 안에 안 떴습니다. 로그에서 web_ui 를 찾아 보세요. 다른 터미널: bash $ROOT/yolo_test_modification.sh ui"; echo
}

start() {  # $1 = preview | dry | live
  doctor || exit 1
  ARM=false; EXEC=true
  case "$1" in preview) EXEC=false; W="물건은 집지 않습니다 (PPO 미리보기까지).";;
               dry)     W="물건은 집지 않습니다 (제어 점검까지).";;
               live|rl|rl-best) ARM=true; W="[네] 를 누르면 실제로 물건을 집습니다.";; esac
  echo; echo "!! 실제 로봇입니다. 주문하면 카메라로 보려고 관찰 자세로 움직입니다. $W"
  [ "$1" = live ] && echo "!! 팔 전체의 충돌은 검사하지 않습니다. 물건 1개부터. 안 담기면 팝업 없이 다시 움직이니 끝날 때까지 손을 넣지 마세요."
  read -rp "비상정지 옆에 사람이 있고 작업 영역이 비었으면 yes 입력: " A; [ "$A" = yes ] || { echo "중단"; exit 1; }
  if [ "$VOICE" = on ] && [ -z "$OPENAI_API_KEY" ]; then
    read -rsp "OpenAI 키를 붙여 넣고 Enter (화면에 안 보임, 저장 안 함): " OPENAI_API_KEY; echo
    [ -n "$OPENAI_API_KEY" ] && export OPENAI_API_KEY || { VOICE=off; echo "음성 끔"; }
  fi
  echo; echo "화면: $URL   주문 (다른 터미널): bash $ROOT/yolo_test_modification.sh order   끝내기: Ctrl+C"; echo
  LEARN=""; GREEDY=false; case "$1" in rl|rl-best) LEARN="$ROOT/demo/runs/episodes";; esac; [ "$1" = rl-best ] && GREEDY=true
  [ "$1" = rl ] && echo "!! 강화학습: 로봇이 매번 다른 자리를 시도합니다. 팝업에서 자리를 꼭 보고 [네], 이상하면 [아니오]."
  PPO_ARGS=(ppo_checkpoint:="$PPO" ppo_grid_mm:="$GRID" ppo_execute:=$EXEC planner_python:="$VPY" ${LEARN:+ppo_learn_dir:="$LEARN" ppo_greedy:=$GREEDY})
  if [ "$ALGO" = exact ]; then
    [ "$1" = preview ] || [ "$1" = rl ] || [ "$1" = rl-best ] && { echo "ALGO=exact 는 dry 또는 live 로"; exit 1; }
    PPO_ARGS=(); echo "계획: 기존 알고리즘 (강화학습 안 씀)"
  else echo "계획: 강화학습 ($PPO), 배치를 못 찾으면 기존 알고리즘"; fi
  watch_ui & W_PID=$!; trap 'kill $W_PID 2>/dev/null' EXIT
  run_clean ros2 launch cobot2_bringup system.launch.py mode:=real host:="$ROBOT_IP" arm:=$ARM repo_root:="$ROOT" \
    camera:=on perception:=real perception_observe:=true model_path:="$MODEL" yolo_python:="$YPY" \
    ${BOX_POSE:+box_view_pose:="$BOX_POSE"} "${PPO_ARGS[@]}" \
    voice:="$VOICE" voice_python:="$VPY" voice_auto_listen:=false announce:=auto \
    ui:=on check:=on gate:=false confirm:=popup port:="$PORT"
}

case "$CMD" in
  setup) cd "$ROOT" || exit 1
    echo "== 1. 시스템 패키지 (apt)"; MISS=""
    for p in $(cat requirements/apt.txt); do dpkg -s "$p" >/dev/null 2>&1 || MISS="$MISS $p"; done
    if [ -n "$MISS" ]; then echo "설치:$MISS"; sudo apt install -y $MISS || exit 1; else echo "모두 있음"; fi
    echo "== 2. UI · 안내 방송 · 음성 (시스템 파이썬)"
    /usr/bin/python3 -c "import fastapi, uvicorn, edge_tts, openai, langchain_openai, sounddevice, dotenv" 2>/dev/null && echo "모두 있음" ||
      /usr/bin/python3 -m pip install --user --break-system-packages -r requirements/system.txt || exit 1
    echo "== 3. YOLO 가상환경 (~/.venvs/yolo)"
    "$YPY" -c "import ultralytics, torch, cv2" 2>/dev/null && echo "있음" ||
      { python3 -m venv --system-site-packages "$HOME/.venvs/yolo" && "$HOME/.venvs/yolo/bin/pip" install -r requirements/yolo.txt || exit 1; }
    echo "== 4. 강화학습 · 음성 노드 가상환경 (.phase2-venv)"
    python3 -m venv --system-site-packages .phase2-venv && .phase2-venv/bin/pip install -r demo/requirements.txt || exit 1
    echo "== 5. DB 접속 파일"; mkdir -p db
    [ -f db/.env ] && echo "있음" || cp "$HOME/cobot2/db/.env" db/.env 2>/dev/null || echo "없음 → 시드 값 사용"
    [ -f "$HOME/cobot2_ws/install/setup.bash" ] || echo "!! 두산 패키지 ~/cobot2_ws 가 없음 (따로 빌드해야 함)"
    echo "설치 끝 → bash yolo_test_modification.sh build" ;;
  build) cd "$ROOT/ws" && env -i HOME="$HOME" USER="$USER" LANG="${LANG:-ko_KR.UTF-8}" TERM="${TERM:-xterm}" \
           PATH="/usr/local/bin:/usr/bin:/bin:$HOME/.local/bin" bash --noprofile --norc -c \
           'source /opt/ros/jazzy/setup.bash && source "$HOME/cobot2_ws/install/setup.bash" && colcon build' ;;
  train)
    D="$ROOT/demo/runs"; mkdir -p "$D"; O="$(dirname "$PPO")"
    [ -f "$PPO" ] && { cp -r "$O" "${O}_$(date +%m%d_%H%M%S)" && echo "이전 모델 보관: ${O}_..."; }
    "$VPY" - "$ROOT/ws/src/packing_planner/config" "$D" <<'PY' || exit 1
import itertools, json, random, sys
conf, out = sys.argv[1:]
P = {p["product_id"]: p for v in json.load(open(conf + "/mongo_seed.json")).values() if isinstance(v, list) for p in v if "length" in p and "product_id" in p}
W = {p["product_id"]: p.get("weight_g", 0) for p in json.load(open(conf + "/ontology_seed.json"))["products"]}
ids = [i for i in ("P001", "P002", "P003") if i in P]          # 제어가 다루는 빼빼로 · 오레오 · 마이쮸
combos = [c for n in (1, 2, 3, 4) for c in itertools.combinations_with_replacement(ids, n)]
random.Random(7).shuffle(combos)
line = lambda c: json.dumps({"items": [{"instance_id": f"{p}-{i}", "product_id": p, "shape": "box", "weight_g": W.get(p) or 0,
                             "dims_mm": [P[p]["length"], P[p]["width"], P[p]["height"]]} for i, p in enumerate(c)]})
k = len(combos) * 4 // 5
open(out + "/train.jsonl", "w").write("\n".join(map(line, combos[:k])) + "\n")
open(out + "/eval.jsonl", "w").write("\n".join(map(line, combos[k:])) + "\n")
print(f"학습 주문 {k}개 · 평가 주문 {len(combos) - k}개 (실제 과자 크기)")
PY
    cd "$ROOT/ws/src/packing_planner" && PYTHONPATH="$PWD" "$VPY" -m packing_planner.phase2_cli --output "$O" \
      --updates "${EPOCHS:-500}" --batch "${BATCH:-32}" --train-orders "$D/train.jsonl" --eval-orders "$D/eval.jsonl" &&
    echo "끝: $O (training.jsonl 학습 기록, evaluation.csv 기존 알고리즘과 비교)" ;;
  doctor) doctor ;;
  view) /usr/bin/python3 "$ROOT/demo/test/box_view_preview.py" ;;
  ui) FAIL=0; ui_checks; [ "$FAIL" = 0 ] || exit 1
      echo "화면만 켭니다 (로봇 · 카메라 없음). 끝내기: Ctrl+C"
      watch_ui & W_PID=$!; trap 'kill $W_PID 2>/dev/null' EXIT
      run_clean ros2 run ui web_ui --host 127.0.0.1 --port "$PORT" --no-gate ;;
  preview|dry|live|rl|rl-best) start "$CMD" ;;
  yolo|yolo-plan)
    D="$ROOT/demo/runs"; mkdir -p "$D"; DET="$D/yolo_detections.json"; O="$(dirname "$PPO")"
    if [ "$CMD" = yolo ]; then
      echo "!! 실제 로봇이 관찰 자세로 움직입니다. 작업대에서 손을 빼세요."
      read -rp "비상정지 옆에 사람이 있으면 yes 입력: " A; [ "$A" = yes ] || { echo "중단"; exit 1; }
      echo "== 1. YOLO 검출 데이터 받기"; run_clean python3 "$ROOT/demo/test/yolo_capture.py" --output "$DET" || exit 1
      echo; echo "== 2. 검출 데이터로 강화학습 (EPOCHS=${EPOCHS:-10})"
      "$VPY" "$ROOT/demo/test/yolo_rl_plan.py" orders --detections "$DET" --output "$D/yolo_orders.jsonl" || exit 1
      [ -f "$PPO" ] && cp -r "$O" "${O}_$(date +%m%d_%H%M%S)"
      (cd "$ROOT/ws/src/packing_planner" && PYTHONPATH="$PWD" "$VPY" -m packing_planner.phase2_cli --train-only --output "$O" \
        --updates "${EPOCHS:-10}" --batch "${BATCH:-8}" --train-orders "$D/yolo_orders.jsonl") || exit 1
      tail -n 1 "$O/training.jsonl"
    fi
    [ -f "$DET" ] || { echo "YOLO 검출 데이터 없음 → bash yolo_test_modification.sh yolo 먼저"; exit 1; }
    echo; echo "== 3. 검출 데이터로 적재 계획"
    "$VPY" "$ROOT/demo/test/yolo_rl_plan.py" plan --detections "$DET" --checkpoint "$PPO" --output "$D/yolo_plan.json"
    [ "$CMD" = yolo ] && echo "새로 배운 모델은 다음 계획부터 바로 쓰입니다" ;;
  control) DET="$ROOT/demo/runs/yolo_detections.json"
    [ -f "$DET" ] || { echo "YOLO 검출 데이터 없음 → bash yolo_test_modification.sh yolo 먼저"; exit 1; }
    run_clean "$VPY" "$ROOT/demo/test/yolo_control_check.py" --detections "$DET" --checkpoint "$PPO" ;;
  loop) echo "!! 에포크마다 실제 로봇이 움직이고 물건을 집습니다. 물건을 놓고 손을 뺀 뒤 Enter, 집기 전에는 팝업 [네] 로 확인합니다."
        read -rp "비상정지 옆에 사람이 있으면 yes 입력: " A; [ "$A" = yes ] || { echo "중단"; exit 1; }
        run_clean python3 "$ROOT/demo/test/yolo_final_loop.py" --python "$VPY" --checkpoint "$PPO" \
          --epochs "${EPOCHS:-10}" $([ "$VOICE" = on ] && echo --voice) $([ "$CV" = apply ] && echo --cv-apply) $([ "$STUCK" = auto ] && echo --stuck-auto) \
          ${COMBOS:+--combos "$COMBOS"} ${EVAL:+--eval "$EVAL"} \
          --products "${PRODUCTS:-오레오,마이쮸}" --min-items "${MIN_ITEMS:-1}" --max-items "${MAX_ITEMS:-3}" --max-each "${MAX_EACH:-1}" \
          --settings "cv=yolo,robot=real,faults=none,assist=none" $([ "$RLDB" = off ] && echo --no-db) ;;   # 2026-12-02: 시뮬 폴더와 같은 루프 (실물은 오레오 · 마이쮸 각 1개)
  order) echo "!! 주문하면 실제 로봇이 관찰 자세로 움직입니다. 작업대에서 손을 빼세요."
         read -rp "비상정지 옆에 사람이 있으면 yes 입력: " A; [ "$A" = yes ] || { echo "중단"; exit 1; }
         run_clean ros2 run pack_control_sim send_order --items "$@" --box "" --wait 1800 --until-done ;;
  *) usage ;;
esac
