#!/usr/bin/env bash
# 실제 두산 M0609 + RG2 + 손목 RealSense 로 강화학습(PPO) 적재 계획을 실행 (2026-12-03, yolo_real).
#   MuJoCo v6(yolo_phase2_muzoko) 에서 학습한 모델로 계획하고, 실제 로봇에서도 같은 루프로 이어서 학습할 수 있다.
#   흐름은 Phase 1 테스트 코드(run_test.sh)와 같다: 음성/CV 주문 → YOLO 검출 → 강화학습 계획 → 3D 팝업 [네] → 로봇 적재 → CV 확인 → 안 담기면 다시.
#   기준 컴퓨터: ASUS Zenbook 14 (AMD Ryzen 5 5625U · 12스레드 · Radeon 내장 · 15GB) → YOLO 는 CPU (물리 코어 6 스레드, 약 36 ms/장).
#   NVIDIA GPU 가 있는 컴퓨터면 bash yolo_real.sh gpu 뒤 자동으로 GPU(device 0 · 16비트). AMD 내장 그래픽은 CUDA 가 아니라 쓰지 않음.
#   사용법: bash yolo_real.sh help
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROBOT_IP="${ROBOT_IP:-192.168.1.100}"
PORT="${PORT:-8000}"
DOMAIN="${ROS_DOMAIN_ID_TEST:-48}"                   # 실제 로봇 (시뮬은 61)
MODEL="${MODEL:-$ROOT/models/best.pt}"               # YOLO v11
GRID="${GRID:-5}"
PPO="${PPO:-$ROOT/demo/runs/training/ppo_${GRID}mm.pt}"   # 계획 · 학습에 쓰는 모델 (실물 학습으로 갱신됨)
PPO_SIM="${PPO_SIM:-$ROOT/models/ppo_v6_sim.pt}"     # MuJoCo v6 에서 학습한 모델 (처음 켤 때 PPO 로 복사, 원본은 그대로)
VPY="$ROOT/.phase2-venv/bin/python"
YPY="$HOME/.venvs/yolo/bin/python"
VOICE="${VOICE:-ask}"                                # ask = 시작할 때 OpenAI 키를 물어 음성 주문을 켤지 정함 (on · off 로 고정)
CV_START="${CV_START:-on}"                           # on = 시작 창: [CV로 적재하기] · [음성으로 적재하기] 를 누르면 로봇 적재까지 진행
BOX_POSE="${BOX_POSE:-off}"                          # 상자 위 촬영 자세: off = 끔 (테스트 코드와 같음, 작업대만 보고 판단), auto = 상자 좌표로 자동 계산 [실물 확인 전], "x,y,z,a,b,c" = 실물에서 확인한 값
LOCAL_OUT="${LOCAL_OUT:-$ROOT/results/real_v6}"      # 로컬 DB 사본 (MongoDB 안 씀)
# YOLO 장치: NVIDIA GPU + CUDA torch 가 있으면 0, 아니면 cpu. CPU 면 스레드를 물리 코어 수로 (SMT 까지 쓰면 오히려 느림)
if [ -z "$YOLO_DEVICE" ]; then
  if command -v nvidia-smi >/dev/null 2>&1 && "$YPY" -c "import torch,sys; sys.exit(not torch.cuda.is_available())" 2>/dev/null; then YOLO_DEVICE=0; else YOLO_DEVICE=cpu; fi
fi
CORES="$(lscpu -p=core 2>/dev/null | grep -v '^#' | sort -u | wc -l)"; [ "${CORES:-0}" -gt 0 ] || CORES="$(nproc)"
YOLO_THREADS="${YOLO_THREADS:-$CORES}"
export YOLO_DEVICE YOLO_THREADS
URL="http://127.0.0.1:$PORT"
CMD="${1:-help}"; [ $# -gt 0 ] && shift
[ "$BOX_POSE" = off ] && BOX_POSE=""

usage() {
  cat <<EOF
준비 (처음 한 번)
  bash yolo_real.sh setup        필요한 패키지 설치 (UI · 음성 · CV · YOLO · 강화학습)
  bash yolo_real.sh gpu          NVIDIA GPU 컴퓨터만: YOLO 를 CUDA 로 (이 Zenbook 은 필요 없음, CPU 로 충분)
  bash yolo_real.sh build        빌드 (코드를 고친 뒤에도)
  bash yolo_real.sh doctor       준비 점검 (로봇은 안 움직임)

시연 · 확인 (터미널 1 에서 켜고, 터미널 2 에서 order · pack)
  bash yolo_real.sh ui           화면만 켜 보기 (로봇 · 카메라 없음)
  bash yolo_real.sh view         상자 위 촬영 자세(BOX_POSE=auto) 계산 값 보기 (로봇 연결 안 함)
  bash yolo_real.sh preview      카메라 + YOLO + 강화학습 계획 · 3D 팝업까지 (관찰 자세로 움직임, 물건은 안 집음)
  bash yolo_real.sh dry          [네] → 제어 점검까지 (물건은 안 집음)
  bash yolo_real.sh demo         실제 적재: 학습한 모델의 가장 좋은 배치로 (배우지 않음). Phase 1 테스트 코드와 같은 흐름
  bash yolo_real.sh pack         터미널 2: 카메라에 보이는 물건 전부 주문
  bash yolo_real.sh order 오레오:1 마이쮸:1     터미널 2: 골라서 주문
  bash yolo_real.sh voice        터미널 2: 마이크로 주문 한 번 (VOICE=on 으로 켰을 때. "헬로 로키"로도 됨)

실제 로봇 강화학습 (MuJoCo v6 모델에서 이어서)
  bash yolo_real.sh rl           터미널 1: 정책이 자리를 뽑아 시도 (기록을 남김)
  bash yolo_real.sh loop         터미널 2: 에포크 반복 (물건 놓고 Enter → 팝업 [네] → 적재 → 점수 → 10 에포크마다 갱신)
  bash yolo_real.sh rl-best      터미널 1: 비교용 (가장 좋은 자리, 배우지 않음) → 터미널 2: EVAL=before bash yolo_real.sh loop
  bash yolo_real.sh status       학습 기록 보기     bash yolo_real.sh save   로컬 DB 사본 저장 ($LOCAL_OUT)

선택: VOICE=on (마이크 주문, OpenAI 키 필요) / BOX_POSE=auto (상자 위 자동 촬영, 실물 확인 전) / ALGO=exact (기존 알고리즘으로 비교)
      PRODUCTS=빼빼로,오레오,마이쮸 (loop 에서 놓을 상품, all = 7종) / MIN_ITEMS=2 MAX_ITEMS=3 / EPOCHS=10 (갱신 간격)
      PPO=모델 경로 (예: ms-05 병렬 학습 결과 served.pt) / ROBOT_IP / PORT=8001 / MODEL=/경로/best.pt / YOLO_DEVICE=cpu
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
    ${YOLO_DEVICE:+YOLO_DEVICE="$YOLO_DEVICE"} ${YOLO_HALF:+YOLO_HALF="$YOLO_HALF"} ${YOLO_THREADS:+YOLO_THREADS="$YOLO_THREADS"} \
    ${PPO_LYING:+PPO_LYING="$PPO_LYING"} \
    ROOT="$ROOT" bash --noprofile --norc -c '
      source /opt/ros/jazzy/setup.bash && source "$HOME/cobot2_ws/install/setup.bash" && source "$ROOT/ws/install/setup.bash" || exit 1
      exec "$@"' _ "$@"
}

ok()   { echo "  [됨]   $*"; }
bad()  { echo "  [안됨] $*"; FAIL=1; }
warn() { echo "  [주의] $*"; }
port_busy() { ss -ltn 2>/dev/null | grep -qE "[:.]$PORT "; }
safety() { read -rp "비상정지 옆에 사람이 있고 작업 영역이 비었으면 yes 입력: " A; [ "$A" = yes ] || { echo "중단"; exit 1; }; }

pick_mic() {   # 이어폰(USB · 블루투스) 마이크가 있으면 기본 마이크로 (테스트 코드 run_test.sh 와 같음). MIC=pactl 소스 이름 으로 직접
  [ "$VOICE" != off ] || return 0
  local m="${MIC:-$(pactl list short sources 2>/dev/null | awk '{print $2}' | grep -E '^(bluez_input|alsa_input\.usb)' | grep -vi realsense | head -1)}"
  [ -n "$m" ] && { pactl set-default-source "$m" && pactl set-source-mute "$m" 0; }
}

mic_level() {   # 기본 마이크 2초 크기 (저장 안 함): 0 이면 무음
  timeout 15 /usr/bin/python3 - 2>/dev/null <<'PY'
import sounddevice as sd
a = sd.rec(32000, samplerate=16000, channels=1, dtype="int16"); sd.wait()
print(int(abs(a[8000:, 0].astype(int)).max()))
PY
}

init_model() {   # 처음 켤 때 MuJoCo v6 모델을 계획 · 학습용 자리로 복사 (이미 있으면 실물로 이어 배운 모델을 그대로 씀)
  mkdir -p "$(dirname "$PPO")" "$ROOT/demo/runs/episodes"
  if [ ! -f "$PPO" ] && [ -f "$PPO_SIM" ]; then cp "$PPO_SIM" "$PPO"; echo "MuJoCo v6 모델로 시작: $PPO_SIM → $PPO"; fi
}

ui_checks() {
  python3 -c "import fastapi, uvicorn" 2>/dev/null && ok "fastapi · uvicorn" || bad "웹 UI 패키지 없음 → bash yolo_real.sh setup"
  [ -f "$ROOT/ws/install/ui/share/ui/static/index.html" ] && ok "UI 화면 파일" || bad "UI 빌드 안 됨 → bash yolo_real.sh build"
  port_busy && bad "포트 $PORT 를 다른 프로그램이 쓰는 중 → 끄거나 PORT=8001" || ok "포트 $PORT"
}

doctor() {
  FAIL=0; init_model
  echo "== 빌드 · 강화학습"
  for p in cobot2_bringup packing_planner packing_interfaces pack_control_sim robot_control perception db_server manual_control voice_processing ui system_check; do
    [ -d "$ROOT/ws/install/$p" ] || bad "빌드 안 됨: $p → bash yolo_real.sh build"
  done
  for p in packing_planner perception ui cobot2_bringup pack_control_sim robot_control voice_processing; do
    d="$(find "$ROOT/ws/install/$p/lib" -type d -path "*site-packages/$p" 2>/dev/null | head -1)"
    [ -n "$d" ] && ! diff -rq -x __pycache__ -x static "$ROOT/ws/src/$p/$p" "$d" >/dev/null 2>&1 && bad "빌드가 예전 코드임: $p → bash yolo_real.sh build"
  done
  for f in packing_planner/config/planner.yaml robot_control/config/robot.yaml cobot2_bringup/launch/system.launch.py; do
    p="${f%%/*}"; i="$ROOT/ws/install/$p/share/$p/${f#*/}"
    [ -f "$i" ] && ! diff -q "$ROOT/ws/src/$f" "$i" >/dev/null 2>&1 && bad "빌드가 예전 설정임: $f → bash yolo_real.sh build"
  done
  [ -f "$HOME/cobot2_ws/install/setup.bash" ] && ok "두산 패키지 (~/cobot2_ws)" || bad "~/cobot2_ws/install 없음 (dsr_msgs2 · 두산 드라이버)"
  if [ -f "$PPO" ]; then
    ok "강화학습 모델 $PPO ($("$VPY" -c "import torch,sys; d=torch.load(sys.argv[1],map_location='cpu',weights_only=True); print(d.get('reward'), '· 갱신', d.get('score_updates'))" "$PPO" 2>/dev/null))"
  else bad "강화학습 모델 없음 → $PPO_SIM 에 MuJoCo v6 모델(ppo_5mm.pt)을 넣기"; fi
  [ -x "$VPY" ] && "$VPY" -c "import torch, shapely" 2>/dev/null && ok "강화학습 파이썬 (torch · shapely)" || bad "$VPY 없음 → bash yolo_real.sh setup"
  [ -f "$ROOT/db/.env" ] && ok "DB 접속 파일 (팀 MongoDB: 상품 · 상자 크기)" || warn "DB 접속 파일 없음 → 시드 값 사용 (mkdir -p $ROOT/db && cp ~/cobot2/db/.env $ROOT/db/)"
  R="$(pgrep -af 'system.launch.py|ros2_control_node|/pack_server|pack_sim_server|m0609_rg2' | grep -v yolo_real.sh)"
  [ -n "$R" ] && { bad "다른 로봇 · 시뮬 실행이 떠 있음 (그 터미널에서 Ctrl+C):"; echo "$R" | cut -c1-110 | sed 's/^/           /'; } || ok "다른 로봇 실행 없음"
  echo "== 화면 (UI) · 팝업"; ui_checks
  python3 -c "import tkinter, matplotlib" 2>/dev/null && ok "3D 팝업 (tkinter · matplotlib)" || bad "sudo apt install -y python3-tk python3-matplotlib"
  [ -n "$DISPLAY$WAYLAND_DISPLAY" ] && ok "모니터 화면" || bad "화면(DISPLAY) 없음 → 노트북 터미널에서 실행"
  python3 -c "import edge_tts" 2>/dev/null && command -v ffplay >/dev/null && ok "안내 방송 (edge-tts · ffplay) · 스피커 $(pactl get-default-sink 2>/dev/null) ($(pactl get-sink-volume @DEFAULT_SINK@ 2>/dev/null | grep -o '[0-9]*%' | head -1))" || warn "안내 방송 패키지 없음 → 소리 없이 진행 (setup)"
  [ "$(pactl get-sink-mute @DEFAULT_SINK@ 2>/dev/null | grep -cE 'yes|예')" = 1 ] && warn "스피커가 음소거됨"
  echo "== 로봇 · 카메라 · YOLO"
  ping -c1 -W1 "$ROBOT_IP" >/dev/null 2>&1 && ok "로봇 $ROBOT_IP 응답" || bad "로봇 $ROBOT_IP 응답 없음 (랜선 · PC 주소 192.168.1.x)"
  timeout 2 bash -c "</dev/tcp/$ROBOT_IP/12345" 2>/dev/null && ok "두산 포트 12345" || bad "두산 포트 12345 안 열림"
  timeout 2 bash -c "</dev/tcp/192.168.1.1/502" 2>/dev/null && ok "RG2 그리퍼 (192.168.1.1:502)" || warn "RG2 그리퍼 Modbus 응답 없음 (컴퓨트박스 · 랜선)"
  [ -d /opt/ros/jazzy/share/realsense2_camera ] && ok "realsense2_camera" || bad "sudo apt install -y ros-jazzy-realsense2-camera"
  lsusb 2>/dev/null | grep -q "8086:0b" && ok "손목 RealSense (USB)" || bad "RealSense 가 USB 에 안 보임 → 카메라 USB 선을 이 노트북에 (USB 3 포트)"
  for d in /sys/bus/usb/devices/*; do
    [ "$(cat "$d/idVendor" 2>/dev/null)" = 8086 ] && grep -qi realsense "$d/product" 2>/dev/null && [ "$(cat "$d/speed")" -lt 5000 ] &&
      warn "카메라가 USB 2 속도($(cat "$d/speed")Mbps) → USB 3 포트 · 선으로"
  done
  [ -f "$MODEL" ] && ok "YOLO 모델 $MODEL" || bad "YOLO 모델 없음: $MODEL"
  [ -x "$YPY" ] && "$YPY" -c "import ultralytics" 2>/dev/null && ok "YOLO 가상환경" || bad "~/.venvs/yolo 또는 ultralytics 없음 → setup"
  if [ "$YOLO_DEVICE" = cpu ]; then
    ok "YOLO CPU 모드: $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | xargs) · 스레드 $YOLO_THREADS (메모리 $(free -g | awk '/^Mem|^메모리/{print $2}')GB)"
    command -v nvidia-smi >/dev/null 2>&1 && warn "NVIDIA GPU 가 있는데 CPU 로 돕니다 → bash yolo_real.sh gpu (그대로 CPU 면 무시)"
  else
    g="$("$YPY" -c "import torch; print(torch.cuda.get_device_name(0))" 2>/dev/null)"; ok "YOLO GPU ($g, device $YOLO_DEVICE)"
  fi
  /usr/bin/python3 - "$ROOT/ws/src/robot_control/config/robot.yaml" <<'PY' 2>/dev/null | while read -r l; do ok "$l"; done
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
on = lambda v: "켬" if v else "끔"
t = d.get("tipping") or {}
print(f"추가 동작: 키 큰 물건 벽 넘기 {on(d['approach'].get('carry_over'))} · 다른 변 다시 집기 {on(d['pack'].get('grasp_retry_other_side'))} · "
      f"넘어뜨리기 {on(t.get('enabled'))}({'상자 안 → 작업대 제자리 밀기' if t.get('mode') == 'push' else t.get('mode')}) · 취소 뒤 자동 home {on(d['pack'].get('home_after_cancel'))} · 누운 물건 집기 켬")
print(f"상품 {len(d['items'])}종 ({', '.join(d['items'])}) · 손가락 깊이 {d['gripper'].get('grasp_depth_max_mm')} mm · 크기로 다시 판정 {on((d.get('camera_scan') or {}).get('refit_by_size'))}")
PY
  grep -q "def yolo_kwargs" "$ROOT/ws/src/robot_control/robot_control/scan_runner.py" 2>/dev/null && ok "YOLO 장치 코드 (CPU 스레드 · GPU 선택)" || bad "YOLO 장치 패치 없음 → make_yolo_real.sh 로 폴더를 다시 (FORCE=1)"
  if [ "$VOICE" != off ]; then
    echo "== 음성"
    vb=bad; [ "$VOICE" = on ] || vb=warn             # ask 면 음성이 안 돼도 CV 로 진행할 수 있어 주의만
    "$VPY" -c "import openai, langchain_openai, sounddevice, scipy" 2>/dev/null && ok "음성 패키지" || $vb "음성 패키지 없음 → setup"
    pick_mic
    SRC="$(pactl get-default-source 2>/dev/null)"; case "$SRC" in ""|*.monitor) $vb "마이크 없음";; *) ok "마이크: $SRC ($(pactl get-source-volume @DEFAULT_SOURCE@ 2>/dev/null | grep -o '[0-9]*%' | head -1))";; esac
    [ "$(pactl get-source-mute @DEFAULT_SOURCE@ 2>/dev/null | grep -cE 'yes|예')" = 1 ] && $vb "마이크가 음소거됨"
    LV="$(mic_level)"; case "$LV" in "") $vb "마이크 녹음 실패";; 0) $vb "마이크가 무음(0) → 다른 마이크로 (MIC=소스이름, pactl list short sources)";; *) ok "마이크 소리 들어옴 (최대 $LV)";; esac
    [ -n "$OPENAI_API_KEY" ] && ok "OpenAI 키" || warn "OpenAI 키 없음 → 시작할 때 물어봄"
  fi
  echo "  [사람] 펜던트: 서보 켜짐 · 자동(원격) · TCP GripperDA_v1 · 공구 무게 Tool Weight, 비상정지 옆에 사람"
  echo; [ "$FAIL" = 0 ] && echo "→ 시작할 수 있습니다." || echo "→ [안됨] 을 먼저 해결하세요."
  return $FAIL
}

watch_ui() {   # 화면이 응답하면 브라우저를 연다
  for _ in $(seq 60); do
    sleep 1
    if curl -fs -o /dev/null --max-time 2 "$URL/api/state"; then
      echo; echo ">>> UI 준비됨: $URL"; echo; xdg-open "$URL" >/dev/null 2>&1 || echo ">>> 브라우저가 안 열리면 주소창에 $URL"; return
    fi
  done
  echo; echo "!!! UI 가 60초 안에 안 떴습니다. 로그에서 web_ui 를 찾아 보세요 (bash yolo_real.sh ui 로 화면만 확인)"; echo
}

start() {  # $1 = preview | dry | demo | rl | rl-best
  doctor || exit 1
  local ARM=false EXEC=true W
  case "$1" in preview) EXEC=false; W="물건은 집지 않습니다 (계획 · 팝업까지).";;
               dry)     W="물건은 집지 않습니다 (제어 점검까지).";;
               demo|rl|rl-best) ARM=true; W="팝업에서 [네] 를 누르면 실제로 물건을 집습니다.";; esac
  echo; echo "!! 실제 로봇입니다. 주문하면 카메라로 보려고 관찰 자세로 움직입니다. $W"
  [ "$ARM" = true ] && echo "!! 팔 전체 충돌은 검사하지 않습니다. 물건 1~2개부터. 안 담기면 팝업 없이 다시 움직이니 끝날 때까지 손을 넣지 마세요."
  safety
  if [ "$VOICE" != off ] && [ -z "$OPENAI_API_KEY" ]; then
    echo "음성 주문(\"헬로 로키 → 오레오 하나 포장해 줘\")을 쓰려면 OpenAI 키가 필요합니다."
    read -rsp "OpenAI 키를 붙여 넣고 Enter (화면에 안 보임, 저장 안 함, 그냥 Enter 면 CV 로만 진행): " OPENAI_API_KEY; echo
    [ -n "$OPENAI_API_KEY" ] && export OPENAI_API_KEY
  fi
  [ "$VOICE" != off ] && [ -n "$OPENAI_API_KEY" ] && VOICE=on || VOICE=off
  case "$1" in rl) CV_START=off;; esac               # rl 은 loop 가 주문함
  # 계획 확인: 실제 로봇 + 강화학습 계획은 사람 확인이 필수 (cobot2_bringup 안전 규칙: "real PPO requires ... manual confirmation")
  #   → 시작 창 버튼 → 계획 3D 팝업 [네] → 로봇 동작. 기존 알고리즘(ALGO=exact)만 CONFIRM=auto 로 팝업 없이 가능
  CONFIRM="${CONFIRM:-popup}"
  if [ "$CONFIRM" = auto ] && [ "${ALGO:-ppo}" != exact ]; then echo "CONFIRM=auto 는 강화학습 계획에서 쓸 수 없음 (안전 규칙) → popup"; CONFIRM=popup; fi
  echo "계획 확인: $([ "$CONFIRM" = auto ] && echo '없음 (기존 알고리즘, 버튼 누르면 바로 적재)' || echo '시작 창 버튼 → 3D 팝업 [네] → 로봇 적재')"
  local LEARN="" GREEDY=false; case "$1" in rl|rl-best) LEARN="$ROOT/demo/runs/episodes";; esac; [ "$1" = rl-best ] && GREEDY=true
  local PPO_ARGS=(ppo_checkpoint:="$PPO" ppo_grid_mm:="$GRID" ppo_execute:=$EXEC planner_python:="$VPY" ${LEARN:+ppo_learn_dir:="$LEARN" ppo_greedy:=$GREEDY})
  # 눕힌 배치 후보(세운 물건을 눕혀 놓는 PPO 계획). MuJoCo 스크립트는 on 으로 두었지만 깨끗한 환경(env -i)으로 넘어가지 않아
  #   학습 중에는 실제로 꺼진 채였다 → 학습한 정책과 같게 기본 off. 켜려면 PPO_LYING=on (정책이 본 적 없는 후보가 늘어남)
  export PPO_LYING="${PPO_LYING:-off}"
  if [ "${ALGO:-ppo}" = exact ]; then
    case "$1" in rl|rl-best) echo "ALGO=exact 는 preview · dry · demo 로"; exit 1;; esac
    PPO_ARGS=(); echo "계획: 기존 알고리즘 (강화학습 안 씀)"
  else echo "계획: 강화학습 ($PPO, $([ "$1" = rl ] && echo '정책이 자리를 뽑아 시도 · 기록' || echo '가장 좋은 배치')). 배치를 못 찾으면 기존 알고리즘"; fi
  echo; echo "화면: $URL"
  echo "주문 방법:"
  [ "$VOICE" = on ] && echo "  · 음성: 시작 창 · UI 의 [주문 시작] 버튼 (호출어로 항상 듣게 하려면 VOICE_AUTO=true)"
  [ "$CV_START" = on ] && echo "  · 시작 창: [CV로 적재하기] (카메라로 보고 보이는 물건 전부) · [음성으로 적재하기] (\"네, 말씀하세요\" 뒤 주문) → 로봇 적재"
  echo "  · 터미널 2: bash $ROOT/yolo_real.sh pack · order 오레오:1"
  [ "$1" = rl ] || [ "$1" = rl-best ] && echo "강화학습 루프 (터미널 2): bash $ROOT/yolo_real.sh loop"
  echo "끝내기: Ctrl+C"; echo
  watch_ui & local W_PID=$!; local C_PID=""
  [ "$CV_START" = on ] && { cv_start & C_PID=$!; }
  trap 'kill $W_PID $C_PID 2>/dev/null; pkill -f "yolo_real_cv_start" 2>/dev/null' EXIT
  run_clean ros2 launch cobot2_bringup system.launch.py mode:=real host:="$ROBOT_IP" arm:=$ARM repo_root:="$ROOT" \
    camera:=on perception:=real perception_observe:=true model_path:="$MODEL" yolo_python:="$YPY" \
    ${BOX_POSE:+box_view_pose:="$BOX_POSE"} "${PPO_ARGS[@]}" \
    voice:="$VOICE" voice_python:="$VPY" voice_auto_listen:="$([ "$VOICE" = on ] && echo "${VOICE_AUTO:-false}" || echo false)" \
    announce:="${ANNOUNCE:-auto}" ui:=on check:=on gate:=false confirm:="$CONFIRM" port:="$PORT"
}

wait_order_done() {   # 음성 주문 뒤: /alert 에 주문 끝(완료 · 실패 · 취소)이 올 때까지 진행 상황을 보여 줌 (최대 30분)
  run_clean python3 - <<'PY'
import json, time, rclpy
from std_msgs.msg import String
GOING = ("BOX_SELECTED", "ITEMS_LEFT", "BOX_FULL", "HIDDEN_FOUND", "HIDDEN_NO_SPACE")
rclpy.init(); n = rclpy.create_node("yolo_real_wait_order"); done = []
def on(m):
    d = json.loads(m.data); print(f"{time.strftime('%H:%M:%S')}  [{d.get('code') or d.get('kind')}] {d.get('text')}", flush=True)
    if d.get("kind") != "manual" and d.get("code") and d.get("code") not in GOING and d.get("order_id"):
        done.append(d)
n.create_subscription(String, "/alert", on, 10); end = time.monotonic() + 1800
while time.monotonic() < end and not done:
    rclpy.spin_once(n, timeout_sec=0.2)
n.destroy_node(); rclpy.try_shutdown()
PY
}

cv_start() {   # 시작 창 (계획 · 제어가 준비되면 뜸): [CV로 적재하기] · [음성으로 적재하기] → 주문 → 계획 → 로봇 적재 → 끝나면 다시 창
  for _ in $(seq 120); do sleep 2; run_clean ros2 action list 2>/dev/null | grep -q "^/pack$" && break; done
  sleep 3
  local pick
  while :; do
    /usr/bin/python3 - "$VOICE" "$1" <<'PY'
import sys, tkinter as tk
voice, mode = sys.argv[1] == "on", sys.argv[2]
r = tk.Tk(); r.title("yolo_real_cv_start · 적재 시작"); r.attributes("-topmost", True); r.geometry("+40+40")
res = {"code": 1}
note = {"preview": "(미리보기: 계획 · 팝업까지, 물건은 안 집음)", "dry": "(제어 점검: 물건은 안 집음)"}.get(mode, "누르면 로봇이 바로 집어서 적재합니다.")
tk.Label(r, text="작업대에 물건을 놓고 손을 뺀 뒤 고르세요.\n"
         "· CV: 로봇이 관찰 자세에서 카메라(YOLO)로 보고, 보이는 물건을 전부 적재\n"
         "· 음성: \"네, 말씀하세요\" 뒤에 \"오레오 하나 포장해 줘\" 처럼 주문\n" + note,
         font=("Noto Sans CJK KR", 12), justify="left", padx=16, pady=12).pack()
f = tk.Frame(r); f.pack(pady=(0, 12))
def pick(c): res["code"] = c; r.destroy()
tk.Button(f, text="CV로 적재하기", font=("Noto Sans CJK KR", 13, "bold"), bg="#2a6fdb", fg="white", padx=14, pady=6,
          command=lambda: pick(10)).pack(side="left", padx=6)
tk.Button(f, text="음성으로 적재하기" if voice else "음성 (꺼짐: OpenAI 키 없음)", font=("Noto Sans CJK KR", 13, "bold"),
          bg="#e07b39" if voice else "#bbbbbb", fg="white", padx=14, pady=6, state="normal" if voice else "disabled",
          command=lambda: pick(11)).pack(side="left", padx=6)
tk.Button(f, text="닫기", font=("Noto Sans CJK KR", 12), padx=10, pady=6, command=lambda: pick(1)).pack(side="left", padx=6)
r.protocol("WM_DELETE_WINDOW", lambda: pick(1))
r.mainloop(); sys.exit(res["code"])
PY
    pick=$?
    case "$pick" in
      10) echo; echo ">>> CV 로 적재: 카메라로 보고 보이는 물건을 전부 담습니다"; echo
          run_clean ros2 run pack_control_sim send_order --items --box "" --wait 1800 --until-done ;;
      11) echo; echo ">>> 음성으로 적재: \"네, 말씀하세요\" 뒤에 주문하세요 (예: 오레오 하나 포장해 줘)"; echo
          out="$(run_clean ros2 service call /voice/order std_srvs/srv/Trigger 2>&1)"; echo "$out" | tail -3
          if echo "$out" | grep -q "success=True"; then wait_order_done
          else echo ">>> 음성 주문이 안 됐습니다 (위 메시지 확인). 다시 고르세요"; fi ;;
      *) break ;;
    esac
  done
  echo ">>> 시작 창을 닫았습니다 (다시: 터미널 2 에서 bash $ROOT/yolo_real.sh pack · voice)"
}

save_local() {   # 로컬 DB 사본: 기록 · 에피소드 · 모델 (바뀐 것만)
  local D="$ROOT/demo/runs"; mkdir -p "$LOCAL_OUT/episodes" || return
  for f in loop_log.jsonl update_log.jsonl eval_log.jsonl; do [ -f "$D/$f" ] && cp -u "$D/$f" "$LOCAL_OUT/"; done
  [ -d "$D/episodes" ] && cp -ru "$D/episodes/." "$LOCAL_OUT/episodes/"
  [ -f "$PPO" ] && cp -u "$PPO" "$LOCAL_OUT/ppo_latest.pt"
  [ -f "$D/training/replay_auto.json" ] && cp -u "$D/training/replay_auto.json" "$LOCAL_OUT/"
  date '+%F %T' > "$LOCAL_OUT/saved_at.txt"; echo "로컬 DB 저장: $LOCAL_OUT"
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
    echo "== 5. DB 접속 파일 (없어도 됨: 상품 · 상자 크기는 시드 값)"; mkdir -p db
    [ -f db/.env ] && echo "있음" || { cp "$HOME/cobot2/db/.env" db/.env 2>/dev/null && echo "~/cobot2/db/.env 를 복사 (공유 · 커밋 금지)" || echo "없음 → 시드 값 사용"; }
    [ -f "$HOME/cobot2_ws/install/setup.bash" ] || echo "!! 두산 패키지 ~/cobot2_ws 가 없음 (따로 빌드해야 함)"
    init_model
    if command -v nvidia-smi >/dev/null 2>&1; then echo "== 6. NVIDIA GPU 있음 → YOLO 를 CUDA 로"; bash "$ROOT/yolo_real.sh" gpu || exit 1
    else echo "== 6. NVIDIA GPU 없음 (AMD 내장 그래픽) → YOLO 는 CPU (CPU torch 그대로)"; fi
    echo "설치 끝 → bash yolo_real.sh build" ;;
  gpu) # YOLO 가상환경(~/.venvs/yolo)의 torch 를 CUDA 판으로 (강화학습 .phase2-venv 는 CPU 그대로: 신경망이 작아 GPU 이득 없음)
    command -v nvidia-smi >/dev/null 2>&1 || { echo "nvidia-smi 없음 → NVIDIA 드라이버부터 (sudo ubuntu-drivers install, 재부팅)"; exit 1; }
    nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
    TORCH_CUDA="${TORCH_CUDA:-cu126}"     # 안 되면 cu118 (오래된 드라이버) · cu128 (최신 GPU)
    [ -x "$YPY" ] || { python3 -m venv --system-site-packages "$HOME/.venvs/yolo" || exit 1; }
    "$HOME/.venvs/yolo/bin/pip" uninstall -y torch torchvision >/dev/null 2>&1
    "$HOME/.venvs/yolo/bin/pip" install torch torchvision --index-url "https://download.pytorch.org/whl/$TORCH_CUDA" || exit 1
    "$HOME/.venvs/yolo/bin/pip" install -r "$ROOT/requirements/yolo.txt" || exit 1
    "$YPY" -c "import torch; assert torch.cuda.is_available(), 'CUDA 를 못 씀 → TORCH_CUDA=cu118 등으로 다시'; print('YOLO GPU:', torch.cuda.get_device_name(0))" ;;
  build) cd "$ROOT/ws" && env -i HOME="$HOME" USER="$USER" LANG="${LANG:-ko_KR.UTF-8}" TERM="${TERM:-xterm}" \
           PATH="/usr/local/bin:/usr/bin:/bin:$HOME/.local/bin" bash --noprofile --norc -c \
           'source /opt/ros/jazzy/setup.bash && source "$HOME/cobot2_ws/install/setup.bash" && colcon build' ;;
  doctor) doctor ;;
  ui) FAIL=0; ui_checks; [ "$FAIL" = 0 ] || exit 1
      echo "화면만 켭니다 (로봇 · 카메라 없음). 끝내기: Ctrl+C"
      watch_ui & W_PID=$!; trap 'kill $W_PID 2>/dev/null' EXIT
      run_clean ros2 run ui web_ui --host 127.0.0.1 --port "$PORT" --no-gate ;;
  preview|dry|demo|rl|rl-best) start "$CMD" ;;
  live) start demo ;;                                  # 예전 이름
  pack) echo "!! 실제 로봇이 관찰 자세로 움직입니다. 카메라에 보이는 물건을 모두 담습니다 (집기 전에 팝업 [네])."
        echo "   끝날 때까지 작업대에 손을 넣거나 물건을 옮기지 마세요 (안 담기면 팝업 없이 다시 움직입니다)."
        safety; run_clean ros2 run pack_control_sim send_order --items --box "" --wait 1800 --until-done ;;
  order) echo "!! 주문하면 실제 로봇이 관찰 자세로 움직입니다. 작업대에서 손을 빼세요."
         [ $# -gt 0 ] || set -- 빼빼로:1 오레오:1
         safety; run_clean ros2 run pack_control_sim send_order --items "$@" --box "" --wait 1800 --until-done ;;
  voice) run_clean ros2 service call /voice/order std_srvs/srv/Trigger ;;
  loop) init_model
        echo "!! 에포크마다 실제 로봇이 움직이고 물건을 집습니다. 안내한 물건을 작업대에 놓고 손을 뺀 뒤 Enter, 집기 전에는 팝업 [네] 로 확인합니다."
        echo "   ${EPOCHS:-10} 에포크마다 이 컴퓨터에서 정책을 갱신합니다 (MuJoCo v6 와 같은 갱신: KL 0.08 · 반복 10 · 조합 기준 · 지난 기록 다시 쓰기)."
        safety
        run_clean python3 "$ROOT/demo/test/yolo_final_loop.py" --python "$VPY" --checkpoint "$PPO" \
          --epochs "${EPOCHS:-10}" --batches "${BATCHES:-1}" $([ "$VOICE" = on ] && echo --voice) $([ "${CVSCORE:-apply}" = apply ] && echo --cv-apply) \
          $([ "$STUCK" = auto ] && echo --stuck-auto) ${COMBOS:+--combos "$COMBOS"} ${EVAL:+--eval "$EVAL"} \
          --products "${PRODUCTS:-빼빼로,오레오,마이쮸}" --min-items "${MIN_ITEMS:-2}" --max-items "${MAX_ITEMS:-3}" --max-each "${MAX_EACH:-1}" \
          --settings "cv=yolo,robot=real,faults=off,assist=off,gap=15,yolo_device=$YOLO_DEVICE" --no-db
        save_local ;;
  view) echo "상자 위 촬영 자세 자동 계산 값 (BOX_POSE=auto 일 때 로봇이 가는 자세, 로봇 연결 안 함)"
        /usr/bin/python3 "$ROOT/demo/test/box_view_preview.py" ;;
  status) /usr/bin/python3 "$ROOT/demo/test/status.py" "$@" ;;
  save) save_local ;;
  *) usage ;;
esac
