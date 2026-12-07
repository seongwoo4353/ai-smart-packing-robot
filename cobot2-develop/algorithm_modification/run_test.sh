#!/usr/bin/env bash
# 알고리즘 수정본 전체 실행 (로봇 카메라 CV/YOLO 검출 · 알고리즘 · 결과 팝업 · 웹 UI · TTS · 로봇 제어, 음성 주문은 VOICE=on). 사용법: bash run_test.sh help
# 이 폴더의 빌드만 쓴다. 다른 작업 공간을 source 한 터미널에서 실행해도 섞이지 않게 환경을 새로 만든다.
ALGO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROBOT_IP="${ROBOT_IP:-192.168.1.100}"
PORT="${PORT:-8000}"
DOMAIN="${ROS_DOMAIN_ID_TEST:-48}"
MODEL="${MODEL:-$ALGO/models/best.pt}"
BOX_POSE="${BOX_POSE:-}"   # 상자 위 관찰 자세 "x,y,z,a,b,c" (실물에서 확인한 값만). 비면 상자 보기 끔
CMD="${1:-run}"; [ $# -gt 0 ] && shift

usage() {
  cat <<EOF
bash run_test.sh            전체 켜기: 로봇 · 카메라 · YOLO · 알고리즘 · 웹 UI · TTS (음성 주문 없음)
bash run_test.sh pack       시작 (다른 터미널): 카메라로 보기 → YOLO 검출 → 검출된 물건 전부 계획 → [네] → 하나씩 적재 · CV 로 담겼는지 확인 · 안 담겼으면 다시
bash run_test.sh build      빌드 (처음 한 번, 코드를 고친 뒤)
bash run_test.sh doctor     준비 상태 점검 (로봇은 안 움직임)
bash run_test.sh order 빼빼로:1 오레오:1   물건을 골라서 시작 (다른 터미널)
선택: DRY=1 bash run_test.sh   팝업까지만, 물건은 안 집음 (카메라로 보려고 움직이기는 함)
      MIC=마이크 소스 이름 (pactl list short sources) / UI=off / TTS=off / VOICE=on (음성 주문도 켬) / PORT=8000 / ROBOT_IP=주소 / MODEL=/경로/best.pt
EOF
}

# 깨끗한 환경에서 실행 (화면 · 소리 · DDS 설정 · 키만 넘김)
run_clean() {
  env -i HOME="$HOME" USER="$USER" LANG="${LANG:-ko_KR.UTF-8}" TERM="${TERM:-xterm}" SHELL=/bin/bash \
    PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:$HOME/.local/bin" \
    DISPLAY="$DISPLAY" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" XAUTHORITY="$XAUTHORITY" \
    XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" DBUS_SESSION_BUS_ADDRESS="$DBUS_SESSION_BUS_ADDRESS" \
    XDG_SESSION_TYPE="$XDG_SESSION_TYPE" ROS_DOMAIN_ID="$DOMAIN" \
    ${RMW_IMPLEMENTATION:+RMW_IMPLEMENTATION="$RMW_IMPLEMENTATION"} ${CYCLONEDDS_URI:+CYCLONEDDS_URI="$CYCLONEDDS_URI"} \
    ${OPENAI_API_KEY:+OPENAI_API_KEY="$OPENAI_API_KEY"} ${VOICE_MIC_DEVICE:+VOICE_MIC_DEVICE="$VOICE_MIC_DEVICE"} \
    ALGO="$ALGO" bash --noprofile --norc -c '
      source /opt/ros/jazzy/setup.bash && source "$HOME/cobot2_ws/install/setup.bash" || exit 1
      [ "$1" = "--base" ] && { shift; } || { source "$ALGO/ws/install/setup.bash" || exit 1; }
      exec "$@"' _ "$@"
}

ok()   { echo "  [됨]   $*"; }
bad()  { echo "  [안됨] $*"; FAIL=1; }
warn() { echo "  [주의] $*"; }

running() { pgrep -af "system.launch.py|ros2_control_node|/pack_server|/packing_planner/planner|pack_sim_server|m0609_rg2" | grep -v "run_test.sh" ; }

# 이어폰(USB · 블루투스) 마이크가 있으면 기본 마이크로. MIC=pactl 소스 이름 으로 직접 고를 수 있음
pick_mic() {
  [ "${VOICE:-off}" = on ] || return 0
  local m="${MIC:-$(pactl list short sources 2>/dev/null | awk '{print $2}' | grep -E '^(bluez_input|alsa_input\.usb)' | grep -v realsense -i | head -1)}"
  [ -n "$m" ] && { pactl set-default-source "$m" && pactl set-source-mute "$m" 0; }
}

# 기본 마이크 2초 크기 (저장 안 함): 0 이면 무음
mic_level() {
  timeout 15 python3 - 2>/dev/null <<'PY'
import numpy as np, sounddevice as sd
a = sd.rec(32000, samplerate=16000, channels=1, dtype="int16"); sd.wait()
print(int(abs(a[8000:, 0].astype(int)).max()))
PY
}

doctor() {
  FAIL=0
  pick_mic
  echo "== 공통"
  if [ -f "$ALGO/ws/install/setup.bash" ]; then
    for p in cobot2_bringup packing_planner packing_interfaces pack_control_sim robot_control perception db_server manual_control voice_processing ui system_check; do
      [ -d "$ALGO/ws/install/$p" ] || bad "빌드 안 됨: $p → bash run_test.sh build"
    done
    for p in packing_planner perception ui cobot2_bringup pack_control_sim robot_control voice_processing db_server system_check manual_control; do
      d="$(find "$ALGO/ws/install/$p/lib" -type d -path "*site-packages/$p" 2>/dev/null | head -1)"
      [ -n "$d" ] && ! diff -rq -x __pycache__ -x static "$ALGO/ws/src/$p/$p" "$d" >/dev/null 2>&1 && bad "빌드가 예전 코드임: $p → bash run_test.sh build"
    done
    diff -q "$ALGO/ws/src/packing_planner/config/planner.yaml" "$ALGO/ws/install/packing_planner/share/packing_planner/config/planner.yaml" >/dev/null 2>&1 || bad "빌드가 예전 설정임: planner.yaml → bash run_test.sh build"
    diff -q "$ALGO/ws/src/cobot2_bringup/launch/system.launch.py" "$ALGO/ws/install/cobot2_bringup/share/cobot2_bringup/launch/system.launch.py" >/dev/null 2>&1 || bad "빌드가 예전 launch 임 → bash run_test.sh build"
    [ "$FAIL" = 0 ] && ok "빌드 ($ALGO/ws/install, 지금 코드와 같음)"
  else bad "빌드 안 됨 → bash run_test.sh build"; fi
  [ -f "$HOME/cobot2_ws/install/setup.bash" ] && ok "두산 패키지" || bad "~/cobot2_ws/install 없음"
  if R="$(running)"; [ -n "$R" ]; then bad "다른 로봇 실행이 떠 있음 (그 터미널에서 Ctrl+C):"; echo "$R" | cut -c1-110 | sed 's/^/           /'; else ok "다른 로봇 실행 없음"; fi
  if [ -f "$ALGO/db/.env" ]; then ok "DB 접속 파일"; else warn "DB 접속 파일 없음 → 시드 값 사용 (mkdir -p $ALGO/db && cp ~/cobot2/db/.env $ALGO/db/)"; fi
  python3 -c "import rdflib" 2>/dev/null && ok "rdflib" || warn "rdflib 없음 → sudo apt install -y python3-rdflib (없으면 물건 크기를 robot.yaml 값으로 봄)"
  python3 -c "import tkinter, matplotlib" 2>/dev/null && ok "결과 팝업 (tkinter · matplotlib)" || bad "python3-tk · python3-matplotlib 설치"
  if [ "${UI:-on}" = on ]; then
    echo "== 웹 UI"
    python3 -c "import fastapi, uvicorn" 2>/dev/null && ok "fastapi · uvicorn" || bad "웹 UI 패키지 없음 → pip install --user --break-system-packages fastapi uvicorn"
    ss -ltn 2>/dev/null | grep -qE "[:.]$PORT " && bad "포트 $PORT 를 다른 프로그램이 쓰는 중 → 끄거나 PORT=8001 bash run_test.sh" || ok "포트 $PORT"
  fi
  if [ "${TTS:-auto}" != off ]; then
    echo "== TTS (말로 안내)"
    python3 -c "import edge_tts" 2>/dev/null && ok "edge-tts" || bad "edge-tts 없음 → pip install --user --break-system-packages edge-tts   (소리 없이 하려면 TTS=off)"
    command -v ffplay >/dev/null && ok "ffplay" || bad "ffplay 없음 → sudo apt install -y ffmpeg"
    ok "스피커: $(pactl get-default-sink 2>/dev/null) ($(pactl get-sink-volume @DEFAULT_SINK@ 2>/dev/null | grep -o '[0-9]*%' | head -1))"
    [ "$(pactl get-sink-mute @DEFAULT_SINK@ 2>/dev/null | grep -cE 'yes|예')" = 1 ] && warn "스피커가 음소거됨"
  fi
  if [ "${VOICE:-off}" = on ]; then
    echo "== 음성"
    python3 -c "import sounddevice, pyaudio, openai, openwakeword, dotenv, langchain_openai, scipy" 2>/dev/null && ok "음성 파이썬 패키지" || bad "음성 파이썬 패키지 빠짐 (sounddevice pyaudio openai openwakeword python-dotenv langchain-openai scipy)"
    SRC="$(pactl get-default-source 2>/dev/null)"; case "$SRC" in ""|*.monitor) bad "마이크 없음";; *) ok "마이크: $SRC ($(pactl get-source-volume @DEFAULT_SOURCE@ 2>/dev/null | grep -o '[0-9]*%' | head -1))";; esac
    [ "$(pactl get-source-mute @DEFAULT_SOURCE@ 2>/dev/null | grep -cE 'yes|예')" = 1 ] && bad "마이크가 음소거됨"
    case "$SRC" in bluez_input*|*usb*) ok "이어폰 마이크 사용 중";; *) warn "이어폰(USB · 블루투스) 마이크 없음 → 위 마이크 사용";; esac
    LV="$(mic_level)"; case "$LV" in "") bad "마이크 녹음 실패";; 0) bad "마이크가 무음(0) → 다른 마이크로 (MIC=소스이름)";; *) ok "마이크 소리 들어옴 (최대 $LV)";; esac
    [ -n "$OPENAI_API_KEY" ] && ok "OpenAI 키 (이 터미널)" || warn "OpenAI 키 없음 → 시작할 때 입력을 물어봄"
  fi
    echo "== 실제 로봇 · 카메라 (CV · YOLO)"
    ping -c1 -W1 "$ROBOT_IP" >/dev/null 2>&1 && ok "로봇 $ROBOT_IP 응답" || bad "로봇 $ROBOT_IP 응답 없음 (랜선 · PC 주소 192.168.1.x)"
    timeout 2 bash -c "</dev/tcp/$ROBOT_IP/12345" 2>/dev/null && ok "두산 포트 12345" || bad "두산 포트 12345 안 열림"
    [ -d /opt/ros/jazzy/share/realsense2_camera ] && ok "realsense2_camera" || bad "realsense2_camera 없음 → sudo apt install -y ros-jazzy-realsense2-camera"
    lsusb 2>/dev/null | grep -q "8086:0b" && ok "RealSense (USB)" || bad "로봇 손목 카메라(RealSense)가 이 컴퓨터 USB 에 안 보임 → 카메라 USB 선을 이 노트북에 꽂기"
    [ -x "$HOME/.venvs/yolo/bin/python" ] && "$HOME/.venvs/yolo/bin/python" -c "import ultralytics" 2>/dev/null && ok "YOLO 가상환경" || bad "~/.venvs/yolo 또는 ultralytics 없음"
    for d in /sys/bus/usb/devices/*; do
      [ "$(cat "$d/idVendor" 2>/dev/null)" = 8086 ] && grep -qi realsense "$d/product" 2>/dev/null && [ "$(cat "$d/speed")" -lt 5000 ] &&
        warn "카메라가 USB 2 속도($(cat "$d/speed")Mbps) → 인식이 느리거나 흐리면 USB 3 포트 · 선으로"
    done
    [ -f "$MODEL" ] && ok "YOLO 모델 $MODEL" || bad "YOLO 모델 없음: $MODEL"
    echo "  [사람] 티치 펜던트: 서보 켜짐 · 자동(원격) · TCP GripperDA_v1 · 공구 무게 Tool Weight, 비상정지 옆에 사람"
  echo; [ "$FAIL" = 0 ] && echo "→ 시작할 수 있습니다." || echo "→ [안됨] 을 먼저 해결하세요."
  return $FAIL
}

need_key() {
  [ "${VOICE:-off}" = on ] || return 0
  if [ -z "$OPENAI_API_KEY" ]; then
    read -rsp "OpenAI 키를 붙여 넣고 Enter (화면에 안 보임, 저장 안 함. 그냥 Enter 면 음성 끔): " OPENAI_API_KEY; echo
    [ -n "$OPENAI_API_KEY" ] && export OPENAI_API_KEY || { VOICE=off; echo "음성 끔 → 다른 터미널에서: bash run_test.sh order 빼빼로:1 오레오:1"; }
  fi
}

guide() {
  echo
  echo "시작: 로그에 '/pack 액션 서버 준비' 가 나오면 다른 터미널에서   bash $ALGO/run_test.sh pack"
  echo "      → 로봇이 관찰 자세로 이동 → 카메라 + YOLO 검출 → 검출된 물건 전부로 상자 · 자리 계획"
  [ "${VOICE:-off}" = on ] && echo "      (음성: \"헬로 로키\" → \"오레오 하나 포장해 줘\")"
  echo "결과: 상자 번호와 3D 적재 팝업 → 그 상자를 테이프 자리에 놓고 [네] → 로봇 적재"
  [ "${UI:-on}" = on ] && echo "화면: http://127.0.0.1:$PORT  (YOLO 사진 · 3D · 마이크/로봇/카메라 상태, 개발자 모드 #dev). 준비되면 브라우저가 열림"
  echo "적재 확인: 물건마다 CV 로 봄 → \"○○가 잘 적재 되었습니다\" / \"적재를 다시 진행합니다\" (다시 적재는 팝업 없이 움직임, 최대 3번)"
  [ -n "$BOX_POSE" ] && echo "상자 보기: 켬 ($BOX_POSE)" || echo "상자 보기: 끔 (작업대만 보고 판단)"
  echo "끝내기: Ctrl+C"
  echo
}

launch() {
  if [ "${UI:-on}" = on ]; then   # 화면이 준비되면 브라우저 열기
    ( for _ in $(seq 60); do sleep 1; timeout 1 bash -c "</dev/tcp/127.0.0.1/$PORT" 2>/dev/null && { xdg-open "http://127.0.0.1:$PORT" >/dev/null 2>&1; break; }; done ) &
  fi
  run_clean ros2 launch cobot2_bringup system.launch.py camera:=on perception:=real voice:="${VOICE:-off}" ui:="${UI:-on}" check:="${UI:-on}" \
    announce:="${TTS:-auto}" port:="$PORT" confirm:=popup ${BOX_POSE:+box_view_pose:="$BOX_POSE"} repo_root:="$ALGO" "$@"
}

case "$CMD" in
  build)  cd "$ALGO/ws" && run_clean --base colcon build ;;
  doctor) doctor ;;
  run)
    doctor || exit 1
    ARM=true; [ -n "$DRY" ] && ARM=false
    echo
    echo "!! 실제 로봇입니다. pack 을 실행하면 카메라로 보려고 로봇이 움직이고, 팝업에서 [네] 를 누르면 물건을 집습니다."
    [ "$ARM" = false ] && echo "   (DRY=1: 물건은 집지 않음)"
    read -rp "비상정지 옆에 사람이 있고 작업 영역이 비었으면 yes 입력: " A; [ "$A" = yes ] || { echo "중단"; exit 1; }
    need_key; guide
    launch mode:=real host:="$ROBOT_IP" arm:=$ARM model_path:="$MODEL" "$@" ;;
  pack)
    echo "!! 실제 로봇이 관찰 자세로 움직입니다. 카메라에 보이는 물건을 모두 담습니다 (집기 전에 [네] 확인)."
    echo "   끝날 때까지 작업대에 손을 넣거나 물건을 옮기지 마세요 (안 담기면 팝업 없이 다시 움직입니다)."
    read -rp "비상정지 옆에 사람이 있고 작업 영역이 비었으면 yes 입력: " A; [ "$A" = yes ] || { echo "중단"; exit 1; }
    run_clean ros2 run pack_control_sim send_order --items --box "" --wait 1800 --until-done ;;
  order)  [ $# -gt 0 ] || set -- 빼빼로:1 오레오:1 마이쮸:1
          run_clean ros2 run pack_control_sim send_order --items "$@" --box "" --wait 1800 --until-done ;;
  *) usage ;;
esac
