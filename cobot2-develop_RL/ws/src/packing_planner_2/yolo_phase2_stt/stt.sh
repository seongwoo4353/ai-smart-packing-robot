#!/usr/bin/env bash
# 음성 주문 → 적재 계획 강화학습 → 동작 제어 (MuJoCo 가상 로봇). 사용법: bash yolo_phase2_stt/stt.sh help
# 시뮬 · 계획 · 제어 · DB 저장은 상위 폴더 yolo_phase2_muzoko.sh 를 그대로 쓰고, 주문 단계만 가상 음성(stt_loop.py)으로 바꾼다.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$HERE")"
CMD="${1:-help}"; [ $# -gt 0 ] && shift

usage() {
  cat <<EOF
bash yolo_phase2_stt/stt.sh check        음성만 확인 (시뮬 없이): 문장 → 합성 → 잡음 → STT → 해석, 조합 5개
bash yolo_phase2_stt/stt.sh rl           터미널 1: 가상 로봇 · 계획(PPO 학습 모드) · 제어 켜기 (yolo_phase2_muzoko.sh rl 과 같음)
bash yolo_phase2_stt/stt.sh loop         터미널 2: 음성 주문으로 에포크 반복 (EPOCHS=20 마다 갱신, BATCHES=1)
bash yolo_phase2_stt/stt.sh auto         혼자 오래: 켜기 + 음성 주문 강화학습 + 꺼지면 다시 (TOTAL=800, yolo_phase2_muzoko.sh auto 와 같은 방식)
선택: TTS=edge (기본, 키 없음 · 인터넷) / openai / text (음성 없이 문장)   SNR="15 30" (잡음 dB 범위)   TRIES=3 (다시 말하기)
      STT · 해석은 OpenAI (키를 물어봄, 저장 안 함). 키 없이 Enter 면 문장 그대로 · 규칙 해석
      그 밖의 옵션은 yolo_phase2_muzoko.sh 와 같음 (PRODUCTS · MIN_ITEMS · MAX_ITEMS · SIM_FAULTS · RLDB ...)
EOF
}

ask_key() {
  [ "${TTS:-edge}" = text ] && return
  if [ -z "$OPENAI_API_KEY" ]; then
    read -rsp "OpenAI 키를 붙여 넣고 Enter (STT · 해석용, 화면에 안 보임 · 저장 안 함. 없으면 그냥 Enter): " OPENAI_API_KEY; echo
    [ -n "$OPENAI_API_KEY" ] && export OPENAI_API_KEY
  fi
}

export LOOP_PY="$HERE/stt_loop.py"
export LOOP_ARGS="--tts ${TTS:-edge} --snr ${SNR:-15 30} --tries ${TRIES:-3}"

case "$CMD" in
  help|-h|--help) usage ;;
  check) ask_key; cd "$ROOT" && OPENAI_API_KEY="$OPENAI_API_KEY" /usr/bin/python3 "$HERE/check_voice.py" --tts "${TTS:-edge}" --snr ${SNR:-15 30} ;;
  rl) exec bash "$ROOT/yolo_phase2_muzoko.sh" rl "$@" ;;
  loop) ask_key; exec bash "$ROOT/yolo_phase2_muzoko.sh" loop "$@" ;;
  auto) ask_key; exec bash "$ROOT/yolo_phase2_muzoko.sh" auto "$@" ;;
  *) usage; exit 1 ;;
esac
