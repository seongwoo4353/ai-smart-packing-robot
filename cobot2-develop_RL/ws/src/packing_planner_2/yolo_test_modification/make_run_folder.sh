#!/usr/bin/env bash
# 브랜치(4kdia_RL_packing_planner_2)에서 MuJoCo 강화학습 실행 폴더 만들기 (2026-12-03)
#   기본 패키지(ws/src/*, packing_planner_2) 위에 오버레이(yolo_test_modification)를 덮어
#   yolo_phase2_muzoko ZIP 과 같은 구조의 폴더를 만든다. 모델 · 학습 데이터는 git 에 없으므로 따로 넣는다.
#
# 쓰는 법:
#   bash make_run_folder.sh [만들 폴더]          기본 ~/yolo_phase2_muzoko_branch
#   MODELS=~/yolo_phase2_muzoko/models bash make_run_folder.sh   YOLO 모델 폴더를 같이 복사
#   RUNS_ZIP=~/v4_로그_결과_200에포크_1203.zip bash make_run_folder.sh   v4 에피소드 · 모델도 같이 (results/mujoco_rl_v4_data 의 ZIP)
#   FORCE=1 bash make_run_folder.sh               이미 있는 폴더에 덮어씀 (demo/runs 는 그대로 둠)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"          # .../ws/src/packing_planner_2/yolo_test_modification
P2="$(dirname "$HERE")"                                       # .../ws/src/packing_planner_2
SRC="$(dirname "$P2")"                                        # .../ws/src
OUT="${1:-$HOME/yolo_phase2_muzoko_branch}"
PKGS=(cobot2_bringup db_server integration_mock manual_control pack_control_sim packing_interfaces perception robot_control system_check test ui voice_processing)

if [ -e "$OUT" ] && [ -z "${FORCE:-}" ]; then
  echo "이미 있음: $OUT  (덮어쓰려면 FORCE=1, 다른 곳이면 폴더 이름을 인자로)"; exit 1
fi
command -v rsync >/dev/null || { echo "rsync 가 필요합니다: sudo apt install -y rsync"; exit 1; }
EX=(--exclude __pycache__ --exclude '*.pyc' --exclude build --exclude install --exclude log)
mkdir -p "$OUT/ws/src" "$OUT/demo"

echo "1. 기본 패키지 (ws/src)"
for p in "${PKGS[@]}"; do
  [ -d "$SRC/$p" ] || { echo "  없음: $SRC/$p"; exit 1; }
  rsync -a "${EX[@]}" "$SRC/$p/" "$OUT/ws/src/$p/"
done
echo "2. 계획 기본 코드 (packing_planner_2 → ws/src/packing_planner, 팀 빌드 제외 표시 · 강화학습 문서 · 결과 · 오버레이는 빼고)"
rsync -a "${EX[@]}" --exclude COLCON_IGNORE --exclude /results --exclude /yolo_test_modification --exclude /yolo_real \
      --exclude /yolo_phase2_stt --exclude /smoke --exclude /docs/muzoko --exclude /docs/reports \
      --exclude '/docs/최종_테스트_방법_*' --exclude '/docs/v4_학습결과_*' --exclude '/docs/MuJoCo_*' --exclude '/docs/강화학습_*' \
      "$P2/" "$OUT/ws/src/packing_planner/"
echo "3. 오버레이 덮기 (yolo_test_modification/ws/src → ws/src, mujoco_sim 포함)"
rsync -a "${EX[@]}" "$HERE/ws/src/" "$OUT/ws/src/"
echo "3b. 누운 물건 집기 패치 얹기 (robot_control_lying/patches, robot_control 파일을 통째로 덮지 않음)"
command -v patch >/dev/null || { echo "patch 가 필요합니다: sudo apt install -y patch"; exit 1; }
for pf in "$HERE"/robot_control_lying/patches/*.patch; do
  patch -s -p1 -N -r - --no-backup-if-mismatch -d "$OUT/ws/src" < "$pf" || { echo "  패치가 안 맞음: $(basename "$pf") (robot_control 이 바뀌었는지 확인)"; exit 1; }
done
echo "4. 실행 스크립트 · 테스트 도구 · 설치 목록 · 데이터 · 음성 테스트"
rsync -a "${EX[@]}" --exclude runs "$HERE/demo/" "$OUT/demo/"
for d in requirements data yolo_phase2_stt; do rsync -a "${EX[@]}" "$HERE/$d/" "$OUT/$d/"; done
cp "$HERE/yolo_phase2_muzoko.sh" "$HERE/yolo_phase2_v6.sh" "$OUT/"
echo "5. 문서"
[ -d "$P2/docs/muzoko" ] && cp "$P2/docs/muzoko/"*.md "$OUT/"
cp "$P2/docs/"최종_테스트_방법_v6_1203.md "$OUT/" 2>/dev/null || true

mkdir -p "$OUT/models" "$OUT/demo/runs/training" "$OUT/demo/runs/episodes"
if [ -n "${MODELS:-}" ]; then echo "6. YOLO 모델 복사: $MODELS"; cp "$MODELS"/*.pt "$OUT/models/"; fi
if [ -n "${RUNS_ZIP:-}" ]; then
  echo "7. v4 데이터 풀기: $RUNS_ZIP"
  T="$(mktemp -d)"; unzip -q "$RUNS_ZIP" -d "$T"
  cp "$T"/v4_로그_결과_200/에피소드/* "$OUT/demo/runs/episodes/"
  cp "$T"/v4_로그_결과_200/모델/* "$OUT/demo/runs/training/"
  mkdir -p "$OUT/demo/runs/v4_데이터" && cp -r "$T"/v4_로그_결과_200/{결과,로그,설명.txt} "$OUT/demo/runs/v4_데이터/"
  rm -rf "$T"
fi

echo
echo "완료: $OUT"
[ -f "$OUT/models/best.pt" ] || echo "※ YOLO 모델 없음 → $OUT/models/best.pt 에 넣기 (팀 공유 드라이브 또는 ZIP 의 models/), 또는 MODELS=… 로 다시 실행"
[ -f "$OUT/demo/runs/training/ppo_5mm.pt" ] || echo "※ PPO 모델 없음 → $OUT/demo/runs/training/ppo_5mm.pt 에 넣기 (results/mujoco_rl_v4_data ZIP 의 모델/), 또는 RUNS_ZIP=… 로 다시 실행"
echo "다음: cd $OUT && bash yolo_phase2_muzoko.sh setup && bash yolo_phase2_muzoko.sh build && bash yolo_phase2_muzoko.sh doctor"
