#!/usr/bin/env bash
# 브랜치에서 실제 로봇 강화학습 실행 폴더 만들기 (2026-12-03, yolo_real)
#   MuJoCo v6 실행 폴더와 같은 코드(기본 패키지 + yolo_test_modification 오버레이 + 누운 물건 집기 패치)에
#   실제 로봇 실행 스크립트(yolo_real.sh) · 문서 · MuJoCo v6 학습 모델을 얹는다.
#
#   bash make_yolo_real.sh [만들 폴더]                              기본 ~/yolo_real
#   MODELS=~/yolo_phase2_muzoko/models bash make_yolo_real.sh        YOLO 모델(best.pt) 폴더를 같이 복사
#   FORCE=1 bash make_yolo_real.sh                                   이미 있는 폴더에 코드만 다시 덮음 (demo/runs · 학습 기록은 그대로)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"          # .../ws/src/packing_planner_2/yolo_real
OUT="${1:-$HOME/yolo_real}"

bash "$HERE/../yolo_test_modification/make_run_folder.sh" "$OUT"
echo "8. 실물 설정 패치 (robot.yaml: 상품 8종 · 깊이 60 · 벽 넘기 · 다른 변 다시 집기 · 넘어뜨리기 push · 그리퍼 무시 영역)"
# 제어 파트 확인용 실물 패치(robot_control: ../yolo_test_modification/robot_control_lying/real_patches) → 인지 등 나머지(patches)
# 동작 코드(그리퍼 자리 무시 · YOLO 장치 · 제자리 밀기 · 인지 detector)는 기본 모듈(오버레이 · robot_control_lying/patches)에 들어 있음.
# 여기서는 실물 설정값(robot.yaml)만 얹는다 (제어 파트 확인용: ../yolo_test_modification/robot_control_lying/real_patches)
for pf in "$HERE"/../yolo_test_modification/robot_control_lying/real_patches/*.patch; do
  if patch -s -p1 -N --dry-run -d "$OUT/ws/src" < "$pf" >/dev/null 2>&1; then patch -s -p1 -N --no-backup-if-mismatch -d "$OUT/ws/src" < "$pf"
  elif patch -s -p1 -R --dry-run -d "$OUT/ws/src" < "$pf" >/dev/null 2>&1; then echo "  이미 들어 있음: $(basename "$pf")"
  else echo "  패치가 안 맞음: $(basename "$pf") (robot_control · perception 이 바뀌었는지 확인)"; exit 1; fi
done
echo "9. 실제 로봇 스크립트 · 문서 · MuJoCo v6 모델"
cp "$HERE/yolo_real.sh" "$OUT/"
cp "$HERE/"*.md "$OUT/" 2>/dev/null || true
mkdir -p "$OUT/models"
cp "$HERE/models/ppo_v6_sim.pt" "$OUT/models/"
echo
echo "완료: $OUT"
[ -f "$OUT/models/best.pt" ] || echo "※ YOLO 모델 없음 → $OUT/models/best.pt 에 넣기 (또는 MODELS=… 로 다시 실행)"
echo "다음: cd $OUT && bash yolo_real.sh setup && bash yolo_real.sh build && bash yolo_real.sh doctor"
