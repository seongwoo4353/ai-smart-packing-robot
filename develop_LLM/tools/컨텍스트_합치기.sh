#!/usr/bin/env bash
# 파일을 직접 못 읽는 AI(웹 채팅 등)용: 프롬프트 + docs + 모든 history를 하나로 합친다.
# 사용법: git pull 한 뒤 tools/컨텍스트_합치기.sh
# 결과:   _전체컨텍스트.md  → 이 파일 내용을 AI 첫 메시지로 붙여 넣거나 첨부한다.
#         (.gitignore 대상. 저장소에 올리지 않는다)
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/_전체컨텍스트.md"

add() {
  echo ""
  echo "<!-- ===== 파일: ${1#$ROOT/} ===== -->"
  echo ""
  cat "$1"
  echo ""
}

{
  echo "# 전체 컨텍스트 (생성: $(date '+%Y-%m-%d %H:%M'))"
  if git -C "$ROOT" rev-parse --short HEAD >/dev/null 2>&1; then
    echo "> 기준 커밋: $(git -C "$ROOT" log -1 --format='%h %ad %s' --date=format:'%Y-%m-%d %H:%M')"
  fi
  echo "> 아래 '프롬프트.md'의 세션 시작 절차를 따르세요. 기록 읽기 단계는 이 파일로 대신합니다."
  add "$ROOT/프롬프트.md"
  for f in "$ROOT/docs/설계/결정사항.md" "$ROOT/docs/규약/인터페이스.md" "$ROOT/docs/흐름도/Phase별_흐름도.md" "$ROOT/docs/흐름도/초기_흐름도.md"; do
    [ -f "$f" ] && add "$f"
  done
  echo ""
  echo "# history (날짜·시각 오름차순)"
  # 파일명(날짜_시각) 기준으로 모든 파트를 섞어 시간순 정렬
  find "$ROOT/history" -type f -name '*.md' -printf '%f\t%p\n' | sort | cut -f2 | while read -r f; do
    add "$f"
  done
} > "$OUT"

echo "생성: $OUT ($(wc -c < "$OUT") bytes)"
