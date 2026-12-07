#!/usr/bin/env bash
# 사용법: tools/새기록.sh <파트> <기능>
# 예)     tools/새기록.sh 인지 객체인식모델선정
# 결과:   history/history_인지/2026-11-26_1430_객체인식모델선정.md 를 템플릿으로 생성
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PARTS="공통 음성LLM 인지 DB온톨로지 계획 제어 통합 UI"

if [ $# -lt 2 ]; then
  echo "사용법: $0 <파트> <기능>"
  echo "파트: $PARTS"
  exit 1
fi

PART="$1"; shift
FEATURE="$(echo "$*" | tr ' ' '-')"
DIR="$ROOT/history/history_$PART"

if [ ! -d "$DIR" ]; then
  echo "알 수 없는 파트: $PART"
  echo "파트: $PARTS"
  exit 1
fi

STAMP="$(date '+%Y-%m-%d_%H%M')"
FILE="$DIR/${STAMP}_${FEATURE}.md"

if [ -e "$FILE" ]; then
  echo "이미 있음: $FILE"
  exit 1
fi

AUTHOR="$(git -C "$ROOT" config user.name 2>/dev/null || true)"

cat > "$FILE" <<EOF
# ${FEATURE}

- 파트: ${PART}
- 작업자: ${AUTHOR}
- 일시: $(date '+%Y-%m-%d %H:%M')
- 사용 AI:

## 목표


## 한 일
-

## 결정한 것
-

## 산출물
-

## 참고 자료
- 없음

## 다른 파트 영향
- 없음

## 미해결 · 질문
-

## 다음 할 일
-
EOF

echo "생성: $FILE"
