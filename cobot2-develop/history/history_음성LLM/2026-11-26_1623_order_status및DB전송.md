# order_status및DB전송

- 파트: 음성LLM
- 작업자: HOTEASIK
- 일시: 2026-11-26 16:23
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
`status`를 `order_status`로 바꾸고, ok인 주문만 DB로 보낸다.

## 한 일
- `status` → `order_status`: `order_parser.py`(LLM 스키마 · 프롬프트), `interpret.py`, `voice_order_node.py`, `voice_order_eval.py`, `test_data/phase1_orders.jsonl`
- 새 파일 `order_record.py`: `should_save()`(ok만 True), `to_db_record()`(ERD 필드 + 제안 필드)
- `voice_order_node.py`: ok일 때 `/order`와 함께 `/db/order` 발행
- 확인 (빌드 안 함, 소스에서 실행)
  - `should_save`: ok만 True, 나머지 5개 값은 False
  - 평가 세트 37/37 통과 (gpt-4o)

## 결정한 것
- 통합 기록 `2026-11-26_1623_order_status및DB전송` 참고

## 산출물
- `ws/src/voice_processing/voice_processing/order_record.py` 외 위 파일들

## 참고 자료
- `docs/데이터 흐름.webp`

## 다른 파트 영향
- DB·온톨로지: `/db/order` 수신 노드 필요

## 미해결 · 질문
- `db_server`가 없어서 실제 MongoDB 저장은 확인 안 함 (`pymongo`도 미설치)

## 다음 할 일
- DB 파트와 `/db/order` 형식 · 방식 확정
