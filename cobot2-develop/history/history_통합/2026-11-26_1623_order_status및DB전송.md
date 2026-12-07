# order_status및DB전송

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-11-26 16:23
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
주문 JSON의 `status`를 ERD Order의 `order_status`로 맞추고, DB로 보내는 통로를 정한다.

## 한 일
- `docs/인터페이스.md`
  - `status` → `order_status`. 값은 그대로 (`ok` / `need_clarification` / `not_order` / `stop` / `cancel` / `count_mismatch`)
  - 새 Topic `/db/order` (임시): MongoDB Order 기록 `{order_id, order_status, items, mode, raw_text, box}`. **`order_status`가 ok일 때만** 보냄
- `docs/대화흐름.md`: `status` 표기를 `order_status`로 변경

## 결정한 것
- `order_status`에 음성 해석 결과 값을 쓴다 (`1617` 기록의 "관계 미정"은 이것으로 정리)
- ok인 주문만 DB에 저장

## 산출물
- `docs/인터페이스.md`, `docs/대화흐름.md`

## 참고 자료
- `docs/데이터 흐름.webp`

## 다른 파트 영향
- DB·온톨로지: `/db/order`를 받아 Order 컬렉션에 저장하고 `order_id`를 발급하는 `db_server` 필요
- 계획 · UI: `/order` 안의 필드 이름이 `order_status`로 바뀜

## 미해결 · 질문
- 작업 진행 · 완료 상태(진행 중, 완료 등)를 `order_status`에 이어서 쓸지 (계획 · 제어 파트가 갱신)
- `/db/order`를 Topic으로 둘지, `order_id`를 돌려받는 Service로 바꿀지
- `items[].product_id`는 여전히 미정
