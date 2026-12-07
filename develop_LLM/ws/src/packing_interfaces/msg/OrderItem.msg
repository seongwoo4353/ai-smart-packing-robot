# [제안] 주문 JSON items[] 한 줄. 통합 초안 2026-11-27
# items 는 name · count 를 쓴다 (확정: docs/인터페이스.md, 2026-11-26 통합)
# product_id 는 계획이 이름 매칭으로 채운다 (MongoDB Order.items[].product_id, FK). 음성 노드는 비워 둔다
string name
uint32 count
string product_id
