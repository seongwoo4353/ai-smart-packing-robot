# [제안] MongoDB Box 컬렉션 한 건 (상자 규격 조회용). 통합 초안 2026-11-27 (계획 파트 초안 기반, packing_interfaces 에 반영 2026-11-27 계획)
# box_id: 우체국 박스 호수 문자열 "1" | "2" | "2-1" (확정: 2026-11-27 통합)
string box_id
string box_name
float64 width             # 상자 내부 너비 (mm, 짧은 변)
float64 length            # 상자 내부 길이 (mm, 긴 변)
float64 height            # 상자 내부 높이 (mm)
# ---- 추가 (통합 2026-11-27): docs/인터페이스.md 상자 정보와 맞춤
string size               # UI 선택 값 small | medium | large (/ui/box_select, 주문 JSON box 와 같은 값)
string label              # 화면 표시 소 | 중 | 대
geometry_msgs/Vector3 outer_mm   # 외경 (x = 길이, y = 너비, z = 높이, mm)
