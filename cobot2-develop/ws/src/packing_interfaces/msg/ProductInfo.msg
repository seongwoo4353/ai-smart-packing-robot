# [제안] 계획 파트 초안. 확정은 통합 파트가 docs/인터페이스.md 에서 한다.
# DB·온톨로지 -> 계획. MongoDB Product(크기) + 온톨로지 속성(ERD 설계 기준)
string product_id
string product_name
float64 width             # MongoDB Product.width  (mm) [확인 필요: 단위]
float64 length            # MongoDB Product.length (mm)
float64 height            # MongoDB Product.height (mm)
float64 weight_g          # 온톨로지: 무게
bool is_valuable          # 온톨로지: 귀중품 여부
float32 fragility         # 온톨로지: 파손 위험 0~1 [제안: 척도 미정]
string temperature        # 온톨로지: 온도 민감성 room | cold | frozen | hot [제안]
string shape              # [제안] box | cylinder | hex_prism | sphere | irregular
float64 grip_width_mm     # [제안] 실제 파지 부분 폭. 0이면 짧은 변
