# [제안] 계획 파트 초안. 확정은 통합 파트가 docs/인터페이스.md 에서 한다.
std_msgs/Header header
string order_id
string packing_result_id   # MongoDB Packing Result 로 이어질 ID
string box_id             # MongoDB Box.box_id (선택된 상자)
geometry_msgs/Vector3 box_inner_mm
geometry_msgs/Pose box_pose          # 선반 기준 상자 내부 바닥 모서리
PackingItem[] items                  # 배열 순서 = 적재 순서
float32 space_utilization
float32 icepack_contact_ratio        # 차가운 물건과 아이스팩이 맞닿은 비율 (아이스팩 없으면 0)
float32 score
string method             # rule | search
uint8 phase
string pack_mode          # simple(그냥 적재) | same_kind(같은 물체끼리)
string[] box_traces       # 상자별 검토 결과 (규칙 2~4)
float32 compute_time_ms
string[] warnings
# ---- 부분 재계획
bool is_replan                       # true 면 items 는 '남은 물건'만. 이미 놓인 물건은 아래 목록
string[] fixed_instance_ids          # 상자 안에 이미 있는 물건 (움직이지 않음)
uint32 replan_count                  # 이 주문에서 몇 번째 재계획인지 (0 = 처음 계획)
